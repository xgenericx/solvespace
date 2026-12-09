"""Tests for slvs_bridge, slvs_ctl and slvs_mcp, against a fake bridge server.

    python -m unittest test_bridge        (from tools/bridge)

Run as `python test_bridge.py serve <file> --port 0 --idle-exit <min>` this
file is instead a fake headless `solvespace-cli serve`, which the sandbox
tests spawn in place of the real one.
"""
from __future__ import annotations

import contextlib
import copy
import hashlib
import io
import json
import os
import queue
import re
import secrets
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import zlib
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import slvs_bridge as sb  # noqa: E402
import slvs_ctl  # noqa: E402

THIS_FILE = str(Path(__file__).resolve())


# ---------------------------------------------------------------------------
# The fake server

def fake_split(text: str) -> list[str]:
    """The server's reading of a request's words (written apart from the client's quoting)."""
    words, i, n = [], 0, len(text)
    while i < n:
        if text[i] == " ":
            i += 1
        elif text[i] == '"':
            i += 1
            buf = []
            while i < n and text[i] != '"':
                if text[i] == "\\" and i + 1 < n:
                    buf.append(text[i + 1])
                    i += 2
                else:
                    buf.append(text[i])
                    i += 1
            if i >= n:
                raise ValueError("unterminated quote")
            i += 1
            words.append("".join(buf))
        else:
            j = i
            while j < n and text[j] != " ":
                j += 1
            words.append(text[i:j])
            i = j
    return words


def tiny_png() -> bytes:
    def chunk(kind: bytes, data: bytes) -> bytes:
        body = kind + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)
    ihdr = struct.pack(">IIBBBBB", 1, 1, 8, 2, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) +
            chunk(b"IDAT", zlib.compress(b"\x00\xff\x00\x00")) + chunk(b"IEND", b""))


def new_sketch() -> dict:
    return {"dims": {"c:1": 10.0, "c:2": 5.0}, "points": {"e:30004": [0.0, 0.0, 0.0]},
            "active": "g:2"}


def sketch_hash(sketch: dict) -> str:
    return hashlib.sha256(json.dumps(sketch, sort_keys=True).encode()).hexdigest()


class FakeFail(Exception):
    """A request refused. Each of `messages` is its text, or (code, text); `code`
    is the failure's, when it's one of them."""

    def __init__(self, error: str, messages=(), code: str | None = None):
        super().__init__(error)
        self.messages = list(messages)
        self.code = code


def coded_fail(code: str, text: str) -> FakeFail:
    """A failure because of one message, which has a code, as the server's are."""
    return FakeFail(text, [(code, text)], code=code)


class FakeBridge:
    """A bridge server with a tiny in-memory sketch: a few dimensions and a point."""

    def __init__(self, bdir: Path | None, *, token: str = "tok-live", headless: bool = False,
                 file: str = "", sketch: dict | None = None, pid: int | None = None,
                 discovery: bool = True, cli: str = "fake-cli", old: bool = False,
                 link_ids: bool = True):
        self.token, self.headless, self.file = token, headless, file
        # An older server: no `home`, `view`, `act`...; batch-end says "done";
        # no links' ids, no codes.
        self.old = old
        self.link_ids = link_ids and not old  # links have ids
        self.sketch = sketch if sketch is not None else new_sketch()
        self.view = {"projRight": [1.0, 0.0, 0.0], "projUp": [0.0, 1.0, 0.0],
                     "offset": [0.0, 0.0, 0.0], "scale": 1.0, "perspective": False,
                     "width": 800, "height": 600}
        self.icons = {"workplanes": True, "constraints": True}
        # The settings, by name, as `config` answers them.
        self.config = {"units": "mm", "chord-tolerance": 0.5,
                       "edit-newly-added-dimensions": True}
        self.steps = 0  # bumped by each step remembered, undone or redone
        self.on_request = None  # called (verb, args) as each request comes, for tests
        self.scrubbed: float | None = None
        self.argv: list[str] = []  # a fake serve's command line
        self.batch_overflow = False  # batch-end says the undo history overflowed
        self.batch_mark = 0
        self.batching = False  # between batch-begin and batch-end
        self.batch_by = 0  # the connection whose batch it is
        self.batches_ended_by_going = 0  # ended, folded, as their connection closed
        self.change_log: list[str] = []  # what each change changed, for `wait`
        self.selection: list[str] = []
        self.undo_stack: list[str] = []
        self.redo_stack: list[str] = []
        self.received: list[list[str]] = []
        self.raw: list[str] = []  # each request line as it came, without its id
        self.log: list[tuple[int, str]] = []  # (connection, line without its id), each
        self.ids: list[str] = []  # each request's id, as it came
        self.bad_ids: list[str] = []  # ids refused, as they came
        self.edit: dict | None = None  # the open edit box, in the property window
        self.edit_target: str | None = None
        self.tool: str | None = None  # a pending drawing tool
        self.chain: list[list[float]] = []
        # As the real one: what answer-next gives is kept for the connection it
        # came on, for that connection's next request, which takes or drops it.
        self.conn_answers: dict[int, list[list[str]]] = {}
        # The request being done, in its connection's thread: its connection,
        # and the answers it may still take.
        self.tl = threading.local()
        self.serials = 0
        self.open_tools = 0
        self.max_tools = 16       # as the real one: more are refused
        self.hello_timeout = 5.0  # and one that doesn't say hello by then is let go
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)  # `wait` lets go of the lock
        self.stop_event = threading.Event()
        self.last_activity = time.monotonic()
        self.pid = pid or os.getpid()
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(8)
        self.srv.settimeout(0.1)
        self.port = self.srv.getsockname()[1]
        self.discovery_path = None
        if discovery and bdir is not None:
            self.discovery_path = Path(bdir) / ("bridge-%d.json" % self.pid)
            info = {"pid": self.pid, "port": self.port, "token": token, "headless": headless,
                    "file": file, "exe": "fake-exe", "cli": cli, "version": "fake"}
            tmp = self.discovery_path.with_suffix(".tmp")
            tmp.write_text(json.dumps(info), encoding="utf-8")
            os.replace(tmp, self.discovery_path)
        self.thread = threading.Thread(target=self._accept_loop, daemon=True)
        self.thread.start()

    def close(self) -> None:
        self.stop_event.set()
        with self.cond:
            self.cond.notify_all()  # a `wait` being answered gives up
        self.thread.join(2)
        try:
            self.srv.close()
        except OSError:
            pass
        if self.discovery_path is not None:
            try:
                self.discovery_path.unlink()
            except OSError:
                pass

    def _accept_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                conn, _ = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            with self.lock:
                full = self.open_tools >= self.max_tools
                if not full:
                    self.open_tools += 1
                    self.serials += 1
                    serial = self.serials
            if full:
                # As the real one: said, and let go.
                try:
                    conn.sendall(b'{"id": 0, "ok": false, "error": "as many tools are '
                                 b'connected as may be", "messages": []}\n')
                finally:
                    conn.close()
                continue
            threading.Thread(target=self._serve, args=(conn, serial), daemon=True).start()

    def _serve(self, conn: socket.socket, serial: int) -> None:
        try:
            self._serve_one(conn, serial)
        except OSError:
            pass  # the tool hung up (as one does that's given up on a `wait`)
        finally:
            with self.lock:
                self.open_tools -= 1
                # What it was given by answer-next goes with it; and a batch it
                # began ends, folded, whatever it was in the middle of.
                self.conn_answers.pop(serial, None)
                if self.batching and self.batch_by == serial:
                    self.batching, self.batch_by = False, 0
                    self.batches_ended_by_going += 1

    def _serve_one(self, conn: socket.socket, serial: int) -> None:
        def send(obj):
            conn.sendall(json.dumps(obj).encode("utf-8") + b"\n")
        with conn:
            f = conn.makefile("rb")
            conn.settimeout(self.hello_timeout)  # let go if it says nothing by then
            try:
                hello = f.readline()
            except (socket.timeout, OSError):
                return
            conn.settimeout(None)
            first = hello.decode("utf-8").rstrip("\r\n").split(" ")
            if len(first) != 2 or first[0] != "hello" or first[1] != self.token:
                send({"id": 0, "ok": False, "error": "say hello with the right token first",
                      "messages": []})
                return
            send({"id": 0, "ok": True, "messages": [],
                  "result": {"version": "fake", "pid": self.pid, "headless": self.headless,
                             "file": self.file}})
            for raw in f:
                if self.stop_event.is_set():
                    return
                line = raw.decode("utf-8").rstrip("\r\n")
                rid, _, rest = line.partition(" ")
                words = fake_split(rest)
                verb, args = words[0], words[1:]
                with self.lock:
                    self.last_activity = time.monotonic()
                    self.received.append([verb] + args)
                    self.raw.append(rest)
                    self.log.append((serial, rest))
                    self.tl.serial = serial
                    # Whatever the request, it takes this connection's answers,
                    # or they're not taken; refused before it's done too.
                    self.tl.pending = self.conn_answers.pop(serial, None) or []
                    self.ids.append(rid)
                    if self.on_request is not None:
                        self.on_request(verb, args)
                    # As the real one takes them (written apart from the client's).
                    good_id = re.fullmatch(r"0|[1-9][0-9]{0,17}", rid) is not None
                    try:
                        if not good_id:
                            self.bad_ids.append(rid)
                            raise FakeFail("the id is a number, of digits, as 7 or 0, up to "
                                           "18 of them")
                        result, msgs = self.do(verb, args)
                        answer = {"id": int(rid), "ok": True, "result": result}
                        answer.update(self._said(msgs))
                        kind = self._change_kind(verb, args)
                        if kind:
                            self.change_log.append(kind)
                            self.cond.notify_all()
                    except FakeFail as e:
                        answer = {"id": int(rid) if good_id else None, "ok": False,
                                  "error": str(e)}
                        answer.update(self._said(e.messages))
                        if e.code and not self.old:
                            answer["code"] = e.code
                    # What no dialog took, said, as the real one says it.
                    left = self._said([("answer-next-not-taken",
                                        "answer-next: not taken: %s" % a)
                                       for a in self.tl.pending])
                    self.tl.pending = []
                    for k, v in left.items():
                        answer[k] = answer.get(k, []) + v
                if verb == "stray":
                    send({"id": int(rid) + 1000, "ok": True, "result": "not yours", "messages": []})
                send(answer)
                if verb == "quit" and answer["ok"]:
                    self.stop_event.set()
                    return

    def _said(self, msgs) -> dict:
        """An answer's messages, and beside them their codes (null for one
        without), but not from an older server."""
        out = {"messages": [m[1] if isinstance(m, tuple) else m for m in msgs]}
        if not self.old:
            out["codes"] = [m[0] if isinstance(m, tuple) else None for m in msgs]
        return out

    # --- verbs ---

    def _known(self, h: str) -> None:
        if h not in self.sketch["dims"] and h not in self.sketch["points"] and h not in ("g:1", "g:2"):
            raise FakeFail("there's nothing called %s" % h)

    def _item(self, h: str) -> dict:
        kind = {"c": "constraint", "e": "entity", "g": "group"}[h[0]]
        return {"h": h, "kind": kind, "type": "fake", "desc": h, "group": "g:2"}

    MAX_UNDO = 100  # as the real one's history holds

    def _push(self, stack: list[str]) -> None:
        """The sketch as it is pushed onto a history; one that's full lets go
        of its oldest, and, in a batch, of one of those before it began."""
        stack.append(json.dumps(self.sketch))
        if len(stack) > self.MAX_UNDO:
            del stack[0]
            if stack is self.undo_stack and self.batching:
                self.batch_mark = max(1, self.batch_mark - 1)

    def _push_undo(self) -> None:
        """As UndoRemember: what could be redone is let go of."""
        self.steps += 1
        self._push(self.undo_stack)
        self.redo_stack.clear()

    def _undo(self):
        """As the undo verb: in a batch, back as far as where it began and no
        further (its error says so in these words); with nothing to undo,
        nothing, and answered all the same, as the real one."""
        if self.batching and len(self.undo_stack) <= self.batch_mark:
            raise FakeFail("not back past where the batch began")
        if self.undo_stack:
            self.steps += 1
            self._push(self.redo_stack)
            self.sketch = json.loads(self.undo_stack.pop())
        return self._do("state", [])

    def _redo(self):
        if self.redo_stack:
            self.steps += 1
            self._push(self.undo_stack)
            self.sketch = json.loads(self.redo_stack.pop())
        return self._do("state", [])

    def _left_to_user(self, what: str, how: str) -> None:
        """New and Open: refused unless headless, as the real one."""
        if not self.headless:
            if how == "key":
                raise FakeFail("ctrl+%s is the key for %s, which would wait for the user, in "
                               "a dialog, so it's left to them" % (what[0], what))
            raise FakeFail("%s would wait for the user, in a dialog, so it's left to them"
                           % what)
        if what == "new":
            self._push_undo()
            self.sketch = {"dims": {}, "points": {}, "active": "g:1"}
            self.undo_stack.clear()
            self.redo_stack.clear()
            self.file = ""
        else:
            path = self._take_file()
            if path is not None:
                self.sketch = json.loads(Path(path).read_text(encoding="utf-8"))
                self.undo_stack.clear()
                self.redo_stack.clear()
                self.file = path

    # The property window: a dimension's "edit" link per dimension, then
    # "teach pose" (a change) and "delete" (a change that asks first). Each
    # link's id is what it does, and to what (unless the server's older).
    def _links(self, window: str) -> tuple[list[str], list[dict]]:
        if window == "motion":
            rows = ["motion: [tab1] [tab2]"]
            links = [{"row": 0, "col": 8, "text": "tab1", "n": 1, "id": "motion-tab:1"},
                     {"row": 0, "col": 15, "text": "tab2", "n": 1, "id": "motion-tab:2"}]
        else:
            rows, links = ["fake text window"], []
            for i, (c, v) in enumerate(sorted(self.sketch["dims"].items()), 1):
                rows.append("%s %g [edit]" % (c, v))
                links.append({"row": i, "col": 9, "text": "edit", "n": i,
                              "id": "constraint-edit-value:" + c[2:]})
            rows.append("[teach pose] [delete]")
            links += [{"row": len(rows) - 1, "col": 1, "text": "teach pose", "n": 1,
                       "id": "teach-pose:2"},
                      {"row": len(rows) - 1, "col": 14, "text": "delete", "n": 1,
                       "id": "delete-last-constraint"}]
        if not self.link_ids:
            for link in links:
                del link["id"]
        return rows, links

    def _find_link(self, window: str, args: list[str]) -> dict | None:
        """The link `click` or `hover` names: by id:<id>, @row:col, or text [n]."""
        rows, links = self._links(window)
        if args[0].startswith("id:"):
            hit = [l for l in links if l.get("id") == args[0][3:]]
        elif args[0].startswith("@"):
            r, c = (int(v) for v in args[0][1:].split(":"))
            hit = [l for l in links if l["row"] == r and l["col"] <= c < l["col"] + len(l["text"])]
        else:
            n = int(args[1]) if len(args) > 1 else 1
            hit = [l for l in links if l["text"] == args[0] and l["n"] == n]
        return hit[0] if hit else None

    def _textwindow(self, window: str) -> dict:
        rows, links = self._links(window)
        return {"window": window, "rows": rows, "links": links,
                "edit": self.edit if window == "property" else None}

    def _mouse_answer(self, pos) -> dict:
        return {"pos": pos, "hover": None, "pending": 1 if self.tool else 0,
                "selected": [self._item(h) for h in self.selection]}

    @staticmethod
    def _change_kind(verb: str, args: list[str]) -> str | None:
        """What a request that succeeded changed, as `wait` names it."""
        if verb in ("select", "select-add", "unselect", "clear-selection", "home"):
            return "selection"
        if verb in ("set", "move", "activate", "undo", "redo", "type", "command", "mouse",
                    "act", "edit"):
            return "sketch"
        if verb == "context-menu" and "choose" in args:
            return "sketch"
        if verb == "view" and args:
            return "view"
        if verb in ("click", "scrub", "click-icon"):
            return "screen"
        return None

    def _take_file(self) -> str | None:
        """The first file answer the request may still take, used up, as a file
        dialog takes it."""
        for a in self.tl.pending:
            if a.startswith("file:"):
                self.tl.pending.remove(a)
                return a[5:]
        return None

    def _message_box(self, text: str, offered: tuple[str, ...]) -> tuple[str, str]:
        """A message box, answered as the real one: the first answer it offers,
        used up; but one that offers only ok takes none, as it asks nothing;
        without one, cancel, or no, or ok. (its answer, what's said of it)"""
        answer = None
        if offered != ("ok",):
            for a in self.tl.pending:
                if a in offered:
                    self.tl.pending.remove(a)
                    answer = a
                    break
        if answer is None:
            answer = next(a for a in ("cancel", "no", "ok") if a in offered or a == "ok")
        return answer, "dialog: %s -> %s" % (text, answer)

    def _delete_last(self) -> str:
        """Asks "Delete it?" (yes or cancel); deletes the last dimension if yes."""
        answer, said = self._message_box("Delete it?", ("yes", "cancel"))
        if answer == "yes" and self.sketch["dims"]:
            self._push_undo()
            self.sketch["dims"].pop(sorted(self.sketch["dims"])[-1])
        return said

    # Verbs that change things, as the real one has them: refused while
    # another connection's batch is open.
    CHANGES = frozenset({
        "act", "edit", "select", "select-add", "unselect", "clear-selection", "command", "set",
        "move", "activate", "undo", "redo", "batch-begin", "save", "context-menu", "mouse",
        "key", "settle", "resize", "click", "type", "home", "hover", "scrub", "click-icon"})

    def do(self, verb: str, args: list[str]):
        if verb in self.CHANGES and self.batching and self.batch_by != self.tl.serial:
            raise FakeFail("another tool's batch is open; till it ends, only that tool "
                           "changes anything")
        return self._do(verb, args)

    def _items(self, what: str) -> list[dict]:
        hs = {"entities": self.sketch["points"], "constraints": self.sketch["dims"],
              "requests": {}}.get(what)
        if hs is None:
            raise FakeFail("list entities, constraints or requests")
        return [self._item(h) for h in sorted(hs)]

    ACTIONS = [{"name": "rename-group", "params": "g:<group> <text>",
                "about": "the group's name"},
               {"name": "set-dimension", "params": "c:<constraint> <value>",
                "about": "a dimension's value"},
               {"name": "edit:constraint-alias", "params": "c:<constraint> <text>",
                "about": "a dimension's alias"},
               {"name": "edit:pose-joint", "params": "i <joint> <degrees>",
                "about": "a joint of the pose being taught"}]

    def _act(self, args: list[str]):
        s = self.sketch
        if not args:
            raise FakeFail("act <name> <arg> ...; see actions for the names")
        name, rest = args[0], args[1:]
        if name == "rename-group":
            if len(rest) != 2:
                raise FakeFail("rename-group g:<group> <text>")
            g, text = rest
            if g not in ("g:1", "g:2"):
                raise coded_fail("no-such-group", "There's no group %s." % g)
            if not text:
                raise coded_fail("group-name-empty", "A group's name can't be empty.")
            self._push_undo()
            s.setdefault("names", {})[g] = text
            return [dict(self._item(g), name=text)], []
        if name == "set-dimension":
            if len(rest) != 2:
                raise FakeFail("set-dimension c:<constraint> <value>")
            self._do("set", rest)
            return [dict(self._item(rest[0]), value=s["dims"][rest[0]])], []
        if name in ("export-trajectory", "export-trajectory-as"):
            if len(rest) != (2 if name == "export-trajectory" else 3):
                raise FakeFail("%s g:<group> %s<path>" % (
                    name, "" if name == "export-trajectory" else "<format> "))
            path = rest[-1]
            if not os.path.isabs(path):
                raise FakeFail("the fake's cwd isn't the tool's: %s" % path)
            Path(path).write_text(json.dumps(s), encoding="utf-8")
            return {"path": path, "group": self._item(rest[0])}, []
        raise coded_fail("no-such-action", "There's no action %s." % name)

    def _edit(self, args: list[str]):
        """edit <meaning> [<handle> ...] [i <n>] <value>"""
        s = self.sketch
        if len(args) < 2:
            raise FakeFail("edit <meaning> [<handle> ...] [i <n>] <value>")
        meaning, rest, value = args[0], args[1:-1], args[-1]
        handles, i = [], None
        while rest:
            if rest[0] == "i" and len(rest) > 1:
                i, rest = int(rest[1]), rest[2:]
            else:
                handles.append(rest[0])
                rest = rest[1:]
        if meaning == "constraint-alias":
            if len(handles) != 1 or handles[0] not in s["dims"]:
                raise coded_fail("cant-find-constraint", "Can't find %s." % handles)
            self._push_undo()
            s.setdefault("aliases", {})[handles[0]] = value
            return [dict(self._item(handles[0]), alias=value)], []
        if meaning == "pose-joint":
            if i is None or handles:
                raise FakeFail("pose-joint takes i <joint> <degrees>")
            try:
                degrees = float(value)
            except ValueError:
                raise coded_fail("not-a-number", "%s isn't a number." % value)
            self._push_undo()
            s.setdefault("joints", {})[str(i)] = degrees
            return [{"joint": i, "degrees": degrees}], []
        raise coded_fail("no-such-meaning", "There's no edit box meaning %s." % meaning)

    MENU = [{"label": "Toggle Construction", "enabled": True, "checked": False},
            {"label": None},
            {"label": "Delete Point", "enabled": False, "checked": False}]

    def _do(self, verb: str, args: list[str]):
        s = self.sketch
        if verb in ("view", "settle", "context-menu", "scrub", "tips", "hover", "icons",
                    "click-icon", "wait", "count", "actions", "act", "edit") and self.old:
            raise FakeFail("there's no verb %s" % verb)
        if verb == "ping":
            return "pong", []
        if verb == "echo":
            return args, []
        if verb == "stray":
            return "yours", []
        if verb == "state":
            # As the real one names them; but an older one counts no steps.
            st = {"file": self.file, "unsaved": bool(self.undo_stack),
                  "headless": self.headless, "activeGroup": s["active"],
                  "pending": 1 if self.tool else 0, "dragging": False, "editing": None,
                  "dialog": False, "batching": self.batching, "groups": 2,
                  "entities": len(s["points"]), "constraints": len(s["dims"]),
                  "selected": len(self.selection), "undo": len(self.undo_stack),
                  "redo": len(self.redo_stack), "units": self.config["units"]}
            if not self.old:
                st["steps"] = self.steps
            return st, []
        if verb == "config":
            if self.old:
                raise FakeFail("there's no verb config")
            if not args:
                return copy.deepcopy(self.config), []
            if len(args) != 3 or args[0] != "set":
                raise FakeFail("config, or config set <name> <value>")
            if not self.headless:
                raise FakeFail("config set is only for a headless SolveSpace; the user's "
                               "settings are left to them")
            name, text = args[1], args[2]
            if name not in self.config:
                raise FakeFail("there's no setting %s" % name)
            was = self.config[name]
            if isinstance(was, bool):
                if text not in ("on", "off"):
                    raise FakeFail("%s is on or off" % name)
                self.config[name] = text == "on"
            elif isinstance(was, (int, float)):
                self.config[name] = float(text)
            else:
                self.config[name] = text
            return copy.deepcopy(self.config), []
        if verb == "selection":
            return {"selected": [self._item(h) for h in self.selection], "hover": None}, []
        if verb in ("select", "select-add", "unselect"):
            for h in args:
                self._known(h)
            if verb == "select":
                self.selection = list(args)
            elif verb == "select-add":
                self.selection += [h for h in args if h not in self.selection]
            else:
                self.selection = [h for h in self.selection if h not in args]
            return None, []
        if verb == "clear-selection":
            self.selection = []
            return None, []
        if verb == "describe":
            for h in args:
                self._known(h)
            return [dict(self._item(h), value=s["dims"].get(h)) for h in args], []
        if verb == "groups":
            return [self._item("g:1"), self._item("g:2")], []
        if verb == "list":
            items, rest = self._items(args[0]), args[1:]
            if rest and rest[0].startswith("g:"):
                rest = rest[1:]
            opts = dict(zip(rest[::2], (int(v) for v in rest[1::2])))
            start = opts.get("offset", 0)
            return items[start:start + opts.get("limit", 1000)], []
        if verb == "count":
            return {"n": len(self._items(args[0]))}, []
        if verb == "argv":
            return self.argv, []
        if verb == "view":
            v = self.view
            if not args:
                return copy.deepcopy(v), []
            if args[0] == "set":
                rest = args[1:]
                while rest:
                    key = rest[0]
                    if key in ("projRight", "projUp", "offset"):
                        v[key] = [float(x) for x in rest[1:4]]
                        rest = rest[4:]
                    elif key == "scale":
                        v["scale"] = float(rest[1])
                        rest = rest[2:]
                    elif key == "perspective" and rest[1:2] in (["on"], ["off"]):
                        v["perspective"] = rest[1] == "on"
                        rest = rest[2:]
                    else:
                        raise FakeFail("view set what? %s" % key)
            elif args[0] == "zoom":
                v["scale"] *= float(args[1])
            elif args[0] == "center":
                v["offset"] = [-float(x) for x in args[1:4]]
            elif args[0] not in ("fit", "rotate", "top", "bottom", "left", "right", "front",
                                 "back", "iso"):
                raise FakeFail("no view %s" % args[0])
            return None, []
        if verb == "settle":
            if not self.headless:
                raise FakeFail("settle is only for a headless SolveSpace")
            return {"settled": True, "ms": 0}, []
        if verb == "context-menu":
            pos = [float(x) for x in args[0:3]]
            if len(args) not in (3, 5) or (len(args) == 5 and args[3] != "choose"):
                raise FakeFail("context-menu <x> <y> <z> [choose <label>]")
            # The press itself, choice or none, as the real one: while a line
            # is being drawn it ends it, and no menu opens; otherwise, with
            # nothing selected, it selects the point under the mouse.
            if self.tool == "line":
                self.tool, self.chain = None, []
                if len(args) == 5:
                    raise FakeFail("the right button opened no menu there")
                return {"items": [], "chosen": None, "pos": pos}, []
            if not self.selection:
                self.selection = [h for h, p in sorted(s["points"].items()) if p == pos]
            out = {"items": copy.deepcopy(self.MENU), "chosen": None}
            if len(args) == 5:
                hit = [i for i in self.MENU if i["label"] == args[4]]
                if not hit or not hit[0]["enabled"]:
                    raise FakeFail("there's no item %s to choose" % args[4])
                self._push_undo()
                s["construction"] = not s.get("construction", False)
                out["chosen"] = args[4]
            out["pos"] = pos
            return out, []
        if verb == "scrub":
            self.scrubbed = float(args[0])
            return self._textwindow("motion"), []
        if verb == "tips":
            return [{"row": 1, "col0": 9, "col1": 13, "text": "edit this dimension"}], []
        if verb == "hover":
            link = self._find_link(args[0], args[1:])
            if link is None:
                raise FakeFail("there's no link like that in the %s window" % args[0])
            return {"hovered": dict(link), "hover": None, "tip": None,
                    "textwindow": self._textwindow(args[0])}, []
        if verb == "icons":
            return [{"name": k, "on": v} for k, v in self.icons.items()], []
        if verb == "click-icon":
            if args[0] not in self.icons:
                raise FakeFail("there's no icon %s" % args[0])
            self.icons[args[0]] = not self.icons[args[0]]
            return None, []
        if verb == "wait":
            # Answered when something it watches changes (from another
            # connection: this one waits), or when the time is up.
            ms, watch = float(args[0]), set(args[1:]) or {"any"}
            start = len(self.change_log)

            def changed() -> list[str]:
                kinds = set(self.change_log[start:])
                return sorted(kinds if "any" in watch else kinds & watch)
            self.cond.wait_for(lambda: bool(changed()) or self.stop_event.is_set(),
                               timeout=ms / 1000.0)
            return {"changed": changed(), "state": self._do("state", [])[0]}, []
        if verb == "received":
            return copy.deepcopy(self.received), []
        if verb == "textwindow":
            return self._textwindow(args[0] if args else "property"), []
        if verb == "home":
            if self.old:
                raise FakeFail("there's no verb home")
            self.selection, self.edit, self.tool, self.chain = [], None, None, []
            return None, []
        if verb == "answer-next":
            # For this connection's next request; those it had before are
            # dropped by this one, as by any request (said not taken).
            answers, said, i = [], [], 0
            while i < len(args):
                if args[i] in ("yes", "no", "ok", "cancel"):
                    answers.append(args[i])
                    said.append(args[i])
                    i += 1
                elif args[i] == "file" and i + 1 < len(args):
                    answers.append("file:" + args[i + 1])
                    said.append("file " + args[i + 1])
                    i += 2
                else:
                    raise FakeFail("answer-next yes, no, ok, cancel or file <path>, as many "
                                   "as there'll be dialogs, in order")
            if not answers:
                raise FakeFail("answer-next yes, no, ok, cancel or file <path>, as many as "
                               "there'll be dialogs, in order")
            self.conn_answers[self.tl.serial] = answers
            return said, []
        if verb == "click":
            window = args[0]
            link, msgs = self._find_link(window, args[1:]), []
            if link is None:
                raise FakeFail("there's no link like that in the %s window" % window)
            if link["text"] == "edit":
                target = sorted(s["dims"])[link["n"] - 1]
                self.edit = {"row": link["row"], "col": link["col"], "value": "%g" % s["dims"][target]}
                self.edit_target = target
            elif link["text"] == "teach pose":
                self._push_undo()
                s["poses"] = s.get("poses", 0) + 1
            elif link["text"] == "delete":
                msgs.append(self._delete_last())
            return {"clicked": dict(link), "textwindow": self._textwindow(window)}, msgs
        if verb == "type":
            if args[0] != "property" or self.edit is None:
                raise FakeFail("there's no edit box open in the %s window" % args[0])
            try:
                value = float(args[1])
            except ValueError:
                raise FakeFail("can't read %r" % args[1])
            self._push_undo()
            s["dims"][self.edit_target] = value
            self.edit = self.edit_target = None
            return None, []
        if verb == "mouse":
            action, nums = args[0], [float(v) for v in args[1:7] if v not in ("steps", "shift", "ctrl")]
            pos = nums[3:6] if action == "drag" else nums[0:3]
            if action == "click" and self.tool == "line":
                self.chain.append(pos)
                if len(self.chain) >= 2:
                    self._push_undo()
                    s.setdefault("lines", []).append(self.chain[-2:])
            return self._mouse_answer(pos), []
        if verb == "key":
            if args[0] == "esc":
                self.tool, self.chain = None, []
            elif args[0] in ("ctrl+z", "ctrl+y"):  # Edit -> Undo, Redo
                (self._undo if args[0] == "ctrl+z" else self._redo)()
            elif args[0] in ("ctrl+n", "ctrl+o"):
                self._left_to_user("new" if args[0] == "ctrl+n" else "open", "key")
            return self._mouse_answer([0.0, 0.0, 0.0]), []
        if verb == "actions":
            return copy.deepcopy(self.ACTIONS), []
        if verb == "act":
            return self._act(args)
        if verb == "edit":
            return self._edit(args)
        if verb == "commands":
            return [{"name": "distance-diameter", "label": "Distance / Diameter",
                     "menu": "Constrain"}], []
        if verb == "command":
            if args[0] == "line-segment":
                self.tool, self.chain = "line", []
                return None, []
            if args[0] == "fail":
                raise FakeFail("Bad selection for this command.",
                               [("bad-selection-for-command", "Bad selection for this command."),
                                ("select-two-points", "Select two points.")],
                               code="bad-selection-for-command")
            if args[0] == "warn":
                return None, [("a-note", "a note from SolveSpace")]
            if args[0] in ("undo", "redo"):  # as the verbs, in a batch too
                return (self._undo if args[0] == "undo" else self._redo)()[0], []
            if args[0] in ("new", "open", "open-recent"):
                self._left_to_user(args[0], "command")
                return None, []
            if args[0] == "fail-after-select":  # refused, after it had selected
                self.selection = ["e:30004"]
                raise FakeFail("went wrong after selecting")
            if args[0] == "notice":  # a box with only OK: it takes no answer
                return None, [self._message_box("Nothing to do.", ("ok",))[1]]
            if args[0] == "notice-then-delete":  # an OK box, then a question
                return None, [self._message_box("Nothing to do.", ("ok",))[1],
                              self._delete_last()]
            if args[0] == "half-fail":  # refused, but after it had changed the sketch
                self._push_undo()
                s["dims"]["c:1"] += 1
                raise FakeFail("went wrong half way")
            if args[0] == "slow":  # answered after a while (the lock held, as the GUI is)
                time.sleep(float(args[1]) if len(args) > 1 else 1.0)
                return None, []
            if args[0] == "export-step":  # a file dialog, then written there
                path = self._take_file()
                if path is None:
                    return None, ["dialog: Export STEP File -> cancel"]
                if not os.path.isabs(path):
                    raise FakeFail("the fake's cwd isn't the tool's: %s" % path)
                Path(path).write_text(json.dumps(s), encoding="utf-8")
                return None, ["dialog: Export STEP File -> %s" % path]
            return None, []
        if verb == "set":
            c, value = args
            if c not in s["dims"]:
                raise FakeFail("there's no constraint %s" % c,
                               [("cant-find-constraint", "Can't find %s." % c)],
                               code="cant-find-constraint")
            try:
                if value[:2] in ("+=", "-="):
                    new = s["dims"][c] + float(value[2:]) * (1 if value[0] == "+" else -1)
                else:
                    new = float(value)
            except ValueError:
                raise FakeFail("can't read %r" % value)
            self._push_undo()
            s["dims"][c] = new
            return None, []
        if verb == "move":
            e = args[0]
            if e not in s["points"]:
                raise FakeFail("there's no point %s" % e)
            self._push_undo()
            s["points"][e] = [float(v) for v in args[1:4]]
            return None, []
        if verb == "activate":
            if args[0] not in ("g:1", "g:2"):
                raise FakeFail("no group %s" % args[0])
            self._push_undo()
            s["active"] = args[0]
            return None, []
        if verb == "undo":
            return self._undo()
        if verb == "redo":
            return self._redo()
        if verb == "batch-begin":
            if self.batching:
                raise FakeFail("a batch has begun already")
            # As the real one: a step remembered as it begins (so what could
            # be redone before is let go of), which is what the batch is undone
            # to. The batch is this connection's.
            self._push_undo()
            self.batching, self.batch_mark = True, len(self.undo_stack)
            self.batch_by = self.tl.serial
            return "batching", []
        if verb == "batch-end":
            if self.batching and self.batch_by != self.tl.serial:
                raise FakeFail("another tool's batch is open; only that tool ends it")
            was, self.batching, self.batch_by = self.batching, False, 0
            if self.old:
                return "done", []
            msgs = (["The undo history couldn't hold all of the batch: only the last of it "
                     "can be undone in one step."] if self.batch_overflow and was else [])
            folded = max(0, len(self.undo_stack) - self.batch_mark) if was else 0
            if was:  # folded into the step remembered as it began
                del self.undo_stack[self.batch_mark:]
                self.redo_stack.clear()
            return {"folded": folded}, msgs
        if verb == "fingerprint":
            return {"hash": sketch_hash(s)}, []
        if verb == "snapshot":
            # As the real one: never over its own file; nor over anything
            # else that's there, unless told to (an older one takes no
            # overwrite, and writes over what's there).
            overwrite = len(args) == 2 and args[1] == "overwrite" and not self.old
            if len(args) != 1 and not overwrite:
                raise FakeFail("snapshot <path> [overwrite]")
            path = Path(args[0])
            if self.file and path.exists() and path.samefile(self.file):
                raise FakeFail("no snapshot: won't write over %s, which is the sketch, or what "
                               "it links or shows" % args[0])
            if path.exists() and not overwrite and not self.old:
                raise FakeFail("no snapshot: won't write over %s, which is there already, "
                               "unless told to overwrite it" % args[0])
            path.write_text(json.dumps(s), encoding="utf-8")
            return {"path": args[0], "hash": sketch_hash(s)}, []
        if verb == "screenshot":
            Path(args[0]).write_bytes(tiny_png())
            return {"path": args[0]}, []
        if verb in ("save", "quit"):
            if not self.headless:
                raise FakeFail("%s is only for a headless SolveSpace" % verb)
            if verb == "save":
                Path(self.file).write_text(json.dumps(s), encoding="utf-8")
            return None, []
        raise FakeFail("no verb %s" % verb)


def fake_serve_main(argv: list[str]) -> int:
    """`serve <file> --port 0 --idle-exit <minutes> [--size <w>x<h>]`, as solvespace-cli
    would; with FAKE_SERVE_NO_SIZE set, as an older one, which doesn't know --size."""
    if "--size" in argv and os.environ.get("FAKE_SERVE_NO_SIZE"):
        print("Unrecognized option '--size'.", file=sys.stderr, flush=True)
        return 1
    file = argv[0]
    idle_minutes = float(argv[argv.index("--idle-exit") + 1])
    sketch = json.loads(Path(file).read_text(encoding="utf-8"))
    fb = FakeBridge(sb.bridge_dir(), token=secrets.token_hex(8), headless=True, file=file,
                    sketch=sketch)
    fb.argv = list(argv)
    if "--size" in argv:
        w, h = argv[argv.index("--size") + 1].split("x")
        fb.view["width"], fb.view["height"] = int(w), int(h)
    print("fake serve listening on", fb.port, flush=True)
    hard_stop = time.monotonic() + 120  # never outlive a test run by much
    while not fb.stop_event.wait(0.1):
        now = time.monotonic()
        if now > hard_stop or now - fb.last_activity > idle_minutes * 60:
            break
    fb.close()
    return 0


# ---------------------------------------------------------------------------
# Tests

class BridgeTestCase(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory(prefix="slvs-bridge-test-")
        self.tmp = Path(self._tmp.name)
        self.bdir = self.tmp / "bridge"
        self.bdir.mkdir()
        self._old_env = os.environ.get("SLVS_BRIDGE_DIR")
        os.environ["SLVS_BRIDGE_DIR"] = str(self.bdir)
        self.fakes: list[FakeBridge] = []
        self.spawned: list[int] = []

    def tearDown(self) -> None:
        for fb in self.fakes:
            fb.close()
        # The tools only ever send ids the server takes: digits, from 1, no 0 before them.
        bad = [rid for fb in self.fakes if not getattr(fb, "bad_ids_expected", False)
               for rid in fb.bad_ids]
        for pid in self.spawned:
            if pid != os.getpid() and sb.pid_alive(pid):
                os.kill(pid, signal.SIGTERM)
        if self._old_env is None:
            os.environ.pop("SLVS_BRIDGE_DIR", None)
        else:
            os.environ["SLVS_BRIDGE_DIR"] = self._old_env
        self._tmp.cleanup()
        self.assertEqual(bad, [], "ids the server would refuse were sent")

    def fake(self, **kw) -> FakeBridge:
        fb = FakeBridge(self.bdir, **kw)
        self.fakes.append(fb)
        return fb

    def inproc_sandbox(self, name: str, live: FakeBridge, **kw) -> FakeBridge:
        """A sandbox whose 'serve' is a fake in this process, with a copy of live's sketch.
        Its record names this process, by pid and start time; it has no discovery
        file unless asked for one (then under `pid`, for this process may have one)."""
        kw.setdefault("discovery", False)
        box = self.fake(token="tok-" + name, headless=True,
                        sketch=copy.deepcopy(live.sketch), **kw)
        sb._save_sandbox({"name": name, "pid": os.getpid(),
                          "started": sb.process_start_time(os.getpid()), "port": box.port,
                          "token": box.token, "base_hash": sketch_hash(live.sketch),
                          "live_pid": live.pid, "file": str(self.tmp / "copy.slvs"),
                          "journal": []})
        return box


class TestQuoting(BridgeTestCase):
    TRICKY = ["plain", "", "two words", 'say "hi"', "back\\slash", 'both \\" mixed',
              r"C:\Users\e191859\OneDrive - Applied Materials\x.slvs", "trailing\\",
              "+=2", "-=2", "e:30004", "tab\there", "\u00e9l\u00e8ve 3\u00b0"]

    def test_exact_forms(self):
        self.assertEqual(sb.quote_arg("abc"), "abc")
        self.assertEqual(sb.quote_arg(""), '""')
        self.assertEqual(sb.quote_arg("a b"), '"a b"')
        self.assertEqual(sb.quote_arg('say "hi"'), r'"say \"hi\""')
        self.assertEqual(sb.quote_arg("C:\\x"), r'"C:\\x"')
        self.assertEqual(sb.quote_arg(1.5), "1.5")
        self.assertEqual(sb.quote_arg(2.0), "2")
        self.assertEqual(sb.quote_arg(-0.0), "0")
        self.assertEqual(sb.format_request(3, "set", ["c:1", "+=2"]), "3 set c:1 +=2")
        with self.assertRaises(ValueError):
            sb.quote_arg("two\nlines")

    def test_floats_keep_their_precision(self):
        # Fixed notation where that's the value to within 1e-12 of it...
        for v, text in [(1.5, "1.5"), (1e-6, "0.000001"), (-3.25, "-3.25"), (123.456, "123.456"),
                        (1e22, "10000000000000000000000"), (0.0, "0"), (-0.0, "0")]:
            self.assertEqual(sb.format_arg(v), text)
        # ...else every bit, as sscanf %lf takes it.
        for v in (1e-20, 1.2345678901234e-7, 1 / 3, 2 / 3 * 1e-5, -7.25e-13, 5e-324):
            text = sb.format_arg(v)
            self.assertEqual(float(text), v, text)
        self.assertEqual(sb.format_arg(1e-20), "9.9999999999999995e-21")
        # For the expression parser: fixed always, every digit.
        for v, text in [(1e-20, "0.00000000000000000001"), (-2.5e-7, "-0.00000025"),
                        (1e22, "10000000000000000000000"), (1 / 3, "0.3333333333333333"),
                        (2.0, "2"), (-0.0, "0"), (12.5, "12.5")]:
            self.assertEqual(sb.expression_number(v), text)
            self.assertNotIn("e", sb.expression_number(v))
            self.assertEqual(float(sb.expression_number(v)), v)
        with self.assertRaises(ValueError):
            sb.expression_number(float("inf"))

    def test_round_trip_parse(self):
        line = sb.format_request(9, "echo", self.TRICKY)
        rid, _, rest = line.partition(" ")
        self.assertEqual(rid, "9")
        self.assertEqual(fake_split(rest), ["echo"] + self.TRICKY)

    def test_round_trip_over_the_wire(self):
        fb = self.fake()
        with sb.Connection(fb.port, fb.token) as c:
            self.assertEqual(c.call("echo", *self.TRICKY), self.TRICKY)


class TestConnection(BridgeTestCase):
    def test_hello(self):
        fb = self.fake(file="C:\\x\\part.slvs")
        with sb.Connection(fb.port, fb.token) as c:
            self.assertEqual(c.hello["pid"], os.getpid())
            self.assertEqual(c.hello["file"], "C:\\x\\part.slvs")
            self.assertEqual(c.call("ping"), "pong")

    def test_handshake_failure(self):
        fb = self.fake()
        with self.assertRaises(sb.BridgeError) as cm:
            sb.Connection(fb.port, "wrong-token")
        self.assertIn("token", cm.exception.error)

    def test_nobody_listening(self):
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()
        with self.assertRaises(sb.BridgeError):
            sb.Connection(port, "x", timeout=2)

    def test_error_with_messages(self):
        fb = self.fake()
        with sb.Connection(fb.port, fb.token) as c:
            with self.assertRaises(sb.BridgeError) as cm:
                c.call("command", "fail")
            self.assertEqual(cm.exception.error, "Bad selection for this command.")
            self.assertEqual(cm.exception.messages,
                             ["Bad selection for this command.", "Select two points."])
            # The connection is still good afterwards, and messages of a
            # successful answer are kept too.
            c.call("command", "warn")
            self.assertEqual(c.last_messages, ["a note from SolveSpace"])
            c.call("ping")
            self.assertEqual(c.last_messages, [])

    def test_wait_longer_than_the_read_timeout(self):
        fb = self.fake()
        with sb.Connection(fb.port, fb.token, timeout=0.3) as c:
            self.assertAlmostEqual(c.timeout_for("wait", ["600000"]), 600.3)
            self.assertAlmostEqual(c.timeout_for("wait", [10 ** 9]), 600.3)  # held to 600 s
            self.assertAlmostEqual(c.timeout_for("settle", []), 5.3)
            self.assertAlmostEqual(c.timeout_for("ping", []), 0.3)
            t0 = time.monotonic()
            r = c.call("wait", 800)
            self.assertGreaterEqual(time.monotonic() - t0, 0.7)
            self.assertEqual(r["changed"], [])
            self.assertEqual(c.call("ping"), "pong")  # still in step
            # A shorter one given for the call still applies.
            with self.assertRaises(sb.BridgeError) as cm:
                c.call("wait", 2000, timeout=0.2)
            self.assertIn("within 0.2 s", cm.exception.error)

    def test_wait_answered_when_another_connection_changes_things(self):
        fb = self.fake()
        got: list = []
        with sb.Connection(fb.port, fb.token) as watcher, \
                sb.Connection(fb.port, fb.token) as other:
            t = threading.Thread(target=lambda: got.append(
                watcher.call("wait", 10000, "selection")), daemon=True)
            t0 = time.monotonic()
            t.start()
            for _ in range(100):  # until it's being waited on
                if ["wait", "10000", "selection"] in fb.received:
                    break
                time.sleep(0.02)
            other.call("set", "c:1", "3")  # the sketch: not watched
            time.sleep(0.1)
            self.assertEqual(got, [])
            other.call("select", "e:30004")
            t.join(5)
            self.assertLess(time.monotonic() - t0, 5)
        self.assertEqual(got[0]["changed"], ["selection"])
        self.assertEqual(got[0]["state"]["constraints"], 2)

    def test_codes_beside_messages(self):
        fb = self.fake()
        with sb.Connection(fb.port, fb.token) as c:
            with self.assertRaises(sb.BridgeError) as cm:
                c.call("command", "fail")
            e = cm.exception
            self.assertEqual(e.code, "bad-selection-for-command")
            self.assertEqual(e.codes, ["bad-selection-for-command", "select-two-points"])
            self.assertEqual(e.error, "Bad selection for this command.")  # as it was
            self.assertEqual(e.coded_error,
                             "bad-selection-for-command: Bad selection for this command.")
            self.assertEqual(e.coded_messages[1], "select-two-points: Select two points.")
            self.assertTrue(str(e).startswith("bad-selection-for-command: Bad selection"))
            c.call("command", "warn")
            self.assertEqual(c.last_codes, ["a-note"])
            c.call("click", "property", "delete")  # a message with no code
            self.assertEqual((c.last_messages, c.last_codes),
                             (["dialog: Delete it? -> cancel"], [None]))
            c.call("ping")
            self.assertEqual(c.last_codes, [])
        # An older server says no codes: None for each message, and no code.
        old = self.fake(token="tok-old", old=True, pid=os.getppid())
        with sb.Connection(old.port, old.token) as c:
            with self.assertRaises(sb.BridgeError) as cm:
                c.call("command", "fail")
            self.assertEqual((cm.exception.code, cm.exception.codes), (None, [None, None]))
            self.assertTrue(str(cm.exception).startswith("Bad selection"))
        self.assertEqual(sb.aligned_codes(["a", "", 3, None], 5), ["a", None, None, None, None])
        self.assertEqual(sb.aligned_codes(["a", "b"], 1), ["a"])
        self.assertEqual(sb.aligned_codes(None, 2), [None, None])

    def test_answers_matched_by_id(self):
        fb = self.fake()
        with sb.Connection(fb.port, fb.token) as c:
            self.assertEqual(c.call("stray"), "yours")
            self.assertEqual(c.call("ping"), "pong")


class TestPerConnection(BridgeTestCase):
    """What the server keeps for a connection: answer-next's answers, a batch."""

    def raw_lines(self, fb: FakeBridge, lines: list[str]) -> list[dict]:
        with socket.create_connection(("127.0.0.1", fb.port), timeout=5) as s:
            f = s.makefile("rb")
            s.sendall(("hello %s\n" % fb.token).encode())
            json.loads(f.readline())
            out = []
            for line in lines:
                s.sendall(line.encode() + b"\n")
                out.append(json.loads(f.readline()))
            return out

    def test_request_ids(self):
        for good in (0, 1, 7, sb.MAX_REQUEST_ID):
            self.assertTrue(sb.is_request_id(sb.format_request(good, "ping").split()[0]))
        for bad in (-1, sb.MAX_REQUEST_ID + 1, True, "1", 1.0, None):
            with self.assertRaises(ValueError):
                sb.format_request(bad, "ping")
        for text, ok in [("0", True), ("1", True), ("123456789012345678", True), ("01", False),
                         ("-1", False), ("+1", False), ("1234567890123456789", False),
                         ("", False), ("1.0", False), ("x", False), (" 1", False)]:
            self.assertEqual(sb.is_request_id(text), ok, text)
        fb = self.fake()
        fb.bad_ids_expected = True
        got = self.raw_lines(fb, ["01 ping", "-1 ping", "1234567890123456789 ping", "x ping",
                                  "7 ping"])
        self.assertEqual([(a["id"], a["ok"]) for a in got],
                         [(None, False)] * 4 + [(7, True)])
        self.assertIn("the id is a number", got[0]["error"])
        # A Connection numbers its requests from 1, as the server takes them.
        fb2 = self.fake(token="tok-2", pid=os.getppid())
        with sb.Connection(fb2.port, fb2.token) as c:
            for _ in range(3):
                c.call("ping")
        self.assertEqual(fb2.ids, ["1", "2", "3"])

    def test_answer_next_is_per_connection(self):
        fb = self.fake()
        with sb.Connection(fb.port, fb.token) as a, sb.Connection(fb.port, fb.token) as b:
            a.call("answer-next", "yes")
            b.call("click", "property", "delete")  # another connection: not its answers
            self.assertEqual(b.last_messages, ["dialog: Delete it? -> cancel"])
            a.call("click", "property", "delete")
            self.assertEqual(a.last_messages, ["dialog: Delete it? -> yes"])
            self.assertEqual(fb.sketch["dims"], {"c:1": 10.0})
            # Refused before it's done, as a verb there's no such: not taken.
            a.call("answer-next", "yes", "file", str(self.tmp / "x.step"))
            with self.assertRaises(sb.BridgeError) as cm:
                a.call("no-such-verb")
            self.assertEqual(cm.exception.messages,
                             ["answer-next: not taken: yes",
                              "answer-next: not taken: file:%s" % (self.tmp / "x.step")])
            self.assertEqual(cm.exception.codes, [sb.NOT_TAKEN_CODE] * 2)
            a.call("click", "property", "delete")
            self.assertEqual(a.last_messages, ["dialog: Delete it? -> cancel"])
        # A connection's answers go with it.
        with sb.Connection(fb.port, fb.token) as c:
            c.call("answer-next", "yes")
        with sb.Connection(fb.port, fb.token) as c:
            c.call("click", "property", "delete")
            self.assertEqual(c.last_messages, ["dialog: Delete it? -> cancel"])
        self.assertEqual(fb.sketch["dims"], {"c:1": 10.0})

    def test_call_answered(self):
        fb = self.fake()
        with sb.Connection(fb.port, fb.token) as c:
            c.call_answered(["yes"], "click", "property", "delete")
            self.assertEqual(c.last_messages, ["dialog: Delete it? -> yes"])
            self.assertEqual([line for _, line in fb.log[-2:]],
                             ["answer-next yes", "click property delete"])
            self.assertEqual(fb.log[-1][0], fb.log[-2][0])  # on the one connection
            # An OK-only box takes none: what's asked for is left for the next.
            c.call_answered(["ok"], "command", "notice")
            self.assertEqual((c.last_messages, c.last_codes),
                             (["dialog: Nothing to do. -> ok", "answer-next: not taken: ok"],
                              [None, sb.NOT_TAKEN_CODE]))
            c.call_answered(["yes"], "command", "notice-then-delete")
            self.assertEqual(c.last_messages, ["dialog: Nothing to do. -> ok",
                                               "dialog: Delete it? -> yes"])
            self.assertEqual(fb.sketch["dims"], {})
            # The request's failure carries what was said of the answers too.
            with self.assertRaises(sb.BridgeError) as cm:
                c.call_answered(["no"], "set", "c:9", "1")
            self.assertEqual(cm.exception.messages,
                             ["Can't find c:9.", "answer-next: not taken: no"])
            sent = len(fb.raw)
            with self.assertRaises(ValueError):
                c.call_answered(["maybe"], "ping")
            self.assertEqual(len(fb.raw), sent)
            self.assertEqual(c.call_answered(None, "ping"), "pong")
            self.assertEqual(fb.raw[-1], "ping")
        self.assertEqual(sb.answer_params(["yes", "file:rel.step"]),
                         ["yes", "file", os.path.abspath("rel.step")])
        for bad in ([], ["file:"], ["YES"], [3]):
            with self.assertRaises(ValueError):
                sb.answer_params(bad)

    def test_batch_is_its_connections(self):
        fb = self.fake()
        with sb.Connection(fb.port, fb.token) as b:
            with sb.Connection(fb.port, fb.token) as a:
                a.call("batch-begin")
                with self.assertRaises(sb.BridgeError) as cm:
                    b.call("set", "c:1", "3")
                self.assertIn("another tool's batch is open", cm.exception.error)
                with self.assertRaises(sb.BridgeError) as cm:
                    b.call("batch-end")
                self.assertIn("only that tool ends it", cm.exception.error)
                b.call("state")  # looking isn't refused
                a.call("set", "c:1", "4")
            # Its connection gone, the batch is ended.
            for _ in range(100):
                if not fb.batching:
                    break
                time.sleep(0.02)
            self.assertEqual((fb.batching, fb.batches_ended_by_going), (False, 1))
            b.call("set", "c:1", "5")
            self.assertEqual(b.call("batch-end"), {"folded": 0})  # none open: nothing folded
        self.assertEqual(fb.sketch["dims"]["c:1"], 5.0)

    def test_at_most_so_many_tools_and_hello_soon(self):
        fb = self.fake()
        fb.max_tools, fb.hello_timeout = 2, 0.3
        a = sb.Connection(fb.port, fb.token)
        try:
            with sb.Connection(fb.port, fb.token):
                with self.assertRaises(sb.BridgeError) as cm:
                    sb.Connection(fb.port, fb.token, timeout=5)
                self.assertIn("as many tools are connected", cm.exception.error)
            for _ in range(100):  # till the server has let it go
                if fb.open_tools < 2:
                    break
                time.sleep(0.02)
            with sb.Connection(fb.port, fb.token) as c:
                self.assertEqual(c.call("ping"), "pong")
        finally:
            a.close()
        # One that says nothing is let go.
        with socket.create_connection(("127.0.0.1", fb.port), timeout=5) as s:
            t0 = time.monotonic()
            self.assertEqual(s.recv(100), b"")
            self.assertLess(time.monotonic() - t0, 3)


class TestDiscovery(BridgeTestCase):
    def test_stale_files_skipped_and_deleted(self):
        fb = self.fake()
        dead = 0x7FFFFFF0  # no such process
        stale = self.bdir / ("bridge-%d.json" % dead)
        stale.write_text(json.dumps({"pid": dead, "port": 1, "token": "t", "headless": False}))
        garbage = self.bdir / "bridge-12.json"
        garbage.write_text("{half written")
        found = sb.list_instances()
        self.assertEqual([i["pid"] for i in found], [fb.pid])
        self.assertFalse(stale.exists())
        self.assertTrue(garbage.exists())  # unreadable ones are left alone

    def test_file_written_before_its_process_started_is_stale(self):
        # Left by a SolveSpace that stopped; its pid (here this process's) has
        # been given since to a process that started after it was written.
        fb = self.fake()
        old = sb.process_start_time(os.getpid()) - 3600
        os.utime(fb.discovery_path, (old, old))
        self.assertEqual(sb.list_instances(clean=False), [])
        self.assertTrue(fb.discovery_path.exists())
        self.assertIsNone(sb.find_instance(os.getpid()))  # and cleaned
        self.assertFalse(fb.discovery_path.exists())
        with self.assertRaises(sb.BridgeError):
            sb.connect()
        # Written since it started: it's real.
        fresh = self.fake(token="tok-fresh", pid=os.getppid())
        self.assertEqual([i["token"] for i in sb.list_instances()], [fresh.token])

    def test_wait_for_discovery_takes_only_the_spawned_ones(self):
        class Proc:  # stands for a serve just spawned, that's still running
            pid = 0x7FFFFF00
            killed = False

            def poll(self):
                return None

            def kill(self):
                self.killed = True
        proc, log = Proc(), self.tmp / "serve.log"
        path = self.bdir / ("bridge-%d.json" % proc.pid)
        spawned = time.time()
        good = {"pid": proc.pid, "port": 1234, "token": "t"}
        path.write_text(json.dumps(good))  # left by an earlier process with that pid
        os.utime(path, (spawned - 3600, spawned - 3600))
        with self.assertRaises(sb.SandboxError):
            sb._wait_for_discovery(proc, 0.3, log, not_before=spawned)
        self.assertTrue(proc.killed)
        path.write_text(json.dumps(dict(good, pid=proc.pid + 1)))  # another's
        with self.assertRaises(sb.SandboxError):
            sb._wait_for_discovery(proc, 0.3, log, not_before=spawned)
        path.write_text(json.dumps(good))
        self.assertEqual(sb._wait_for_discovery(proc, 0.3, log, not_before=spawned), good)

    def test_pid_alive(self):
        self.assertTrue(sb.pid_alive(os.getpid()))
        self.assertFalse(sb.pid_alive(0x7FFFFFF0))
        self.assertFalse(sb.pid_alive(-1))
        self.assertFalse(sb.pid_alive(None))

    def test_live_target(self):
        with self.assertRaises(sb.BridgeError) as cm:
            sb.connect()
        self.assertIn("no SolveSpace", cm.exception.error)
        a = self.fake(token="tok-a")
        # A headless one doesn't count as live.
        self.fake(token="tok-h", headless=True, pid=os.getppid())
        with sb.connect() as c:
            self.assertEqual(c.hello["pid"], a.pid)

    def test_live_target_ambiguous(self):
        self.fake(token="tok-a", file="a.slvs")
        b = self.fake(token="tok-b", file="b.slvs", pid=os.getppid())
        with self.assertRaises(sb.BridgeError) as cm:
            sb.connect("live")
        msg = cm.exception.error
        self.assertIn("pid %d" % os.getpid(), msg)
        self.assertIn("pid %d" % os.getppid(), msg)
        with sb.connect(pid=os.getppid()) as c:
            self.assertEqual(c.hello["file"], "b.slvs")
        with sb.connect("pid:%d" % b.pid) as c:
            self.assertEqual(c.hello["file"], "b.slvs")
        with self.assertRaises(sb.BridgeError):
            sb.connect(pid=0x7FFFFFF0)


class TestSandbox(BridgeTestCase):
    def test_journal_records_successful_changes_only(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            self.assertIsInstance(c, sb.SandboxConnection)
            c.call("select", "e:30004")
            c.call("fingerprint")
            c.call("set", "c:1", "20")
            c.call("move", "e:30004", 1.5, 2.0, -3.25)
            with self.assertRaises(sb.BridgeError):
                c.call("set", "c:99", "1")
            c.call("state")
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["select", "e:30004"], ["set", "c:1", "20"],
                          ["move", "e:30004", "1.5", "2", "-3.25"]])
        self.assertEqual(live.received, [])  # nothing reached the live one

    def test_apply(self):
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "20")
            c.call("move", "e:30004", 1, 2, 3)
        out = sb.sandbox_apply("sb1")
        self.assertEqual(out["applied"], 2)
        self.assertTrue(out["match"])
        self.assertFalse(out["forced"])
        self.assertEqual(live.sketch["dims"]["c:1"], 20.0)
        self.assertEqual(live.sketch["points"]["e:30004"], [1.0, 2.0, 3.0])
        verbs = [r[0] for r in live.received]
        # The batch first, so what's compared is what's replayed onto.
        self.assertEqual(verbs, ["batch-begin", "fingerprint", "config", "home", "set", "move",
                                 "batch-end", "fingerprint"])
        self.assertEqual(len({serial for serial, _ in live.log}), 1)  # one connection
        self.assertNotIn("warnings", out)
        rec = sb.load_sandbox("sb1")
        self.assertEqual(rec["journal"], [])
        self.assertEqual(rec["base_hash"], sketch_hash(live.sketch))
        self.assertEqual(rec["base_hash"], sketch_hash(box.sketch))
        # And it can be done again from there.
        with sb.connect("sb1") as c:
            c.call("set", "c:2", "+=1")
        self.assertTrue(sb.sandbox_apply("sb1")["match"])
        self.assertEqual(live.sketch["dims"]["c:2"], 6.0)

    def test_apply_refused_when_live_changed(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "20")
        with sb.connect("live") as c:
            c.call("set", "c:2", "99")  # the user changes the sketch meanwhile
        live.received.clear()
        with self.assertRaises(sb.SandboxError) as cm:
            sb.sandbox_apply("sb1")
        self.assertIn("changed since", cm.exception.error)
        self.assertIn("nothing was applied", cm.exception.error)
        # Compared inside the batch, which is ended at once.
        self.assertEqual([r[0] for r in live.received],
                         ["batch-begin", "fingerprint", "config", "batch-end"])
        self.assertFalse(live.batching)
        self.assertEqual(live.sketch["dims"]["c:1"], 10.0)
        self.assertEqual(len(sb.load_sandbox("sb1")["journal"]), 1)

    def test_apply_forced(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "20")
        with sb.connect("live") as c:
            c.call("set", "c:2", "99")
        out = sb.sandbox_apply("sb1", force=True)
        self.assertTrue(out["forced"])
        self.assertEqual(live.sketch["dims"]["c:1"], 20.0)
        self.assertFalse(out["match"])  # live has c:2 = 99, the sandbox doesn't
        self.assertIn("note", out)
        # So it's diverged: the next apply is refused till it's reset.
        self.assertIn("apply was forced", sb.load_sandbox("sb1")["diverged"])
        self.assertIn("apply was forced", out["diverged"])
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "21")
        with self.assertRaises(sb.SandboxError) as cm:
            sb.sandbox_apply("sb1", force=True)
        self.assertIn("sandbox reset sb1", cm.exception.error)
        self.assertEqual(live.sketch["dims"]["c:1"], 20.0)

    def test_batch_end_sent_when_a_step_fails(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        rec = sb.load_sandbox("sb1")
        rec["journal"] = [["set", "c:1", "20"], ["set", "c:99", "1"], ["set", "c:2", "7"]]
        sb._save_sandbox(rec)
        with self.assertRaises(sb.ApplyError) as cm:
            sb.sandbox_apply("sb1")
        e = cm.exception
        self.assertEqual((e.step, e.applied, e.request), (2, 1, ["set", "c:99", "1"]))
        self.assertIn("step 2 of 3", e.error)
        self.assertIn("Can't find c:99.", e.messages)
        self.assertEqual([r[0] for r in live.received],
                         ["batch-begin", "fingerprint", "config", "home", "set", "set",
                          "batch-end"])
        self.assertEqual(live.sketch["dims"]["c:2"], 5.0)
        self.assertEqual(len(sb.load_sandbox("sb1")["journal"]), 3)  # kept

    def test_spawned_sandbox_lifecycle(self):
        live = self.fake(file=str(self.tmp / "my part.slvs"))
        live.view.update(width=1234.0, height=567, projRight=[0, 1, 0], projUp=[0, 0, 1.0],
                         offset=[1.5, -2, 3], scale=2.5, perspective=True)
        live.config.update({"units": "inch", "chord-tolerance": 0.25,
                            "edit-newly-added-dimensions": False})
        out = sb.sandbox_new("spawned", serve_prefix=[sys.executable, THIS_FILE], wait=20)
        pid = out["pid"]
        self.spawned.append(pid)
        self.assertNotEqual(pid, os.getpid())
        self.assertTrue(sb.pid_alive(pid))
        self.assertTrue(out["matches_live"])
        self.assertNotIn("token", out)
        self.assertNotIn("warnings", out)
        self.assertEqual(out["size"], "1234x567")
        # Read before the snapshot: the view, the settings.
        self.assertEqual(live.received[:3], [["view"], ["config"], ["snapshot", out["file"]]])
        with sb._connect_sandbox("spawned", journal=False) as c:
            # Started with the live window's size; given its settings and its
            # view, then sent home, as soon as it was up, before the
            # fingerprint; not journaled.
            argv = c.call("argv")
            self.assertEqual(argv[argv.index("--size") + 1], "1234x567")
            got = c.call("received")
            self.assertEqual(got[:3], [["config", "set", "chord-tolerance", "0.25"],
                                       ["config", "set", "edit-newly-added-dimensions", "off"],
                                       ["config", "set", "units", "inch"]])
            self.assertEqual([r[0] for r in got[3:]], ["view", "home", "state", "fingerprint",
                                                       "argv", "received"])
            self.assertEqual(got[3], ["view", "set", "projRight", "0", "1", "0",
                                      "projUp", "0", "0", "1", "offset", "1.5", "-2", "3",
                                      "scale", "2.5", "perspective", "on"])
            view = c.call("view")
            self.assertEqual((view["width"], view["height"], view["offset"], view["scale"],
                              view["perspective"]), (1234, 567, [1.5, -2.0, 3.0], 2.5, True))
            self.assertEqual(c.call("config"), live.config)
            self.assertEqual(c.call("state")["units"], "inch")
        self.assertEqual(sb.load_sandbox("spawned")["journal"], [])
        rec = sb.load_sandbox("spawned")
        self.assertTrue(sb.process_is(pid, rec["started"]))  # its start time, recorded
        self.assertEqual(Path(rec["file"]).name, "my part.slvs")
        self.assertEqual(rec["live_pid"], live.pid)
        self.assertEqual(rec["base_hash"], sketch_hash(live.sketch))
        # It's headless, so it doesn't make "live" ambiguous.
        with sb.connect() as c:
            self.assertEqual(c.hello["pid"], live.pid)
        self.assertEqual([s["name"] for s in sb.sandbox_list()], ["spawned"])
        with self.assertRaises(sb.SandboxError):
            sb.sandbox_new("spawned", serve_prefix=[sys.executable, THIS_FILE])

        with sb.connect("spawned") as c:
            c.call("set", "c:1", "33")
            self.assertTrue(c.hello["headless"])
        with sb.connect("pid:%d" % pid) as c:  # by its pid: the sandbox, recorded
            self.assertIsInstance(c, sb.SandboxConnection)
            c.call("set", "c:2", "+=1")
        self.assertEqual(sb.sandbox_journal("spawned")["journal"],
                         [["set", "c:1", "33"], ["set", "c:2", "+=1"]])
        self.assertEqual(live.sketch["dims"]["c:1"], 10.0)
        self.assertEqual(rec["floor"], {"undo": 0, "redo": 0})
        applied = sb.sandbox_apply("spawned")
        self.assertTrue(applied["match"])
        self.assertTrue(applied["sandbox_home"])
        self.assertNotIn("diverged", applied)
        self.assertEqual(live.sketch["dims"], {"c:1": 33.0, "c:2": 6.0})
        # The next journal begins where the sandbox's undo history is now.
        self.assertEqual(sb.load_sandbox("spawned")["floor"], {"undo": 2, "redo": 0})
        # The live settings changed since: refused, saying which.
        live.config["units"] = "mm"
        with sb.connect("spawned") as c:
            c.call("set", "c:1", "34")
        with self.assertRaises(sb.SandboxError) as cm:
            sb.sandbox_apply("spawned")
        self.assertIn('units: "mm" (live) vs "inch" (sandbox)', cm.exception.error)
        self.assertIn("nothing was applied", cm.exception.error)
        self.assertEqual(live.sketch["dims"]["c:1"], 33.0)

        closed = sb.sandbox_close("spawned")
        self.assertTrue(closed["was_running"])
        self.assertTrue(closed["removed"])
        self.assertFalse(sb.pid_alive(pid))
        self.assertFalse((sb.sandboxes_dir() / "spawned").exists())
        self.assertEqual(sb.sandbox_list(), [])
        with self.assertRaises(sb.SandboxError):
            sb.connect("spawned")

    def test_sandbox_new_fallbacks(self):
        # A solvespace-cli that doesn't know --size: started once more without
        # it. And a setting the sandbox refuses: said, and the others sent.
        live = self.fake()
        live.config["only-live"] = 3.0
        os.environ["FAKE_SERVE_NO_SIZE"] = "1"
        try:
            out = sb.sandbox_new("nosize", serve_prefix=[sys.executable, THIS_FILE], wait=20)
        finally:
            del os.environ["FAKE_SERVE_NO_SIZE"]
        self.spawned.append(out["pid"])
        self.assertTrue(out["matches_live"])
        self.assertIsNone(out["size"])
        self.assertEqual(len(out["warnings"]), 2)
        self.assertIn("--size", out["warnings"][0])
        self.assertEqual(out["warnings"][1],
                         "the sandbox refused `config set only-live 3` (there's no setting "
                         "only-live), so its only-live may differ from the live one's")
        with sb._connect_sandbox("nosize", journal=False) as c:
            self.assertNotIn("--size", c.call("argv"))
            self.assertEqual([r[0] for r in c.call("received")][4:8],
                             ["view", "home", "state", "fingerprint"])
        # Settings that differ, whichever has one the other hasn't, refuse apply.
        with self.assertRaises(sb.SandboxError) as cm:
            sb.sandbox_apply("nosize")
        self.assertIn("only-live: 3.0 (live) vs missing (sandbox)", cm.exception.error)
        log = (sb.sandboxes_dir() / "nosize" / "serve.log").read_text(errors="replace")
        self.assertIn("Unrecognized option '--size'", log)
        sb.sandbox_close("nosize")

        # A live SolveSpace that doesn't know `view`: neither --size nor view set.
        old = self.fake(token="tok-old", old=True, pid=os.getppid())
        out = sb.sandbox_new("noview", "pid:%d" % old.pid,
                             serve_prefix=[sys.executable, THIS_FILE], wait=20)
        self.spawned.append(out["pid"])
        self.assertTrue(out["matches_live"])
        self.assertIsNone(out["size"])
        self.assertIn("`view`", out["warnings"][0])
        self.assertIn("doesn't know `config`", out["warnings"][1])  # warned, not refused
        with sb._connect_sandbox("noview", journal=False) as c:
            self.assertNotIn("--size", c.call("argv"))
            self.assertEqual([r[0] for r in c.call("received")][:3],
                             ["home", "state", "fingerprint"])
        # Diverged: refused until it's reset, which stops it and copies again.
        sb._mark_diverged("noview", "for the test")
        with self.assertRaises(sb.SandboxError):
            sb.sandbox_apply("noview", live="pid:%d" % old.pid)
        out = sb.sandbox_reset("noview", "pid:%d" % old.pid,
                               serve_prefix=[sys.executable, THIS_FILE], wait=20)
        self.spawned.append(out["pid"])
        self.assertNotIn("diverged", sb.load_sandbox("noview"))
        self.assertFalse(sb.pid_alive(self.spawned[-2]))  # the one before, stopped
        self.assertTrue(sb.sandbox_apply("noview", live="pid:%d" % old.pid)["match"])
        sb.sandbox_close("noview")

    def test_new_verbs_journaled_or_not(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            menu = c.call("context-menu", 1.0, 2.0, 0.0)  # only looks
            self.assertEqual(menu["items"][1], {"label": None})
            r = c.call("context-menu", 1.0, 2.0, 0.0, "choose", "Toggle Construction")
            self.assertEqual(r["chosen"], "Toggle Construction")
            for verb, *args in [("view",), ("view", "set", "scale", 2.0), ("view", "fit"),
                                ("view", "iso"), ("view", "rotate", 10, 0), ("settle",),
                                ("settle", 100), ("wait", 0), ("wait", 0, "selection"),
                                ("count", "constraints"), ("tips", "property"),
                                ("hover", "property", "edit", 2), ("icons",),
                                ("list", "constraints", "limit", 1, "offset", 1),
                                ("textwindow", "motion"), ("argv",)]:
                c.call(verb, *args)
            self.assertEqual(c.call("count", "constraints"), {"n": 2})
            self.assertEqual([i["h"] for i in c.call("list", "constraints", "offset", 1)],
                             ["c:2"])
            c.call("scrub", 1.5)
            c.call("click-icon", "workplanes")
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["context-menu", "1", "2", "0"],
                          ["context-menu", "1", "2", "0", "choose", "Toggle Construction"],
                          ["scrub", "1.5"], ["click-icon", "workplanes"]])
        self.assertTrue(sb.is_journaled("context-menu", ["0", "0", "0", "choose", "x"]))
        self.assertTrue(sb.is_journaled("context-menu", ["0", "0", "0"]))
        self.assertFalse(sb.is_journaled("resize", ["640x480"]))
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertEqual(out["folded"], 1)  # the context-menu's change; the others aren't undone
        self.assertTrue(live.sketch["construction"])
        self.assertEqual((live.scrubbed, live.icons["workplanes"]), (1.5, False))
        self.assertEqual(live.view["scale"], 1.0)  # the sandbox's view isn't applied

    def test_answer_next_file_paths_made_absolute(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        old = os.getcwd()
        os.chdir(self.tmp)
        try:
            expected = os.path.abspath(os.path.join("out", "part.step"))
            (self.tmp / "out").mkdir()
            with sb.connect("sb1") as c:
                c.call("answer-next", "yes", "file", os.path.join("out", "part.step"))
                c.call("command", "export-step")
                self.assertIn("dialog: Export STEP File -> %s" % expected, c.last_messages)
                self.assertIn("answer-next: not taken: yes", c.last_messages)
        finally:
            os.chdir(old)
        self.assertTrue(Path(expected).exists())
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["answer-next", "yes", "file", expected], ["command", "export-step"]])
        os.remove(expected)
        out = sb.sandbox_apply("sb1")  # from another directory: the path is whole
        self.assertTrue(out["match"])
        self.assertTrue(Path(expected).exists())
        self.assertIn("answer-next: not taken: yes", out["messages"])
        self.assertEqual(sb.absolute_paths("answer-next", ["file", "file", "no"]),
                         ["file", os.path.abspath("file"), "no"])

    def test_apply_surfaces_batch_end_messages(self):
        live = self.fake()
        live.batch_overflow = True
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "20")
            c.call("set", "c:2", "21")
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertEqual(out["folded"], 2)
        self.assertEqual(len(out["warnings"]), 1)
        self.assertTrue(out["warnings"][0].startswith("batch-end: The undo history"))

    def test_positional_click_journaled_by_label(self):
        # A server that gives links no ids: clicks are recorded by text and n.
        live = self.fake(link_ids=False)
        self.inproc_sandbox("sb1", live, link_ids=False)
        with sb.connect("sb1") as c:
            r = c.call("click", "property", "@2:10")  # the second "edit" link, by position
            self.assertEqual(r["clicked"], {"row": 2, "col": 9, "text": "edit", "n": 2})
            self.assertIsNotNone(r["textwindow"]["edit"])
            c.call("type", "property", "7")
            c.call("textwindow", "property")  # only looks: not recorded
            c.call("click", "motion", "tab2")
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["click", "property", "edit", "2"], ["type", "property", "7"],
                          ["click", "motion", "tab2", "1"]])
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertEqual(live.sketch["dims"]["c:2"], 7.0)
        self.assertEqual(live.raw[2:6], ["config", "home", "click property edit 2",
                                         "type property 7"])

    def test_click_journaled_by_id(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            r = c.call("click", "property", "@2:10")  # by position...
            self.assertEqual(r["clicked"]["id"], "constraint-edit-value:2")
            c.call("type", "property", "7")
            c.call("click", "property", "teach pose")  # ...by text...
            c.call("click", "motion", "id:motion-tab:2")  # ...and by id: all recorded by id
            c.call("hover", "property", "id:teach-pose:2")  # only looks: not recorded
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["click", "property", "id:constraint-edit-value:2"],
                          ["type", "property", "7"],
                          ["click", "property", "id:teach-pose:2"],
                          ["click", "motion", "id:motion-tab:2"]])
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertEqual(live.sketch["dims"]["c:2"], 7.0)
        self.assertEqual(live.sketch["poses"], 1)
        self.assertEqual(live.raw[4:8], ["click property id:constraint-edit-value:2",
                                         "type property 7", "click property id:teach-pose:2",
                                         "click motion id:motion-tab:2"])

    def test_act_and_edit_journaled_and_replayed(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            actions = c.call("actions")  # only looks: not recorded
            self.assertEqual(set(actions[0]), {"name", "params", "about"})
            self.assertIn("rename-group", [a["name"] for a in actions])
            self.assertEqual(c.call("act", "rename-group", "g:2", "arm")[0]["name"], "arm")
            c.call("act", "set-dimension", "c:1", "+=2")
            c.call("edit", "constraint-alias", "c:1", "my dim")
            c.call("edit", "pose-joint", "i", 2, 45.5)
            with self.assertRaises(sb.BridgeError) as cm:
                c.call("act", "rename-group", "g:9", "x")  # refused: not recorded
            self.assertEqual(cm.exception.code, "no-such-group")
            c.call("command", "warn")
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["act", "rename-group", "g:2", "arm"],
                          ["act", "set-dimension", "c:1", "+=2"],
                          ["edit", "constraint-alias", "c:1", "my dim"],
                          ["edit", "pose-joint", "i", "2", "45.5"],
                          ["command", "warn"]])
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertEqual(out["folded"], 4)
        self.assertEqual(live.raw[4:8], ["act rename-group g:2 arm", "act set-dimension c:1 +=2",
                                         'edit constraint-alias c:1 "my dim"',
                                         "edit pose-joint i 2 45.5"])
        self.assertEqual((live.sketch["names"], live.sketch["dims"]["c:1"],
                          live.sketch["aliases"], live.sketch["joints"]),
                         ({"g:2": "arm"}, 12.0, {"c:1": "my dim"}, {"2": 45.5}))
        # Codes come back beside the messages, in step with them.
        self.assertEqual((out["messages"], out["codes"]), (["a note from SolveSpace"], ["a-note"]))

        # A step that fails on the live one: the ApplyError has its code.
        with sb.connect("sb1") as c:
            c.call("command", "warn")
        rec = sb.load_sandbox("sb1")
        rec["journal"].append(["act", "rename-group", "g:9", "x"])
        sb._save_sandbox(rec)
        with self.assertRaises(sb.ApplyError) as cm:
            sb.sandbox_apply("sb1")
        e = cm.exception
        self.assertEqual((e.step, e.applied, e.code), (2, 1, "no-such-group"))
        self.assertEqual(len(e.codes), len(e.messages))
        self.assertEqual(dict(zip(e.messages, e.codes)),
                         {"a note from SolveSpace": "a-note",
                          "There's no group g:9.": "no-such-group"})

    def test_answer_next_kept_next_to_its_request(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("answer-next", "yes")
            with self.assertRaises(sb.BridgeError):
                c.call("click", "property", "no such link")
            # Used up by the click that failed, so not kept for the next one.
            self.assertEqual(sb.sandbox_journal("sb1")["journal"], [])
            c.call("answer-next", "yes")
            c.call("click", "property", "delete")
            self.assertIn("dialog: Delete it? -> yes", c.last_messages)
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["answer-next", "yes"],
                          ["click", "property", "id:delete-last-constraint"]])
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertNotIn("c:2", live.sketch["dims"])
        self.assertIn("dialog: Delete it? -> yes", out["messages"])
        # All of apply over one connection: begun, replayed and ended on it.
        self.assertEqual(len({serial for serial, _ in live.log}), 1)
        self.assertEqual([line for _, line in live.log],
                         ["batch-begin", "fingerprint", "config", "home", "answer-next yes",
                          "click property id:delete-last-constraint", "batch-end",
                          "fingerprint"])

    def test_answer_next_dropped_with_its_connection(self):
        # As slvs_ctl answer-next by itself: the server lets the answers go
        # as the connection closes, and so the journal does.
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("answer-next", "yes")
            self.assertEqual(sb.sandbox_journal("sb1")["journal"], [["answer-next", "yes"]])
        self.assertEqual(sb.sandbox_journal("sb1")["journal"], [])
        self.assertNotIn("answer_conn", sb.load_sandbox("sb1"))
        with sb.connect("sb1") as c:
            c.call("click", "property", "delete")
            self.assertEqual(c.last_messages, ["dialog: Delete it? -> cancel"])
        self.assertIn("c:2", box.sketch["dims"])
        # One an older slvs_bridge left last is let go by the next step.
        rec = sb.load_sandbox("sb1")
        rec["journal"].append(["answer-next", "yes"])
        rec["answer_depths"] = [0, 0]
        sb._save_sandbox(rec)
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "3")
        rec = sb.load_sandbox("sb1")
        self.assertEqual(rec["journal"], [["click", "property", "id:delete-last-constraint"],
                                          ["set", "c:1", "3"]])
        self.assertNotIn("answer_depths", rec)
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertIn("c:2", live.sketch["dims"])

    def test_answer_next_kept_with_its_request_across_connections(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as a, sb.connect("sb1") as b:
            a.call("answer-next", "yes")
            b.call("set", "c:1", "20")  # recorded before a's answer-next, not after it
            b.call("state")             # looks only: a's answer-next stays
            self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                             [["set", "c:1", "20"], ["answer-next", "yes"]])
            a.call("click", "property", "delete")
            self.assertIn("dialog: Delete it? -> yes", a.last_messages)
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["set", "c:1", "20"], ["answer-next", "yes"],
                          ["click", "property", "id:delete-last-constraint"]])
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertEqual(live.sketch["dims"], {"c:1": 20.0})
        # Two connections' answer-nexts, one after the other: which goes with
        # which can't be kept, so it's said to have diverged.
        self.inproc_sandbox("sb2", live)
        with sb.connect("sb2") as a, sb.connect("sb2") as b:
            a.call("answer-next", "yes")
            b.call("answer-next", "no")
            a.call("click", "property", "delete")
        self.assertIn("between an answer-next and the request", sb.load_sandbox("sb2")["diverged"])

    def test_apply_refused_while_another_tools_batch_is_open(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "20")
        with sb.connect("live") as other:
            other.call("batch-begin")
            with self.assertRaises(sb.SandboxError) as cm:
                sb.sandbox_apply("sb1")
            self.assertIn("another tool's batch is open", cm.exception.error)
            self.assertIn("nothing was applied", cm.exception.error)
            self.assertEqual(live.sketch["dims"]["c:1"], 10.0)
            self.assertEqual(len(sb.load_sandbox("sb1")["journal"]), 1)
        for _ in range(100):  # its batch ends as it goes
            if not live.batching:
                break
            time.sleep(0.02)
        self.assertTrue(sb.sandbox_apply("sb1")["match"])
        self.assertEqual(live.sketch["dims"]["c:1"], 20.0)

    def test_drawing_a_line_replays(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("command", "line-segment")
            c.call("mouse", "click", 0.0, 0.0, 0.0)
            self.assertEqual(c.call("mouse", "click", 10.0, 5.0, 0.0)["pending"], 1)
            self.assertEqual(c.call("key", "esc")["pending"], 0)
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["command", "line-segment"], ["mouse", "click", "0", "0", "0"],
                          ["mouse", "click", "10", "5", "0"], ["key", "esc"]])
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertEqual(live.sketch["lines"], [[[0.0, 0.0, 0.0], [10.0, 5.0, 0.0]]])

    def test_apply_on_a_server_without_home(self):
        live = self.fake(old=True)
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "20")
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        # Neither `config` nor `home` known: warned of, and gone on without.
        self.assertEqual(len(out["warnings"]), 2)
        self.assertIn("doesn't know `config`", out["warnings"][0])
        self.assertIn("doesn't know `home`", out["warnings"][1])
        self.assertNotIn("folded", out)  # batch-end said "done"
        self.assertEqual([r[0] for r in live.received],
                         ["batch-begin", "fingerprint", "config", "home", "set", "batch-end",
                          "fingerprint"])

    def test_bad_names(self):
        for bad in ("", "live", "../x", "a b", ".hidden"):
            with self.assertRaises(sb.SandboxError):
                sb.load_sandbox(bad)
        for bad, why in [("a.", "end with '.'"), ("x.", "end with '.'"), ("a/b", "separator"),
                         ("a\\b", "separator"), ("con", "device"), ("CON", "device"),
                         ("nul.txt", "device"), ("Aux", "device"), ("prn", "device"),
                         ("com1", "device"), ("LPT9", "device"), ("LIVE", "'live'"),
                         ("a:b", "not a usable"), (None, "needs a name")]:
            with self.assertRaises(sb.SandboxError) as cm:
                sb.sandbox_name(bad)
            self.assertIn(why, cm.exception.error, bad)
            with self.assertRaises(sb.SandboxError):
                sb.sandbox_new(bad, serve_prefix=["never-run"])
        for ok in ("com10", "console", "lpt", "a.b", "nul_", "com1x"):
            self.assertEqual(sb.sandbox_name(ok), ok)
        self.assertEqual(sb.sandbox_name("Try1"), "try1")

    def test_names_kept_in_lower_case(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("SB1") as c:
            self.assertEqual(c.sandbox_name, "sb1")
            c.call("set", "c:1", "20")
        self.assertEqual(sb.sandbox_journal("Sb1"),
                         {"name": "sb1", "base_hash": sketch_hash(live.sketch),
                          "live_pid": live.pid, "journal": [["set", "c:1", "20"]]})
        self.assertEqual([s["name"] for s in sb.sandbox_list()], ["sb1"])
        self.assertTrue(sb.sandbox_apply("sB1")["match"])
        self.assertTrue(sb.sandbox_close("SB1")["removed"])

    def test_close_tolerates_gone(self):
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        box.close()
        rec = sb.load_sandbox("sb1")
        rec["pid"] = 0x7FFFFFF0
        sb._save_sandbox(rec)
        out = sb.sandbox_close("sb1")
        self.assertFalse(out["was_running"])
        self.assertTrue(out["removed"])

    def test_undo_and_redo_replay_inside_the_batch(self):
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "20")
            c.call("undo")
            c.call("set", "c:2", "7")
            c.call("set", "c:1", "30")
            c.call("undo")
            c.call("redo")
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["set", "c:1", "20"], ["undo"], ["set", "c:2", "7"],
                          ["set", "c:1", "30"], ["undo"], ["redo"]])
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertEqual(out["folded"], 2)
        self.assertEqual(live.sketch["dims"], {"c:1": 30.0, "c:2": 7.0})
        self.assertFalse(live.batching)
        # Undone in the sandbox, after it was applied, it would take back
        # what's been applied: which on the live one goes back past where the
        # batch began. So it's refused here, not sent, and not journaled.
        sent = len(box.raw)
        with sb.connect("sb1") as c:
            for how in (["undo"], ["command", "undo"], ["key", "ctrl+z"], ["key", "ctrl+Z"]):
                with self.assertRaises(sb.SandboxError) as cm:
                    c.call(*how)
                self.assertIn("nothing in this sandbox to undo", cm.exception.error)
                self.assertIn("what's been applied already", cm.exception.error)
        self.assertEqual(box.raw[sent:], ["state"] * 4)  # only looked
        self.assertEqual(box.sketch["dims"], {"c:1": 30.0, "c:2": 7.0})
        self.assertEqual(sb.load_sandbox("sb1")["journal"], [])
        # Were one journaled all the same (as by an older slvs_bridge), the
        # live one's batch refuses it, by verb, command or key alike.
        for how in (["undo"], ["command", "undo"], ["key", "ctrl+z"]):
            rec = sb.load_sandbox("sb1")
            rec["journal"] = [how]
            sb._save_sandbox(rec)
            with self.assertRaises(sb.ApplyError) as cm:
                sb.sandbox_apply("sb1")
            self.assertIn("where the batch began", cm.exception.error)
            self.assertEqual((cm.exception.step, cm.exception.applied), (1, 0))
            self.assertEqual(live.sketch["dims"], {"c:1": 30.0, "c:2": 7.0})
            self.assertFalse(live.batching)

    def test_context_menu_without_choose_is_recorded(self):
        # The right button's press ends a line being drawn, with no menu: so
        # what's drawn after it is drawn the same on replay.
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("command", "line-segment")
            c.call("mouse", "click", 0.0, 0.0, 0.0)
            c.call("mouse", "click", 10.0, 5.0, 0.0)
            self.assertEqual(c.call("context-menu", 10.0, 5.0, 0.0)["items"], [])
            c.call("mouse", "click", 20.0, 0.0, 0.0)
            c.call("mouse", "click", 30.0, 0.0, 0.0)
            # And a press with nothing selected selects what's there.
            c.call("context-menu", 0.0, 0.0, 0.0)
            self.assertEqual(c.call("selection")["selected"][0]["h"], "e:30004")
        self.assertEqual(box.sketch["lines"], [[[0.0, 0.0, 0.0], [10.0, 5.0, 0.0]]])
        self.assertIn(["context-menu", "10", "5", "0"], sb.sandbox_journal("sb1")["journal"])
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertEqual(live.sketch["lines"], [[[0.0, 0.0, 0.0], [10.0, 5.0, 0.0]]])
        self.assertIn(["context-menu", "0", "0", "0"], live.received)

    def test_sandbox_sent_home_after_apply(self):
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("select", "e:30004")
            c.call("click", "property", "edit", 1)  # opens an edit box
        self.assertEqual((box.selection, box.edit is None), (["e:30004"], False))
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertTrue(out["sandbox_home"])
        self.assertNotIn("warnings", out)
        # Both at home now, as the next apply starts the live one: not recorded.
        self.assertEqual(box.received[-2:], [["home"], ["state"]])
        self.assertEqual((box.selection, box.edit), ([], None))
        self.assertEqual(sb.load_sandbox("sb1")["journal"], [])
        # From a sandbox too old to know `home`: a warning, and False.
        old_live = self.fake(token="tok-old-live", old=True, pid=os.getppid())
        self.inproc_sandbox("sb2", old_live, old=True)
        with sb.connect("sb2") as c:
            c.call("set", "c:1", "3")
        out = sb.sandbox_apply("sb2", live="pid:%d" % old_live.pid)
        self.assertFalse(out["sandbox_home"])
        self.assertEqual(len(out["warnings"]), 3)  # no config; no home, live and sandbox

    def test_failed_answer_next_drops_the_one_before(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("answer-next", "yes")
            with self.assertRaises(sb.BridgeError):
                c.call("answer-next", "maybe")  # refused, and the yes is gone with it
            self.assertEqual(sb.sandbox_journal("sb1")["journal"], [])
            c.call("click", "property", "delete")
            self.assertIn("dialog: Delete it? -> cancel", c.last_messages)
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["click", "property", "id:delete-last-constraint"]])
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertIn("c:2", live.sketch["dims"])  # not deleted here either

    def test_diverged_when_unanswered_or_refused_after_a_change(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "20")
            with self.assertRaises(sb.BridgeError):
                c.call("set", "c:99", "1")  # refused, and nothing changed: fine
            self.assertNotIn("diverged", sb.load_sandbox("sb1"))
            with self.assertRaises(sb.ConnectionLost) as cm:
                c.call("command", "slow", "0.6", timeout=0.2)
            self.assertIn("within 0.2 s", cm.exception.error)
        rec = sb.load_sandbox("sb1")
        self.assertIn("command got no answer", rec["diverged"])
        self.assertTrue(sb.sandbox_list()[0]["diverged"])
        self.assertIn("diverged", sb.sandbox_journal("sb1"))
        for force in (False, True):
            with self.assertRaises(sb.SandboxError) as cm:
                sb.sandbox_apply("sb1", force=force)
            self.assertIn("sandbox reset sb1", cm.exception.error)
            self.assertIn("nothing was applied", cm.exception.error)
        self.assertEqual(live.received, [])  # refused before the live one was asked

        # Refused, but the undo depth changed: diverged too.
        self.inproc_sandbox("sb2", live)
        with sb.connect("sb2") as c:
            with self.assertRaises(sb.BridgeError) as cm:
                c.call("command", "half-fail")
            self.assertEqual(cm.exception.error, "went wrong half way")
            self.assertEqual(c.last_messages, [])  # not the depth check's
        self.assertIn("changed the sandbox all the same (steps 0 -> 1, undo 0 -> 1)",
                      sb.load_sandbox("sb2")["diverged"])
        self.assertEqual(sb.load_sandbox("sb2")["journal"], [])
        with self.assertRaises(sb.SandboxError):
            sb.sandbox_apply("sb2")

        # The depths before a request that follows an answer-next aren't
        # asked for between the two (that would use up the answers).
        box3 = self.inproc_sandbox("sb3", live)
        with sb.connect("sb3") as c:
            c.call("answer-next", "yes")
            sent = len(box3.received)
            c.call("click", "property", "delete")
            self.assertIn("dialog: Delete it? -> yes", c.last_messages)
            self.assertEqual([r[0] for r in box3.received[sent:]], ["click"])
        self.assertNotIn("diverged", sb.load_sandbox("sb3"))

    def test_pid_of_a_sandbox_is_the_sandbox(self):
        live = self.fake()
        # A sandbox listening as another process does (its discovery file
        # under the parent's pid), as a spawned serve would.
        box = self.inproc_sandbox("sb1", live, discovery=True, pid=os.getppid())
        for how in ({"target": "pid:%d" % os.getppid()}, {"pid": os.getppid()}):
            with sb.connect(**how) as c:
                self.assertIsInstance(c, sb.SandboxConnection)
                self.assertEqual(c.sandbox_name, "sb1")
                c.call("set", "c:1", "+=1")
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["set", "c:1", "+=1"], ["set", "c:1", "+=1"]])
        self.assertEqual((box.sketch["dims"]["c:1"], live.received), (12.0, []))
        for target in ("pid:%d" % os.getppid(), os.getppid()):
            with self.assertRaises(sb.SandboxError) as cm:
                sb.sandbox_apply("sb1", live=target)
            self.assertIn("is sandbox 'sb1'", cm.exception.error)
        self.assertTrue(sb.sandbox_apply("sb1")["match"])
        self.assertEqual(live.sketch["dims"]["c:1"], 12.0)

    def test_close_never_kills_another_process(self):
        # A sandbox whose serve has gone, its pid given since to another
        # process (here a child that sleeps), and a discovery file left with
        # the sandbox's token: that process isn't the sandbox, and stays.
        child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"],
                                 stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                 stderr=subprocess.DEVNULL)
        try:
            started = sb.process_start_time(child.pid)
            self.assertIsNotNone(started)
            self.assertTrue(sb.process_is(child.pid, started))
            self.assertFalse(sb.process_is(child.pid, started - 100))
            dead = socket.socket()
            dead.bind(("127.0.0.1", 0))
            port = dead.getsockname()[1]
            dead.close()
            sb._save_sandbox({"name": "gone", "pid": child.pid, "started": started - 100,
                              "port": port, "token": "tok-gone", "base_hash": "x",
                              "live_pid": None, "file": "x.slvs", "journal": []})
            (self.bdir / ("bridge-%d.json" % child.pid)).write_text(json.dumps(
                {"pid": child.pid, "port": port, "token": "tok-gone", "headless": True}))
            self.assertFalse(sb.sandbox_list()[0]["running"])
            with self.assertRaises(sb.SandboxError):
                sb.connect("gone")
            t0 = time.monotonic()
            out = sb.sandbox_close("gone")
            self.assertLess(time.monotonic() - t0, 3)  # not waited for, either
            self.assertFalse(out["was_running"])
            self.assertTrue(out["removed"])
            self.assertIsNone(child.poll())
            # Killed only by its own start time.
            self.assertFalse(sb._terminate(child.pid, started - 100))
            self.assertFalse(sb._terminate(child.pid, None))
            self.assertIsNone(child.poll())
            self.assertTrue(sb._terminate(child.pid, started))
            child.wait(10)
        finally:
            if child.poll() is None:
                child.kill()
                child.wait(10)

    def test_process_start_time(self):
        me = sb.process_start_time(os.getpid())
        self.assertIsNotNone(me)
        self.assertLessEqual(me, time.time())
        self.assertGreater(me, time.time() - 3600)
        self.assertTrue(sb.same_start(me, sb.process_start_time(os.getpid())))
        self.assertTrue(sb.process_is(os.getpid(), me))
        for nobody in (0x7FFFFFF0, 0, -1, None, "x"):
            self.assertIsNone(sb.process_start_time(nobody))
            self.assertFalse(sb.process_is(nobody, me))
        self.assertFalse(sb.same_start(None, None))


class TestSandboxRefusesAndNotices(BridgeTestCase):
    """What a sandbox refuses before it's sent, what it notices, and how its
    journal is kept and applied."""

    def journal(self, name: str = "sb1") -> list:
        return sb.sandbox_journal(name)["journal"]

    def test_the_fake_as_the_real_one(self):
        live = self.fake()
        with sb.connect() as c:
            # Nothing to undo or redo: done, as nothing, and answered.
            self.assertEqual(c.call("undo")["undo"], 0)
            self.assertEqual(c.call("redo")["redo"], 0)
            self.assertEqual(c.call("state")["steps"], 0)
            c.call("batch-begin")  # a step remembered as it begins
            self.assertEqual((c.call("state")["undo"], c.call("state")["steps"]), (1, 1))
            c.call("set", "c:1", "3")
            for how in (["undo"], ["command", "undo"], ["key", "ctrl+z"]):
                if how != ["undo"]:
                    c.call("set", "c:1", "3")
                c.call(*how)
                with self.assertRaises(sb.BridgeError) as cm:
                    c.call(*how)
                self.assertEqual(cm.exception.error, "not back past where the batch began")
            self.assertEqual(c.call("batch-end"), {"folded": 0})
            self.assertEqual(c.call("state")["undo"], 1)
            for how in (["command", "new"], ["key", "ctrl+o"]):
                with self.assertRaises(sb.BridgeError) as cm:
                    c.call(*how)
                self.assertIn("left to them", cm.exception.error)
            with self.assertRaises(sb.BridgeError) as cm:
                c.call("config", "set", "units", "inch")
            self.assertIn("headless", cm.exception.error)
            self.assertIs(c.call("view")["perspective"], False)
        self.assertEqual(live.config["units"], "mm")

    def test_apply_compares_settings(self):
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "20")
        box.config["units"] = "inch"
        box.config["chord-tolerance"] = 0.5 + 1e-12  # the same, but for rounding
        with self.assertRaises(sb.SandboxError) as cm:
            sb.sandbox_apply("sb1")
        e = cm.exception.error
        self.assertIn('the settings differ', e)
        self.assertIn('units: "mm" (live) vs "inch" (sandbox)', e)
        self.assertNotIn("chord-tolerance", e)
        self.assertNotIn("changed since", e)
        self.assertEqual([r[0] for r in live.received],
                         ["batch-begin", "fingerprint", "config", "batch-end"])
        self.assertEqual(live.sketch["dims"]["c:1"], 10.0)
        self.assertEqual(len(self.journal()), 1)
        # Forced: applied, said which, and the sandbox diverged after.
        out = sb.sandbox_apply("sb1", force=True)
        self.assertTrue(out["forced"])
        self.assertTrue(out["match"])
        self.assertEqual(out["settings_differ"], ['units: "mm" (live) vs "inch" (sandbox)'])
        self.assertEqual(live.sketch["dims"]["c:1"], 20.0)
        self.assertIn("settings differ: units", sb.load_sandbox("sb1")["diverged"])
        self.assertEqual((sb.config_text(True), sb.config_text(False), sb.config_text(0.25),
                          sb.config_text(3), sb.config_text("inch")),
                         ("on", "off", "0.25", "3", "inch"))

    def test_unfaithful_apply_marks_diverged(self):
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "20")
        box.sketch["dims"]["c:2"] = 99.0  # behind the journal's back
        out = sb.sandbox_apply("sb1")
        self.assertFalse(out["match"])
        self.assertIn("wasn't faithful", sb.load_sandbox("sb1")["diverged"])
        with self.assertRaises(sb.SandboxError):
            sb.sandbox_apply("sb1")
        # Nor if the sandbox can't be fingerprinted after.
        box2 = self.inproc_sandbox("sb2", live)
        with sb.connect("sb2") as c:
            c.call("set", "c:2", "8")
        box2.close()
        # (Not waited for long: on Windows a refused connection takes ~2 s.)
        out = sb.sandbox_apply("sb2", force=True, timeout=0.5)  # the live one has changed
        self.assertIn("couldn't fingerprint", out["note"])
        self.assertIn("couldn't read the sandbox's settings", out["warnings"][0])
        self.assertIn("diverged", sb.load_sandbox("sb2"))

    def test_undo_and_redo_with_nothing_in_the_journal_to_undo(self):
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            for how in (["undo"], ["command", "undo"], ["key", "ctrl+z"]):
                with self.assertRaises(sb.SandboxError) as cm:
                    c.call(*how)
                self.assertIn("nothing in this sandbox to undo", cm.exception.error)
                self.assertIn("take back nothing", cm.exception.error)
            for how in (["redo"], ["command", "redo"], ["key", "ctrl+y"]):
                with self.assertRaises(sb.SandboxError) as cm:
                    c.call(*how)
                self.assertIn("nothing in this sandbox to redo", cm.exception.error)
            self.assertEqual(set(box.raw), {"state"})  # only looked
            c.call("key", "ctrl+shift+z")  # isn't Undo: sent, and recorded
            c.call("set", "c:1", "20")
            c.call("key", "ctrl+z")
            c.call("command", "redo")
            with self.assertRaises(sb.SandboxError):
                c.call("redo")
            # Refused here, not sent: the answers given before it still wait.
            c.call("answer-next", "yes")
            with self.assertRaises(sb.SandboxError):
                c.call("redo")
            c.call("click", "property", "delete")
            self.assertIn("dialog: Delete it? -> yes", c.last_messages)
        self.assertEqual(self.journal(),
                         [["key", "ctrl+shift+z"], ["set", "c:1", "20"], ["key", "ctrl+z"],
                          ["command", "redo"], ["answer-next", "yes"],
                          ["click", "property", "id:delete-last-constraint"]])
        out = sb.sandbox_apply("sb1")
        self.assertTrue(out["match"])
        self.assertEqual(live.sketch["dims"], {"c:1": 20.0})

    def test_redo_floor_after_apply(self):
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "20")
            c.call("set", "c:2", "7")
            c.call("undo")
        self.assertTrue(sb.sandbox_apply("sb1")["match"])
        # The live batch ended without what it could redo; the sandbox has it.
        self.assertEqual((len(live.redo_stack), len(box.redo_stack)), (0, 1))
        self.assertEqual(sb.load_sandbox("sb1")["floor"], {"undo": 1, "redo": 1})
        with sb.connect("sb1") as c:
            with self.assertRaises(sb.SandboxError) as cm:
                c.call("redo")
            self.assertIn("nothing in this sandbox to redo", cm.exception.error)
            c.call("set", "c:2", "8")  # lets go of what could be redone
            c.call("undo")             # ... and so the floor's lowered
            self.assertEqual(sb.load_sandbox("sb1")["floor"], {"undo": 1, "redo": 0})
            c.call("redo")
        self.assertEqual(self.journal(), [["set", "c:2", "8"], ["undo"], ["redo"]])
        self.assertTrue(sb.sandbox_apply("sb1")["match"])
        self.assertEqual(live.sketch["dims"], {"c:1": 20.0, "c:2": 8.0})

    def test_full_undo_history(self):
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        box.undo_stack = [json.dumps(box.sketch)] * 100  # full
        with sb.connect("sb1") as c:
            with self.assertRaises(sb.BridgeError):
                c.call("command", "half-fail")
        # The depth stayed at 100; the steps counted on.
        why = sb.load_sandbox("sb1")["diverged"]
        self.assertIn("steps 0 -> 1", why)
        self.assertNotIn("undo 100", why)
        # And the floor's lowered as a full history lets go of what's under it.
        box2 = self.inproc_sandbox("sb2", live)
        box2.undo_stack = [json.dumps(box2.sketch)] * 100
        rec = sb.load_sandbox("sb2")
        rec["floor"] = {"undo": 100, "redo": 0}
        sb._save_sandbox(rec)
        with sb.connect("sb2") as c:
            with self.assertRaises(sb.SandboxError):
                c.call("undo")
            c.call("set", "c:1", "20")
            self.assertEqual(sb.load_sandbox("sb2")["floor"]["undo"], 99)
            c.call("undo")
            with self.assertRaises(sb.SandboxError):
                c.call("undo")
        self.assertEqual(self.journal("sb2"), [["set", "c:1", "20"], ["undo"]])
        self.assertNotIn("diverged", sb.load_sandbox("sb2"))

    def test_refused_but_changed_by_more_than_the_depths(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            with self.assertRaises(sb.BridgeError):
                c.call("command", "fail-after-select")
        self.assertIn("selected 0 -> 1", sb.load_sandbox("sb1")["diverged"])
        self.assertEqual(self.journal(), [])
        # A choice refused after its press did what it does: the press is recorded.
        box = self.inproc_sandbox("sb2", live)
        with sb.connect("sb2") as c:
            with self.assertRaises(sb.BridgeError):
                c.call("context-menu", 0.0, 0.0, 0.0, "choose", "Delete Point")  # greyed
            self.assertEqual(box.selection, ["e:30004"])  # the press selected
            with self.assertRaises(sb.BridgeError):
                c.call("context-menu", 1.0, 1.0, 0.0, "choose", "No Such")  # changes nothing
            c.call("clear-selection")
            c.call("command", "line-segment")
            c.call("mouse", "click", 0.0, 0.0, 0.0)
            c.call("mouse", "click", 10.0, 5.0, 0.0)
            with self.assertRaises(sb.BridgeError):  # the press ends the line; no menu
                c.call("context-menu", 10.0, 5.0, 0.0, "choose", "Toggle Construction")
        self.assertNotIn("diverged", sb.load_sandbox("sb2"))
        self.assertEqual(self.journal("sb2"),
                         [["context-menu", "0", "0", "0"], ["clear-selection"],
                          ["command", "line-segment"], ["mouse", "click", "0", "0", "0"],
                          ["mouse", "click", "10", "5", "0"], ["context-menu", "10", "5", "0"]])
        out = sb.sandbox_apply("sb2")
        self.assertTrue(out["match"])
        self.assertIsNone(live.tool)

    def test_new_open_and_batches_refused_in_a_sandbox(self):
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            for how in (["command", "new"], ["command", "open"], ["command", "open-recent"],
                        ["key", "ctrl+n"], ["key", "ctrl+o"], ["key", "ctrl+N"]):
                with self.assertRaises(sb.SandboxError) as cm:
                    c.call(*how)
                self.assertIn("left to the user", cm.exception.error)
                self.assertIn("couldn't be applied", cm.exception.error)
            for verb in ("batch-begin", "batch-end"):
                with self.assertRaises(sb.SandboxError) as cm:
                    c.call(verb)
                self.assertIn("a sandbox is applied as one batch; don't batch in it",
                              cm.exception.error)
        self.assertEqual(box.raw, [])  # none of it sent
        self.assertEqual(self.journal(), [])
        # Headless, New is done (by what isn't journaled, as here).
        with sb._connect_sandbox("sb1", journal=False) as c:
            c.call("command", "new")
        self.assertEqual(box.sketch["dims"], {})

    def test_export_paths_made_absolute(self):
        for args, want in [
                (["export-trajectory", "g:2", "out"], [2]),  # by where it is
                (["export-trajectory-as", "g:2", "gcode", "prog"], [3]),
                (["export-every", "sub/x.csv"], [1]),        # by what it ends with
                (["something", "g:2", "x\\y.STEP", "notes.txt"], [2, 3]),
                (["rename-group", "g:2", "a b.txt"], []),    # a name, not a path
                (["rename-group", "g:2", "arm"], []),
                (["export-trajectory", "g:2", ""], [])]:
            got = sb.absolute_paths("act", args)
            self.assertEqual(got, [os.path.abspath(a) if i in want else a
                                   for i, a in enumerate(args)], args)
        self.assertEqual(sb.absolute_paths("edit", ["x", "a.txt"]), ["x", "a.txt"])
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        old = os.getcwd()
        os.chdir(self.tmp)
        try:
            expected = os.path.abspath("traj.csv")
            with sb.connect("sb1") as c:
                c.call("act", "export-trajectory", "g:2", "traj.csv")
        finally:
            os.chdir(old)
        self.assertEqual(self.journal(), [["act", "export-trajectory", "g:2", expected]])
        os.remove(expected)
        self.assertTrue(sb.sandbox_apply("sb1")["match"])  # from another directory
        self.assertTrue(Path(expected).exists())

    def test_journal_lock(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        lock = sb._sandbox_dir("sb1") / sb.LOCK_NAME
        lock.write_text("another tool")
        threading.Timer(0.3, lock.unlink).start()
        t0 = time.monotonic()
        with sb.connect("sb1") as c:
            c.call("set", "c:1", "20")  # waits for it
            self.assertGreaterEqual(time.monotonic() - t0, 0.25)
            # One left by a tool that's gone is taken away.
            lock.write_text("gone")
            stale = time.time() - sb.LOCK_STALE - 5
            os.utime(lock, (stale, stale))
            t0 = time.monotonic()
            c.call("set", "c:2", "7")
            self.assertLess(time.monotonic() - t0, 2)
        self.assertEqual(self.journal(), [["set", "c:1", "20"], ["set", "c:2", "7"]])
        self.assertFalse(lock.exists())
        # One held too long: given up on, saying so.
        lock.write_text("stuck")
        wait, sb.LOCK_WAIT = sb.LOCK_WAIT, 0.2
        try:
            with self.assertRaises(sb.SandboxError) as cm:
                sb._record("sb1", ["set", "c:1", "1"], "x", False)
            self.assertIn("stayed locked", cm.exception.error)
        finally:
            sb.LOCK_WAIT = wait
            lock.unlink()
        self.assertEqual(len(self.journal()), 2)

    def test_apply_takes_out_what_it_replayed_by_number(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as a:
            a.call("set", "c:1", "20")
        other = sb.connect("sb1")
        try:
            other.call("answer-next", "yes")  # waits, last, for other's next request
            self.assertEqual(sb.load_sandbox("sb1")["numbers"], [1, 2])

            # While apply replays the first step, a step is recorded in the
            # sandbox, before the answer-next that waits.
            def meanwhile(verb, args):
                if [verb] + args == ["set", "c:1", "20"]:
                    live.on_request = None
                    sb._record("sb1", ["set", "c:2", "7"], "third", False)
            live.on_request = meanwhile
            self.assertEqual(sb.sandbox_apply("sb1")["applied"], 2)
            rec = sb.load_sandbox("sb1")
            self.assertEqual((rec["journal"], rec["numbers"]), ([["set", "c:2", "7"]], [3]))
        finally:
            other.close()
        self.assertNotIn("diverged", sb.load_sandbox("sb1"))
        # A record from an older slvs_bridge, unnumbered, is numbered from 1.
        rec = sb.load_sandbox("sb1")
        del rec["numbers"], rec["next_number"]
        rec["journal"].append(["set", "c:1", "5"])
        sb._save_sandbox(rec)
        rec = sb.load_sandbox("sb1")
        self.assertEqual((rec["numbers"], rec["next_number"]), ([1, 2], 3))

    def test_apply_step_without_an_answer(self):
        live = self.fake()
        self.inproc_sandbox("sb1", live)
        rec = sb.load_sandbox("sb1")
        rec["journal"] = [["set", "c:1", "20"], ["command", "slow", "0.6"]]
        sb._save_sandbox(rec)
        with self.assertRaises(sb.ApplyError) as cm:
            sb.sandbox_apply("sb1", timeout=0.3)
        e = cm.exception
        self.assertEqual((e.step, e.applied), (2, 1))
        self.assertIn("got no answer", e.error)
        self.assertIn("may or may not have been done", e.error)
        for _ in range(100):  # the batch ends as its connection does
            if not live.batching:
                break
            time.sleep(0.02)
        self.assertFalse(live.batching)

    def test_snapshot_over_what_is_there(self):
        live = self.fake(file=str(self.tmp / "part.slvs"))
        Path(live.file).write_text("{}")
        target = str(self.tmp / "copy.slvs")
        with sb.connect() as c:
            self.assertEqual(sb.snapshot_to(c, target)["path"], target)  # new: once
            Path(target).write_text("stale")
            sb.snapshot_to(c, target)  # there already: once more, told to overwrite
            with self.assertRaises(sb.BridgeError) as cm:
                sb.snapshot_to(c, live.file)  # its own file: never, and not tried again
            self.assertIn("which is the sketch", cm.exception.error)
        self.assertEqual(live.received, [["snapshot", target], ["snapshot", target],
                                         ["snapshot", target, "overwrite"],
                                         ["snapshot", live.file]])
        self.assertEqual(json.loads(Path(target).read_text()), live.sketch)
        # A folder that can't be cleared: said, and nothing copied.
        d = sb._sandbox_dir("stuck")
        d.mkdir(parents=True)
        (d / "leftover").write_text("x")
        remove, sb._remove_dir = sb._remove_dir, lambda path: False
        try:
            with self.assertRaises(sb.SandboxError) as cm:
                sb.sandbox_new("stuck", serve_prefix=["never-run"])
        finally:
            sb._remove_dir = remove
        self.assertIn("couldn't clear", cm.exception.error)
        self.assertEqual(len(live.received), 4)

    def test_copy_names_and_words(self):
        for live_file, name in [("C:\\x\\sandbox.json", "copy-sandbox.json"),
                                ("/x/Serve.LOG", "copy-Serve.LOG"),
                                ("sandbox.json.lock", "copy-sandbox.json.lock"),
                                ("sandbox.json.tmp", "copy-sandbox.json.tmp"),
                                ("C:\\x\\part.slvs", "part.slvs"), ("", "untitled.slvs")]:
            self.assertEqual(sb.copy_name(live_file), name)
        import slvs_mcp
        self.assertNotIn("no timers", slvs_mcp.INSTRUCTIONS)
        self.assertIn("between requests", slvs_mcp.INSTRUCTIONS)
        self.assertNotIn("does nothing between calls",
                         slvs_mcp.TOOLS["solvespace_settle"]["description"])
        doc = " ".join(sb._record.__doc__.split())
        self.assertIn("can't be told from one still waiting", doc)
        self.assertNotIn("one whose connection went without closing) is let go", doc)


class TestCtl(BridgeTestCase):
    def run_ctl(self, *argv):
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = slvs_ctl.main(list(argv))
        return code, out.getvalue(), err.getvalue()

    def test_verbs(self):
        live = self.fake()
        code, out, err = self.run_ctl("state")
        self.assertEqual(code, 0, err)
        self.assertEqual(json.loads(out)["activeGroup"], "g:2")
        code, out, err = self.run_ctl("set", "c:1", "-=2")
        self.assertEqual(code, 0, err)
        self.assertEqual(live.sketch["dims"]["c:1"], 8.0)
        code, out, err = self.run_ctl("command", "warn")
        self.assertEqual((code, err.strip()), (0, "a-note: a note from SolveSpace"))
        code, out, err = self.run_ctl("command", "fail")
        self.assertEqual(code, 1)
        self.assertEqual(err.splitlines(),
                         ["error: bad-selection-for-command: Bad selection for this command.",
                          "bad-selection-for-command: Bad selection for this command.",
                          "select-two-points: Select two points."])
        code, out, err = self.run_ctl("--sandbox", "nope", "ping")
        self.assertEqual(code, 1)
        self.assertEqual(self.run_ctl()[0], 2)
        # What can't be sent, or done here, is said in one line, not a traceback.
        sent = len(live.raw)
        code, out, err = self.run_ctl("set", "c:1", "1\n2")
        self.assertEqual((code, out), (1, ""))
        self.assertEqual(len(err.splitlines()), 1, err)
        self.assertTrue(err.startswith("error: a bridge argument can't hold a line break"), err)
        code, out, err = self.run_ctl("sandbox", "journal", "con")
        self.assertEqual(code, 1)
        self.assertIn("device", err)
        self.assertEqual(len(live.raw), sent)

    def test_screenshot_path_made_absolute(self):
        live = self.fake()
        old = os.getcwd()
        os.chdir(self.tmp)
        try:
            code, out, err = self.run_ctl("screenshot", "shot.png", "40x30")
        finally:
            os.chdir(old)
        self.assertEqual(code, 0, err)
        sent = live.received[-1]
        self.assertEqual(sent[0], "screenshot")
        self.assertTrue(os.path.isabs(sent[1]))
        self.assertEqual(sent[2], "40x30")
        self.assertTrue((self.tmp / "shot.png").read_bytes().startswith(b"\x89PNG"))

    def test_mouse_key_click_pass_through(self):
        live = self.fake()
        for argv, line in [
                (("mouse", "drag", "-1", "0", "0", "2.50", "3", "0", "steps", "5", "shift"),
                 "mouse drag -1 0 0 2.50 3 0 steps 5 shift"),
                (("key", "ctrl+z"), "key ctrl+z"),
                (("click", "property", "@1:9"), "click property @1:9"),
                (("click", "property", "teach pose"), 'click property "teach pose"'),
                (("textwindow", "motion"), "textwindow motion")]:
            code, out, err = self.run_ctl(*argv)
            self.assertEqual(code, 0, err)
            self.assertEqual(live.raw[-1], line)
        self.assertEqual(json.loads(out)["window"], "motion")

    def test_answer_next_file_and_new_verbs(self):
        live = self.fake()
        old = os.getcwd()
        os.chdir(self.tmp)
        try:
            code, out, err = self.run_ctl("answer-next", "yes", "file", "rel.step")
            expected = os.path.abspath("rel.step")
        finally:
            os.chdir(old)
        self.assertEqual(code, 0, err)
        self.assertEqual(live.received[-1], ["answer-next", "yes", "file", expected])
        for argv, line in [
                (("context-menu", "1", "2", "0", "choose", "Toggle Construction"),
                 'context-menu 1 2 0 choose "Toggle Construction"'),
                (("view", "set", "scale", "2"), "view set scale 2"),
                (("--timeout", "0.2", "wait", "500", "view"), "wait 500 view"),
                (("count", "entities"), "count entities"),
                (("click-icon", "workplanes"), "click-icon workplanes")]:
            code, out, err = self.run_ctl(*argv)
            self.assertEqual(code, 0, err)
            self.assertEqual(live.raw[-1], line)

    def test_actions_link_ids_and_codes(self):
        live = self.fake()
        for argv, line in [
                (("actions",), "actions"),
                (("act", "rename-group", "g:2", "arm"), "act rename-group g:2 arm"),
                (("edit", "constraint-alias", "c:1", "my dim"),
                 'edit constraint-alias c:1 "my dim"'),
                (("edit", "pose-joint", "i", "2", "45"), "edit pose-joint i 2 45"),
                (("click", "property", "id:teach-pose:2"), "click property id:teach-pose:2"),
                (("hover", "motion", "id:motion-tab:1"), "hover motion id:motion-tab:1")]:
            code, out, err = self.run_ctl(*argv)
            self.assertEqual(code, 0, err)
            self.assertEqual(live.raw[-1], line)
        self.assertEqual(live.sketch["names"], {"g:2": "arm"})
        code, out, err = self.run_ctl("act", "rename-group", "g:9", "x")
        self.assertEqual((code, out), (1, ""))
        self.assertEqual(err.splitlines(), ["error: no-such-group: There's no group g:9.",
                                            "no-such-group: There's no group g:9."])
        # A failure with no code is shown as before.
        code, out, err = self.run_ctl("click", "property", "id:nope")
        self.assertEqual(err.splitlines(),
                         ["error: there's no link like that in the property window"])
        # And sandbox apply's messages, with their codes.
        self.inproc_sandbox("sb1", live)
        with sb.connect("sb1") as c:
            c.call("command", "warn")
        code, out, err = self.run_ctl("sandbox", "apply", "sb1")
        self.assertEqual(code, 0, err)
        self.assertEqual(err.splitlines(), ["a-note: a note from SolveSpace"])
        self.assertNotIn("codes", json.loads(out))

    def test_answer_option_on_the_same_connection(self):
        live = self.fake()
        code, out, err = self.run_ctl("--answer", "yes", "click", "property", "delete")
        self.assertEqual(code, 0, err)
        self.assertEqual([line for _, line in live.log[-2:]],
                         ["answer-next yes", "click property delete"])
        self.assertEqual(live.log[-1][0], live.log[-2][0])
        self.assertEqual(err.splitlines(), ["dialog: Delete it? -> yes"])
        self.assertEqual(live.sketch["dims"], {"c:1": 10.0})
        # Several, in order; a file's made absolute from here.
        old = os.getcwd()
        os.chdir(self.tmp)
        try:
            code, out, err = self.run_ctl("--answer", "no", "--answer", "file:out.step",
                                          "command", "export-step")
            expected = os.path.abspath("out.step")
        finally:
            os.chdir(old)
        self.assertEqual(code, 0, err)
        self.assertEqual(live.received[-2], ["answer-next", "no", "file", expected])
        self.assertTrue(Path(expected).exists())
        self.assertEqual(err.splitlines(), ["dialog: Export STEP File -> %s" % expected,
                                            "answer-next-not-taken: answer-next: not taken: no"])
        # Refused here: a bad answer, or with what isn't a request.
        sent = len(live.raw)
        for argv in (("--answer", "maybe", "ping"), ("--answer", "file:", "ping"),
                     ("--answer", "yes", "instances"), ("--answer", "yes", "sandbox", "list"),
                     ("--answer", "yes", "answer-next", "yes")):
            self.assertEqual(self.run_ctl(*argv)[0], 2, argv)
        self.assertEqual(len(live.raw), sent)
        # Sent by itself, answer-next lasts no longer than its run: said so.
        live.sketch["dims"]["c:2"] = 5.0
        code, out, err = self.run_ctl("answer-next", "yes")
        self.assertEqual(code, 0, err)
        self.assertIn("warning: answer-next lasts only for the connection", err)
        self.assertIn("--answer yes", err)
        code, out, err = self.run_ctl("click", "property", "delete")
        self.assertEqual(err.splitlines(), ["dialog: Delete it? -> cancel"])
        code, out, err = self.run_ctl("batch-begin")
        self.assertEqual(code, 0, err)
        self.assertIn("warning: a batch is its connection's", err)
        for _ in range(100):  # ended, folded, as slvs_ctl's connection closed
            if not live.batching:
                break
            time.sleep(0.02)
        self.assertEqual(live.batches_ended_by_going, 1)

    def test_instances_hide_tokens(self):
        self.fake()
        code, out, err = self.run_ctl("instances")
        self.assertEqual(code, 0)
        found = json.loads(out)
        self.assertEqual(len(found), 1)
        self.assertNotIn("token", found[0])


class TestMcp(BridgeTestCase):
    def setUp(self) -> None:
        super().setUp()
        self.proc = subprocess.Popen(
            [sys.executable, str(HERE / "slvs_mcp.py")], stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=dict(os.environ))
        self.lines: queue.Queue = queue.Queue()
        threading.Thread(target=self._read, daemon=True).start()
        threading.Thread(target=self.proc.stderr.read, daemon=True).start()  # drain
        self.next_id = 1

    def tearDown(self) -> None:
        try:
            self.proc.stdin.close()
            self.proc.wait(5)
        except (OSError, subprocess.TimeoutExpired):
            self.proc.kill()
            self.proc.wait(5)
        self.proc.stdout.close()
        self.proc.stderr.close()
        super().tearDown()

    def _read(self) -> None:
        for line in self.proc.stdout:
            self.lines.put(line)

    def send(self, obj) -> None:
        self.proc.stdin.write(json.dumps(obj).encode("utf-8") + b"\n")
        self.proc.stdin.flush()

    def request(self, method, params=None) -> dict:
        rid = self.next_id
        self.next_id += 1
        msg = {"jsonrpc": "2.0", "id": rid, "method": method}
        if params is not None:
            msg["params"] = params
        self.send(msg)
        answer = json.loads(self.lines.get(timeout=15))
        self.assertEqual(answer["id"], rid)
        return answer

    def tool(self, name, /, **args) -> dict:
        answer = self.request("tools/call", {"name": name, "arguments": args})
        self.assertIn("result", answer, answer)
        return answer["result"]

    def test_end_to_end(self):
        live = self.fake()
        live.selection = ["e:30004"]
        init = self.request("initialize", {"protocolVersion": "2025-03-26", "capabilities": {},
                                           "clientInfo": {"name": "test", "version": "0"}})
        self.assertEqual(init["result"]["protocolVersion"], "2025-03-26")
        self.assertEqual(init["result"]["capabilities"], {"tools": {}})
        self.send({"jsonrpc": "2.0", "method": "notifications/initialized"})
        self.assertEqual(self.request("ping")["result"], {})

        tools = {t["name"]: t for t in self.request("tools/list")["result"]["tools"]}
        for name in ("solvespace_state", "solvespace_selection", "solvespace_screenshot",
                     "solvespace_sandbox_apply", "solvespace_move_point"):
            self.assertIn(name, tools)
            self.assertEqual(tools[name]["inputSchema"]["type"], "object")
        self.assertIn("target", tools["solvespace_state"]["inputSchema"]["properties"])

        state = self.tool("solvespace_state")
        self.assertFalse(state.get("isError", False))
        self.assertEqual(json.loads(state["content"][0]["text"])["activeGroup"], "g:2")

        sel = self.tool("solvespace_selection")
        self.assertEqual(json.loads(sel["content"][0]["text"])["selected"][0]["h"], "e:30004")

        shot = self.tool("solvespace_screenshot", width=64, height=48)
        kinds = [c["type"] for c in shot["content"]]
        self.assertEqual(kinds, ["text", "image"])
        image = shot["content"][1]
        self.assertEqual(image["mimeType"], "image/png")
        self.assertEqual(__import__("base64").b64decode(image["data"]), tiny_png())
        self.assertEqual(live.received[-1][2], "64x48")
        self.assertFalse(os.path.exists(live.received[-1][1]))  # temp file removed

        self.tool("solvespace_set_dimension", constraint="c:1", value="12")
        self.assertEqual(live.sketch["dims"]["c:1"], 12.0)
        self.tool("solvespace_set_dimension", constraint="c:1", value=2.5e-7)
        self.assertEqual(live.raw[-1], "set c:1 0.00000025")  # fixed, for the expression parser
        self.tool("solvespace_set_dimension", constraint="c:1", value=12)
        self.assertIn("solvespace_sandbox_reset", tools)

        bad = self.tool("solvespace_set_dimension", constraint="c:99", value="1")
        self.assertTrue(bad["isError"])
        self.assertIn("c:99", bad["content"][0]["text"])
        self.assertIn("Can't find c:99.", bad["content"][-1]["text"])

        missing = self.tool("solvespace_describe")
        self.assertTrue(missing["isError"])

        unknown = self.request("no/such/method")
        self.assertEqual(unknown["error"]["code"], -32601)
        unknown_tool = self.request("tools/call", {"name": "nope", "arguments": {}})
        self.assertEqual(unknown_tool["error"]["code"], -32602)

    def test_clicks_mouse_and_keys(self):
        live = self.fake()
        tools = {t["name"]: t for t in self.request("tools/list")["result"]["tools"]}
        for name in ("solvespace_click_link", "solvespace_type", "solvespace_answer_next",
                     "solvespace_home", "solvespace_mouse", "solvespace_key"):
            self.assertIn(name, tools)
            self.assertIn("target", tools[name]["inputSchema"]["properties"])
        window = tools["solvespace_textwindow"]["inputSchema"]["properties"]["window"]
        self.assertEqual(window["enum"], ["property", "motion"])

        def ok(name, line, /, **args):
            r = self.tool(name, **args)
            self.assertFalse(r.get("isError", False), r)
            self.assertEqual(live.raw[-1], line)
            return json.loads(r["content"][0]["text"])

        tw = ok("solvespace_textwindow", "textwindow")
        self.assertEqual(tw["links"][0]["text"], "edit")
        ok("solvespace_textwindow", "textwindow motion", window="motion")
        ok("solvespace_mouse", "mouse drag 0 0 0 10 5 0 steps 20",
           action="drag", point=[0, 0, 0], to=[10, 5, 0])
        ok("solvespace_mouse", "mouse drag 0 0 0 1.25 -2 0 steps 3 shift ctrl",
           action="drag", point=[0, 0, 0], to=[1.25, -2, 0], steps=3, shift=True, ctrl=True)
        ok("solvespace_mouse", "mouse double-click 1.5 0 0", action="double_click",
           point=[1.5, 0, 0])
        ok("solvespace_mouse", "mouse click 0.000001 0 0 ctrl", action="click",
           point=[1e-6, 0, 0], ctrl=True)
        r = ok("solvespace_click_link", "click property @2:9", row=2, col=9)
        self.assertEqual(r["clicked"]["n"], 2)
        ok("solvespace_type", "type property 3.5", text="3.5")
        self.assertEqual(live.sketch["dims"]["c:2"], 3.5)
        # Nothing typed (clearing a box) is sent, not refused here; the fake
        # has no box open now, so it's SolveSpace's refusal that comes back.
        r = self.tool("solvespace_type", window="sketch", text="")
        self.assertEqual(live.raw[-1], 'type sketch ""')
        self.assertNotIn("bad arguments", r["content"][0]["text"])
        ok("solvespace_click_link", 'click property "teach pose"', text="teach pose")
        ok("solvespace_click_link", "click motion tab2 1", window="motion", text="tab2", n=1)
        sent = len(live.raw)
        r = self.tool("solvespace_answer_next", answer="yes")  # kept: nothing sent yet
        self.assertEqual(json.loads(r["content"][0]["text"])["answers"], ["yes"])
        self.assertEqual(len(live.raw), sent)
        r = self.tool("solvespace_home")  # sent with the next call, on its connection
        self.assertEqual(live.log[-2][1:], ("answer-next yes",))
        self.assertEqual(live.log[-1][1:], ("home",))
        self.assertEqual(live.log[-1][0], live.log[-2][0])
        self.assertIn("answer-next-not-taken: answer-next: not taken: yes",
                      r["content"][-1]["text"])
        ok("solvespace_key", "key esc", key="esc")
        self.assertNotIn("answer-next", live.raw[-2])  # and let go after it

        sent = len(live.raw)
        for name, args in [("solvespace_mouse", {"action": "drag", "point": [0, 0, 0]}),
                           ("solvespace_mouse", {"action": "move", "point": [0, 0]}),
                           ("solvespace_mouse", {"action": "move", "point": [0, 0, 0],
                                                 "shift": True}),
                           ("solvespace_click_link", {"text": "edit", "row": 1, "col": 9}),
                           ("solvespace_click_link", {}),
                           ("solvespace_answer_next", {"answer": "maybe"}),
                           ("solvespace_textwindow", {"window": "other"})]:
            r = self.tool(name, **args)
            self.assertTrue(r.get("isError"), (name, args))
        self.assertEqual(len(live.raw), sent)  # refused before anything was sent

    def test_new_tools(self):
        live = self.fake()
        tools = {t["name"]: t for t in self.request("tools/list")["result"]["tools"]}
        for name in ("solvespace_context_menu", "solvespace_view", "solvespace_settle",
                     "solvespace_scrub", "solvespace_tips", "solvespace_hover_link",
                     "solvespace_icons", "solvespace_click_icon", "solvespace_wait",
                     "solvespace_count"):
            self.assertIn(name, tools)
            self.assertIn("target", tools[name]["inputSchema"]["properties"])
        self.assertIn("offset", tools["solvespace_list"]["inputSchema"]["properties"])
        self.assertIn("answers", tools["solvespace_answer_next"]["inputSchema"]["properties"])
        init = self.request("initialize", {"protocolVersion": "2025-06-18"})["result"]
        for word in ("solvespace_wait", "solvespace_view", "solvespace_settle", "file:"):
            self.assertIn(word, init["instructions"])

        def ok(name, line, /, **args):
            r = self.tool(name, **args)
            self.assertFalse(r.get("isError", False), r)
            self.assertEqual(live.raw[-1], line)
            return json.loads(r["content"][0]["text"])

        self.assertEqual(ok("solvespace_view", "view", action="get")["width"], 800)
        ok("solvespace_view", "view fit", action="fit")
        ok("solvespace_view", "view iso", action="named", name="iso")
        ok("solvespace_view", "view rotate 30 0", action="rotate", about_up=30)
        ok("solvespace_view", "view rotate 0 -12.5", action="rotate", about_right=-12.5)
        ok("solvespace_view", "view zoom 2", action="zoom", factor=2)
        ok("solvespace_view", "view center 1 2.5 0", action="center", point=[1, 2.5, 0])
        ok("solvespace_view", "view set projRight 1 0 0 offset 0 0 -3 scale 2.5",
           action="set", projRight=[1, 0, 0], offset=[0, 0, -3], scale=2.5)
        sent = len(live.raw)
        r = self.tool("solvespace_answer_next", answer="no")  # the older form
        self.assertEqual(json.loads(r["content"][0]["text"])["answers"], ["no"])
        r = self.tool("solvespace_answer_next", answers=["yes", "ok"])  # replaces them
        self.assertEqual(r["content"][-1]["text"], "SolveSpace said:\nanswer-next-not-taken: "
                         "answer-next: not taken: no (not sent: replaced by these)")
        r = self.tool("solvespace_answer_next", answers=["no", "file:sub/rel.step"])
        self.assertFalse(r.get("isError", False), r)
        kept = json.loads(r["content"][0]["text"])["answers"]
        self.assertEqual(len(live.raw), sent)  # none of them sent
        ok("solvespace_context_menu", "context-menu 1 2 0", point=[1, 2, 0])
        sent = live.received[-2]
        self.assertEqual(sent[:3], ["answer-next", "no", "file"])
        self.assertTrue(os.path.isabs(sent[3]), sent)
        self.assertTrue(sent[3].endswith(os.path.join("sub", "rel.step")), sent)
        self.assertEqual(kept, ["no", "file:" + sent[3]])
        r = ok("solvespace_context_menu", 'context-menu 1 2 0 choose "Toggle Construction"',
               point=[1, 2, 0], choose="Toggle Construction")
        self.assertEqual(r["chosen"], "Toggle Construction")
        ok("solvespace_scrub", "scrub 1.5", seconds=1.5)
        ok("solvespace_tips", "tips property")
        ok("solvespace_tips", "tips motion", window="motion")
        ok("solvespace_hover_link", "hover property edit 2", text="edit", n=2)
        ok("solvespace_icons", "icons")
        ok("solvespace_click_icon", "click-icon workplanes", name="workplanes")
        self.assertEqual(ok("solvespace_wait", "wait 50 selection view", ms=50,
                            watch=["selection", "view"])["changed"], [])
        self.assertEqual(ok("solvespace_count", "count constraints g:2", what="constraints",
                            group="g:2"), {"n": 2})
        ok("solvespace_list", "list constraints limit 1 offset 1", what="constraints",
           limit=1, offset=1)
        r = self.tool("solvespace_settle", ms=100)  # the live one isn't headless
        self.assertTrue(r["isError"])
        self.assertEqual(live.raw[-1], "settle 100")

        sent = len(live.raw)
        for name, args in [("solvespace_view", {"action": "set"}),
                           ("solvespace_view", {"action": "zoom", "name": "top"}),
                           ("solvespace_view", {"action": "named"}),
                           ("solvespace_view", {"action": "spin"}),
                           ("solvespace_view", {"action": "center", "point": [1, 2]}),
                           ("solvespace_answer_next", {}),
                           ("solvespace_answer_next", {"answers": ["file:"]}),
                           ("solvespace_answer_next", {"answers": ["maybe"]}),
                           ("solvespace_wait", {"watch": ["everything"]}),
                           ("solvespace_scrub", {"seconds": -1}),
                           ("solvespace_count", {"what": "groups"})]:
            r = self.tool(name, **args)
            self.assertTrue(r.get("isError"), (name, args))
        self.assertEqual(len(live.raw), sent)  # refused before anything was sent

    def test_actions_link_ids_and_codes(self):
        live = self.fake()
        tools = {t["name"]: t for t in self.request("tools/list")["result"]["tools"]}
        for name in ("solvespace_actions", "solvespace_act", "solvespace_edit"):
            self.assertIn(name, tools)
            self.assertIn("target", tools[name]["inputSchema"]["properties"])
        act = tools["solvespace_act"]["inputSchema"]
        self.assertEqual(act["properties"]["args"]["items"], {"type": "string"})
        self.assertEqual(act["required"], ["name"])
        edit = tools["solvespace_edit"]["inputSchema"]
        self.assertEqual(set(edit["properties"]),
                         {"meaning", "handles", "i", "value", "answers", "target"})
        self.assertEqual(edit["required"], ["meaning", "value"])
        for name in ("solvespace_click_link", "solvespace_hover_link"):
            self.assertIn("id", tools[name]["inputSchema"]["properties"])
        self.assertNotIn("required", tools["solvespace_hover_link"]["inputSchema"])
        self.assertIn("prefer an action", tools["solvespace_actions"]["description"].lower())
        init = self.request("initialize", {"protocolVersion": "2025-06-18"})["result"]
        for word in ("Prefer actions", "solvespace_act", "solvespace_edit", "by its id",
                     "stable across languages"):
            self.assertIn(word, init["instructions"])

        def ok(name, line, /, **args):
            r = self.tool(name, **args)
            self.assertFalse(r.get("isError", False), r)
            self.assertEqual(live.raw[-1], line)
            return r

        r = ok("solvespace_actions", "actions")
        self.assertIn("rename-group", [a["name"] for a in json.loads(r["content"][0]["text"])])
        ok("solvespace_act", "act rename-group g:2 arm", name="rename-group", args=["g:2", "arm"])
        ok("solvespace_act", "act set-dimension c:1 25", name="set-dimension", args=["c:1", 25])
        ok("solvespace_act", 'edit constraint-alias c:2 "x y"', name="edit:constraint-alias",
           args=["c:2", "x y"])
        ok("solvespace_edit", 'edit constraint-alias c:1 "my dim"', meaning="constraint-alias",
           handles=["c:1"], value="my dim")
        ok("solvespace_edit", "edit pose-joint i 2 45.5", meaning="edit:pose-joint", i=2,
           value="45.5")
        ok("solvespace_edit", 'edit constraint-alias c:1 ""', meaning="constraint-alias",
           handles=["c:1"], value="")
        self.assertEqual((live.sketch["names"], live.sketch["dims"]["c:1"],
                          live.sketch["aliases"], live.sketch["joints"]),
                         ({"g:2": "arm"}, 25.0, {"c:1": "", "c:2": "x y"}, {"2": 45.5}))
        r = ok("solvespace_click_link", "click property id:teach-pose:2", id="teach-pose:2")
        self.assertEqual(json.loads(r["content"][0]["text"])["clicked"]["id"], "teach-pose:2")
        ok("solvespace_click_link", "click motion id:motion-tab:2", window="motion",
           id="id:motion-tab:2")
        ok("solvespace_hover_link", "hover property id:constraint-edit-value:1",
           id="constraint-edit-value:1")
        ok("solvespace_hover_link", "hover property edit 2", text="edit", n=2)

        # Codes: beside each message, and first in a failure's text.
        r = ok("solvespace_command", "command warn", name="warn")
        self.assertEqual(r["content"][-1]["text"], "SolveSpace said:\na-note: a note from SolveSpace")
        bad = self.tool("solvespace_act", name="rename-group", args=["g:9", "x"])
        self.assertTrue(bad["isError"])
        self.assertEqual([c["text"] for c in bad["content"]],
                         ["no-such-group: There's no group g:9.",
                          "SolveSpace said:\nno-such-group: There's no group g:9."])
        bad = self.tool("solvespace_command", name="fail")
        self.assertEqual(bad["content"][0]["text"],
                         "bad-selection-for-command: Bad selection for this command.")
        self.assertEqual(bad["content"][-1]["text"],
                         "SolveSpace said:\nbad-selection-for-command: Bad selection for this "
                         "command.\nselect-two-points: Select two points.")
        bad = self.tool("solvespace_click_link", id="nope")  # no code: as it was
        self.assertEqual([c["text"] for c in bad["content"]],
                         ["there's no link like that in the property window"])

        sent = len(live.raw)
        for name, args in [("solvespace_click_link", {"id": "teach-pose:2", "text": "edit"}),
                           ("solvespace_click_link", {"id": "teach-pose:2", "n": 1}),
                           ("solvespace_click_link", {"id": "x", "row": 1, "col": 1}),
                           ("solvespace_hover_link", {}),
                           ("solvespace_hover_link", {"id": "x", "text": "edit"}),
                           ("solvespace_act", {"args": ["g:2"]}),
                           ("solvespace_act", {"name": "rename-group", "args": [True]}),
                           ("solvespace_act", {"name": "rename-group", "args": {"g": 2}}),
                           ("solvespace_act", {"name": "edit:", "args": ["1"]}),
                           ("solvespace_edit", {"meaning": "pose-joint"}),
                           ("solvespace_edit", {"meaning": "edit:", "value": "1"}),
                           ("solvespace_edit", {"meaning": "pose-joint", "i": -1, "value": "1"}),
                           ("solvespace_edit", {"meaning": "constraint-alias", "handles": [""],
                                                "value": "1"})]:
            r = self.tool(name, **args)
            self.assertTrue(r.get("isError"), (name, args))
        self.assertEqual(len(live.raw), sent)  # refused before anything was sent

    def test_answers_sent_with_the_next_call_on_its_target(self):
        live = self.fake()
        box = self.inproc_sandbox("sb1", live)
        tools = {t["name"]: t for t in self.request("tools/list")["result"]["tools"]}
        self.assertEqual(sorted(n for n, t in tools.items()
                                if "answers" in t["inputSchema"]["properties"]),
                         ["solvespace_act", "solvespace_answer_next", "solvespace_click_link",
                          "solvespace_command", "solvespace_context_menu", "solvespace_edit",
                          "solvespace_key", "solvespace_mouse", "solvespace_type"])

        def said(r):
            return r["content"][-1]["text"] if len(r["content"]) > 1 else ""

        def same_connection(fb, *lines):
            got = fb.log[-len(lines):]
            self.assertEqual([line for _, line in got], list(lines))
            self.assertEqual(len({serial for serial, _ in got}), 1, got)

        # Kept for the target they're given for: a call on another doesn't take them.
        self.tool("solvespace_answer_next", answers=["yes"], target="SB1")
        self.tool("solvespace_click_link", text="delete")  # live
        self.assertEqual(live.raw[-1], "click property delete")
        self.assertIn("c:2", live.sketch["dims"])
        r = self.tool("solvespace_click_link", text="delete", target="sb1")
        self.assertFalse(r.get("isError", False), r)
        same_connection(box, "answer-next yes", "click property delete")
        self.assertIn("dialog: Delete it? -> yes", said(r))
        self.assertEqual(box.sketch["dims"], {"c:1": 10.0})
        self.assertEqual(sb.sandbox_journal("sb1")["journal"],
                         [["answer-next", "yes"],
                          ["click", "property", "id:delete-last-constraint"]])
        self.tool("solvespace_click_link", text="delete", target="sb1")  # let go after it
        self.assertEqual(box.raw[-2:], ["state", "click property delete"])  # the depths' state

        # A call's own answers.
        r = self.tool("solvespace_click_link", text="delete", answers=["yes"])
        same_connection(live, "answer-next yes", "click property delete")
        self.assertEqual(live.sketch["dims"], {"c:1": 10.0})
        r = self.tool("solvespace_command", name="notice", answers=["ok"])  # OK only: none taken
        same_connection(live, "answer-next ok", "command notice")
        self.assertIn("answer-next-not-taken: answer-next: not taken: ok", said(r))
        # ... which replace those kept.
        self.tool("solvespace_answer_next", answers=["no"])
        r = self.tool("solvespace_command", name="notice-then-delete", answers=["yes"])
        same_connection(live, "answer-next yes", "command notice-then-delete")
        self.assertEqual(said(r), "SolveSpace said:\n"
                         "answer-next-not-taken: answer-next: not taken: no (not sent: replaced "
                         "by this call's answers)\n"
                         "dialog: Nothing to do. -> ok\ndialog: Delete it? -> yes")
        self.assertEqual(live.sketch["dims"], {})

        # Kept ones are let go by the next call even if it fails before sending.
        self.tool("solvespace_answer_next", answers=["yes"])
        sent = len(live.raw)
        r = self.tool("solvespace_click_link")
        self.assertTrue(r["isError"])
        self.assertIn("answer-next: not taken: yes (not sent: this call failed before its "
                      "request was sent)", said(r))
        self.assertEqual(len(live.raw), sent)
        self.tool("solvespace_state")
        self.assertEqual(live.raw[-1:], ["state"])
        self.assertEqual(len(live.raw), sent + 1)
        # And bad answers given to a call are refused before anything's sent.
        r = self.tool("solvespace_key", key="esc", answers=["maybe"])
        self.assertTrue(r["isError"])
        self.assertEqual(len(live.raw), sent + 1)
        # A call that sends no request of its own takes them too, unsent.
        self.tool("solvespace_answer_next", answers=["cancel"])
        r = self.tool("solvespace_sandbox_apply", name="sb1", force=True)
        self.assertIn("answer-next: not taken: cancel (not sent: this call sent SolveSpace "
                      "no request for them to go with)", said(r))
        self.assertNotIn("answer-next cancel", live.raw)

    def test_protocol_version_fallback(self):
        init = self.request("initialize", {"protocolVersion": "1999-01-01"})
        self.assertEqual(init["result"]["protocolVersion"], "2025-06-18")

    def test_no_solvespace_is_a_tool_error(self):
        result = self.tool("solvespace_state")
        self.assertTrue(result["isError"])
        self.assertIn("no SolveSpace", result["content"][0]["text"])


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "serve":
        sys.exit(fake_serve_main(sys.argv[2:]))
    unittest.main()
