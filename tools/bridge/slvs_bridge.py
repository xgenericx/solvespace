"""Client for the SolveSpace bridge.

The protocol is described in developer_docs/bridge-protocol.md. In short: each
SolveSpace that listens writes a discovery file `bridge-<pid>.json`; a tool
connects to 127.0.0.1:<port>, sends `hello <token>`, then sends one request
per line (`<id> <verb> [arg ...]`) and gets one line of JSON back per request.

On top of that this module keeps "sandboxes": a copy of what the user has open,
loaded in a headless `solvespace-cli serve`, where changes are tried first and
recorded, then replayed onto the user's SolveSpace as one undoable step.

Standard library only.
"""
from __future__ import annotations

import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Iterable, Sequence

DEFAULT_TIMEOUT = 60.0  # seconds; a solve can be slow
SANDBOX_START_WAIT = 30.0
IDLE_EXIT_MINUTES = 60

# Verbs that change a sketch, or what the next change acts on, and so are
# recorded in a sandbox's journal once they've succeeded there.
# batch-begin/batch-end, snapshot, save and quit are deliberately not here:
# apply makes its own batch, and the others don't change the sketch.
#
# `click` is recorded by the link it found (see journal_step): by its id, what
# it does, when the server names one, else by its label and n, so that a click
# sent by position replays as a click on the same link. `act` and `edit` (the
# actions, done by name) are recorded as sent. `answer-next` is
# recorded as sent (its file paths made absolute): it applies to the request
# after it, and replaying in order keeps the two adjacent.
#
# `context-menu` is recorded only when it chooses an item (see is_journaled):
# without `choose` it only looks. Not recorded: what only looks, the view
# verbs, `resize`, `settle`, `wait`, `count`, `tips`, `icons`, `hover`,
# `actions`.
JOURNALED_VERBS = frozenset({
    "select", "select-add", "unselect", "clear-selection", "command", "set",
    "move", "activate", "undo", "redo",
    "click", "type", "answer-next", "mouse", "key", "home",
    "scrub", "click-icon", "act", "edit",
})

# Verbs given a time in ms, which may be answered only once it's up: the read
# timeout for one is the connection's plus that time. (settle's is 5000 if not
# given; the server holds both to 600000 at most.)
_LONG_VERBS = {"wait": None, "settle": 5000}
MAX_WAIT_MS = 600000


def is_journaled(verb: str, args: Sequence[Any]) -> bool:
    """Whether a request that succeeded in a sandbox is recorded in its journal."""
    if verb == "context-menu":
        # context-menu <x> <y> <z> choose <label>
        return len(args) >= 5 and format_arg(args[3]) == "choose"
    return verb in JOURNALED_VERBS


class BridgeError(Exception):
    """An answer with ok:false, or a failure to talk to SolveSpace at all.

    `error` is why, as SolveSpace said it; `code`, when the failure was one of
    SolveSpace's messages, is that message's code, which doesn't change with
    the language (None otherwise, as from an older SolveSpace or a failure to
    talk to it at all). `messages` are what it would have shown, and `codes`
    their codes, one for each, None for one without.
    """

    def __init__(self, error: str, messages: Iterable[Any] | None = None, *,
                 code: str | None = None, codes: Iterable[Any] | None = None):
        self.error = str(error)
        self.messages = [message_text(m) for m in (messages or [])]
        self.codes = aligned_codes(codes, len(self.messages))
        self.code = code if isinstance(code, str) and code else None
        super().__init__(self.error)

    @property
    def coded_error(self) -> str:
        """The error, after its code if it has one: `<code>: <error>`."""
        return coded_text(self.code, self.error)

    @property
    def coded_messages(self) -> list[str]:
        """Each message, after its code if it has one: `<code>: <text>`."""
        return coded_lines(self.messages, self.codes)

    def __str__(self) -> str:
        if not self.messages:
            return self.coded_error
        return self.coded_error + "\n" + "\n".join("  " + m for m in self.coded_messages)


class SandboxError(BridgeError):
    """Something about a sandbox (missing, not running, refused to apply)."""


class ApplyError(SandboxError):
    """A step of a sandbox's journal failed when replayed on the live SolveSpace."""

    def __init__(self, error: str, messages: Iterable[Any] | None = None, *,
                 step: int = 0, request: Sequence[str] = (), applied: int = 0,
                 code: str | None = None, codes: Iterable[Any] | None = None):
        super().__init__(error, messages, code=code, codes=codes)
        self.step = step                # 1-based index into the journal
        self.request = list(request)    # [verb, args...] of the failing step
        self.applied = applied          # how many steps went through before it


def message_text(m: Any) -> str:
    return m if isinstance(m, str) else json.dumps(m)


def aligned_codes(codes: Iterable[Any] | None, n: int) -> list[str | None]:
    """`n` codes, one for each message: as given, None where there's none (a
    code that isn't a non-empty string, or one missing at the end)."""
    out = [c if isinstance(c, str) and c else None for c in (codes or [])][:n]
    return out + [None] * (n - len(out))


def coded_text(code: str | None, text: str) -> str:
    return "%s: %s" % (code, text) if code else text


def coded_lines(messages: Sequence[str], codes: Sequence[str | None]) -> list[str]:
    """Each message as `<code>: <text>`, or as itself if it has no code."""
    codes = aligned_codes(codes, len(messages))
    return [coded_text(c, m) for m, c in zip(messages, codes)]


# ---------------------------------------------------------------------------
# Request lines

_NEEDS_QUOTES = re.compile(r'[\s"\\]')


def format_arg(arg: Any) -> str:
    """The text of one argument, before quoting."""
    if isinstance(arg, float):
        # Fixed notation: SolveSpace's expression parser is sure to read it.
        text = format(arg, ".10f").rstrip("0").rstrip(".")
        return "0" if text in ("", "-0") else text
    return str(arg)


def quote_arg(arg: Any) -> str:
    """One argument as it goes on a request line.

    Quoted when it's empty or holds whitespace, a quote or a backslash; inside
    the quotes a quote is \\" and a backslash is \\\\.
    """
    text = format_arg(arg)
    if "\n" in text or "\r" in text:
        raise ValueError("a bridge argument can't hold a line break: %r" % text)
    if text == "" or _NEEDS_QUOTES.search(text):
        return '"' + text.replace("\\", "\\\\").replace('"', '\\"') + '"'
    return text


def absolute_paths(verb: str, args: Sequence[Any]) -> list[Any]:
    """The arguments, with the paths the server is to use made absolute.

    The server's working directory isn't the tool's, so a relative path is
    taken from the tool's here: the first argument of `screenshot` and
    `snapshot`, and each `file <path>` of `answer-next`.
    """
    out = list(args)
    if verb in ("screenshot", "snapshot") and out:
        out[0] = os.path.abspath(format_arg(out[0]))
    elif verb == "answer-next":
        i = 0
        while i < len(out):
            if format_arg(out[i]) == "file" and i + 1 < len(out):
                out[i + 1] = os.path.abspath(format_arg(out[i + 1]))
                i += 2
            else:
                i += 1
    return out


def format_request(req_id: int, verb: str, args: Sequence[Any] = ()) -> str:
    """The line (without its newline) for a request."""
    if not verb or _NEEDS_QUOTES.search(verb):
        raise ValueError("not a verb: %r" % verb)
    return " ".join([str(req_id), verb] + [quote_arg(a) for a in args])


# ---------------------------------------------------------------------------
# Discovery

def bridge_dir() -> Path:
    """Where SolveSpaces that listen describe themselves (SLVS_BRIDGE_DIR overrides)."""
    env = os.environ.get("SLVS_BRIDGE_DIR")
    if env:
        return Path(env)
    if os.name == "nt":
        base = os.environ.get("LOCALAPPDATA") or str(Path.home() / "AppData" / "Local")
        return Path(base) / "SolveSpace" / "bridge"
    xdg = os.environ.get("XDG_RUNTIME_DIR")
    if xdg:
        return Path(xdg) / "solvespace-bridge"
    return Path.home() / ".solvespace-bridge"


def pid_alive(pid: Any) -> bool:
    """Whether a process with this pid is running."""
    try:
        pid = int(pid)
    except (TypeError, ValueError):
        return False
    if pid <= 0:
        return False
    if os.name == "nt":
        if pid > 0xFFFFFFFF:
            return False
        import ctypes
        from ctypes import wintypes
        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        k32.OpenProcess.restype = wintypes.HANDLE
        k32.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
        k32.GetExitCodeProcess.argtypes = [wintypes.HANDLE, ctypes.POINTER(wintypes.DWORD)]
        k32.GetExitCodeProcess.restype = wintypes.BOOL
        k32.CloseHandle.argtypes = [wintypes.HANDLE]
        PROCESS_QUERY_LIMITED_INFORMATION = 0x1000
        STILL_ACTIVE = 259
        handle = k32.OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, False, pid)
        if not handle:
            # Access denied means it exists but belongs to someone else.
            return ctypes.get_last_error() == 5
        try:
            code = wintypes.DWORD()
            if not k32.GetExitCodeProcess(handle, ctypes.byref(code)):
                return True
            return code.value == STILL_ACTIVE
        finally:
            k32.CloseHandle(handle)
    try:
        os.kill(pid, 0)
    except PermissionError:
        return True
    except (OSError, OverflowError):
        return False
    return True


_DISCOVERY_RE = re.compile(r"^bridge-(\d+)\.json$")


def list_instances(clean: bool = True) -> list[dict]:
    """Every SolveSpace listening on the bridge, from the discovery files.

    Files naming a pid that's no longer running are skipped, and deleted if
    `clean`. Each dict is the file's contents plus "discovery": its path.
    """
    d = bridge_dir()
    found = []
    try:
        names = sorted(os.listdir(d))
    except OSError:
        return []
    for name in names:
        m = _DISCOVERY_RE.match(name)
        if not m:
            continue
        path = d / name
        try:
            info = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue  # being written, or unreadable; leave it alone
        if not isinstance(info, dict):
            continue
        pid = info.get("pid", int(m.group(1)))
        if not pid_alive(pid):
            if clean:
                try:
                    path.unlink()
                except OSError:
                    pass
            continue
        info["discovery"] = str(path)
        found.append(info)
    return found


def find_instance(pid: int) -> dict | None:
    for inst in list_instances():
        if int(inst.get("pid", -1)) == int(pid):
            return inst
    return None


def public_instance(inst: dict) -> dict:
    """An instance as it may be shown: without its token."""
    return {k: v for k, v in inst.items() if k != "token"}


# ---------------------------------------------------------------------------
# Connections

class Connection:
    """One connection to a SolveSpace: `call(verb, *args)` -> result."""

    def __init__(self, port: int, token: str, host: str = "127.0.0.1",
                 timeout: float = DEFAULT_TIMEOUT):
        self.timeout = timeout
        self.instance: dict = {}
        self.last_messages: list[str] = []
        self.last_codes: list[str | None] = []  # one for each of last_messages
        self._next_id = 1
        try:
            self._sock = socket.create_connection((host, int(port)), timeout=timeout)
        except OSError as e:
            raise BridgeError("can't connect to SolveSpace on port %s: %s" % (port, e)) from e
        self._rfile = self._sock.makefile("rb")
        try:
            # The first line is `hello <token>`, with no id; it's answered with id 0.
            self.hello = self._exchange("hello " + quote_arg(token), 0, "hello")
        except BaseException:
            self.close()
            raise

    def __enter__(self) -> "Connection":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def close(self) -> None:
        for f in (getattr(self, "_rfile", None), getattr(self, "_sock", None)):
            if f is not None:
                try:
                    f.close()
                except OSError:
                    pass
        self._rfile = self._sock = None

    def call(self, verb: str, *args: Any, timeout: float | None = None) -> Any:
        """Send one request; return its result, or raise BridgeError.

        `timeout` (seconds) is how long to wait for this answer: by default
        the connection's, and for `wait` and `settle` that plus the time
        they're given. Relative paths the server is to use are made absolute
        first (see absolute_paths). The answer's captured messages are left
        in `last_messages`, and their codes in `last_codes` (one for each,
        None for one without).
        """
        args = tuple(absolute_paths(verb, args))
        if timeout is None:
            timeout = self.timeout_for(verb, args)
        req_id = self._next_id
        self._next_id += 1
        return self._exchange(format_request(req_id, verb, args), req_id, verb, timeout)

    def timeout_for(self, verb: str, args: Sequence[Any]) -> float:
        """How long to wait for the answer to a request: longer for `wait` and `settle`."""
        if verb not in _LONG_VERBS:
            return self.timeout
        ms: Any = args[0] if args else _LONG_VERBS[verb]
        try:
            ms = min(max(float(ms), 0.0), MAX_WAIT_MS)
        except (TypeError, ValueError):
            return self.timeout  # the server will say what's wrong with it
        return self.timeout + ms / 1000.0

    def _exchange(self, line: str, req_id: int, verb: str,
                  timeout: float | None = None) -> Any:
        if self._sock is None:
            raise BridgeError("the connection to SolveSpace is closed")
        self.last_messages, self.last_codes = [], []
        timeout = self.timeout if timeout is None else timeout
        try:
            self._sock.settimeout(timeout)
            self._sock.sendall(line.encode("utf-8") + b"\n")
            while True:
                raw = self._rfile.readline()
                if not raw:
                    raise BridgeError("SolveSpace closed the connection (during %s)" % verb)
                try:
                    answer = json.loads(raw.decode("utf-8"))
                except ValueError:
                    raise BridgeError("SolveSpace sent something that isn't JSON: %r" % raw[:200])
                if isinstance(answer, dict) and answer.get("id") == req_id:
                    break
                # An answer to something else (an earlier request that timed
                # out, say): not ours, skip it.
        except socket.timeout:
            self.close()  # the stream is out of step now
            raise BridgeError("no answer from SolveSpace to %s within %g s" % (verb, timeout))
        except OSError as e:
            self.close()
            raise BridgeError("lost the connection to SolveSpace (during %s): %s" % (verb, e)) from e
        self.last_messages = [message_text(m) for m in (answer.get("messages") or [])]
        self.last_codes = aligned_codes(answer.get("codes"), len(self.last_messages))
        if answer.get("ok"):
            return answer.get("result")
        raise BridgeError(answer.get("error") or "%s failed" % verb, self.last_messages,
                          code=answer.get("code"), codes=self.last_codes)


class SandboxConnection(Connection):
    """A connection to a sandbox: changes that succeed are added to its journal."""

    sandbox_name: str = ""

    def call(self, verb: str, *args: Any, timeout: float | None = None) -> Any:
        args = tuple(absolute_paths(verb, args))  # and recorded so: absolute
        try:
            result = super().call(verb, *args, timeout=timeout)
        except BridgeError:
            if verb != "answer-next":
                _drop_trailing_answer(self.sandbox_name)
            raise
        if is_journaled(verb, args):
            _append_journal(self.sandbox_name, journal_step(verb, args, result))
        elif verb != "answer-next":
            _drop_trailing_answer(self.sandbox_name)
        return result


def journal_step(verb: str, args: Sequence[Any], result: Any) -> list[str]:
    """What's recorded for a request that succeeded in a sandbox.

    A click is recorded by the link it hit, whichever form was sent: by its
    id, `["click", <window>, "id:<id>"]`, when the answer's `clicked` has one,
    since that names what the link does and doesn't change with the language,
    the layout or the link's text; else (an older server) by its text and n,
    `["click", <window>, <text>, <n>]`. Either way a click by `@row:col`
    replays as a click on the same link even where the window's layout differs.
    """
    step = [verb] + [format_arg(a) for a in args]
    if verb == "click" and args and isinstance(result, dict):
        clicked = result.get("clicked")
        if isinstance(clicked, dict):
            link_id = clicked.get("id")
            if isinstance(link_id, str) and link_id:
                return ["click", format_arg(args[0]), "id:" + link_id]
            if clicked.get("text") is not None:
                return ["click", format_arg(args[0]), str(clicked["text"]),
                        str(clicked.get("n") or 1)]
    return step


def parse_target(target: str | None) -> tuple[str, Any]:
    """("live", None), ("pid", <n>) or ("sandbox", <name>)."""
    if target is None or target in ("", "live"):
        return "live", None
    if target.startswith("pid:"):
        try:
            return "pid", int(target[4:])
        except ValueError:
            raise BridgeError("not a pid: %r" % target)
    return "sandbox", target


def connect(target: str | None = None, pid: int | None = None,
            timeout: float = DEFAULT_TIMEOUT) -> Connection:
    """Connect to a SolveSpace.

    target None or "live": the one SolveSpace with a window that's listening
    (unless `pid` picks one); "pid:<n>": that one; anything else: the sandbox
    of that name, whose changes are journalled.
    """
    kind, value = parse_target(target)
    if kind == "pid":
        pid = value
    elif kind == "sandbox":
        if pid is not None:
            raise BridgeError("give a pid or a sandbox, not both")
        return _connect_sandbox(value, timeout)

    if pid is not None:
        inst = find_instance(pid)
        if inst is None:
            raise BridgeError("no SolveSpace with pid %s is listening on the bridge" % pid)
    else:
        live = [i for i in list_instances() if not i.get("headless")]
        if not live:
            raise BridgeError(
                "no SolveSpace is listening on the bridge (turn it on in "
                "Configuration -> bridge for other tools; looked in %s)" % bridge_dir())
        if len(live) > 1:
            listing = "; ".join("pid %s (%s)" % (i.get("pid"), i.get("file") or "untitled")
                                for i in live)
            raise BridgeError("%d SolveSpaces are listening on the bridge: %s. "
                              "Pick one by pid." % (len(live), listing))
        inst = live[0]
    conn = Connection(inst["port"], inst["token"], timeout=timeout)
    conn.instance = inst
    return conn


# ---------------------------------------------------------------------------
# Sandboxes

_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$")
_children: list[subprocess.Popen] = []  # keeps spawned Popen objects from being collected


def sandboxes_dir() -> Path:
    return bridge_dir() / "sandboxes"


def _sandbox_dir(name: str) -> Path:
    if not isinstance(name, str) or not _NAME_RE.match(name) or name in ("live",):
        raise SandboxError("not a usable sandbox name: %r (letters, digits, _ . -; "
                           "not 'live')" % (name,))
    return sandboxes_dir() / name


def load_sandbox(name: str) -> dict:
    path = _sandbox_dir(name) / "sandbox.json"
    try:
        rec = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        raise SandboxError("there's no sandbox named %r" % name) from None
    except (OSError, ValueError) as e:
        raise SandboxError("can't read %s: %s" % (path, e)) from e
    rec.setdefault("journal", [])
    return rec


def _save_sandbox(rec: dict) -> None:
    d = _sandbox_dir(rec["name"])
    d.mkdir(parents=True, exist_ok=True)
    tmp = d / "sandbox.json.tmp"
    with open(tmp, "w", encoding="utf-8", newline="") as f:
        json.dump(rec, f, indent=2)
        f.write("\n")
    os.replace(tmp, d / "sandbox.json")


def _append_journal(name: str, step: list[str]) -> None:
    rec = load_sandbox(name)
    rec["journal"].append(step)
    _save_sandbox(rec)


def _drop_trailing_answer(name: str) -> None:
    """An `answer-next` last in the journal was used up by a request that isn't
    recorded (one that failed, or only looked): drop it, or on replay it would
    answer the next recorded step's dialogs instead."""
    try:
        rec = load_sandbox(name)
    except SandboxError:
        return
    if rec["journal"] and rec["journal"][-1][:1] == ["answer-next"]:
        rec["journal"].pop()
        _save_sandbox(rec)


def _send_home(conn: Connection) -> str | None:
    """Send `home`; None if done, or a warning if the server is too old to know it.

    Any other failure is raised.
    """
    try:
        conn.call("home")
    except BridgeError as e:
        if "no verb" in e.error.lower():
            return ("this SolveSpace doesn't know `home` (an older one?), so it wasn't put "
                    "at its home screen first; recorded clicks on links may not find the "
                    "same links")
        raise
    return None


def _public_sandbox(rec: dict) -> dict:
    out = {k: v for k, v in rec.items() if k not in ("token", "journal")}
    out["steps"] = len(rec.get("journal") or [])
    out["running"] = pid_alive(rec.get("pid"))
    return out


def _connect_sandbox(name: str, timeout: float = DEFAULT_TIMEOUT,
                     journal: bool = True) -> Connection:
    rec = load_sandbox(name)
    if not pid_alive(rec.get("pid")):
        raise SandboxError(
            "sandbox %r isn't running any more (it stops after %d idle minutes); "
            "`sandbox reset %s` copies what's open again" % (name, IDLE_EXIT_MINUTES, name))
    cls = SandboxConnection if journal else Connection
    conn = cls(rec["port"], rec["token"], timeout=timeout)
    conn.sandbox_name = name
    conn.instance = {"pid": rec.get("pid"), "port": rec.get("port"), "headless": True,
                     "file": rec.get("file"), "sandbox": name}
    return conn


def _live_connection(live: Any, timeout: float) -> tuple[Connection, bool]:
    """(connection, whether we opened it) for a Connection or a target."""
    if isinstance(live, Connection):
        return live, False
    if isinstance(live, int):
        return connect(pid=live, timeout=timeout), True
    if parse_target(live)[0] == "sandbox":
        raise SandboxError("%r is a sandbox, not a SolveSpace the user has open" % live)
    return connect(live, timeout=timeout), True


def _spawn_detached(argv: list[str], log_path: Path) -> subprocess.Popen:
    """Start a process that outlives this one and any job object it's in."""
    log = open(log_path, "ab")
    try:
        kw: dict[str, Any] = dict(stdin=subprocess.DEVNULL, stdout=log,
                                  stderr=subprocess.STDOUT, close_fds=True,
                                  cwd=str(log_path.parent))
        if os.name == "nt":
            DETACHED_PROCESS = 0x00000008
            CREATE_NEW_PROCESS_GROUP = 0x00000200
            CREATE_BREAKAWAY_FROM_JOB = 0x01000000
            flags = DETACHED_PROCESS | CREATE_NEW_PROCESS_GROUP
            try:
                proc = subprocess.Popen(argv, creationflags=flags | CREATE_BREAKAWAY_FROM_JOB, **kw)
            except FileNotFoundError:
                raise
            except OSError:
                # The job we're in forbids breakaway; once more, without it.
                proc = subprocess.Popen(argv, creationflags=flags, **kw)
        else:
            proc = subprocess.Popen(argv, start_new_session=True, **kw)
    finally:
        log.close()
    _children.append(proc)
    return proc


def _log_tail(path: Path, lines: int = 15) -> str:
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""
    tail = text.splitlines()[-lines:]
    return ("\n" + "\n".join(tail)) if tail else ""


def _wait_for_discovery(proc: subprocess.Popen, wait: float, log_path: Path) -> dict:
    path = bridge_dir() / ("bridge-%d.json" % proc.pid)
    deadline = time.monotonic() + wait
    while True:
        if path.exists():
            try:
                info = json.loads(path.read_text(encoding="utf-8"))
                if isinstance(info, dict) and info.get("port") and info.get("token"):
                    return info
            except (OSError, ValueError):
                pass  # half-written; look again
        code = proc.poll()
        if code is not None:
            raise SandboxError("solvespace-cli serve stopped (exit code %s) before it was "
                               "listening; its log is %s%s" % (code, log_path, _log_tail(log_path)))
        if time.monotonic() > deadline:
            proc.kill()
            raise SandboxError("solvespace-cli serve wasn't listening after %g s, so it was "
                               "stopped; its log is %s%s" % (wait, log_path, _log_tail(log_path)))
        time.sleep(0.2)


def _start_serve(argv: list[str], wait: float, log_path: Path,
                 unknown_option: str | None = None) -> tuple[Any, Any]:
    """(process, discovery info) of a serve started and listening.

    If it stops at once saying `unknown_option` is unrecognized (an older
    solvespace-cli), (None, None), so the caller can start it without.
    """
    try:
        start = log_path.stat().st_size
    except OSError:
        start = 0
    try:
        proc = _spawn_detached(argv, log_path)
    except OSError as e:
        raise SandboxError("can't start %s: %s" % (argv[0], e)) from e
    try:
        return proc, _wait_for_discovery(proc, wait, log_path)
    except SandboxError:
        if unknown_option and proc.poll() is not None:
            try:
                with open(log_path, "rb") as f:
                    f.seek(start)
                    said = f.read().decode("utf-8", "replace").lower()
            except OSError:
                said = ""
            if unknown_option in said and ("unrecognized" in said or "unknown" in said):
                return None, None
        raise


def _num(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _view_size(view: dict | None) -> str | None:
    """`<w>x<h>` of the live window, for `serve --size`, or None."""
    if not view:
        return None
    w, h = view.get("width"), view.get("height")
    if not (_num(w) and _num(h)) or round(w) < 1 or round(h) < 1:
        return None
    return "%dx%d" % (round(w), round(h))


def _view_set_args(view: dict | None) -> list[str]:
    """The arguments of `view set` that give another SolveSpace this view."""
    out: list[str] = []
    for key in ("projRight", "projUp", "offset"):
        v = (view or {}).get(key)
        if isinstance(v, list) and len(v) == 3 and all(_num(x) for x in v):
            out += [key] + [format_arg(float(x)) for x in v]
    scale = (view or {}).get("scale")
    if _num(scale) and scale > 0:
        out += ["scale", format_arg(float(scale))]
    perspective = (view or {}).get("perspective")
    if isinstance(perspective, bool):
        out += ["perspective", "on" if perspective else "off"]
    return out


def _remove_dir(path: Path) -> bool:
    """Delete a sandbox's directory, waiting a little for files still held open."""
    for attempt in range(15):
        try:
            shutil.rmtree(path)
            return True
        except FileNotFoundError:
            return True
        except OSError:
            time.sleep(0.2)
    return not path.exists()


def sandbox_new(name: str, live: Any = None, *, serve_prefix: Sequence[str] | None = None,
                wait: float = SANDBOX_START_WAIT, timeout: float = DEFAULT_TIMEOUT) -> dict:
    """Copy what the user has open into a new sandbox, and start a headless serve on it.

    `live` is a Connection, a target ("live", "pid:<n>") or None. `serve_prefix`
    replaces [<live's solvespace-cli>] at the front of the serve command (tests
    use it to run a fake).
    """
    d = _sandbox_dir(name)
    if (d / "sandbox.json").exists():
        old = load_sandbox(name)
        if pid_alive(old.get("pid")):
            raise SandboxError("sandbox %r already exists (pid %s); close or reset it first"
                               % (name, old.get("pid")))
        _remove_dir(d)  # left by one that's stopped
    warnings: list[str] = []
    conn, ours = _live_connection(live, timeout)
    try:
        hello = conn.hello if isinstance(conn.hello, dict) else {}
        live_file = hello.get("file") or ""
        live_pid = conn.instance.get("pid") or hello.get("pid")
        # The window's size and the view, so the sandbox is made with the
        # same: what the mouse's points pick depends on them.
        view = None
        try:
            v = conn.call("view")
            view = v if isinstance(v, dict) else None
        except BridgeError as e:
            if "no verb" in e.error.lower():
                warnings.append("the SolveSpace the user has open doesn't know `view` (an "
                                "older one?), so the sandbox has the default window size "
                                "and view; the mouse's points may pick differently in it")
            else:
                warnings.append("couldn't read the live view (%s), so the sandbox has the "
                                "default window size and view" % e.error)
        d.mkdir(parents=True, exist_ok=True)
        if os.name != "nt":
            os.chmod(sandboxes_dir(), 0o700)
        copy = (d / (Path(live_file.replace("\\", "/")).name if live_file else "untitled.slvs"))
        copy = copy.absolute()
        snap = conn.call("snapshot", str(copy))
        base_hash = snap.get("hash") if isinstance(snap, dict) else None
        if not base_hash:
            raise SandboxError("snapshot didn't give a hash: %r" % (snap,))
        if serve_prefix:
            prefix = list(serve_prefix)
        else:
            cli = conn.instance.get("cli")
            if not cli:
                raise SandboxError("the SolveSpace the user has open didn't say where its "
                                   "solvespace-cli is (no \"cli\" in its discovery file)")
            prefix = [cli]
    finally:
        if ours:
            conn.close()

    argv = prefix + ["serve", str(copy), "--port", "0", "--idle-exit", str(IDLE_EXIT_MINUTES)]
    size = _view_size(view)
    log_path = d / "serve.log"
    proc, info = None, None
    if size:
        proc, info = _start_serve(argv + ["--size", size], wait, log_path,
                                  unknown_option="--size")
        if proc is None:
            size = None
            warnings.append("this solvespace-cli doesn't know `serve --size` (an older "
                            "one?), so the sandbox's window is the default size, not the "
                            "live one's; the mouse's points may pick differently in it")
    if proc is None:
        proc, info = _start_serve(argv, wait, log_path)

    rec = {"name": name, "pid": proc.pid, "port": info["port"], "token": info["token"],
           "base_hash": base_hash, "live_pid": live_pid, "file": str(copy),
           "size": size, "journal": []}
    _save_sandbox(rec)

    # With the live view, so the mouse's points land on the same things (not
    # journaled; the view isn't). Then started as `home` has it, as apply
    # starts the live one, so that a click recorded by a link's text and n
    # finds the same link in both (not journaled either). Then check that the
    # copy, loaded, is what was copied: if it isn't, apply will refuse (or
    # replay onto something different), so say so now.
    out = _public_sandbox(rec)
    try:
        with _connect_sandbox(name, timeout, journal=False) as s:
            view_args = _view_set_args(view)
            if view_args:
                try:
                    s.call("view", "set", *view_args)
                except BridgeError as e:
                    warnings.append("couldn't give the sandbox the live view (%s); the "
                                    "mouse's points may pick differently in it" % e.error)
            try:
                w = _send_home(s)
            except BridgeError as e:
                w = "couldn't send the sandbox home: %s" % e.error
            if w:
                warnings.append(w)
            out["matches_live"] = s.call("fingerprint").get("hash") == base_hash
    except (BridgeError, AttributeError) as e:
        out["matches_live"] = None
        out["note"] = "couldn't fingerprint the sandbox: %s" % e
    if warnings:
        out["warnings"] = warnings
    return out


def sandbox_apply(name: str, force: bool = False, live: Any = None,
                  timeout: float = DEFAULT_TIMEOUT) -> dict:
    """Replay a sandbox's journal onto the user's SolveSpace, as one undoable step.

    Refused if the user's sketch has changed since it was copied, unless
    `force`. Raises ApplyError at the first step that fails there.
    """
    rec = load_sandbox(name)
    journal = rec.get("journal") or []
    if live is None:
        lp = rec.get("live_pid")
        live = "pid:%s" % lp if lp and find_instance(lp) else "live"
    conn, ours = _live_connection(live, timeout)
    messages: list[str] = []
    codes: list[str | None] = []  # one for each of messages
    warnings: list[str] = []

    def heard() -> None:
        messages.extend(conn.last_messages)
        codes.extend(aligned_codes(conn.last_codes, len(conn.last_messages)))

    try:
        live_pid = conn.instance.get("pid") or (conn.hello or {}).get("pid")
        live_hash = conn.call("fingerprint")["hash"]
        changed = live_hash != rec.get("base_hash")
        if changed and not force:
            raise SandboxError(
                "the sketch open in SolveSpace (pid %s) has changed since sandbox %r was "
                "copied from it, so what was recorded in the sandbox may not mean the same "
                "there; nothing was applied. Apply with force to do it anyway, or reset the "
                "sandbox to copy what's open now." % (live_pid, name))
        failure = None
        applied = 0
        folded = None
        end_messages: list[str] = []
        if journal:
            # As the sandbox was when it was made: nothing selected, nothing
            # pending, the windows at their first screens. That's selection and
            # screens only, which aren't undoable, so it's outside the batch.
            try:
                w = _send_home(conn)
            except BridgeError as e:
                raise SandboxError("couldn't put the live SolveSpace at its home screen "
                                   "before applying (%s); nothing was applied" % e.error,
                                   e.messages, code=e.code, codes=e.codes) from e
            heard()
            if w:
                warnings.append(w)
            conn.call("batch-begin")
            heard()
            try:
                for i, step in enumerate(journal, 1):
                    try:
                        conn.call(step[0], *step[1:])
                    except BridgeError as e:
                        failure = (i, step, e)
                        break
                    heard()
                    applied += 1
            finally:
                # Answered {"folded": <steps>}, or "done" by an older server;
                # its messages say if the undo history couldn't hold it all,
                # and so it can't all be undone in one step: a warning.
                try:
                    end = conn.call("batch-end")
                    if isinstance(end, dict) and _num(end.get("folded")):
                        folded = int(end["folded"])
                    end_messages = ["batch-end: " + m for m in
                                    coded_lines(conn.last_messages, conn.last_codes)]
                except BridgeError as e:
                    end_messages = ["batch-end failed: %s" % e]
        warnings += end_messages
        if failure:
            i, step, e = failure
            done = ("nothing was changed" if applied == 0 else
                    "the %d step(s) before it were applied, as one step Undo takes back"
                    % applied)
            raise ApplyError("step %d of %d (%s) failed on the live SolveSpace: %s; %s. "
                             "The journal is kept."
                             % (i, len(journal), " ".join(quote_arg(a) for a in step),
                                e.error, done),
                             warnings + messages + e.messages, step=i, request=step,
                             applied=applied, code=e.code,
                             codes=[None] * len(warnings) + codes + e.codes)
        new_hash = conn.call("fingerprint")["hash"]
    finally:
        if ours:
            conn.close()

    sandbox_hash = None
    note = None
    try:
        with _connect_sandbox(name, timeout, journal=False) as s:
            sandbox_hash = s.call("fingerprint")["hash"]
    except BridgeError as e:
        note = "couldn't fingerprint the sandbox: %s" % e

    rec = load_sandbox(name)
    rec["journal"] = rec["journal"][len(journal):]  # anything recorded meanwhile stays
    rec["base_hash"] = new_hash
    rec["live_pid"] = live_pid
    _save_sandbox(rec)

    out = {"sandbox": name, "applied": len(journal), "live_pid": live_pid,
           "forced": bool(changed and force), "live_hash": new_hash,
           "sandbox_hash": sandbox_hash,
           "match": sandbox_hash is not None and sandbox_hash == new_hash,
           "messages": messages, "codes": codes}
    if folded is not None:
        out["folded"] = folded
    if warnings:
        out["warnings"] = warnings
    if note:
        out["note"] = note
    elif not out["match"]:
        out["note"] = ("the live sketch and the sandbox now differ" +
                       (" (expected: the live sketch had changed and apply was forced)"
                        if out["forced"] else "; the replay wasn't faithful") +
                       "; reset the sandbox before working in it again")
    return out


def sandbox_list() -> list[dict]:
    d = sandboxes_dir()
    out = []
    try:
        names = sorted(os.listdir(d))
    except OSError:
        return []
    for n in names:
        try:
            out.append(_public_sandbox(load_sandbox(n)))
        except SandboxError:
            continue
    return out


def sandbox_journal(name: str) -> dict:
    rec = load_sandbox(name)
    return {"name": name, "base_hash": rec.get("base_hash"), "live_pid": rec.get("live_pid"),
            "journal": rec["journal"]}


def sandbox_close(name: str) -> dict:
    """Stop a sandbox's serve (if it's still running) and delete its directory."""
    d = _sandbox_dir(name)
    rec = load_sandbox(name)
    pid = rec.get("pid")
    was_running = pid_alive(pid)
    if was_running:
        try:
            with Connection(rec["port"], rec["token"], timeout=10) as c:
                c.call("quit")
        except BridgeError:
            pass  # already going, or not ours to talk to
        if pid != os.getpid():
            deadline = time.monotonic() + 5.0
            while pid_alive(pid) and time.monotonic() < deadline:
                time.sleep(0.2)
            # Still there: kill it, but only if its discovery file proves the
            # pid is still our serve and not a new process that reused it.
            disc = bridge_dir() / ("bridge-%s.json" % pid)
            if pid_alive(pid) and disc.exists():
                try:
                    info = json.loads(disc.read_text(encoding="utf-8"))
                    if info.get("token") == rec.get("token"):
                        os.kill(int(pid), signal.SIGTERM)
                except (OSError, ValueError):
                    pass
    # If this process started it, collect its exit status.
    for p in [p for p in _children if p.pid == pid]:
        if p.poll() is not None:
            _children.remove(p)
    removed = _remove_dir(d)
    out = {"closed": name, "was_running": was_running, "removed": removed}
    if not removed:
        out["note"] = "couldn't delete %s" % d
    return out


def sandbox_reset(name: str, live: Any = None, **kw: Any) -> dict:
    """Close the sandbox (if there is one) and copy what's open again."""
    try:
        rec = load_sandbox(name)
    except SandboxError:
        rec = None
    if rec is not None:
        if live is None and rec.get("live_pid") and find_instance(rec["live_pid"]):
            live = "pid:%s" % rec["live_pid"]
        sandbox_close(name)
    return sandbox_new(name, live, **kw)
