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

import contextlib
import decimal
import json
import math
import os
import re
import secrets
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
# recorded as sent (its file paths made absolute), with `overwrite` after just
# the files a dialog of the next request took (see journal_step): it applies to the next
# request on the same connection only, and apply replays the whole journal
# over one connection, so the two stay together as long as they're adjacent in
# the journal (SandboxConnection keeps them so).
#
# `context-menu` is recorded whether it chooses an item or not: the right
# button's press itself does what it does, choice or none, selecting what's
# under the mouse and, while a line is being drawn, ending it (which may add a
# constraint). `undo` and `redo` are recorded too: apply replays them inside
# its batch, where the server takes them as long as `undo` doesn't go back past
# where the batch began. Not recorded: what only looks, the view verbs,
# `resize`, `settle`, `wait`, `count`, `tips`, `icons`, `hover`, `actions`,
# `operations`.
JOURNALED_VERBS = frozenset({
    "select", "select-add", "unselect", "clear-selection", "command", "set",
    "move", "activate", "undo", "redo",
    "click", "type", "answer-next", "mouse", "key", "home",
    "context-menu", "scrub", "click-icon", "act", "edit",
})

# Verbs given a time in ms, which may be answered only once it's up: the read
# timeout for one is the connection's plus that time. (settle's is 5000 if not
# given; the server holds both to 600000 at most.)
_LONG_VERBS = {"wait": None, "settle": 5000}
MAX_WAIT_MS = 600000

# A request's id, as the server takes it: digits, no sign, no 0 before them
# (but 0 itself), at most 18 of them. A Connection numbers its requests from 1.
MAX_REQUEST_ID = 10 ** 18 - 1
_REQUEST_ID_RE = re.compile(r"^(0|[1-9][0-9]{0,17})$")

# The words answer-next takes for a message box; a file dialog's is
# `file <path>`, given to answer_params as "file:<path>".
ANSWER_WORDS = ("yes", "no", "ok", "cancel")
# The code beside "answer-next: not taken: <answer>" in an answer's messages.
NOT_TAKEN_CODE = "answer-next-not-taken"


def is_journaled(verb: str, args: Sequence[Any] = ()) -> bool:
    """Whether a request that succeeded in a sandbox is recorded in its journal."""
    return verb in JOURNALED_VERBS


# How many steps SolveSpace's undo history holds (MAX_UNDO); one full lets go
# of its oldest as each is remembered, its depth staying at this.
UNDO_HISTORY = 100

# `state`'s "pending" while a line or curve is being drawn, its last point
# following the mouse: GraphicsWindow::Pending's DRAGGING_NEW_POINT (3),
# _LINE_POINT (4), _CUBIC_POINT (5), _ARC_POINT (6) and _RADIUS (10), in
# src/ui.h. Esc takes it away, undoing the step it was begun with. Apply
# refuses a sandbox left so, any of them: replayed, its journal would leave
# the live one drawing as the batch ends. (What the server's batch-end refuses,
# "a line or curve is being drawn", is its own to say: not taken from here.)
DRAWING_PENDING = frozenset({3, 4, 5, 6, 10})


def is_drawing(st: Any) -> bool:
    """Whether a `state` says a line or curve is being drawn: by its "drawing",
    where the server gives one, else by "pending"."""
    if not isinstance(st, dict):
        return False
    if isinstance(st.get("drawing"), bool):
        return st["drawing"]
    p = st.get("pending")
    return _num(p) and int(p) in DRAWING_PENDING


# How long apply goes on asking, while the user is busy with the live
# SolveSpace (dragging something; or, for batch-end, as the server says it, "a
# line or curve is being drawn"), before it gives up: batch-begin, the `home`
# before the replay, each step and batch-end are each asked so. Asked again
# after BUSY_FIRST s, then twice as long each time,
# BUSY_MOST s at most. The connection is kept open meanwhile, its batch with it.
BUSY_RETRY = 30.0
BUSY_FIRST = 0.1
BUSY_MOST = 1.0

# A sweep (`act sweep`, the design sweep) is walked by a timer, so in a
# sandbox, headless, only as it's told to `settle`; one that ran to its end
# so is recorded as a `settle` step, and apply, replaying that, waits as long
# as SWEEP_WAIT s for the live one's to end (`state`'s "sweeping"), asking
# again after SWEEP_FIRST s, then twice as long each time, BUSY_MOST s at
# most, since the live one walks it meanwhile by itself: so that what came
# after it in the sandbox, as `apply-sweep` or `clear-sweep`, comes after it
# there too, and isn't refused as the sweep is still running.
SWEEP_WAIT = 600.0
SWEEP_FIRST = 0.05


def is_settle_step(step: Sequence[str]) -> bool:
    """Whether a journal's step is a `settle` that ran a sweep to its end."""
    return list(step[:1]) == ["settle"]


def user_busy(error: str, drawing_too: bool = False) -> bool:
    """Whether a refusal is because the user is dragging something ("the user
    is dragging something..."), or, with `drawing_too`, drawing a line or curve
    ("a line or curve is being drawn..."): what's refused for that is done once
    they've let go, or finished."""
    e = error.lower()
    return "the user is dragging" in e or (drawing_too and "being drawn" in e)


def _key_parts(key: str) -> tuple[bool, bool, str]:
    """(ctrl, shift, key) of a `key` verb's argument, read as the server reads
    it: `ctrl+` and `shift+` before it, in any order; a single character in
    lower case."""
    ctrl = shift = False
    while True:
        if key.startswith("ctrl+") and len(key) > 5:
            ctrl, key = True, key[5:]
        elif key.startswith("shift+") and len(key) > 6:
            shift, key = True, key[6:]
        else:
            break
    return ctrl, shift, key.lower() if len(key) == 1 else key


def menu_command_of(verb: str, args: Sequence[Any]) -> str | None:
    """The menu command a request does, by its name as `command` takes it, if
    it's `command <name>`, or `key` with that command's key: Undo (ctrl+z),
    Redo (ctrl+y), New (ctrl+n) and Open (ctrl+o); else None."""
    if verb == "command" and len(args) == 1:
        return format_arg(args[0])
    if verb == "key" and len(args) == 1:
        ctrl, shift, key = _key_parts(format_arg(args[0]))
        if ctrl and not shift:
            return {"z": "undo", "y": "redo", "n": "new", "o": "open", "s": "save"}.get(key)
        if ctrl and shift and key == "s":
            return "save-as"
    return None


def undo_kind(verb: str, args: Sequence[Any]) -> str | None:
    """"undo" or "redo" for a request that's Edit -> Undo or Redo, by verb,
    menu command or key; else None."""
    if verb in ("undo", "redo") and not args:
        return verb
    cmd = menu_command_of(verb, args)
    return cmd if cmd in ("undo", "redo") else None


# What a sandbox refuses, client-side, before it's sent: what couldn't be
# applied to the SolveSpace the user has open.
_PUTS_AWAY = ("new", "open", "open-recent")
_SAVES = ("save", "save-as")


def sandbox_refusal(verb: str, args: Sequence[Any]) -> str | None:
    """Why a request isn't sent to a sandbox, or None if it is."""
    if verb in ("batch-begin", "batch-end"):
        return ("%s refused: a sandbox is applied as one batch; don't batch in it" % verb)
    cmd = menu_command_of(verb, args)
    if cmd in _PUTS_AWAY:
        return ("%s refused in a sandbox: %s would put away the copy, and, applied, the "
                "sketch the user has open, after which what's recorded wouldn't mean the "
                "same; do it on the live SolveSpace instead"
                % (" ".join([verb] + [format_arg(a) for a in args]), cmd))
    # Saved in a sandbox, it's the copy that's saved; applied, it would be
    # the user's sketch, or it saved as, somewhere else, which isn't what the
    # sandbox did. Saving is done on the live one, after the apply.
    if cmd in _SAVES:
        return ("%s refused in a sandbox: apply first, then save the SolveSpace the user "
                "has open" % " ".join([verb] + [format_arg(a) for a in args]))
    return None


def same_file(a: str, b: str) -> bool:
    """Whether two paths name the same file: by os.path.samefile where both
    are there, else by their absolute paths, in the case the system keeps."""
    try:
        if os.path.exists(a) and os.path.exists(b):
            return os.path.samefile(a, b)
    except (OSError, ValueError):
        pass
    try:
        return (os.path.normcase(os.path.abspath(a)) == os.path.normcase(os.path.abspath(b)))
    except (TypeError, ValueError):
        return False


def written_paths(verb: str, args: Sequence[Any]) -> list[str]:
    """The paths a request may have the server write (its arguments made
    absolute first, by absolute_paths): `snapshot`'s and `screenshot`'s; an
    `act`'s that are paths (an export's); each `file <path>` of `answer-next`
    (a dialog it's for may be a save's)."""
    if verb in ("snapshot", "screenshot"):
        return [format_arg(args[0])] if args else []
    if verb == "act" and args:
        at = _ACT_PATH_ARGS.get(format_arg(args[0]))
        return [format_arg(args[i]) for i in range(1, len(args))
                if format_arg(args[i]) and (i == at or looks_like_path(format_arg(args[i])))]
    if verb == "answer-next":
        return _answer_files(["answer-next"] + [format_arg(a) for a in args])
    return []


def live_file_refusal(verb: str, args: Sequence[Any], live_file: str | None) -> str | None:
    """Why a request isn't sent to a sandbox copied from `live_file`: it
    names that file, the user's own, as one to write (see written_paths)."""
    if not live_file:
        return None
    for p in written_paths(verb, args):
        if same_file(p, live_file):
            return ("%s refused in a sandbox: %s is the file of the sketch the user has open, "
                    "which a sandbox never writes; not sent" % (verb, p))
    return None


def is_request_id(text: Any) -> bool:
    """Whether this is an id the server takes, as it's written on the line."""
    return isinstance(text, str) and bool(_REQUEST_ID_RE.match(text))


def answer_params(answers: Iterable[Any]) -> list[str]:
    """The arguments of `answer-next` for answers given as words: "yes", "no",
    "ok", "cancel", or "file:<path>" (the path made absolute, from here, since
    the server's working directory isn't ours). ValueError for anything else,
    or for none."""
    if isinstance(answers, str):
        answers = [answers]
    params: list[str] = []
    for a in answers:
        if isinstance(a, str) and a in ANSWER_WORDS:
            params.append(a)
        elif isinstance(a, str) and a.startswith("file:") and a[5:]:
            params += ["file", os.path.abspath(a[5:])]
        else:
            raise ValueError("each answer is yes, no, ok, cancel or file:<path>, not %r" % (a,))
    if not params:
        raise ValueError("no answers given (yes, no, ok, cancel or file:<path>)")
    return params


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


class ConnectionLost(BridgeError):
    """A request was sent, but no answer came: it timed out, or the connection
    was lost or went out of step. Whether the request was done is unknown."""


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
    """The text of one argument, before quoting.

    A float is in fixed notation, to 10 places, when that's the value to
    within 1e-12 of it; otherwise (very small or finely divided values) as
    '%.17g', which keeps every bit but may have an exponent, as `1e-20`. The
    server reads the mouse's and the view's numbers with sscanf %lf / strtod,
    which take that; for what goes to SolveSpace's expression parser (a
    dimension's value, an action's), which takes no signed exponent, use
    expression_number.
    """
    if isinstance(arg, float):
        if not math.isfinite(arg):
            return "%.17g" % arg
        text = format(arg, ".10f").rstrip("0").rstrip(".")
        if text in ("", "-0"):
            text = "0"
        if abs(float(text) - arg) <= 1e-12 * abs(arg):
            return text
        return "%.17g" % arg
    return str(arg)


def expression_number(value: float) -> str:
    """A number as SolveSpace's expression parser reads it: in fixed notation
    always (it takes no exponent with a sign), with all the digits of the
    float's shortest exact form, so that nothing is lost."""
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("not a finite number: %r" % value)
    text = format(decimal.Decimal(repr(value)), "f")
    if "." in text:
        text = text.rstrip("0").rstrip(".")
    return "0" if text in ("", "-0") else text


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


# The actions whose argument at this index (counting the action's name as 0)
# is a file they write.
_ACT_PATH_ARGS = {"export-trajectory": 2, "export-trajectory-as": 3, "export-analysis": 2}
# What an `act` argument that's a file's path ends with.
PATH_EXTENSIONS = (".csv", ".svg", ".step", ".stp", ".dxf", ".stl", ".png", ".slvs", ".txt",
                   ".json", ".ngc", ".gcode", ".ino", ".script", ".urp", ".html", ".htm")
_BARE_FILE_RE = re.compile(r"^[^\s/\\:]+$")


def looks_like_path(text: str) -> bool:
    """Whether an `act` argument is taken for a file's path: it ends with one
    of PATH_EXTENSIONS (in any case), and it holds a path separator (/ or \\),
    or it's a bare file name (no spaces, separators or ':'). So a name given to
    an action that looks so, as `notes.txt`, is taken for a path too."""
    if not text.lower().endswith(PATH_EXTENSIONS):
        return False
    return "/" in text or "\\" in text or bool(_BARE_FILE_RE.match(text))


def absolute_paths(verb: str, args: Sequence[Any]) -> list[Any]:
    """The arguments, with the paths the server is to use made absolute.

    The server's working directory isn't the tool's, so a relative path is
    taken from the tool's here: the first argument of `screenshot` and
    `snapshot`, each `file <path>` of `answer-next`, and of `act`, the path
    of `export-trajectory g:<n> <path>`, `export-trajectory-as g:<n>
    <format> <path>` and `export-analysis g:<n> <path>`, and any other
    argument that looks like a file's path (see looks_like_path).
    """
    out = list(args)
    if verb in ("screenshot", "snapshot") and out:
        out[0] = os.path.abspath(format_arg(out[0]))
    elif verb == "act" and out:
        at = _ACT_PATH_ARGS.get(format_arg(out[0]))
        for i in range(1, len(out)):
            text = format_arg(out[i])
            if text and (i == at or looks_like_path(text)):
                out[i] = os.path.abspath(text)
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
    """The line (without its newline) for a request. The id is an int from 0
    to MAX_REQUEST_ID, written as the server takes it: digits only, no sign,
    no 0 before them."""
    if isinstance(req_id, bool) or not isinstance(req_id, int) or \
            not 0 <= req_id <= MAX_REQUEST_ID:
        raise ValueError("not a request id (an int from 0 to %d): %r" % (MAX_REQUEST_ID, req_id))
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


def _as_pid(pid: Any) -> int | None:
    try:
        pid = int(pid)
    except (TypeError, ValueError):
        return None
    if pid <= 0 or (os.name == "nt" and pid > 0xFFFFFFFF):
        return None
    return pid


_PROCESS_TERMINATE = 0x0001
_PROCESS_QUERY_LIMITED_INFORMATION = 0x1000
_k32 = None


def _kernel32() -> Any:
    global _k32
    if _k32 is None:
        import ctypes
        from ctypes import wintypes
        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        k32.OpenProcess.restype = wintypes.HANDLE
        k32.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
        k32.GetExitCodeProcess.argtypes = [wintypes.HANDLE, ctypes.POINTER(wintypes.DWORD)]
        k32.GetExitCodeProcess.restype = wintypes.BOOL
        k32.GetProcessTimes.argtypes = [wintypes.HANDLE] + [ctypes.POINTER(wintypes.FILETIME)] * 4
        k32.GetProcessTimes.restype = wintypes.BOOL
        k32.TerminateProcess.argtypes = [wintypes.HANDLE, wintypes.UINT]
        k32.TerminateProcess.restype = wintypes.BOOL
        k32.CloseHandle.argtypes = [wintypes.HANDLE]
        _k32 = k32
    return _k32


def _handle_start_time(k32: Any, handle: Any) -> float | None:
    """When the process of a Windows handle was created, in seconds since 1970."""
    import ctypes
    from ctypes import wintypes
    times = [wintypes.FILETIME() for _ in range(4)]
    if not k32.GetProcessTimes(handle, *(ctypes.byref(t) for t in times)):
        return None
    ft = (times[0].dwHighDateTime << 32) | times[0].dwLowDateTime
    if not ft:
        return None
    return ft / 1e7 - 11644473600.0  # from 100 ns since 1601


def process_start_time(pid: Any) -> float | None:
    """When the process with this pid was started, in seconds since 1970, or
    None if that can't be told (no such process, someone else's, or a system
    that doesn't say). Two processes that have had the same pid, one after the
    other, have different start times: so a pid and its start time name one
    process, as a pid alone doesn't."""
    pid = _as_pid(pid)
    if pid is None:
        return None
    if os.name == "nt":
        k32 = _kernel32()
        handle = k32.OpenProcess(_PROCESS_QUERY_LIMITED_INFORMATION, False, pid)
        if not handle:
            return None
        try:
            return _handle_start_time(k32, handle)
        finally:
            k32.CloseHandle(handle)
    try:
        with open("/proc/%d/stat" % pid, "rb") as f:
            stat = f.read().decode("ascii", "replace")
        with open("/proc/stat", "rb") as f:
            btime = next(int(line.split()[1]) for line in f.read().decode().splitlines()
                         if line.startswith("btime "))
        # The fields after the name, which is in parentheses and may hold
        # anything: the 22nd field of all, its start, in clock ticks since boot.
        ticks = int(stat[stat.rindex(")") + 2:].split()[19])
        return btime + ticks / os.sysconf("SC_CLK_TCK")
    except (OSError, ValueError, IndexError, StopIteration):
        return None


def same_start(a: Any, b: Any) -> bool:
    """Whether two start times, as process_start_time gives them, are the same one."""
    return _num(a) and _num(b) and abs(float(a) - float(b)) < 1e-3


def process_is(pid: Any, started: Any) -> bool:
    """Whether the process `pid` is running, and is the one that was started
    at `started` (as process_start_time said then), not a later one that has
    been given the same pid."""
    return pid_alive(pid) and same_start(process_start_time(pid), started)


def _terminate(pid: Any, started: Any) -> bool:
    """Stop the process `pid`, but only if it's the one started at `started`;
    whether it was told to stop. Where the start time can't be told, nothing is
    stopped."""
    pid = _as_pid(pid)
    if pid is None or not _num(started) or pid == os.getpid():
        return False
    if os.name == "nt":
        # Checked and stopped through the same handle: the pid can't be given
        # to another process between the two.
        k32 = _kernel32()
        handle = k32.OpenProcess(_PROCESS_TERMINATE | _PROCESS_QUERY_LIMITED_INFORMATION,
                                 False, pid)
        if not handle:
            return False
        try:
            if not same_start(_handle_start_time(k32, handle), started):
                return False
            return bool(k32.TerminateProcess(handle, 1))
        finally:
            k32.CloseHandle(handle)
    if not process_is(pid, started):
        return False
    try:
        os.kill(pid, signal.SIGTERM)
    except OSError:
        return False
    return True


def pid_alive(pid: Any) -> bool:
    """Whether a process with this pid is running (whichever process it is:
    see process_is)."""
    pid = _as_pid(pid)
    if pid is None:
        return False
    if os.name == "nt":
        import ctypes
        from ctypes import wintypes
        k32 = _kernel32()
        STILL_ACTIVE = 259
        handle = k32.OpenProcess(_PROCESS_QUERY_LIMITED_INFORMATION, False, pid)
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
# How much earlier than its process's start a discovery file's time may be
# and still be taken as written by it: what a file system's times may be off
# by (FAT keeps them to 2 s).
_MTIME_SLACK = 2.0


def _written_before(started: float | None, mtime: float) -> bool:
    """Whether a file with this mtime was written before a process started then
    existed, and so isn't that process's."""
    return started is not None and mtime < started - _MTIME_SLACK


def list_instances(clean: bool = True) -> list[dict]:
    """Every SolveSpace listening on the bridge, from the discovery files.

    Files naming a pid that's no longer running are skipped, and deleted if
    `clean`; so are those written before the process now with that pid
    started, which a SolveSpace that has stopped left, its pid since given to
    another process. Each dict is the file's contents plus "discovery": its path.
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
            before = path.stat()
            info = json.loads(path.read_text(encoding="utf-8"))
            after = path.stat()
        except (OSError, ValueError):
            continue  # being written, or unreadable; leave it alone
        if (before.st_mtime_ns, before.st_size) != (after.st_mtime_ns, after.st_size):
            continue  # written again as it was read
        if not isinstance(info, dict):
            continue
        pid = info.get("pid", int(m.group(1)))
        if not pid_alive(pid) or _written_before(process_start_time(pid), after.st_mtime):
            if clean:
                try:
                    # Unless it's been written again since (by a SolveSpace
                    # that has the pid now).
                    if path.stat().st_mtime_ns == after.st_mtime_ns:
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
    """One connection to a SolveSpace: `call(verb, *args)` -> result.

    What the server keeps for a tool, it keeps for its connection: the answers
    `answer-next` gives are for the next request on the same connection (and
    dropped by it, used or not), and a batch begun on it is its own (others are
    refused changes, and batch-end, till it ends; it ends, folded, when the
    connection closes). So send an `answer-next` and the request it's for on
    one Connection, as `call_answered` does, and a batch from begin to end.
    """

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
        except ConnectionLost as e:
            self.close()
            # A SolveSpace with as many tools connected as it takes (16) says
            # so and closes at once, before it reads the hello: what's seen
            # then may be only the connection's being reset.
            raise BridgeError("SolveSpace closed the connection before answering hello (%s); "
                              "perhaps as many tools are connected as may be (16 at once)"
                              % e.error) from e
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

    def call_answered(self, answers: Iterable[Any] | None, verb: str, *args: Any,
                      timeout: float | None = None) -> Any:
        """`call(verb, *args)`, with `answer-next` sent just before it on this
        connection when there are `answers` (as answer_params takes them:
        "yes", "no", "ok", "cancel", "file:<path>"), so that the dialogs the
        request raises are answered so. If answer-next is refused, the request
        isn't sent. `last_messages` (or a failure's messages) are the
        answer-next's then the request's, among them an
        "answer-next: not taken: ..." for each answer no dialog took."""
        params = answer_params(answers) if answers else []
        if not params:
            return self.call(verb, *args, timeout=timeout)
        try:
            self.call("answer-next", *params)
        except ConnectionLost:
            raise
        except BridgeError as e:
            raise BridgeError("answer-next was refused (%s), so %s wasn't sent" % (e.error, verb),
                              e.messages, code=e.code, codes=e.codes) from e
        said, said_codes = self.last_messages, self.last_codes
        try:
            result = self.call(verb, *args, timeout=timeout)
        except BridgeError as e:
            e.messages = said + e.messages
            e.codes = said_codes + e.codes
            raise
        self.last_messages = said + self.last_messages
        self.last_codes = said_codes + self.last_codes
        return result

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
                    self.close()
                    raise ConnectionLost("SolveSpace closed the connection (during %s)" % verb)
                try:
                    answer = json.loads(raw.decode("utf-8"))
                except ValueError:
                    self.close()  # out of step: what's next can't be trusted
                    raise ConnectionLost("SolveSpace sent something that isn't JSON (during "
                                         "%s): %r" % (verb, raw[:200]))
                if isinstance(answer, dict) and answer.get("id") == req_id:
                    break
                # An answer to something else (an earlier request that timed
                # out, say): not ours, skip it.
        except socket.timeout:
            self.close()  # the stream is out of step now
            raise ConnectionLost("no answer from SolveSpace to %s within %g s" % (verb, timeout))
        except OSError as e:
            self.close()
            raise ConnectionLost("lost the connection to SolveSpace (during %s): %s"
                                 % (verb, e)) from e
        except BaseException:
            self.close()  # interrupted mid-exchange: out of step, as on a timeout
            raise
        self.last_messages = [message_text(m) for m in (answer.get("messages") or [])]
        self.last_codes = aligned_codes(answer.get("codes"), len(self.last_messages))
        if answer.get("ok"):
            return answer.get("result")
        raise BridgeError(answer.get("error") or "%s failed" % verb, self.last_messages,
                          code=answer.get("code"), codes=self.last_codes)


# What of `state` is compared before and after a recorded request that's
# refused, to tell whether it changed the sandbox all the same: "steps" (how
# many times anything has been remembered, undone or redone, which counts on
# when the undo history is full and its depth doesn't), the depths, and what
# the mouse, the selection and the sketch are.
STATE_WATCHED = ("steps", "undo", "redo", "pending", "selected", "entities", "constraints",
                 "editing", "activeGroup")


def state_snapshot(st: Any) -> dict | None:
    """Those of STATE_WATCHED that `state` gave, or None if it gave no depths."""
    if not isinstance(st, dict) or not (_num(st.get("undo")) and _num(st.get("redo"))):
        return None
    return {k: st[k] for k in STATE_WATCHED if k in st}


def state_changes(before: dict, after: dict) -> list[str]:
    """What differs between two state_snapshots, as `<field> <before> -> <after>`,
    of the fields both have."""
    return ["%s %s -> %s" % (k, json.dumps(before[k]), json.dumps(after[k]))
            for k in STATE_WATCHED if k in before and k in after and before[k] != after[k]]


def _press_only(verb: str, args: Sequence[Any]) -> list[str] | None:
    """For `context-menu x y z choose <label>`, the press without the choice."""
    if verb == "context-menu" and len(args) == 5 and format_arg(args[3]) == "choose":
        return ["context-menu"] + [format_arg(a) for a in args[:3]]
    return None


class SandboxConnection(Connection):
    """A connection to a sandbox: changes that succeed are added to its journal.

    A change that may have been done without being recorded marks the sandbox
    "diverged", and apply refuses it until it's reset: one sent that got no
    answer (timed out, or the connection was lost), and one refused (ok:false)
    that changed the sandbox all the same, as `state` says it just before and
    just after (STATE_WATCHED: "steps" where the server gives it, the undo and
    redo depths, what's pending, selected, being edited, the counts, the active
    group). But a `context-menu ... choose` refused after its press changed
    something (the press selects, or ends a line being drawn, whatever's
    chosen) is recorded as the press alone, `context-menu x y z`.

    Refused here, and not sent (SandboxError), as what couldn't be applied:
    `batch-begin` and `batch-end` (apply makes the batch), New and Open (by
    command or key, which the live SolveSpace leaves to the user), and Undo or
    Redo (by verb, command or key) with nothing in the sandbox's journal to
    undo or redo: an undo back past where the journal began (the undo depth at
    or below the "floor" recorded then) would undo what's been applied
    already, or nothing; a redo with no redo made since, nothing. A no-op
    undo or redo is so never journaled. And whatever would have the sandbox
    write the user's own file, the live one's (`live_file`, as the record
    has it): a snapshot or screenshot to it, an act export to it, an
    answer-next with it as a file (see live_file_refusal). A serve that takes
    `--protect` refuses those itself; one that doesn't (an older one) has only
    this.

    An `answer-next` is for the next request on the same connection only, and
    apply replays the journal over one connection; so it's kept in the journal
    just before the request that took it. While it waits for that request it's
    the journal's last step, and the record names this connection as its
    (`answer_conn`), so that another connection's changes are recorded before
    it rather than after. If this connection's next request isn't recorded (it
    only looked, or it failed), or the connection closes first, the server has
    dropped the answers, and the answer-next is dropped from the journal too.
    A request refused here isn't sent, and so leaves the answers waiting.
    """

    sandbox_name: str = ""
    live_file: str = ""  # the file of the sketch the sandbox was copied from

    def __init__(self, *a: Any, **kw: Any):
        # Before connecting: close() looks at them, if the hello fails.
        self.conn_id = "%d-%s" % (os.getpid(), secrets.token_hex(6))
        self._answering = False  # this connection's answer-next waits for its request
        self._answer_state: dict | None = None  # the state just before it
        self._answer_step: list[str] | None = None  # it, as it was journaled
        super().__init__(*a, **kw)

    def close(self) -> None:
        if getattr(self, "_answering", False):
            # The server drops a connection's answers with it.
            self._answering = False
            _drop_answer(self.sandbox_name, self.conn_id)
        super().close()

    def call(self, verb: str, *args: Any, timeout: float | None = None) -> Any:
        args = tuple(absolute_paths(verb, args))  # and recorded so: absolute
        name = self.sandbox_name
        refusal = sandbox_refusal(verb, args)
        if refusal:
            raise SandboxError(refusal + "; not sent")
        refusal = live_file_refusal(verb, args, self.live_file)
        if refusal:
            raise SandboxError(refusal)
        recorded = is_journaled(verb, args)
        kind = undo_kind(verb, args)
        # A settle is recorded if it runs a sweep that was running to its end.
        # (Not asked after an answer-next, which asking would use up.)
        sweeping = verb == "settle" and not self._answering and self._sweeping()
        # Whatever this request is, it takes this connection's answers, or
        # drops them. The state before a request that follows an answer-next
        # isn't asked for between the two, since asking would use the answers
        # up: it's that asked for just before the answer-next.
        waiting, self._answering = self._answering, False
        before = None
        if recorded:
            before = self._answer_state if waiting else self._state()
            if before is not None:
                why = _floor_refusal(name, kind, before)
                if why:
                    self._answering = waiting  # not sent: the answers still wait
                    raise SandboxError(why)
        try:
            result = super().call(verb, *args, timeout=timeout)
        except ConnectionLost as e:
            if waiting:
                _drop_answer(name, self.conn_id)
            if recorded:
                _mark_diverged(name, "%s got no answer: %s" % (verb, e.error))
            raise
        except BridgeError as e:
            if waiting:
                _drop_answer(name, self.conn_id)
            if before is not None:
                after = self._state()
                changes = state_changes(before, after) if after is not None else []
                press = _press_only(verb, args)
                if changes and press:
                    # Nothing was chosen, but the press did what it does.
                    self._record_done(press, False)
                elif changes:
                    _mark_diverged(name, "%s was refused (%s), but changed the sandbox all "
                                         "the same (%s)" % (verb, e.error, ", ".join(changes)))
            raise
        except BaseException as e:
            # Stopped (KeyboardInterrupt, SystemExit...) between sending it and
            # reading its answer, which closes the connection: it may have
            # been done. Marked at once, without waiting for the lock. (Not
            # what's raised before anything's sent, as an argument that can't
            # be, which leaves the connection open.)
            if (recorded or waiting) and self._sock is None:
                _mark_diverged_now(name, "%s was interrupted (%s) before its answer was read, "
                                         "so it may have been done without being recorded"
                                   % (verb, type(e).__name__))
            raise
        if recorded:
            step = journal_step(verb, args, result)
            answer_step = None
            if waiting and self._answer_step is not None:
                # Its answer-next, as it's to be replayed: `overwrite` after
                # each file a dialog of this request took, and no other.
                answer_step = answer_step_taken(
                    self._answer_step,
                    dialog_files_taken(self._answer_step, self.last_messages, self.last_codes))
            self._record_done(step, waiting, answer_step)
            if verb == "answer-next":
                self._answering, self._answer_state = True, before
                self._answer_step = step
            elif before is not None and kind != "undo":
                self._follow_full_history(before)
        elif waiting:
            _drop_answer(name, self.conn_id)
        if sweeping and isinstance(result, dict) and result.get("settled") is True \
                and not self._sweeping():
            self._record_done(["settle"], False)
        return result

    def _sweeping(self) -> bool:
        """Whether the sandbox's design sweep is running, as `state` says (not,
        for a server that doesn't say); the last messages left as they were."""
        kept = (self.last_messages, self.last_codes)
        try:
            st = Connection.call(self, "state")
        except BridgeError:
            return False
        finally:
            self.last_messages, self.last_codes = kept
        return isinstance(st, dict) and st.get("sweeping") is True

    def _record_done(self, step: list[str], waiting: bool,
                     answer_step: list[str] | None = None) -> None:
        """_record a step that's been done in the sandbox; if it can't be (the
        lock held too long, the disk, an interrupt), the sandbox is marked
        diverged without the lock (see _mark_diverged_now), as it's been
        changed by what its journal doesn't have; and raised, a SandboxError
        saying so for what isn't an interrupt."""
        try:
            _record(self.sandbox_name, step, self.conn_id, waiting, answer_step)
        except BaseException as e:
            why = ("%s was done in the sandbox, but couldn't be recorded in its journal (%s)"
                   % (step[0], e if isinstance(e, Exception) else type(e).__name__))
            _mark_diverged_now(self.sandbox_name, why)
            if isinstance(e, (OSError, SandboxError)):
                raise SandboxError(why + "; the sandbox is marked diverged: `sandbox reset %s` "
                                   "copies what's open again" % self.sandbox_name) from e
            raise

    def _follow_full_history(self, before: dict) -> None:
        """With the undo history full, each step remembered lets go of its
        oldest, and so of one under the floor: the floor's lowered by as many
        as were remembered (by "steps"), when the depth was full before and
        after. (Only then: what can't be told is left, which errs on refusing
        an undo, never on journaling one past the floor.)"""
        if before.get("undo", 0) < UNDO_HISTORY or not _num(before.get("steps")):
            return
        floor = sandbox_floor(load_sandbox(self.sandbox_name))
        if floor["undo"] <= 0:
            return
        after = self._state()
        if after is None or after.get("undo", 0) < UNDO_HISTORY or not _num(after.get("steps")):
            return
        dropped = int(after["steps"]) - int(before["steps"])
        if dropped > 0:
            _lower_floor(self.sandbox_name, undo=floor["undo"] - dropped)

    def _state(self) -> dict | None:
        """What of `state` is watched (state_snapshot), as it is now, or None
        if it can't be said; the last messages left as they were."""
        kept = (self.last_messages, self.last_codes)
        try:
            st = Connection.call(self, "state")
        except BridgeError:
            return None
        finally:
            self.last_messages, self.last_codes = kept
        return state_snapshot(st)


def sandbox_floor(rec: dict) -> dict:
    """The undo and redo depths where the sandbox's journal began, {"undo",
    "redo"}: past which an undo, or a redo, isn't the journal's to do. 0 and 0
    where none was recorded (a record from an older slvs_bridge)."""
    floor = rec.get("floor")
    floor = floor if isinstance(floor, dict) else {}
    return {k: int(floor[k]) if _num(floor.get(k)) else 0 for k in ("undo", "redo")}


def _floor_refusal(name: str, kind: str | None, st: dict) -> str | None:
    """Why an undo or redo isn't sent to the sandbox (its state now `st`), or
    None. A redo floor above the redo depth now is lowered to it: a step
    remembered since has let go of what could be redone, and what can be
    redone after is what's been undone since."""
    floor = sandbox_floor(load_sandbox(name))
    if st["redo"] < floor["redo"]:
        _lower_floor(name, redo=st["redo"])
        floor["redo"] = st["redo"]
    if kind == "undo" and st["undo"] <= floor["undo"]:
        return ("nothing in this sandbox to undo: its undo depth is %d, and its journal began "
                "at %d, so an undo would take back %s, which couldn't be applied; not sent"
                % (st["undo"], floor["undo"],
                   "nothing" if st["undo"] == 0 else "what's been applied already"))
    if kind == "redo" and st["redo"] <= floor["redo"]:
        return ("nothing in this sandbox to redo: nothing's been undone in it since its "
                "journal began (redo depth %d, %d then); not sent" % (st["redo"], floor["redo"]))
    return None


def _lower_floor(name: str, undo: int | None = None, redo: int | None = None) -> None:
    """The floor lowered (never raised) to these."""
    try:
        with journal_lock(name):
            rec = load_sandbox(name)
            floor = sandbox_floor(rec)
            if undo is not None:
                floor["undo"] = max(0, min(floor["undo"], int(undo)))
            if redo is not None:
                floor["redo"] = max(0, min(floor["redo"], int(redo)))
            rec["floor"] = floor
            _save_sandbox(rec)
    except SandboxError:
        pass


def journal_step(verb: str, args: Sequence[Any], result: Any) -> list[str]:
    """What's recorded for a request that succeeded in a sandbox.

    A click is recorded by the link it hit, whichever form was sent: by its
    id, `["click", <window>, "id:<id>"]`, when the answer's `clicked` has one,
    since that names what the link does and doesn't change with the language,
    the layout or the link's text; else (an older server) by its text and n,
    `["click", <window>, <text>, <n>]`. Either way a click by `@row:col`
    replays as a click on the same link even where the window's layout differs.

    What writes a file is recorded told it may write over what's there: the
    sandbox's run wrote it, so it's there when the live one does it again:
    `act export-trajectory g:<n> <path>`, `act export-trajectory-as g:<n>
    <format> <path>` and `act export-analysis g:<n> <path>` (whose page's
    folders, each set's, are written into with it) with `overwrite` after
    them. An `answer-next` is recorded
    as sent but with no `overwrite` after any `file <path>`: whether a dialog
    took the file isn't known till the request after it is answered, and then
    the journal's answer-next is rewritten (answer_step_taken) with
    `overwrite` after each file a dialog took, and only those. A save's dialog
    that refused one (cancelled, as `-> cancel: won't write over ...`) wrote
    nothing in the sandbox, and mustn't be told on the live one that it may.
    """
    step = [verb] + [format_arg(a) for a in args]
    units = style_units_step(verb, step, result)
    if units:
        return units
    if verb == "act" and len(step) > 1 and step[1] in _ACT_PATH_ARGS:
        if step[-1] != "overwrite" and len(step) == _ACT_PATH_ARGS[step[1]] + 2:
            step.append("overwrite")
        return step
    if verb == "answer-next":
        return answer_step_taken(step, ())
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


# A click on a custom style's units links, by its id: which it changes, and to
# what (TextWindow::ScreenChangeStyleYesNo, w W g G).
_STYLE_UNITS_LINK = re.compile(r"^change-style-yes-no\.([wWgG]):([0-9a-f]+)$")
_STYLE_UNITS_OF = {"w": ("width", "mm"), "W": ("width", "pixels"),
                   "g": ("text-height", "mm"), "G": ("text-height", "pixels")}


def style_units_step(verb: str, step: Sequence[str], result: Any) -> list[str] | None:
    """A style's units changed, as recorded: `act set-style-units s:<style>
    width|text-height mm|pixels <zoom>`, at the zoom it was done at (its
    answer's "scale", or its click's), so that it's done the same at whatever
    zoom it's replayed; for the act given none, and for a click on the units
    links. None for anything else, or an answer without the zoom (an older
    server)."""
    if verb == "act" and len(step) == 5 and step[1] == "set-style-units":
        scale = result.get("scale") if isinstance(result, dict) else None
        if _num(scale) and scale > 0:
            return list(step) + [repr(float(scale))]
        return None
    if verb == "click" and isinstance(result, dict) and isinstance(result.get("clicked"), dict):
        clicked = result["clicked"]
        m = _STYLE_UNITS_LINK.match(str(clicked.get("id") or ""))
        scale = clicked.get("scale")
        if m and _num(scale) and scale > 0:
            what, units = _STYLE_UNITS_OF[m.group(1)]
            return ["act", "set-style-units", "s:" + m.group(2), what, units,
                    repr(float(scale))]
    return None


def _answer_files(step: Sequence[str]) -> list[str]:
    """The paths of an answer-next's `file <path>` answers, in order."""
    out, i = [], 1
    while i < len(step):
        if step[i] == "file" and i + 1 < len(step):
            out.append(step[i + 1])
            i += 3 if step[i + 2:i + 3] == ["overwrite"] else 2
        else:
            i += 1
    return out


def answer_step_taken(step: Sequence[str], taken: Iterable[int]) -> list[str]:
    """An answer-next step as it's journaled: as sent, but with `overwrite`
    after the `file <path>` answers whose index (counting the file answers
    from 0) is in `taken`, and after no others."""
    taken = set(taken)
    out, i, k = ["answer-next"], 1, 0
    while i < len(step):
        if step[i] == "file" and i + 1 < len(step):
            out += ["file", step[i + 1]] + (["overwrite"] if k in taken else [])
            i += 3 if step[i + 2:i + 3] == ["overwrite"] else 2
            k += 1
        else:
            out.append(step[i])
            i += 1
    return out


# What the server says of a file dialog a tool's request raised (src/platform/
# gui.cpp, FileDialogForTool::RunModal), coded "choose-a-file": `dialog: choose
# a file [(<title>)] -> <path>` for one that took a file; `... -> cancel:
# <why>` for a save's that took one and refused it (as one that's there,
# without overwrite), and so wrote nothing; `... -> cancel` for one left with
# no file answer.
CHOOSE_FILE_CODE = "choose-a-file"
_CHOOSE_FILE_TEXT = "dialog: choose a file"


def _same_path_text(a: str, b: str) -> bool:
    try:
        return os.path.normcase(os.path.normpath(a)) == os.path.normcase(os.path.normpath(b))
    except (TypeError, ValueError):
        return False


def _says_chosen(message: str, path: str) -> bool:
    """Whether a file dialog's message says it took `path`: what follows one
    of its ` -> ` is that path (the title, or the path, may hold ` -> ` too)."""
    i = message.find(" -> ")
    while i != -1:
        if _same_path_text(message[i + 4:], path):
            return True
        i = message.find(" -> ", i + 1)
    return False


def dialog_files_taken(step: Sequence[str], messages: Sequence[str],
                       codes: Sequence[str | None] = ()) -> list[int]:
    """Which of an answer-next's file answers (by index, from 0) a file
    dialog took, by what the request after it said. File dialogs take the file
    answers in order, the first left each; so each `choose a file` message is
    of the next one: taken (`-> <path>`), refused (`-> cancel: <why>`, used up),
    or none left for it (`-> cancel`)."""
    files = _answer_files(step)
    codes = aligned_codes(codes, len(messages))
    taken, k = [], 0
    for m, c in zip(messages, codes):
        if k >= len(files):
            break
        if c != CHOOSE_FILE_CODE and not m.startswith(_CHOOSE_FILE_TEXT):
            continue
        if m.rstrip().endswith(" -> cancel"):
            continue  # no file answer left for it: none used
        if " -> cancel: " in m:
            k += 1  # taken from the answers, and refused: nothing written
            continue
        # Anything else is the next file answer taken, whatever its text says
        # of the path, so that the rest stay in step.
        taken.append(k)
        k += 1
    return taken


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
    of that name, whose changes are journalled. A pid that's a sandbox's is
    connected to as that sandbox, journalled.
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
        name = _sandbox_of(inst)
        if name is not None:
            return _connect_sandbox(name, timeout)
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

_NAME_RE = re.compile(r"^[a-z0-9][a-z0-9_.-]{0,63}$")
# Names Windows keeps for devices, with or without an extension.
_RESERVED_NAMES = frozenset(["con", "prn", "aux", "nul"] +
                            ["com%d" % i for i in range(1, 10)] +
                            ["lpt%d" % i for i in range(1, 10)])
_children: list[subprocess.Popen] = []  # keeps spawned Popen objects from being collected


def sandboxes_dir() -> Path:
    return bridge_dir() / "sandboxes"


def sandbox_name(name: Any) -> str:
    """A sandbox's name as it's kept: in lower case, since on Windows `Try1`
    and `try1` would be the same directory. Refused, with why: a path
    separator, a trailing '.' (which Windows drops), a name Windows keeps for
    a device (con, prn, aux, nul, com1-9, lpt1-9, with or without an
    extension), 'live', and anything but letters, digits, _ . - (starting with
    a letter or digit, at most 64)."""
    if not isinstance(name, str) or not name:
        raise SandboxError("a sandbox needs a name")
    if "/" in name or "\\" in name:
        raise SandboxError("a sandbox's name can't hold a path separator: %r" % name)
    if name.endswith("."):
        raise SandboxError("a sandbox's name can't end with '.' (Windows would drop it): %r"
                           % name)
    low = name.lower()
    if low.split(".")[0] in _RESERVED_NAMES:
        raise SandboxError("%r can't be a sandbox's name: Windows keeps it for a device "
                           "(con, prn, aux, nul, com1-com9, lpt1-lpt9)" % name)
    if low == "live":
        raise SandboxError("'live' can't be a sandbox's name: it's the SolveSpace the user "
                           "has open")
    if not _NAME_RE.match(low):
        raise SandboxError("not a usable sandbox name: %r (letters, digits, _ . -, starting "
                           "with a letter or digit, at most 64)" % name)
    return low


def _sandbox_dir(name: str) -> Path:
    return sandboxes_dir() / sandbox_name(name)


def _sandbox_running(rec: dict) -> bool:
    """Whether a sandbox's serve is still running: its pid, and the start time
    recorded when it was started, if one was (one from an older slvs_bridge
    has none, and is told by its pid only)."""
    if rec.get("started") is None:
        return pid_alive(rec.get("pid"))
    return process_is(rec.get("pid"), rec.get("started"))


def _sandbox_of(inst: dict) -> str | None:
    """The name of the sandbox a listening SolveSpace is, or None: the one
    whose serve gave that token, and is running."""
    token = inst.get("token")
    if not token:
        return None
    try:
        names = sorted(os.listdir(sandboxes_dir()))
    except OSError:
        return None
    for n in names:
        try:
            rec = load_sandbox(n)
        except SandboxError:
            continue
        if rec.get("token") == token and _sandbox_running(rec):
            return rec["name"]
    return None


# How long a file of a sandbox's that's being replaced (on Windows, one that's
# open, being read, can't be for a moment) is tried again for.
REPLACE_WAIT = 2.0


def _retrying(what: Any) -> Any:
    """`what()`, tried again for up to REPLACE_WAIT s while it's refused with
    PermissionError: on Windows a file being replaced, or read as it is, is
    for a moment."""
    deadline = time.monotonic() + REPLACE_WAIT
    delay = 0.005
    while True:
        try:
            return what()
        except PermissionError:
            if time.monotonic() > deadline:
                raise
            time.sleep(delay)
            delay = min(delay * 2, 0.1)


# Beside sandbox.json: the sandbox has diverged, said where the lock couldn't
# be had (or there was no time to wait for it), as when a step done couldn't
# be recorded. Written without the lock; load_sandbox takes it as "diverged".
DIVERGED_NAME = "sandbox.diverged"


def _mark_diverged_now(name: str, why: str) -> None:
    """Mark the sandbox diverged without its lock, by DIVERGED_NAME beside its
    sandbox.json; the first reason's kept. Never raises."""
    try:
        path = _sandbox_dir(name) / DIVERGED_NAME
        with open(path, "x", encoding="utf-8", newline="") as f:
            f.write(why + "\n")
    except (OSError, SandboxError):
        pass


def load_sandbox(name: str) -> dict:
    name = sandbox_name(name)
    path = _sandbox_dir(name) / "sandbox.json"
    try:
        rec = json.loads(_retrying(lambda: path.read_text(encoding="utf-8")))
    except FileNotFoundError:
        raise SandboxError("there's no sandbox named %r" % name) from None
    except (OSError, ValueError) as e:
        raise SandboxError("can't read %s: %s" % (path, e)) from e
    if not isinstance(rec, dict):
        raise SandboxError("can't read %s: not a sandbox's record" % path)
    if not rec.get("diverged"):
        try:
            said = (path.parent / DIVERGED_NAME).read_text(encoding="utf-8").strip()
        except FileNotFoundError:
            said = None
        except OSError:
            said = ""  # there, being written
        if said is not None:
            rec["diverged"] = said or "marked diverged (%s)" % DIVERGED_NAME
    j = rec.setdefault("journal", [])
    # Each step has a number, in "numbers", one for each, never given twice:
    # so that apply takes out of the journal the steps it replayed, by their
    # numbers, whatever's been recorded meanwhile. A record from an older
    # slvs_bridge (or one written by hand) is numbered from 1.
    nums = rec.get("numbers")
    if not (isinstance(nums, list) and len(nums) == len(j) and
            all(isinstance(n, int) and not isinstance(n, bool) for n in nums) and
            len(set(nums)) == len(nums)):
        rec["numbers"] = list(range(1, len(j) + 1))
    nxt = rec.get("next_number")
    top = max(rec["numbers"], default=0) + 1
    rec["next_number"] = nxt if isinstance(nxt, int) and nxt >= top else top
    return rec


# The lock taken around each load-modify-save of a sandbox.json: a file made
# only if it isn't there (O_EXCL). One older than LOCK_STALE seconds was left
# by a process that's gone, and is taken away; one held longer than LOCK_WAIT
# is waited for no more.
LOCK_STALE = 30.0
LOCK_WAIT = 35.0
LOCK_NAME = "sandbox.json.lock"
_O_BINARY = getattr(os, "O_BINARY", 0)  # on Windows: written as it is, no CR added


def _read_bytes(path: Path) -> bytes | None:
    try:
        with open(path, "rb") as f:
            return f.read()
    except OSError:
        return None


def _put_back(taken: Path, path: Path) -> None:
    """A lock taken away that wasn't stale, put back, unless another's been
    made there since (then its holder's release, which checks that it's its
    own, leaves that one be)."""
    try:
        os.link(taken, path)  # never over another's
    except FileExistsError:
        pass
    except OSError:
        if os.name == "nt":
            try:
                os.rename(taken, path)  # which, on Windows, isn't over another's either
                return
            except OSError:
                pass
    try:
        taken.unlink()
    except OSError:
        pass


def _break_stale(path: Path, seen: bytes) -> None:
    """Take away a lock that's stale: renamed to a name of its own first (which
    only one of the tools that found it stale can do), and deleted only if
    it's the one found stale, by what's in it; one made since by a tool that
    took it after another broke it is put back."""
    taken = path.with_name("%s.stale-%d-%s" % (path.name, os.getpid(), secrets.token_hex(4)))
    try:
        os.rename(path, taken)
    except OSError:
        return  # gone already, or another has it
    if _read_bytes(taken) == seen:
        try:
            taken.unlink()
        except OSError:
            pass
    else:
        _put_back(taken, path)


@contextlib.contextmanager
def journal_lock(name: str):
    """Hold a sandbox's journal lock (sandbox.json.lock in its directory).

    It's a file made only if it isn't there (O_EXCL), holding the pid, the
    time and a token of its own. One older than LOCK_STALE s is taken away (by
    _break_stale, so that two waiters that find it stale don't take away a
    lock one of them has made since); and it's let go of only if it's still
    this one's, by what's in it."""
    path = _sandbox_dir(name) / LOCK_NAME
    deadline = time.monotonic() + LOCK_WAIT
    delay = 0.005
    mine = ("%d %.3f %s\n" % (os.getpid(), time.time(), secrets.token_hex(8))).encode("ascii")
    while True:
        try:
            fd = os.open(str(path), os.O_CREAT | os.O_EXCL | os.O_WRONLY | _O_BINARY, 0o600)
            break
        except FileNotFoundError:
            raise SandboxError("there's no sandbox named %r" % sandbox_name(name)) from None
        except (FileExistsError, PermissionError):
            # Held; or, on Windows, being taken away just now.
            try:
                age = time.time() - path.stat().st_mtime
            except OSError:
                age = 0.0
            if age > LOCK_STALE:
                seen = _read_bytes(path)
                if seen is not None:
                    _break_stale(path, seen)
                    continue
        if time.monotonic() > deadline:
            raise SandboxError("sandbox %r's journal stayed locked for %g s (%s); if no tool "
                               "is using it, delete that file" % (sandbox_name(name), LOCK_WAIT,
                                                                 path))
        time.sleep(delay)
        delay = min(delay * 2, 0.1)
    try:
        try:
            os.write(fd, mine)
        except BaseException:
            os.close(fd)
            fd = -1
            try:
                path.unlink()
            except OSError:
                pass
            raise
        finally:
            if fd != -1:
                os.close(fd)
        yield
    finally:
        if _read_bytes(path) == mine:
            try:
                path.unlink()
            except OSError:
                pass


def _save_sandbox(rec: dict) -> None:
    d = _sandbox_dir(rec["name"])
    d.mkdir(parents=True, exist_ok=True)
    tmp = d / "sandbox.json.tmp"
    with open(tmp, "w", encoding="utf-8", newline="") as f:
        json.dump(rec, f, indent=2)
        f.write("\n")
    # On Windows, refused for a moment while a tool reads it without the lock.
    _retrying(lambda: os.replace(tmp, d / "sandbox.json"))


def _trailing_answer(rec: dict) -> bool:
    j = rec["journal"]
    return bool(j) and j[-1][:1] == ["answer-next"]


_INTERLEAVED = ("another tool's changes were recorded between an answer-next and the "
                "request it was for, so the two can't be replayed together")


def _record(name: str, step: list[str], conn_id: str, waiting: bool,
            answer_step: list[str] | None = None) -> None:
    """Add a step that succeeded, sent on the connection `conn_id`, to the
    journal, numbered (see load_sandbox); `waiting`: that connection's
    answer-next was the request just before it, whose answers it took.
    `answer_step`, given with `waiting`, is that answer-next as it's to be
    replayed, now that what its answers did is known (`overwrite` after the
    files a dialog took): it replaces the journal's, last and still this
    connection's.

    It goes last; but before another connection's answer-next that's last,
    waiting for that connection's next request, which on replay would
    otherwise answer this one's dialogs. An answer-next last that's no
    connection's (as one an older slvs_bridge left, that names none) is let
    go: the server dropped it with its connection. One whose connection went
    without closing (its process stopped) can't be told from one still
    waiting, and is kept last, others' steps going before it; replayed, it's
    dropped unused by what comes after it (the next answer-next, which
    replaces it, or batch-end), and apply takes it out of the journal."""
    with journal_lock(name):
        rec = load_sandbox(name)
        j, nums = rec["journal"], rec["numbers"]
        number = rec["next_number"]
        rec["next_number"] = number + 1
        trailing = _trailing_answer(rec)
        owner = rec.get("answer_conn") if trailing else None
        is_answer = step[:1] == ["answer-next"]
        if waiting and owner != conn_id:
            # Its answer-next isn't last any more (another's came after it):
            # replayed, its answers would go to another's step.
            if not rec.get("diverged"):
                rec["diverged"] = _INTERLEAVED
            j.append(step)
            nums.append(number)
        elif trailing and owner not in (None, conn_id) and not is_answer:
            j.insert(len(j) - 1, step)
            nums.insert(len(nums) - 1, number)
        else:
            if trailing and owner is None:
                j.pop()
                nums.pop()
            elif waiting and trailing and answer_step is not None:
                j[-1] = list(answer_step)  # this connection's, which this step took
            j.append(step)
            nums.append(number)
        if is_answer:
            rec["answer_conn"] = conn_id  # whose the last answer-next is
        rec.pop("answer_depths", None)  # an older slvs_bridge's; the connection keeps them now
        _save_sandbox(rec)


def _drop_answer(name: str, conn_id: str) -> None:
    """The answer-next the connection `conn_id` sent last was dropped by the
    server unused: by a request that isn't recorded (one that failed, even
    another answer-next, or one that only looked), or by the connection's
    closing. Drop it from the journal too, or on replay it would answer the
    next recorded step's dialogs. (If an apply has taken it already, as the
    journal's last step, it was replayed with nothing after it to answer.) If
    it isn't last any more, another connection's answer-next having come after
    it, it can't be told which it is: the sandbox is marked diverged."""
    try:
        with journal_lock(name):
            rec = load_sandbox(name)
            if rec.get("answer_conn") == conn_id:
                if _trailing_answer(rec):
                    rec["journal"].pop()
                    rec["numbers"].pop()
                rec.pop("answer_conn", None)
                _save_sandbox(rec)
            elif not rec.get("diverged"):
                rec["diverged"] = _INTERLEAVED
                _save_sandbox(rec)
    except (SandboxError, OSError) as e:
        # Left in the journal, it would answer the next step's dialogs.
        _mark_diverged_now(name, "an answer-next the server dropped couldn't be taken out of "
                                 "the journal (%s)" % e)


def _mark_diverged(name: str, why: str) -> None:
    """The sandbox may have been changed by what isn't in its journal: apply
    refuses it until it's reset. The first reason is kept. Where the journal
    can't be had (its lock held too long), by _mark_diverged_now."""
    try:
        with journal_lock(name):
            rec = load_sandbox(name)
            if not rec.get("diverged"):
                rec["diverged"] = why
                _save_sandbox(rec)
    except (SandboxError, OSError):
        _mark_diverged_now(name, why)


def _send_home(conn: Connection, tries: dict | None = None) -> str | None:
    """Send `home`; None if done, or a warning if the server is too old to know it.

    With `tries`, asked again while the user's dragging something (as
    _asked_till_free, which fills it in). Any other failure is raised.
    """
    try:
        if tries is None:
            conn.call("home")
        else:
            _asked_till_free(conn, ["home"], False, tries)
    except BridgeError as e:
        if "no verb" in e.error.lower():
            return ("this SolveSpace doesn't know `home` (an older one?), so it wasn't put "
                    "at its home screen first; recorded clicks on links may not find the "
                    "same links")
        raise
    return None


def _public_sandbox(rec: dict) -> dict:
    out = {k: v for k, v in rec.items()
           if k not in ("token", "journal", "answer_depths", "answer_conn", "numbers",
                        "next_number", "floor", "config")}
    out["steps"] = len(rec.get("journal") or [])
    out["running"] = _sandbox_running(rec)
    return out


def _connect_sandbox(name: str, timeout: float = DEFAULT_TIMEOUT,
                     journal: bool = True) -> Connection:
    name = sandbox_name(name)
    rec = load_sandbox(name)
    if not _sandbox_running(rec):
        raise SandboxError(
            "sandbox %r isn't running any more (it stops after %d idle minutes); "
            "`sandbox reset %s` copies what's open again" % (name, IDLE_EXIT_MINUTES, name))
    cls = SandboxConnection if journal else Connection
    conn = cls(rec["port"], rec["token"], timeout=timeout)
    conn.sandbox_name = name
    if isinstance(conn, SandboxConnection):
        conn.live_file = rec.get("live_file") or ""
    conn.instance = {"pid": rec.get("pid"), "port": rec.get("port"), "headless": True,
                     "file": rec.get("file"), "sandbox": name}
    return conn


def _live_connection(live: Any, timeout: float) -> tuple[Connection, bool]:
    """(connection, whether we opened it) for a Connection or a target."""
    if isinstance(live, Connection):
        return live, False
    if isinstance(live, int):
        conn = connect(pid=live, timeout=timeout)
    elif parse_target(live)[0] == "sandbox":
        raise SandboxError("%r is a sandbox, not a SolveSpace the user has open" % live)
    else:
        conn = connect(live, timeout=timeout)
    if isinstance(conn, SandboxConnection):
        conn.close()
        given = "pid %s" % live if isinstance(live, int) else str(live)
        raise SandboxError("%s is sandbox %r, not a SolveSpace the user has open"
                           % (given, conn.sandbox_name))
    return conn, True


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
    # Taken while this process holds it, so the pid is still its: with the
    # pid, it names this process and no later one given the same pid.
    proc.started = process_start_time(proc.pid)  # type: ignore[attr-defined]
    return proc


def _log_tail(path: Path, lines: int = 15) -> str:
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""
    tail = text.splitlines()[-lines:]
    return ("\n" + "\n".join(tail)) if tail else ""


def _wait_for_discovery(proc: Any, wait: float, log_path: Path,
                        not_before: float | None = None) -> dict:
    """The discovery file of the serve just started: one naming its pid, and,
    if `not_before` (time.time() as it was started) is given, not written
    before then; one left by an earlier process given the same pid is not it."""
    path = bridge_dir() / ("bridge-%d.json" % proc.pid)
    deadline = time.monotonic() + wait
    while True:
        try:
            if not_before is None or not _written_before(not_before, path.stat().st_mtime):
                info = json.loads(path.read_text(encoding="utf-8"))
                if (isinstance(info, dict) and info.get("pid") == proc.pid and
                        info.get("port") and info.get("token")):
                    return info
        except (OSError, ValueError):
            pass  # not there yet, or half-written; look again
        code = proc.poll()
        if code is not None:
            raise SandboxError("solvespace-cli serve stopped (exit code %s) before it was "
                               "listening; its log is %s%s" % (code, log_path, _log_tail(log_path)))
        if time.monotonic() > deadline:
            proc.kill()
            raise SandboxError("solvespace-cli serve wasn't listening after %g s, so it was "
                               "stopped; its log is %s%s" % (wait, log_path, _log_tail(log_path)))
        time.sleep(0.2)


class _UnknownOption(Exception):
    """serve stopped at once, saying it doesn't know this option."""

    def __init__(self, option: str):
        super().__init__(option)
        self.option = option


def _start_serve(argv: list[str], wait: float, log_path: Path,
                 optional: Sequence[str] = ()) -> tuple[Any, Any]:
    """(process, discovery info) of a serve started and listening.

    If it stops at once saying one of `optional` is unrecognized (an older
    solvespace-cli), _UnknownOption for it, so the caller can start it
    without.
    """
    try:
        start = log_path.stat().st_size
    except OSError:
        start = 0
    spawned_at = time.time()
    try:
        proc = _spawn_detached(argv, log_path)
    except OSError as e:
        raise SandboxError("can't start %s: %s" % (argv[0], e)) from e
    try:
        return proc, _wait_for_discovery(proc, wait, log_path, not_before=spawned_at)
    except SandboxError:
        if optional and proc.poll() is not None:
            try:
                with open(log_path, "rb") as f:
                    f.seek(start)
                    said = f.read().decode("utf-8", "replace").lower()
            except OSError:
                said = ""
            if "unrecognized" in said or "unknown" in said:
                # As it names it ('--size'), else anywhere in what it said.
                for form in ("'%s'", "%s"):
                    for option in optional:
                        if form % option.lower() in said:
                            raise _UnknownOption(option) from None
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


def _set_start(name: str, st: dict | None, settings: dict | None,
               session: dict | None = None) -> None:
    """Where the sandbox's journal begins: its undo and redo depths now, and
    its settings, and the poses ticked and branch flips found, which apply
    compares the live one's with."""
    if st is None and settings is None and session is None:
        return
    with journal_lock(name):
        rec = load_sandbox(name)
        if st is not None:
            rec["floor"] = {"undo": int(st["undo"]), "redo": int(st["redo"])}
        if settings is not None:
            rec["config"] = settings
        if session is not None:
            rec["session"] = session
        _save_sandbox(rec)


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


# What a sandbox's directory holds of its own: a copy can't be named so.
_SANDBOX_FILES = frozenset(["sandbox.json", "sandbox.json.tmp", LOCK_NAME, "serve.log",
                            DIVERGED_NAME])


def copy_name(live_file: str) -> str:
    """The name of the copy of the live sketch in its sandbox's directory: its
    file's own name ("untitled.slvs" if it has none), but with "copy-" before
    it if it would be the name of one of the sandbox's own files."""
    base = Path(live_file.replace("\\", "/")).name if live_file else ""
    base = base or "untitled.slvs"
    return "copy-" + base if base.lower() in _SANDBOX_FILES else base


def _exists_refusal(error: str) -> bool:
    """Whether snapshot refused a target because something's there already
    ("... which is there already, unless told to overwrite it")."""
    e = error.lower()
    return "there already" in e or "already exists" in e or "unless told to overwrite" in e


def snapshot_to(conn: Connection, path: Any) -> Any:
    """`snapshot <path>`; and, only if that's refused as something's there
    already, once more with `overwrite`. (An older server, which takes no
    `overwrite`, writes over what's there without being asked.)"""
    try:
        return conn.call("snapshot", path)
    except ConnectionLost:
        raise
    except BridgeError as e:
        if not _exists_refusal(e.error):
            raise
    return conn.call("snapshot", path, "overwrite")


def _no_verb(e: BridgeError) -> bool:
    return "no verb" in e.error.lower()


def read_config(conn: Connection) -> dict | None:
    """`config`, the settings by name, or None from a server that doesn't know
    it (an older one). Any other failure is raised."""
    try:
        got = conn.call("config")
    except ConnectionLost:
        raise
    except BridgeError as e:
        if _no_verb(e):
            return None
        raise
    if not isinstance(got, dict):
        raise BridgeError("config didn't answer settings by name: %r" % (got,))
    return got


def read_session(conn: Connection) -> dict | None:
    """`session`: the poses ticked and the branch flips found, which aren't
    saved with the sketch, with all of it as one "state"; or None from a server
    that doesn't know it (an older one). Any other failure is raised."""
    try:
        got = conn.call("session")
    except ConnectionLost:
        raise
    except BridgeError as e:
        if _no_verb(e):
            return None
        raise
    if not isinstance(got, dict) or not isinstance(got.get("state"), str):
        raise BridgeError("session didn't answer a state: %r" % (got,))
    return got


def session_difference(live: dict, sandbox: dict) -> str | None:
    """How the poses ticked and the branch flips found differ, the live one's
    and the sandbox's, or None if they don't."""
    if live.get("state") == sandbox.get("state"):
        return None
    out = []
    for key, what in (("ticked", "the poses ticked"), ("branchFlips", "the branch flips found")):
        if json.dumps(live.get(key), sort_keys=True) != json.dumps(sandbox.get(key),
                                                                   sort_keys=True):
            out.append("%s: %s (live) vs %s (sandbox)" % (what, json.dumps(live.get(key)),
                                                          json.dumps(sandbox.get(key))))
    return "; ".join(out) or ("the poses ticked or the branch flips found: %s (live) vs %s "
                              "(sandbox)" % (live.get("state"), sandbox.get("state")))


def config_text(value: Any) -> str:
    """A setting's value as `config set` takes it: a choice as on or off, a
    number in fixed notation (expression_number: some, as export-every, are
    read by SolveSpace's expression parser, which takes no exponent with a
    sign), text as it is."""
    if isinstance(value, bool):
        return "on" if value else "off"
    if _num(value):
        return expression_number(value)
    return str(value)


def _same_setting(a: Any, b: Any) -> bool:
    if _num(a) and _num(b):
        return abs(float(a) - float(b)) <= 1e-9 * max(1.0, abs(float(a)), abs(float(b)))
    return type(a) is type(b) and a == b


def config_differences(live: dict, sandbox: dict) -> list[str]:
    """The settings that differ, as `<name>: <live's> (live) vs <sandbox's>
    (sandbox)`, "missing" for one that one of them doesn't have."""
    out = []
    for k in sorted(set(live) | set(sandbox)):
        a = json.dumps(live[k]) if k in live else "missing"
        b = json.dumps(sandbox[k]) if k in sandbox else "missing"
        if k not in live or k not in sandbox or not _same_setting(live[k], sandbox[k]):
            out.append("%s: %s (live) vs %s (sandbox)" % (k, a, b))
    return out


def _copy_settings(conn: Connection, settings: dict) -> list[str]:
    """Each setting sent to the sandbox with `config set` (not journaled);
    warnings for those it refuses."""
    warnings = []
    for k in sorted(settings):
        try:
            conn.call("config", "set", k, config_text(settings[k]))
        except ConnectionLost:
            raise
        except BridgeError as e:
            if _no_verb(e):
                return ["the sandbox's solvespace-cli doesn't know `config` (an older one?), "
                        "so its settings weren't made the live one's; units and the like may "
                        "differ, and apply will refuse it if they do"]
            warnings.append("the sandbox refused `config set %s %s` (%s), so its %s may "
                            "differ from the live one's" % (k, config_text(settings[k]),
                                                            e.error, k))
    return warnings


def sandbox_new(name: str, live: Any = None, *, serve_prefix: Sequence[str] | None = None,
                wait: float = SANDBOX_START_WAIT, timeout: float = DEFAULT_TIMEOUT) -> dict:
    """Copy what the user has open into a new sandbox, and start a headless serve on it.

    `live` is a Connection, a target ("live", "pid:<n>") or None. `serve_prefix`
    replaces [<live's solvespace-cli>] at the front of the serve command (tests
    use it to run a fake). The name is kept in lower case (see sandbox_name).

    The sandbox is given the live one's settings (`config`, each sent with
    `config set`, not journaled), its window's size and its view, and is sent
    `home`; where any of that can't be done, it's said in "warnings". Its
    serve is told never to write the live one's file (`--protect <file>`); a
    solvespace-cli that doesn't know `--protect` is started without it, with a
    warning, and then only SandboxConnection's refusals (live_file_refusal)
    keep the sandbox off that file. The record keeps it as "live_file", and
    whether the serve took it as "protected".
    """
    name = sandbox_name(name)
    d = _sandbox_dir(name)
    if (d / "sandbox.json").exists():
        old = load_sandbox(name)
        if _sandbox_running(old):
            raise SandboxError("sandbox %r already exists (pid %s); close or reset it first"
                               % (name, old.get("pid")))
    if d.exists() and not _remove_dir(d):  # left by one that's stopped, or half made
        raise SandboxError("couldn't clear %s, left by an earlier sandbox %r (a file in it "
                           "may be held open); nothing was copied" % (d, name))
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
        # And its settings, which the sandbox is given: what's typed is read
        # in the units shown, for one.
        settings = None
        try:
            settings = read_config(conn)
            if settings is None:
                warnings.append("the SolveSpace the user has open doesn't know `config` (an "
                                "older one?), so the sandbox has the default settings; its "
                                "units, and so what's typed, may differ")
        except ConnectionLost:
            raise
        except BridgeError as e:
            warnings.append("couldn't read the live settings (%s), so the sandbox has the "
                            "default ones; its units may differ" % e.error)
        # And the poses ticked and the branch flips found, which aren't saved
        # with the copy: what copy-pose-to-ticked and make-branch-flip act on.
        session = None
        try:
            session = read_session(conn)
        except ConnectionLost:
            raise
        except BridgeError as e:
            warnings.append("couldn't read the live poses ticked and branch flips found (%s), "
                            "so the sandbox has none" % e.error)
        d.mkdir(parents=True, exist_ok=True)
        if os.name != "nt":
            os.chmod(sandboxes_dir(), 0o700)
        copy = (d / copy_name(live_file)).absolute()
        if copy.exists():
            # Not over what was there (snapshot refuses to, unless told).
            try:
                copy.unlink()
            except OSError:
                pass  # then snapshot is told to overwrite it, or says why not
        snap = snapshot_to(conn, str(copy))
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
    # The user's own file, which the sandbox is never to write, even told to
    # overwrite (`--protect`): its copy doesn't link it, so the serve's own
    # check (never the sketch, nor what it links or shows) doesn't cover it.
    # What the live sketch links or shows, the copy links or shows too, and so
    # is the serve's to refuse already.
    protect = [live_file] if live_file else []
    while True:
        extra = [w for p in protect for w in ("--protect", p)]
        extra += ["--size", size] if size else []
        try:
            proc, info = _start_serve(argv + extra, wait, log_path,
                                      optional=(["--size"] if size else []) +
                                               (["--protect"] if protect else []))
            break
        except _UnknownOption as u:
            if u.option == "--size":
                size = None
                warnings.append("this solvespace-cli doesn't know `serve --size` (an older "
                                "one?), so the sandbox's window is the default size, not the "
                                "live one's; the mouse's points may pick differently in it")
            else:
                warnings.append("this solvespace-cli doesn't know `serve --protect` (an older "
                                "one?), so the sandbox's serve doesn't itself refuse to write "
                                "over the live file, %s; this tool refuses, before sending "
                                "them, a snapshot, screenshot, export or file answer naming it"
                                % live_file)
                protect = []

    rec = {"name": name, "pid": proc.pid, "started": getattr(proc, "started", None),
           "port": info["port"], "token": info["token"],
           "base_hash": base_hash, "live_pid": live_pid, "file": str(copy),
           "live_file": live_file or None, "protected": bool(protect),
           "size": size, "journal": [], "numbers": [], "next_number": 1,
           "floor": {"undo": 0, "redo": 0}}
    with journal_lock(name):  # a tool may be at it already, by the discovery file
        _save_sandbox(rec)

    # With the live settings and view, so that what's typed is read the same
    # and the mouse's points land on the same things (not journaled; neither
    # is). Then started as `home` has it, as apply starts the live one, so
    # that a click recorded by a link's text and n finds the same link in
    # both (not journaled either); and where its undo history is then, the
    # floor its journal begins at. Then check that the copy, loaded, is what
    # was copied: if it isn't, apply will refuse (or replay onto something
    # different), so say so now.
    out = _public_sandbox(rec)
    try:
        with _connect_sandbox(name, timeout, journal=False) as s:
            if settings:
                warnings += _copy_settings(s, settings)
            if session:
                try:
                    s.call("session", "set", session["state"])
                except ConnectionLost:
                    raise
                except BridgeError as e:
                    warnings.append("the sandbox wasn't given the live poses ticked and branch "
                                    "flips found (%s), so it has none; apply will refuse it if "
                                    "the live one has any" % e.error)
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
            # Its settings as they are now, given the live one's: what the
            # journal begins with, which the live one's are compared with at
            # apply (the sandbox's own may be changed meanwhile, by what's
            # recorded, as `command dimensions-in-inches`, and by what isn't,
            # as `view set perspective`).
            try:
                start_settings = read_config(s)
            except ConnectionLost:
                raise
            except BridgeError:
                start_settings = None
            try:
                start_session = read_session(s)
            except ConnectionLost:
                raise
            except BridgeError:
                start_session = None
            _set_start(name, state_snapshot(s.call("state")), start_settings, start_session)
            out["matches_live"] = s.call("fingerprint").get("hash") == base_hash
    except (BridgeError, AttributeError) as e:
        out["matches_live"] = None
        out["note"] = "couldn't fingerprint the sandbox: %s" % e
    if warnings:
        out["warnings"] = warnings
    return out


def _sandbox_look(name: str, timeout: float) -> tuple[dict | None, dict | None, str | None]:
    """(the sandbox's settings, its `state`, None); None for either that
    couldn't be read, and then why, last."""
    try:
        with _connect_sandbox(name, timeout, journal=False) as s:
            st = s.call("state")
            got = read_config(s)
    except BridgeError as e:
        return None, None, "couldn't read the sandbox's state and settings (%s)" % e.error
    st = st if isinstance(st, dict) else None
    if got is None:
        return None, st, "the sandbox's SolveSpace doesn't know `config` (an older one?)"
    return got, st, None


def _sweep_ended(conn: Connection, meanwhile: Any = None, most: float | None = None) -> None:
    """Once the live SolveSpace's design sweep isn't running, as `state` says
    (at once, for a server that doesn't say), asked again as SWEEP_WAIT says;
    `meanwhile()` called as it waits. Raises BridgeError if it's still running
    after `most` s (SWEEP_WAIT if not given)."""
    most = SWEEP_WAIT if most is None else most
    started = time.monotonic()
    pause = SWEEP_FIRST
    while True:
        st = conn.call("state")
        if not (isinstance(st, dict) and st.get("sweeping") is True):
            return
        waited = time.monotonic() - started
        if waited >= most:
            raise BridgeError("the design sweep was still running after %.0f s; what came "
                              "after it in the sandbox, as it ran to its end, would be done "
                              "while it's still running" % waited)
        if meanwhile:
            meanwhile()
        time.sleep(min(pause, max(0.0, most - waited)))
        pause = min(pause * 2, BUSY_MOST)


def _asked_till_free(conn: Connection, step: Sequence[str], drawing_too: bool, tries: dict,
                     answers: Sequence[str] | None = None) -> Any:
    """conn.call(*step), asked again while it's refused because the user's
    busy (see user_busy), for up to BUSY_RETRY s, the connection kept open;
    `tries` given "refused" (how many times) and "waited" (s). A refusal drops
    what answer-next gave for it, so `answers`, the answer-next it came after,
    is sent again before it's asked again. The last refusal is raised, if
    it's refused still."""
    start = time.monotonic()
    delay = BUSY_FIRST
    tries.setdefault("refused", 0)
    while True:
        try:
            result = conn.call(step[0], *step[1:])
            tries["waited"] = time.monotonic() - start
            return result
        except ConnectionLost:
            raise
        except BridgeError as e:
            left = start + BUSY_RETRY - time.monotonic()
            tries["waited"] = time.monotonic() - start
            if not user_busy(e.error, drawing_too) or left <= 0:
                raise
            tries["refused"] += 1
            time.sleep(min(delay, left))
            delay = min(delay * 2, BUSY_MOST)
            if answers:
                conn.call(answers[0], *answers[1:])


# How long an apply that's said it's applying (see _mark_applying) may go
# without saying so again, before it's taken to have stopped, whatever its
# pid: it says so again as it goes, every APPLYING_REFRESH s at most, between
# steps and before batch-end, each of which may be asked for BUSY_RETRY s
# and answered within the connection's timeout. ("longest" in what it
# records, for one whose timeout is longer.)
APPLYING_LONGEST = 300.0
APPLYING_REFRESH = 10.0


def _applying_refusal(name: str, rec: dict) -> str | None:
    """Why a sandbox isn't applied as an apply of it is, or was, going on:
    one began its batch on the live SolveSpace, and hasn't recorded since
    what it did (as it does with the steps it replayed taken out of the
    journal, or with the journal kept as it failed, or refused before a step
    was sent). If that apply is still going, in a process that's running,
    it's to be waited for; if not, it stopped between the two, and its steps
    may have been applied: the sandbox is marked diverged, so that they
    aren't applied twice."""
    a = rec.get("applying")
    if not isinstance(a, dict):
        return None
    n = len(a.get("numbers") or [])
    at = a.get("at")
    longest = a.get("longest") if _num(a.get("longest")) else APPLYING_LONGEST
    recent = _num(at) and time.time() - at < longest
    if a.get("pid") != os.getpid() and recent and process_is(a.get("pid"), a.get("started")):
        return ("another apply of sandbox %r (pid %s) is applying it to the live SolveSpace "
                "now; nothing was applied: apply again once it's done" % (name, a.get("pid")))
    why = ("an apply (pid %s) began its batch on the live SolveSpace, to replay %d step(s), "
           "and stopped before it recorded what it had done: they may have been applied "
           "already" % (a.get("pid"), n))
    _mark_diverged(name, why)
    return why


def _mark_applying(name: str, mark: dict) -> str | None:
    """Recorded as soon as the live batch has begun, and again as the apply
    goes on (its "at" now): an apply's replaying the steps `mark` names (see
    _applying_refusal). None, or a warning if it couldn't be."""
    mark["at"] = round(time.time(), 3)
    try:
        with journal_lock(name):
            rec = load_sandbox(name)
            rec["applying"] = dict(mark)
            _save_sandbox(rec)
    except (SandboxError, OSError) as e:
        return ("couldn't record that the sandbox was being applied (%s); were this apply to "
                "stop before it's done, a later one couldn't tell its steps were applied" % e)
    return None


def _clear_applying(name: str, mark: dict) -> None:
    """The apply that recorded `mark` has said what it did (refused before
    any step, or failed with the journal kept): "applying" taken away, if
    it's still that one's."""
    try:
        with journal_lock(name):
            rec = load_sandbox(name)
            a = rec.get("applying")
            if isinstance(a, dict) and a.get("id") == mark.get("id"):
                rec.pop("applying")
                _save_sandbox(rec)
    except (SandboxError, OSError):
        pass  # left: the next apply takes the sandbox for diverged, never applies twice


def sandbox_apply(name: str, force: bool = False, live: Any = None,
                  timeout: float = DEFAULT_TIMEOUT) -> dict:
    """Replay a sandbox's journal onto the user's SolveSpace, as one undoable step.

    All of it over one connection (`live`'s, if it's a Connection), in this
    order: `batch-begin` first, so that nothing changes the sketch from then
    on but this; then `fingerprint`, compared with what was copied, and
    `config`, compared with the settings the sandbox's journal began with
    (kept in sandbox.json as it's made and after each apply; the sandbox's own
    may have changed since, by what's recorded and will be replayed, as
    `command dimensions-in-inches`, or by what isn't, as `view set
    perspective`); then `home`, every step, `state`, `batch-end`,
    `fingerprint` and `config`. The server keeps a batch, and what answer-next
    gives, for the connection they're sent on. (With nothing recorded, there's
    no batch: only the comparisons.)

    Refused, the batch ended and nothing applied, if the user's sketch has
    changed since it was copied, or its settings differ from those the
    journal began with (said which), unless `force`; and, whatever `force`
    is: if the sandbox has diverged (a change sent to it got no answer, or was
    refused but changed it all the same, or couldn't be recorded; or an apply
    before this was forced, or didn't leave the two the same, or stopped
    after ending its batch and before it recorded so); and if the sandbox has
    a line or curve being drawn, as its journal ends mid-line (finish it there
    first, with `key esc` or a right-press, which are recorded). A server
    without `config` (an older one) has its settings left uncompared, with a
    warning.

    batch-begin, the `home` before the replay, a step, or batch-end, refused
    because the user is dragging something (batch-end: or as "a line or curve
    is being drawn") is asked again, for up to BUSY_RETRY s each, the
    connection kept open; said in "warnings". batch-end refused still is left
    to the server: the batch ends as the connection does, once the user's
    done.

    As soon as its batch has begun, the apply records that it's applying
    ("applying" in sandbox.json, said again as it goes on), and takes it away
    as it records what it did: the steps it replayed taken out of the
    journal; or the journal kept, as it was refused before a step was sent,
    or a step failed. An apply that finds one left by an apply that has
    stopped (an interrupt during the replay, say) marks the sandbox diverged
    rather than apply it twice; one by an apply still going is refused.

    Raises ApplyError at the first step that fails there. Afterwards the
    sandbox is sent `home` too (not recorded), so that what's recorded next
    starts where the next apply will start the live one; `sandbox_home` in the
    result says whether it went. The steps replayed are taken out of the
    journal by their numbers (any recorded meanwhile stay); the journal's undo
    floor is the sandbox's depth then, and its settings the sandbox's. "match"
    is whether the live sketch and the sandbox, and their settings, are then
    the same. An apply that was forced, or after which they aren't, or the
    sandbox can't be fingerprinted, marks the sandbox diverged.
    """
    name = sandbox_name(name)
    rec = load_sandbox(name)
    if rec.get("diverged"):
        raise SandboxError(
            "sandbox %r may no longer be what its journal says (%s), so it can't be applied; "
            "nothing was applied. `sandbox reset %s` copies what's open again (and drops "
            "what was recorded)." % (name, rec["diverged"], name))
    why = _applying_refusal(name, rec)
    if why:
        if "is applying it to the live SolveSpace now" in why:
            raise SandboxError(why)
        raise SandboxError(
            "sandbox %r can't be applied: %s; nothing was applied. `sandbox reset %s` copies "
            "what's open again (and drops what was recorded)." % (name, why, name))
    journal = list(rec.get("journal") or [])
    numbers = list(rec["numbers"])
    if live is None:
        lp = rec.get("live_pid")
        live = "pid:%s" % lp if lp and find_instance(lp) else "live"
    box_settings, box_state, look_note = _sandbox_look(name, timeout)
    if journal and is_drawing(box_state):
        raise SandboxError(
            "sandbox %r has a line or curve being drawn (pending %s), its journal ending in the "
            "middle of it: replayed, the live SolveSpace would be left drawing it as the batch "
            "ends. Finish it in the sandbox first: `key esc` takes it away, a right-press "
            "(`context-menu <x> <y> <z>`) ends it where it is, and either is recorded. Nothing "
            "was applied." % (name, box_state.get("pending")))
    start_settings = rec.get("config") if isinstance(rec.get("config"), dict) else box_settings
    conn, ours = _live_connection(live, timeout)
    messages: list[str] = []
    codes: list[str | None] = []  # one for each of messages
    warnings: list[str] = []
    if look_note and journal and box_state is None:
        warnings.append(look_note + ", so whether its journal ends with a line being drawn "
                        "wasn't checked")

    def heard() -> None:
        messages.extend(conn.last_messages)
        codes.extend(aligned_codes(conn.last_codes, len(conn.last_messages)))

    failure = None
    applied = 0
    folded = None
    begun = False
    end_messages: list[str] = []
    changed = False
    differences: list[str] = []
    session_differs: str | None = None
    start_session: dict | None = None
    live_session_after: dict | None = None
    live_pid = None
    new_hash = None
    live_after = None
    live_note = None
    # What's recorded in sandbox.json, as soon as the live batch has begun,
    # while this apply goes on: so that one stopped meanwhile (by an
    # interrupt, say) is caught by the next apply, not applied twice.
    mark: dict = {"id": secrets.token_hex(6), "numbers": list(numbers), "pid": os.getpid(),
                  "started": process_start_time(os.getpid()),
                  "longest": max(APPLYING_LONGEST, 3.0 * (BUSY_RETRY + 2.0 * timeout))}
    marked = False
    marked_at = 0.0
    steps_sent = False

    def still_applying() -> None:
        # Said again as it goes on, so that it isn't taken to have stopped.
        nonlocal marked_at
        if marked and time.monotonic() - marked_at > APPLYING_REFRESH:
            marked_at = time.monotonic()
            _mark_applying(name, mark)

    def busy_said(what: str, tries: dict) -> None:
        if tries.get("refused"):
            warnings.append("%s was refused %d time(s), as the user was dragging something, "
                            "and done after %.1f s" % (what, tries["refused"],
                                                       tries.get("waited", 0.0)))

    def end_batch() -> None:
        # Answered {"folded": <steps>}, or "done" by an older server; its
        # messages say if the undo history couldn't hold it all, and so it
        # can't all be undone in one step: a warning. Asked again while the
        # user is dragging, or drawing, which it would fold in half done.
        nonlocal folded, end_messages
        tries: dict = {}
        try:
            still_applying()
            end = _asked_till_free(conn, ["batch-end"], True, tries)
            if isinstance(end, dict) and _num(end.get("folded")):
                folded = int(end["folded"])
            end_messages = ["batch-end: " + m for m in
                            coded_lines(conn.last_messages, conn.last_codes)]
            if tries.get("refused"):
                end_messages.insert(0, "batch-end was refused %d time(s), as the user was busy "
                                       "with the live SolveSpace, and went through after %.1f s"
                                    % (tries["refused"], tries.get("waited", 0.0)))
        except BridgeError as e:
            gone = isinstance(e, ConnectionLost) or conn._sock is None
            if gone:
                end_messages = ["batch-end failed: %s (the batch ends, folded, as the "
                                "connection does)" % e]
            elif user_busy(e.error, True):
                end_messages = ["batch-end was refused for %.0f s, the user being busy with the "
                                "live SolveSpace (%s): %s" % (
                                    tries.get("waited", 0.0), e.error,
                                    "the batch is left to end, folded into one step, as this "
                                    "connection closes; the live SolveSpace ends it then, once "
                                    "they've let go, or finished what they're drawing" if ours
                                    else "the batch is still open on the connection given; end "
                                    "it there (batch-end) once they're done")]
            else:
                end_messages = ["batch-end failed: %s" % e]

    try:
        live_pid = conn.instance.get("pid") or (conn.hello or {}).get("pid")
        try:
            if journal:
                # The batch is this connection's: begun, compared in, replayed
                # into and ended on it, with every answer-next and the request
                # after it, so that each finds the answers it was given; and
                # begun first, so that what's compared is what's replayed onto.
                # (Were the connection lost, the server would end the batch,
                # folded, itself.) Asked again while the user's dragging.
                tries: dict = {}
                try:
                    _asked_till_free(conn, ["batch-begin"], False, tries)
                except BridgeError as e:
                    raise SandboxError("couldn't begin a batch on the live SolveSpace (%s); "
                                       "nothing was applied" % e.error,
                                       e.messages, code=e.code, codes=e.codes) from e
                begun = True
                heard()
                busy_said("batch-begin", tries)
                # Asked again now that the batch is this one's: another apply
                # may have begun, or finished, since the record was read.
                again = load_sandbox(name)
                why = _applying_refusal(name, again)
                if why or again.get("diverged") or list(again.get("numbers") or []) != numbers:
                    raise SandboxError(
                        "sandbox %r changed as this apply began (%s); nothing was applied"
                        % (name, why or again.get("diverged") or "its journal changed"))
                w = _mark_applying(name, mark)
                if w:
                    warnings.append(w)
                else:
                    marked, marked_at = True, time.monotonic()
            live_hash = conn.call("fingerprint")["hash"]
            changed = live_hash != rec.get("base_hash")
            live_settings = read_config(conn)
            if live_settings is None:
                warnings.append("the SolveSpace the user has open doesn't know `config` (an "
                                "older one?), so its settings weren't compared with the "
                                "sandbox's; units and the like may differ")
            elif start_settings is None:
                warnings.append(look_note + ", so they weren't compared with the live "
                                "ones; units and the like may differ")
            else:
                differences = config_differences(live_settings, start_settings)
            # The poses ticked and the branch flips found, as the journal began
            # with them: what's replayed acts on those.
            if isinstance(rec.get("session"), dict):
                start_session = rec["session"]
            if start_session is not None:
                live_session = read_session(conn)
                if live_session is not None:
                    session_differs = session_difference(live_session, start_session)
            if (changed or differences or session_differs) and not force:
                why = []
                if changed:
                    why.append("the sketch open in SolveSpace (pid %s) has changed since "
                               "sandbox %r was copied from it, so what was recorded in the "
                               "sandbox may not mean the same there" % (live_pid, name))
                if differences:
                    why.append("the settings differ from those the sandbox's journal began "
                               "with, so what was recorded (as what's typed, in the units "
                               "shown) may not mean the same there: " + "; ".join(differences))
                if session_differs:
                    why.append("the poses ticked or the branch flips found differ from those "
                               "the sandbox's journal began with, so what was recorded (as "
                               "copy-pose-to-ticked, or make-branch-flip) may act on others "
                               "there: " + session_differs)
                raise SandboxError(
                    "%s; nothing was applied. Apply with force to do it anyway, or reset the "
                    "sandbox to copy what's open now." % "; and ".join(why))
            if journal:
                # As the sandbox was when it was made: nothing selected,
                # nothing pending, the windows at their first screens.
                tries = {}
                try:
                    w = _send_home(conn, tries)
                except BridgeError as e:
                    raise SandboxError("couldn't put the live SolveSpace at its home screen "
                                       "before applying (%s); nothing was applied" % e.error,
                                       e.messages, code=e.code, codes=e.codes) from e
                heard()
                busy_said("home", tries)
                if w:
                    warnings.append(w)
                for i, step in enumerate(journal, 1):
                    tries = {}
                    before = journal[i - 2] if i > 1 and journal[i - 2][:1] == ["answer-next"] \
                        else None
                    still_applying()
                    steps_sent = True
                    try:
                        if is_settle_step(step):
                            # Not sent: the live sweep's waited for instead.
                            _sweep_ended(conn, still_applying)
                        else:
                            _asked_till_free(conn, step, False, tries, before)
                    except BridgeError as e:
                        failure = (i, step, e)
                        break
                    heard()
                    applied += 1
                    busy_said("step %d (%s)" % (i, " ".join(quote_arg(a) for a in step)),
                              tries)
                if failure is None:
                    # Not drawing, as the sandbox wasn't: else the user is, or
                    # the replay wasn't faithful; batch-end, refused while "a
                    # line or curve is being drawn", is asked again meanwhile.
                    try:
                        st = conn.call("state")
                    except ConnectionLost:
                        raise
                    except BridgeError:
                        st = None
                    if is_drawing(st):
                        warnings.append(
                            "after the replay the live SolveSpace has a line or curve being "
                            "drawn (pending %s), which the sandbox hadn't: the user's, or the "
                            "replay wasn't faithful; batch-end, if it's refused as a line or "
                            "curve is being drawn, is asked again for up to %g s"
                            % (st.get("pending"), BUSY_RETRY))
        finally:
            if begun:
                end_batch()
        warnings += end_messages
        if failure:
            i, step, e = failure
            sent = " ".join(quote_arg(a) for a in step)
            if isinstance(e, ConnectionLost):
                done = ("so it may or may not have been done; %s, as one step Undo takes back, "
                        "with it if it was" % ("nothing before it was changed" if applied == 0
                                               else "the %d step(s) before it were applied"
                                               % applied))
                text = ("step %d of %d (%s) got no answer from the live SolveSpace (%s), %s. "
                        "The journal is kept." % (i, len(journal), sent, e.error, done))
            else:
                done = ("nothing was changed" if applied == 0 else
                        "the %d step(s) before it were applied, as one step Undo takes back"
                        % applied)
                text = ("step %d of %d (%s) failed on the live SolveSpace: %s; %s. "
                        "The journal is kept." % (i, len(journal), sent, e.error, done))
            raise ApplyError(text, warnings + messages + e.messages, step=i, request=step,
                             applied=applied, code=e.code,
                             codes=[None] * len(warnings) + codes + e.codes)
        try:
            new_hash = conn.call("fingerprint")["hash"]
            live_after = read_config(conn)
            if start_session is not None:
                live_session_after = read_session(conn)
        except BridgeError as e:
            live_note = "couldn't look at the live SolveSpace after applying (%s)" % e.error
    except Exception as e:
        # What it did is said: refused before a step was sent, or a step
        # failed, the journal kept (and the live sketch changed, if any was
        # applied, which the next apply's fingerprint sees). Not so for what
        # stopped it otherwise once a step was sent (the connection lost
        # after the replay, say), nor for an interrupt: left, so that the next
        # apply takes it for diverged rather than applying it twice.
        if marked and (not steps_sent or isinstance(e, ApplyError)):
            _clear_applying(name, mark)
        raise
    finally:
        if ours:
            conn.close()
    forced = bool(force and (changed or differences or session_differs))

    # The sandbox to its home too, as the live one is sent before the next
    # apply: so that what's recorded next is recorded from where it will be
    # replayed from. Not recorded; it changes no sketch, so after the
    # fingerprint. Where its undo history is then is the next journal's
    # floor, and its settings what the next journal begins with.
    sandbox_hash = None
    sandbox_home = False
    floor = None
    box_after = None
    box_session_after = None
    note = None
    try:
        with _connect_sandbox(name, timeout, journal=False) as s:
            sandbox_hash = s.call("fingerprint")["hash"]
            box_after = read_config(s)
            try:
                box_session_after = read_session(s)
            except ConnectionLost:
                raise
            except BridgeError:
                box_session_after = None
            try:
                w = _send_home(s)
            except BridgeError as e:
                w = "couldn't send the sandbox home after applying (%s); what's recorded " \
                    "next may not replay as it was done" % e.error
            if w:
                warnings.append(w)
            else:
                sandbox_home = True
            floor = state_snapshot(s.call("state"))
    except BridgeError as e:
        note = "couldn't fingerprint the sandbox: %s" % e
    after_differ = (config_differences(live_after, box_after)
                    if live_after is not None and box_after is not None else [])
    session_after_differs = (session_difference(live_session_after, box_session_after)
                             if live_session_after is not None and box_session_after is not None
                             else None)
    match = (sandbox_hash is not None and new_hash is not None and sandbox_hash == new_hash
             and not after_differ and not session_after_differs)

    diverged = None
    if forced:
        diverged = ("apply was forced (%s), so the sandbox isn't a copy of what the user has "
                    "open" % "; ".join((["the live sketch had changed"] if changed else []) +
                                       (["settings differ: " + "; ".join(differences)]
                                        if differences else []) +
                                       ([session_differs] if session_differs else [])))
    elif sandbox_hash is None:
        diverged = ("after apply the sandbox couldn't be fingerprinted (%s), so it can't be "
                    "told to be what the user has open" % note)
    elif new_hash is None:
        diverged = ("after apply the live sketch couldn't be fingerprinted (%s), so it can't be "
                    "told to be what the sandbox is" % live_note)
    elif sandbox_hash != new_hash:
        diverged = "after apply the live sketch and the sandbox differ: the replay wasn't faithful"
    elif after_differ:
        diverged = ("after apply the live settings and the sandbox's differ (%s): what changed "
                    "them in the sandbox wasn't all recorded (as `view set perspective`, which "
                    "isn't)" % "; ".join(after_differ))
    elif session_after_differs:
        diverged = ("after apply the live poses ticked or branch flips found and the sandbox's "
                    "differ (%s): the replay wasn't faithful" % session_after_differs)
    try:
        with journal_lock(name):
            rec = load_sandbox(name)
            done = set(numbers)  # replayed; anything recorded meanwhile stays
            keep = [(s, n) for s, n in zip(rec["journal"], rec["numbers"]) if n not in done]
            rec["journal"] = [s for s, _ in keep]
            rec["numbers"] = [n for _, n in keep]
            if new_hash is not None:
                rec["base_hash"] = new_hash
            rec["live_pid"] = live_pid
            if floor is not None:
                rec["floor"] = {"undo": int(floor["undo"]), "redo": int(floor["redo"])}
            if box_after is not None:
                rec["config"] = box_after
            if box_session_after is not None:
                rec["session"] = box_session_after
            rec.pop("applying", None)
            if diverged and not rec.get("diverged"):
                rec["diverged"] = diverged
            _save_sandbox(rec)
    except (SandboxError, OSError) as e:
        # The steps were applied, but the journal still has them.
        _mark_diverged_now(name, "applied to the live SolveSpace, but the journal couldn't be "
                                 "updated after (%s): it still has what was applied" % e)
        raise SandboxError("sandbox %r was applied, but its journal couldn't be updated after "
                           "(%s), so it's marked diverged: `sandbox reset %s` copies what's "
                           "open again" % (name, e, name)) from e

    out = {"sandbox": name, "applied": len(journal), "live_pid": live_pid,
           "forced": forced, "live_hash": new_hash,
           "sandbox_hash": sandbox_hash, "match": match,
           "sandbox_home": sandbox_home,
           "messages": messages, "codes": codes}
    if folded is not None:
        out["folded"] = folded
    if differences:
        out["settings_differ"] = differences
    if after_differ:
        out["settings_differ_after"] = after_differ
    if session_differs:
        out["session_differ"] = session_differs
    if session_after_differs:
        out["session_differ_after"] = session_after_differs
    if warnings:
        out["warnings"] = warnings
    if diverged:
        out["diverged"] = diverged
    if note or live_note:
        out["note"] = "; ".join(n for n in (live_note, note) if n)
    elif not match:
        out["note"] = ("the live %s and the sandbox's now differ" % (
                           "sketch" if sandbox_hash != new_hash else
                           "settings" if after_differ else
                           "poses ticked or branch flips found") +
                       (" (expected: the live sketch had changed and apply was forced)"
                        if forced and changed else "; the replay wasn't faithful") +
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
            continue  # not a sandbox's (or a name that isn't usable any more)
    return out


def sandbox_journal(name: str) -> dict:
    name = sandbox_name(name)
    rec = load_sandbox(name)
    out = {"name": name, "base_hash": rec.get("base_hash"), "live_pid": rec.get("live_pid"),
           "journal": rec["journal"]}
    if rec.get("diverged"):
        out["diverged"] = rec["diverged"]
    return out


def sandbox_close(name: str) -> dict:
    """Stop a sandbox's serve (if it's still running) and delete its directory.

    It's stopped only if it's still the process that was started: the pid and
    its start time, as recorded then, must both be its, so that a process
    given the pid since is never stopped. (Where the start time couldn't be
    told, it's asked to quit, but never killed.)
    """
    name = sandbox_name(name)
    d = _sandbox_dir(name)
    rec = load_sandbox(name)
    pid = rec.get("pid")
    was_running = _sandbox_running(rec)
    if was_running:
        try:
            with Connection(rec["port"], rec["token"], timeout=10) as c:
                c.call("quit")
        except BridgeError:
            pass  # already going, or not ours to talk to
        if pid != os.getpid():
            deadline = time.monotonic() + 5.0
            while _sandbox_running(rec) and time.monotonic() < deadline:
                time.sleep(0.2)
            # Still there: kill it, if it's still the process that was
            # started (by its start time), not one given its pid since.
            if _sandbox_running(rec):
                _terminate(pid, rec.get("started"))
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
    """Close the sandbox (if there is one) and copy what's open again: which
    is also how one that has diverged is made usable again."""
    name = sandbox_name(name)
    try:
        rec = load_sandbox(name)
    except SandboxError:
        rec = None
    if rec is not None:
        if live is None and rec.get("live_pid") and find_instance(rec["live_pid"]):
            live = "pid:%s" % rec["live_pid"]
        sandbox_close(name)
    return sandbox_new(name, live, **kw)
