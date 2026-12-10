"""An MCP server (stdio) that lets a model see and change a running SolveSpace.

Register it with Claude Code:

    claude mcp add solvespace -- <path to python> <path to>/slvs_mcp.py

It speaks JSON-RPC 2.0, one message per line, on stdin/stdout; it logs only to
stderr. Each tool call opens its own connection over the bridge (see
slvs_bridge.py and developer_docs/bridge-protocol.md).

The server keeps what `answer-next` gives for the connection it came on, for
that connection's next request; so solvespace_answer_next sends nothing: the
answers are kept here, for their target, and sent with the next tool call on
that target, just before its request, on its connection (and let go then,
whether a dialog took them or not). The tools that may raise dialogs also take
`answers` themselves.
"""
from __future__ import annotations

import base64
import json
import logging
import os
import shutil
import sys
import tempfile
import traceback
from typing import Any, Callable

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import slvs_bridge as sb  # noqa: E402

log = logging.getLogger("slvs_mcp")

SERVER_NAME = "solvespace"
SERVER_VERSION = "0.1.0"
PROTOCOL_VERSIONS = ("2024-11-05", "2025-03-26", "2025-06-18")
LATEST_PROTOCOL = "2025-06-18"

INSTRUCTIONS = """\
These tools see and change a SolveSpace (a parametric 2D/3D CAD program) that is \
running on this computer, usually the one the user has open.

- Everything in a sketch is named by a handle `kind:hex`, as in the .slvs file: \
`e:30004` an entity (point, line, arc, workplane...), `c:1f` a constraint \
(dimensions are constraints), `g:2` a group, `r:3` a request, `p:30010` a parameter.
- "What the user has selected" (or is pointing at) is solvespace_selection. Start \
from solvespace_state to see what's open.
- Changes you make (selecting, menu commands, dimension values, dragging points) are \
made as the user would make them, and each can be undone by the user with Edit -> Undo.
- Prefer actions: solvespace_actions lists, by name, what the Property Browser's and the \
motion window's edit boxes and links do, and solvespace_act does one at once (e.g. \
rename-group with args ["g:2", "arm"]): direct, checked as the user's typing would be, \
and not dependent on what the screen shows. For an edit box with no action yet \
(edit:<meaning> in the list), solvespace_edit. Click and type only for what has neither. \
solvespace_operations says, for every link (or one, by its id), how it's done by name.
- The Property Browser and the motion window can be used as the user uses them: \
solvespace_textwindow shows one, with its clickable links; solvespace_click_link clicks \
one (teach pose, edit, toggles, group settings, tabs), best by its id from \
solvespace_textwindow's links (as activate-group:2: what it does, the same whatever the \
language or layout), rather than its text; if that opens an edit box, \
solvespace_type types into it. A question a click would ask is cancelled unless it's \
given answers: pass answers (e.g. ["yes"]) to the call itself, or call \
solvespace_answer_next just before it on the same target. solvespace_home starts from \
nothing selected \
and the windows at their first screens. solvespace_tips, solvespace_hover_link, \
solvespace_icons and solvespace_click_icon do the rest of what the mouse does there; \
solvespace_scrub drags along the motion window's timing plots.
- File dialogs: Save, Save As, exports, import and link work through solvespace_command \
given the file as an answer, "file:<full path>" (e.g. solvespace_command name \
export-surfaces, answers ["file:C:/out/part.step"]; or solvespace_answer_next first). \
Without a file answer the file dialog is cancelled. Only Exit is left to the user; New \
and Open ask first if what's open isn't saved, and do nothing unless answered "no" (don't \
save) or "yes" (save first); never during a batch. Answers are for the one call they go with (or, from solvespace_answer_next, the \
next call on that target), and let go after it: any no dialog took are reported as \
"answer-next-not-taken: answer-next: not taken: ...".
- The mouse and keys work over the sketch: solvespace_mouse moves, clicks, double-clicks \
or drags at points given in mm in the sketch (not pixels), turns the wheel, strokes a \
path, draws a selection box, drags a dimension's label, or strokes the push brush; \
solvespace_key presses a key. \
To draw, start a tool with solvespace_command (e.g. line-segment), click the points, then \
key esc. A new dimension opens a value box on the sketch (editing: c:N): solvespace_type \
window sketch, or key esc. solvespace_context_menu lists, or chooses from, the menu the \
right button opens at a point.
- solvespace_view reads or changes the view (fit, top/front/iso..., rotate, zoom, center, \
or set exactly). Changing it moves the USER's view, isn't undoable and isn't recorded in a \
sandbox; screenshot with fit doesn't need it.
- To follow along with the user, solvespace_wait blocks until they change the selection, \
the sketch, the view or what the Property Browser shows (or the time is up), and says \
what changed; call it again to keep following.
- Big sketches: solvespace_count counts entities, constraints or requests without \
listing them; solvespace_list pages with limit and offset.
- What SolveSpace says (errors, messages, questions) comes with a code, as \
"<code>: <text>", e.g. bad-selection-for-horizontal-vertical-constraint; a failed call's \
text starts with its code. Codes are stable across languages: go by the code, not the \
words.
- For anything risky or many-stepped, work in a sandbox first: solvespace_sandbox_new \
copies what's open into a SolveSpace with no window, with the same settings (units...), \
window size and view; pass its name as `target` to the other tools; check the result \
(solvespace_state, solvespace_screenshot); then solvespace_sandbox_apply replays what you \
did onto the user's sketch as one undoable step. That includes actions (act and edit), \
clicks on links (replayed by their id, or by their text and n where SolveSpace gives no \
id), typing, answers, the mouse and keys, the right button's presses (with a choice or \
without), undo and redo, scrubs and icon clicks; both start from home, so links are found \
the same in each. Apply is refused if the user's sketch or settings have changed since \
(force overrides), and while the sandbox is left drawing a line (key esc there first). \
A sandbox refuses, before sending: an undo or redo with nothing in its \
journal to undo or redo (one past what was applied already, or a no-op), New and Open, \
and batch-begin/batch-end (apply makes the batch). If a change sent to a sandbox gets no \
answer, or is refused but changes it anyway, or an apply was forced or didn't leave the \
two the same, the sandbox is marked diverged and won't apply until \
solvespace_sandbox_reset copies what's open again. A sandbox runs what SolveSpace \
schedules (playing poses, a walk through the moves, a drag's slices) between requests, as \
it comes due, as the user's does: after something that plays out over time, call \
solvespace_settle, which waits until nothing more is due, before checking the result.
"""

TARGET_PROP = {
    "type": "string",
    "description": ('Which SolveSpace: "live" (the default) is the one the user has open; '
                    'a sandbox name (from solvespace_sandbox_new) is that copy; "pid:<n>" '
                    'picks one by process id when several are open.'),
}
HANDLES_PROP = {
    "type": "array", "items": {"type": "string"}, "minItems": 1,
    "description": "Handles like e:30004, c:1f, g:2, r:3, p:30010.",
}


ANSWERS_PROP = {
    "type": "array", "minItems": 1,
    "items": {"type": "string", "description": "yes, no, ok, cancel, or file:<path>"},
    "description": ("How to answer the dialogs this call would raise, in order: each takes "
                    "the first it can, a message box \"yes\", \"no\", \"ok\" or \"cancel\" "
                    "(one with only OK takes none), a file dialog \"file:<full path>\". Sent "
                    "just before this call's request, on its connection; any no dialog takes "
                    "are reported as answer-next: not taken. Replaces any kept by "
                    "solvespace_answer_next for this target."),
}

# Answers solvespace_answer_next gave, by target (as _target_key has it), for
# the next tool call on that target: the server keeps answers for the
# connection they come on, and each call has a connection of its own.
PENDING_ANSWERS: dict[str, list[str]] = {}


def _target_key(target: Any) -> str:
    """The target as answers are kept for it: "live", "pid:<n>", or a sandbox's
    name in lower case (as it's kept); a target that isn't any, as given."""
    try:
        kind, value = sb.parse_target(target or None)
        if kind == "live":
            return "live"
        if kind == "pid":
            return "pid:%d" % value
        return sb.sandbox_name(value)
    except sb.BridgeError:
        return str(target)


def _answers_arg(args: dict, key: str = "answers") -> list[str]:
    """Answers as given ("yes", ..., "file:<path>"), checked, file paths made
    absolute (from this server's working directory), as they'll be sent."""
    answers = args.get(key)
    if isinstance(answers, str):
        answers = [answers]
    if not isinstance(answers, list) or not answers:
        raise ToolInputError("%s must be a non-empty list of yes, no, ok, cancel or "
                             "file:<path>" % key)
    out = []
    for a in answers:
        try:
            sb.answer_params([a])
        except ValueError:
            raise ToolInputError("each answer is yes, no, ok, cancel or file:<path>, "
                                 "not %r" % (a,))
        out.append("file:" + os.path.abspath(a[5:]) if a.startswith("file:") else a)
    return out


class Ctx:
    """Per tool call: the messages SolveSpace captured along the way, and their
    codes (one for each, None for one without); and the answers to send just
    before its first request, on the same connection."""

    def __init__(self, key: str | None = None) -> None:
        self.messages: list[str] = []
        self.codes: list[str | None] = []
        self.key = key            # the target, as answers are kept for it
        self.answers: list[str] = []  # not sent yet

    def heard(self, messages: list[str], codes: list[Any] | None = None) -> None:
        self.messages += messages
        self.codes += sb.aligned_codes(codes, len(messages))

    def not_taken(self, answers: list[str], why: str) -> None:
        """Answers that were never sent, said as the server says those no dialog took."""
        self.heard(["answer-next: not taken: %s (not sent: %s)" % (a, why) for a in answers],
                   [sb.NOT_TAKEN_CODE] * len(answers))

    def call(self, args: dict, verb: str, *params: Any) -> Any:
        with sb.connect(args.get("target") or "live") as conn:
            # Answers go with this request, on this connection, or not at all.
            answers, self.answers = self.answers, []
            # A failure's messages are the error's, which call_tool adds.
            result = conn.call_answered(answers, verb, *params)
            self.heard(conn.last_messages, conn.last_codes)
            return result


class ToolInputError(Exception):
    pass


class Content(list):
    """What a tool returns when it's MCP content blocks already (an image, say),
    rather than a result to be sent as JSON text; a plain list (groups, list,
    describe...) is a result."""


TOOLS: dict[str, dict] = {}


def tool(name: str, description: str, properties: dict | None = None,
         required: tuple[str, ...] = (), target: bool = True,
         may_be_empty: tuple[str, ...] = (), answers: bool = False) -> Callable:
    """`may_be_empty`: those of `required` that may be "" (a value typed as
    nothing, say), though not left out. `answers`: it may raise dialogs, and
    takes `answers` for them."""
    props = dict(properties or {})
    if answers:
        props["answers"] = ANSWERS_PROP
    if target:
        props["target"] = TARGET_PROP

    def register(fn: Callable[[dict, Ctx], Any]) -> Callable:
        schema: dict[str, Any] = {"type": "object", "properties": props}
        if required:
            schema["required"] = list(required)
        TOOLS[name] = {"name": name, "description": description, "inputSchema": schema,
                       "handler": fn, "required": required, "may_be_empty": may_be_empty,
                       "target": target, "answers": answers}
        return fn
    return register


def _str(args: dict, key: str) -> str:
    v = args.get(key)
    if not isinstance(v, str) or not v:
        raise ToolInputError("%s must be a non-empty string" % key)
    return v


def _handles(args: dict) -> list[str]:
    hs = args.get("handles")
    if isinstance(hs, str):
        hs = [hs]
    if not isinstance(hs, list) or not hs or not all(isinstance(h, str) and h for h in hs):
        raise ToolInputError("handles must be a non-empty list of handle strings")
    return hs


# --- seeing -----------------------------------------------------------------

@tool("solvespace_instances",
      "List the SolveSpaces running on this computer with the bridge turned on (pid, "
      "whether headless, file, version), and the sandboxes. Use when another tool says "
      "there are none or several.", target=False)
def _instances(args: dict, ctx: Ctx) -> Any:
    return {"instances": [sb.public_instance(i) for i in sb.list_instances()],
            "sandboxes": sb.sandbox_list()}


@tool("solvespace_state",
      "What's open in SolveSpace: the file and whether it's unsaved, the active group "
      "and workplane, what the mouse is doing, whether a dialog is up, counts of groups, "
      "entities and constraints, undo/redo depth, and the active group's solve result "
      "and degrees of freedom. A good first call.")
def _state(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "state")


@tool("solvespace_selection",
      "What the user has selected in SolveSpace right now, and what the mouse is hovering "
      "over: {selected: [item...], hover: item or null}. Each item is {h, kind, type, "
      "desc, group}. Use this whenever the user says 'this', 'these' or 'the selected...'.")
def _selection(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "selection")


@tool("solvespace_describe",
      "Everything about some things, by handle: an entity's points and their positions in "
      "mm, its parameters and values; a constraint's entities, its value as shown and as "
      "held, whether it's a reference dimension, its alias; a group's type, solve result "
      "and degrees of freedom.",
      {"handles": HANDLES_PROP}, required=("handles",))
def _describe(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "describe", *_handles(args))


@tool("solvespace_groups", "Every group in the sketch, in order, in short form.")
def _groups(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "groups")


@tool("solvespace_list",
      "List entities, constraints or requests in short form ({h, kind, type, desc, group}), "
      "optionally only those of one group; at most 1000, or `limit`, starting from the "
      "`offset`th (0 is the first). For a big sketch, solvespace_count first, then page "
      "with limit and offset.",
      {"what": {"type": "string", "enum": ["entities", "constraints", "requests"]},
       "group": {"type": "string", "description": "A group handle like g:2."},
       "limit": {"type": "integer", "minimum": 1},
       "offset": {"type": "integer", "minimum": 0}},
      required=("what",))
def _list(args: dict, ctx: Ctx) -> Any:
    params = _what_group(args)
    if args.get("limit") is not None:
        params += ["limit", _int(args, "limit", 1)]
    if args.get("offset") is not None:
        params += ["offset", _int(args, "offset", 0)]
    return ctx.call(args, "list", *params)


def _what_group(args: dict) -> list[Any]:
    what = _str(args, "what")
    if what not in ("entities", "constraints", "requests"):
        raise ToolInputError("what must be entities, constraints or requests")
    params: list[Any] = [what]
    if args.get("group"):
        params.append(_str(args, "group"))
    return params


@tool("solvespace_count",
      "How many entities, constraints or requests there are (of one group, if given), "
      "without listing them: {n}.",
      {"what": {"type": "string", "enum": ["entities", "constraints", "requests"]},
       "group": {"type": "string", "description": "A group handle like g:2."}},
      required=("what",))
def _count(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "count", *_what_group(args))


WINDOW_PROP = {
    "type": "string", "enum": ["property", "motion"], "default": "property",
    "description": "property: the Property Browser (text window); motion: the motion window.",
}


def _window(args: dict) -> str:
    w = args.get("window") or "property"
    if w not in ("property", "motion"):
        raise ToolInputError("window must be property or motion")
    return w


@tool("solvespace_textwindow",
      "The Property Browser (window property, the default) or the motion window (window "
      "motion), as the user sees it: {window, rows, links, edit}. rows are its lines of "
      "text, check boxes as [ ] / [x], radio buttons as ( ) / (o); links are what can be "
      "clicked, each {row, col, text, n, id} (n: which of the links with that text, from "
      "the top, counting from 1; id: what clicking it does, and to what, as "
      "activate-group:2, which doesn't change with the language, the layout or the "
      "link's text), for solvespace_click_link, best by id; edit is {row, col, value} "
      "while an edit box is open there (type into it with solvespace_type), else null.",
      {"window": WINDOW_PROP})
def _textwindow(args: dict, ctx: Ctx) -> Any:
    if args.get("window"):
        return ctx.call(args, "textwindow", _window(args))
    return ctx.call(args, "textwindow")


@tool("solvespace_commands",
      "Every menu command, as {name, label, menu}; `name` is what solvespace_command takes.")
def _commands(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "commands")


@tool("solvespace_screenshot",
      "A picture of the SolveSpace view as it is now (drawn in software), as a PNG image: "
      "the window's size, unless a size is given. With fit, zoomed to show the whole "
      "sketch, for the picture only; the user's view isn't changed.",
      {"width": {"type": "integer", "minimum": 16, "maximum": 4096},
       "height": {"type": "integer", "minimum": 16, "maximum": 4096},
       "fit": {"type": "boolean", "description": "zoom to fit the whole sketch (default false)"}})
def _screenshot(args: dict, ctx: Ctx) -> Any:
    # A folder of our own, and in it a .png that isn't there yet: the server
    # writes over nothing that's there unless told to, and here nothing is.
    folder = tempfile.mkdtemp(prefix="slvs-shot-")
    path = os.path.join(folder, "view.png")
    try:
        params: list[Any] = [path]
        if args.get("width") or args.get("height"):
            params.append("%dx%d" % (int(args.get("width") or 800), int(args.get("height") or 600)))
        if args.get("fit"):
            params.append("fit")
        ctx.call(args, "screenshot", *params)
        with open(path, "rb") as f:
            data = f.read()
    finally:
        shutil.rmtree(folder, ignore_errors=True)
    return Content([
        {"type": "text", "text": "Screenshot of the SolveSpace view (%d bytes PNG)." % len(data)},
        {"type": "image", "data": base64.b64encode(data).decode("ascii"),
         "mimeType": "image/png"}])


# --- changing -----------------------------------------------------------------

@tool("solvespace_select",
      "Change what's selected in SolveSpace. mode replace (default) selects these and "
      "nothing else; add selects these too; remove unselects them. Menu commands "
      "(solvespace_command) act on the selection.",
      {"handles": HANDLES_PROP,
       "mode": {"type": "string", "enum": ["replace", "add", "remove"], "default": "replace"}},
      required=("handles",))
def _select(args: dict, ctx: Ctx) -> Any:
    verb = {"replace": "select", "add": "select-add", "remove": "unselect"}.get(
        args.get("mode") or "replace")
    if verb is None:
        raise ToolInputError("mode must be replace, add or remove")
    return ctx.call(args, verb, *_handles(args))


@tool("solvespace_clear_selection", "Select nothing.")
def _clear_selection(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "clear-selection")


@tool("solvespace_command",
      "Run a menu command by name (see solvespace_commands), as if the user chose it, on "
      "what's selected: e.g. distance-diameter with two points selected dimensions them. "
      "Save, Save As, the exports, import and link work: give the file in answers "
      "([\"file:<full path>\"]), or the file dialog is cancelled and the command does "
      "nothing more; a question it asks, as yes or no. Only Exit is refused. New and Open "
      "ask first if what's open has unsaved changes, and do nothing unless answers say no "
      "(don't save) or yes (save first); in a sandbox they're refused (applied, they'd put "
      "away the user's sketch).",
      {"name": {"type": "string"}}, required=("name",), answers=True)
def _command(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "command", _str(args, "name"))


@tool("solvespace_set_dimension",
      "Type a value into a dimension (a constraint handle like c:1f), as the user would: "
      "in the units shown, an expression, or '+=2' / '-=2'. The sketch is re-solved.",
      {"constraint": {"type": "string", "description": "Constraint handle, like c:1f."},
       "value": {"type": "string", "description": "e.g. \"25\", \"10*2\", \"+=2\"."}},
      required=("constraint", "value"))
def _set_dimension(args: dict, ctx: Ctx) -> Any:
    value = args.get("value")
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        value = sb.expression_number(value)  # fixed notation, every digit
    if not isinstance(value, str) or not value:
        raise ToolInputError("value must be a non-empty string")
    return ctx.call(args, "set", _str(args, "constraint"), value)


@tool("solvespace_move_point",
      "Drag a point entity (e:...) to x, y, z in mm, as the mouse would, solving as it goes; "
      "constraints still hold, so it may not end exactly there.",
      {"point": {"type": "string", "description": "Point entity handle, like e:30004."},
       "x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"}},
      required=("point", "x", "y", "z"))
def _move_point(args: dict, ctx: Ctx) -> Any:
    try:
        xyz = [float(args[k]) for k in ("x", "y", "z")]
    except (KeyError, TypeError, ValueError):
        raise ToolInputError("x, y and z must be numbers")
    return ctx.call(args, "move", _str(args, "point"), *xyz)


@tool("solvespace_activate_group", "Make a group (g:...) the active one.",
      {"group": {"type": "string", "description": "Group handle, like g:2."}},
      required=("group",))
def _activate_group(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "activate", _str(args, "group"))


@tool("solvespace_undo",
      "Edit -> Undo. In a sandbox, refused (not sent) when there's nothing in its journal "
      "to undo: nothing done in it since it was made, or last applied.")
def _undo(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "undo")


@tool("solvespace_redo",
      "Edit -> Redo. In a sandbox, refused (not sent) when nothing's been undone in it "
      "since its journal began.")
def _redo(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "redo")


# --- the Property Browser and the motion window, as the user clicks them -------

def _is_num(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _int(args: dict, key: str, minimum: int = 0) -> int:
    v = args.get(key)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or v != int(v) or v < minimum:
        raise ToolInputError("%s must be an integer >= %d" % (key, minimum))
    return int(v)


LINK_ID_PROP = {
    "type": "string",
    "description": ("The link's id, as in links[].id (e.g. activate-group:2): what it does, "
                    "which doesn't change with the language or the layout. Preferred over "
                    "text."),
}


def _link_id(args: dict) -> str:
    """`id:<id>`, as click and hover take it (an id given as id:<id> already is kept)."""
    v = _str(args, "id")
    return v if v.startswith("id:") else "id:" + v


@tool("solvespace_click_link",
      "Click a link in the Property Browser (window property, the default) or the motion "
      "window (window motion), as the user would: teach pose, edit, check boxes and other "
      "toggles, a group's settings, tabs, and so on. If solvespace_actions has an action "
      "for what you mean, use solvespace_act instead. Give the link's id (best: it "
      "doesn't change with the language or the layout), or its text (and n, which of the "
      "links with that text, from the top, default 1), or its row and col, as "
      "solvespace_textwindow lists them. Answers what was clicked, {text, n, row, col, "
      "id}, and the window as it is afterwards. If the click opens an edit box (the "
      "window's edit isn't null), follow with solvespace_type. A question the click would "
      "ask is cancelled and reported in the messages, unless it's given answers (or "
      "solvespace_answer_next was called just before, on the same target).",
      {"window": WINDOW_PROP,
       "id": LINK_ID_PROP,
       "text": {"type": "string", "description": "The link's text, as in links[].text."},
       "n": {"type": "integer", "minimum": 1, "default": 1,
             "description": "Which of the links with that text, from the top."},
       "row": {"type": "integer", "minimum": 0, "description": "With col, instead of text."},
       "col": {"type": "integer", "minimum": 0}}, answers=True)
def _click_link(args: dict, ctx: Ctx) -> Any:
    window = _window(args)
    has_id = args.get("id") not in (None, "")
    has_text = args.get("text") not in (None, "")
    has_pos = args.get("row") is not None or args.get("col") is not None
    if has_id + has_text + has_pos != 1:
        raise ToolInputError("give one of: id; text (and optionally n); or row and col")
    if args.get("n") is not None and not has_text:
        raise ToolInputError("n goes with text, not with id or row and col")
    if has_id:
        return ctx.call(args, "click", window, _link_id(args))
    if has_text:
        params: list[Any] = [_str(args, "text")]
        if args.get("n") is not None:
            params.append(_int(args, "n", 1))
        return ctx.call(args, "click", window, *params)
    return ctx.call(args, "click", window,
                    "@%d:%d" % (_int(args, "row"), _int(args, "col")))


@tool("solvespace_type",
      "Type text into an open edit box and press Enter, as the user would: in the "
      "Property Browser (window property, the default) or the motion window (window "
      "motion) after clicking a link that opens one (solvespace_click_link); or on the "
      "sketch (window sketch), where a dimension's value box opens when one's just been "
      "made with solvespace_command (its answer, and solvespace_state, say editing: c:N) "
      "or double-clicked. While the sketch's box is open the mouse does nothing over the "
      "sketch: type its value, or solvespace_key esc to close it; a click or mouse "
      "action closes it first. text may be empty, to clear the box.",
      {"window": {"type": "string", "enum": ["property", "motion", "sketch"],
                  "default": "property",
                  "description": "property: the Property Browser; motion: the motion "
                                 "window; sketch: a dimension's value box on the sketch."},
       "text": {"type": "string", "description": "What's typed; \"\" types nothing."}},
      required=("text",), may_be_empty=("text",), answers=True)
def _type(args: dict, ctx: Ctx) -> Any:
    w = args.get("window") or "property"
    if w not in ("property", "motion", "sketch"):
        raise ToolInputError("window must be property, motion or sketch")
    text = args.get("text")
    if not isinstance(text, str):
        raise ToolInputError("text must be a string")
    return ctx.call(args, "type", w, text)


@tool("solvespace_answer_next",
      "Say how to answer the dialogs that would wait for the user during the NEXT call on "
      "the same target (a click, command, key...): message boxes and file dialogs. (Or "
      "give answers to that call itself: command, click_link, type, act, edit, mouse, key "
      "and context_menu take them too.) Nothing is sent now: they're kept here, and sent "
      "with the next call on that target, just before its request, then let go, whether "
      "a dialog took them or not. answers is a list, in order; each dialog takes the "
      "first answer it can: a message box \"yes\", \"no\", \"ok\" or \"cancel\" (one "
      "with only OK takes none: it asks nothing), a file dialog \"file:<path>\" (give a "
      "full path; a relative one is taken from this server's working directory), which "
      "it's then given as if the user had chosen it. So [\"file:C:/out/part.step\"] then "
      "solvespace_command export-surfaces exports there; [\"yes\", \"file:C:/x.slvs\"] "
      "answers a question, then Save As. Answers no dialog takes are reported in the "
      "messages as 'answer-next: not taken: ...'. Without an answer, message boxes are "
      "cancelled (or answered no, or ok) and file dialogs cancelled, reported as "
      "'dialog: <text> -> <answer>'. (answer, one word, is the older form of answers.)",
      {"answers": {"type": "array", "minItems": 1,
                   "items": {"type": "string",
                             "description": "yes, no, ok, cancel, or file:<path>"}},
       "answer": {"type": "string", "enum": list(sb.ANSWER_WORDS),
                  "description": "Older form: one answer; use answers."}})
def _answer_next(args: dict, ctx: Ctx) -> Any:
    if args.get("answers") in (None, []) and args.get("answer") not in (None, ""):
        answers = _answers_arg(args, "answer")
    else:
        answers = _answers_arg(args)
    PENDING_ANSWERS[ctx.key or "live"] = answers
    return {"answers": answers, "target": ctx.key,
            "kept": "for the next call on this target: sent just before its request, on "
                    "its connection, and let go after it"}


@tool("solvespace_home",
      "Put SolveSpace as the user would start: nothing selected, no tool pending, the "
      "Property Browser at its home screen, and the motion window on its first tab.")
def _home(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "home")


@tool("solvespace_tips",
      "The tips the Property Browser (window property, the default) or the motion window "
      "(window motion) shows when the mouse is over things: [{row, col0, col1, text}], "
      "row and the columns from col0 to col1 being where the mouse shows it.",
      {"window": WINDOW_PROP})
def _tips(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "tips", _window(args))


@tool("solvespace_hover_link",
      "Put the mouse over a link in the Property Browser (window property, the default) or "
      "the motion window, without clicking, as the user would: what it points at is "
      "hovered (highlighted) in the sketch. Give its id (best), or its text and n (which "
      "of the links with that text, from the top, default 1), as solvespace_textwindow "
      "lists them.",
      {"window": WINDOW_PROP,
       "id": LINK_ID_PROP,
       "text": {"type": "string", "description": "The link's text, as in links[].text."},
       "n": {"type": "integer", "minimum": 1, "default": 1}})
def _hover_link(args: dict, ctx: Ctx) -> Any:
    window = _window(args)
    has_id = args.get("id") not in (None, "")
    has_text = args.get("text") not in (None, "")
    if has_id == has_text:
        raise ToolInputError("give either id, or text (and optionally n)")
    if has_id:
        if args.get("n") is not None:
            raise ToolInputError("n goes with text, not with id")
        return ctx.call(args, "hover", window, _link_id(args))
    params: list[Any] = [window, _str(args, "text")]
    if args.get("n") is not None:
        params.append(_int(args, "n", 1))
    return ctx.call(args, "hover", *params)


@tool("solvespace_icons",
      "The icons along the top of the Property Browser (show/hide workplanes, normals, "
      "points, constraints, faces, outlines, mesh, hidden lines...): [{name, on}]. Click "
      "one with solvespace_click_icon.")
def _icons(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "icons")


@tool("solvespace_click_icon",
      "Click one of the Property Browser's icons along its top, by name as "
      "solvespace_icons lists it, as the user would (usually toggles showing something).",
      {"name": {"type": "string", "description": "As in solvespace_icons' name."}},
      required=("name",))
def _click_icon(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "click-icon", _str(args, "name"))


@tool("solvespace_scrub",
      "Drag along the motion window's timing plots to a time, in seconds from the first "
      "pose, as the user would: the robot is put where it is then, through the moves. "
      "Answers the motion window as solvespace_textwindow window motion does.",
      {"seconds": {"type": "number", "minimum": 0}}, required=("seconds",))
def _scrub(args: dict, ctx: Ctx) -> Any:
    t = args.get("seconds")
    if not _is_num(t) or t < 0:
        raise ToolInputError("seconds must be a number >= 0")
    return ctx.call(args, "scrub", sb.format_arg(float(t)))


# --- actions: what the edit boxes and links do, by name ---------------------------

def _arg_text(v: Any, what: str) -> str:
    """One argument of act or edit, as a string: strings as they are, numbers
    written out (a float in fixed notation, every digit, as the expression
    parser reads it)."""
    if isinstance(v, str):
        return v
    if isinstance(v, int) and not isinstance(v, bool):
        return str(v)
    if isinstance(v, float):
        if v != v or v in (float("inf"), float("-inf")):
            raise ToolInputError("%s must be finite numbers, not %r" % (what, v))
        return sb.expression_number(v)
    raise ToolInputError("%s must be strings (handles as kind:hex, values as text), "
                         "not %r" % (what, v))


@tool("solvespace_actions",
      "Every action: what the Property Browser's and the motion window's edit boxes and "
      "links do, done at once by name, [{name, params, about}], params saying what it "
      "takes (as g:<group> <text>). Prefer an action, with solvespace_act, over clicking "
      "links and typing whenever there's one for what you mean: it's direct, it's checked "
      "as the user's typing would be, and it doesn't depend on what the screen shows. "
      "Names edit:<meaning> are edit boxes with no action of their own: use "
      "solvespace_edit with that meaning.")
def _actions(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "actions")


@tool("solvespace_operations",
      "How each thing the user can do is done by a tool, by name: {links: [{link, which, "
      "how, note}], commands, mouse}. Each link in the Property Browser and the motion "
      "window (by the name its id begins with, which of what it does by the character "
      "after the dot, or all of it for \"\"), with how it's done: `act <action>` "
      "(solvespace_act), `edit <meaning>` (solvespace_edit), `config <setting>`, "
      "`command <name>`, `select`, `hover`, `set`, `view`, `activate`; `click` for what only "
      "changes what's shown (solvespace_click_link by its id); `user` for what's left to the "
      "user, the note saying why. Given a link's id, as solvespace_textwindow's links have "
      "it (as pose-teach:20001), only what that link does.",
      {"link": {"type": "string",
                "description": "A link's id, as solvespace_textwindow's links have it; or "
                               "leave out for every link"}})
def _operations(args: dict, ctx: Ctx) -> Any:
    if args.get("link") in (None, ""):
        return ctx.call(args, "operations")
    link = _str(args, "link")
    # As click takes it, id:<id>, or as textwindow's links have it.
    return ctx.call(args, "operations", link[3:] if link.startswith("id:") else link)


@tool("solvespace_act",
      "Do an action by name (from solvespace_actions), with its arguments in the order its "
      "params give them: handles as kind:hex (g:2, c:1f), values as strings, e.g. name "
      "rename-group, args [\"g:2\", \"arm\"]. Checked as the user's typing would be; "
      "undoable; answers what it did it to, described as solvespace_describe would. "
      "Recorded and replayed in a sandbox.",
      {"name": {"type": "string", "description": "The action's name, as solvespace_actions "
                                                 "lists it."},
       "args": {"type": "array", "items": {"type": "string"},
                "description": "Its arguments, in order: handles as kind:hex, values as "
                               "strings (each one argument, spaces and all)."}},
      required=("name",), answers=True)
def _act(args: dict, ctx: Ctx) -> Any:
    name = _str(args, "name")
    rest = args.get("args")
    if rest is None:
        rest = []
    elif isinstance(rest, str):
        rest = [rest]
    if not isinstance(rest, list):
        raise ToolInputError("args must be a list of strings")
    params = [_arg_text(a, "args") for a in rest]
    if name.startswith("edit:"):  # listed by actions, but done by edit
        if not name[5:]:
            raise ToolInputError("edit: needs a meaning after it")
        return ctx.call(args, "edit", name[5:], *params)
    return ctx.call(args, "act", name, *params)


@tool("solvespace_edit",
      "For an edit box that has no action of its own (solvespace_actions lists them as "
      "edit:<meaning>): give the value as that edit box, opened for those handles (and "
      "the i-th of them, for a box that's one of several, like a joint of a pose), would "
      "take it, checked as the user's typing would be; undoable. Prefer solvespace_act "
      "where there's an action. Recorded and replayed in a sandbox.",
      {"meaning": {"type": "string",
                   "description": "As solvespace_actions lists it, after edit: (either form "
                                  "is taken)."},
       "handles": {"type": "array", "items": {"type": "string"},
                   "description": "What the box is opened for: handles like g:2, c:1f."},
       "i": {"type": "integer", "minimum": 0,
             "description": "Which of several boxes for the same, where there are several."},
       "value": {"type": "string", "description": "What's typed into it, as text."}},
      required=("meaning", "value"), may_be_empty=("value",), answers=True)
def _edit(args: dict, ctx: Ctx) -> Any:
    meaning = _str(args, "meaning")
    if meaning.startswith("edit:"):
        meaning = meaning[5:]
    if not meaning:
        raise ToolInputError("meaning must be a non-empty string")
    params: list[Any] = [meaning]
    hs = args.get("handles")
    if hs not in (None, []):
        params += _handles(args)
    if args.get("i") is not None:
        params += ["i", _int(args, "i", 0)]
    params.append(_arg_text(args.get("value"), "value"))
    return ctx.call(args, "edit", *params)


# --- the mouse and the keys, over the sketch -----------------------------------

_POINT_PROP = {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3,
               "description": "[x, y, z] in mm, in the sketch's (model) coordinates."}
_MOUSE_VERBS = {"move": "move", "click": "click", "double_click": "double-click",
                "drag": "drag", "wheel": "wheel", "path": "path", "select_box": "select-box",
                "drag_label": "drag-label", "brush": "brush"}
# What each takes, besides action: the point, to, points, and what's held.
_MOUSE_TAKES = {
    "move": ("point",), "click": ("point", "shift", "ctrl"), "double_click": ("point",),
    "drag": ("point", "to", "steps", "shift", "ctrl"),
    "select_box": ("point", "to", "steps", "shift", "ctrl"),
    "wheel": ("point", "clicks", "shift", "ctrl"),
    "path": ("points", "steps", "shift", "ctrl"),
    "drag_label": ("constraint", "to", "steps"),
    "brush": ("radius", "points", "steps", "shift"),
}


def _point(args: dict, key: str) -> list[str]:
    p = args.get(key)
    if (not isinstance(p, list) or len(p) != 3 or
            not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in p)):
        raise ToolInputError("%s must be [x, y, z], three numbers (mm)" % key)
    return [sb.format_arg(float(v)) for v in p]


def _points(args: dict, least: int) -> list[str]:
    ps = args.get("points")
    if not isinstance(ps, list) or len(ps) < least or len(ps) > 1000:
        raise ToolInputError("points must be a list of %d to 1000 [x, y, z]" % least)
    out: list[str] = []
    for i, p in enumerate(ps):
        out += _point({"points[%d]" % i: p}, "points[%d]" % i)
    return out


@tool("solvespace_mouse",
      "Use the mouse over the sketch, as the user would. Points are model coordinates in "
      "mm, [x, y, z], put where they're drawn in the view as it is now, so what's under "
      "them is what's picked (within a few pixels, so give points on what's meant). "
      "move: hover there, no button. click: select what's there (shift/ctrl as held "
      "keys), or, with a drawing tool started by solvespace_command (e.g. command "
      "line-segment), put a point there; click at each end, then solvespace_key esc to "
      "finish a chain. double_click: edit a dimension that's there. drag: press at point, "
      "move to `to` in `steps` steps (default 20), let go: moves what's under the first "
      "point the way the user would, with what holds it (pins, prods) still holding. "
      "wheel: `clicks` of the wheel at point (positive zooms in, about there; -100 to "
      "100; shift a tenth as far); with the push brush waiting (command push-brush) it "
      "sizes the brush instead, 1.2 times a click, unless ctrl; over the label of a "
      "dimension that's selected, in pose mode, it steps it once, as its spinners do. "
      "path: press at the first "
      "of `points`, drag through each in turn (`steps` per segment, default 4), let go at "
      "the last: a stroke. select_box: press at point, over nothing, and drag to `to`: "
      "selects what's in the box (refused if point is over something, which it would "
      "drag, or with a tool waiting). drag_label: drag a dimension's (`constraint`, c:N) "
      "label from where it's drawn to `to` (refused for one with no label). brush: the "
      "push brush (in pose mode; begun if it isn't) of `radius` mm, stroked through "
      "`points` (steps per segment, default 4), pushing the moves; shift leaves it as a "
      "post as it's let go; it then waits to push again (solvespace_key esc ends it). "
      "For the right button, use solvespace_context_menu. Answers {pos, hover, pending, "
      "editing, selected}, with view and brush (its radius, or null) for wheel, brush for "
      "brush, and label (where it's drawn now) for drag_label.",
      {"action": {"type": "string", "enum": list(_MOUSE_VERBS)},
       "point": dict(_POINT_PROP, description="move, click, double_click, drag, select_box, "
                     "wheel: where, [x, y, z] in mm."),
       "to": dict(_POINT_PROP, description="drag, select_box, drag_label: where to let go, "
                  "[x, y, z] in mm."),
       "points": {"type": "array", "items": _POINT_PROP, "minItems": 1,
                  "description": "path (2 or more), brush (1 or more): the points pressed "
                                 "at, dragged through, and let go at, in order."},
       "clicks": {"type": "number", "minimum": -100, "maximum": 100,
                  "description": "wheel only: how many clicks; positive zooms in."},
       "constraint": {"type": "string",
                      "description": "drag_label only: the dimension, like c:1."},
       "radius": {"type": "number", "exclusiveMinimum": 0,
                  "description": "brush only: the push brush's radius, in mm."},
       "steps": {"type": "integer", "minimum": 1,
                 "description": "drag, select_box, drag_label (default 20); path and brush, "
                                "per segment (default 4): how many moves."},
       "shift": {"type": "boolean", "description": "with shift held (click, drag, wheel, "
                 "path, select_box), or as it's let go (brush)"},
       "ctrl": {"type": "boolean", "description": "with ctrl held (click, drag, wheel, path, "
                "select_box)"}},
      required=("action",), answers=True)
def _mouse(args: dict, ctx: Ctx) -> Any:
    action = _str(args, "action")
    verb = _MOUSE_VERBS.get(action)
    if verb is None:
        raise ToolInputError("action must be one of " + ", ".join(_MOUSE_VERBS))
    takes = _MOUSE_TAKES[action]
    for k in ("point", "to", "points", "clicks", "constraint", "radius", "steps", "shift",
              "ctrl"):
        # Given at all, even as 0, which isn't False here.
        if args.get(k) is not None and args.get(k) is not False and k not in takes:
            raise ToolInputError("%s doesn't go with %s" % (k, action))
    params: list[Any] = [verb]
    if action == "drag_label":
        c = _str(args, "constraint")
        if not c.startswith("c:"):
            raise ToolInputError("constraint must be a constraint's handle, like c:1")
        params += [c] + _point(args, "to")
    elif action == "brush":
        r = args.get("radius")
        if not _is_num(r) or not r > 0:
            raise ToolInputError("radius must be a number of mm, more than 0")
        params += [sb.format_arg(float(r))] + _points(args, 1)
    elif action == "path":
        params += _points(args, 2)
    else:
        params += _point(args, "point")
        if action in ("drag", "select_box"):
            params += _point(args, "to")
        if action == "wheel":
            n = args.get("clicks")
            if not _is_num(n) or not abs(n) <= 100:
                raise ToolInputError("clicks must be a number from -100 to 100")
            params.append(sb.format_arg(float(n)))
    if action == "drag":
        params += ["steps", _int(args, "steps", 1) if args.get("steps") is not None else 20]
    elif "steps" in takes and args.get("steps") is not None:
        params += ["steps", _int(args, "steps", 1)]
    mods = [k for k in ("shift", "ctrl") if args.get(k)]
    return ctx.call(args, "mouse", *(params + mods))


@tool("solvespace_key",
      "Press a key in the sketch's window, as the user would: esc (e.g. to finish a chain "
      "of lines, or drop a pending tool), del, enter, tab, backspace, f1 to f12, or a "
      "character; ctrl+ and shift+ before it for those held, as ctrl+z. Answers {pos, "
      "hover, pending, selected}.",
      {"key": {"type": "string", "description": "e.g. esc, del, f3, ctrl+z, shift+a, l"}},
      required=("key",), answers=True)
def _key(args: dict, ctx: Ctx) -> Any:
    return ctx.call(args, "key", _str(args, "key"))


@tool("solvespace_context_menu",
      "The menu the right mouse button opens at a point of the sketch ([x, y, z] in mm, "
      "as solvespace_mouse takes): {items: [{label, enabled, checked}], a separator being "
      "label null}. Without choose, nothing is chosen from it, but the press still does "
      "what the right button does: it may select what's there, and while a line is being "
      "drawn it ends it (and no menu opens). With choose, that item (its label as listed) "
      "is chosen, as if clicked; the answer adds chosen. In a sandbox it's recorded and "
      "replayed either way.",
      {"point": _POINT_PROP,
       "choose": {"type": "string", "description": "The label of the item to choose."}},
      required=("point",), answers=True)
def _context_menu(args: dict, ctx: Ctx) -> Any:
    params: list[Any] = _point(args, "point")
    if args.get("choose") not in (None, ""):
        params += ["choose", _str(args, "choose")]
    return ctx.call(args, "context-menu", *params)


# --- the view, timers, following the user --------------------------------------

_VEC_PROP = {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3}
_NAMED_VIEWS = ("top", "bottom", "left", "right", "front", "back", "iso")
# The parameters each view action takes (besides action and target).
_VIEW_PARAMS = {"get": (), "fit": (), "named": ("name",),
                "set": ("projRight", "projUp", "offset", "scale"),
                "rotate": ("about_up", "about_right"), "zoom": ("factor",),
                "center": ("point",)}


@tool("solvespace_view",
      "See or change the view of the sketch. This moves the USER's view, as their mouse "
      "would (not undoable; not recorded in a sandbox, so a sandbox's view isn't applied). "
      "action get: {projRight, projUp, offset, scale, perspective, width, height} (the "
      "window's size in pixels). fit: Zoom to Fit. named: look along name (top, bottom, "
      "left, right, front, back, iso). rotate: about_up and about_right, degrees, as "
      "dragging with the middle button. zoom: factor (2 is twice as close). center: put "
      "point [x, y, z] mm in the middle. set: any of projRight, projUp, offset ([x, y, z] "
      "each) and scale, as get gives them.",
      {"action": {"type": "string", "enum": list(_VIEW_PARAMS)},
       "name": {"type": "string", "enum": list(_NAMED_VIEWS)},
       "about_up": {"type": "number", "description": "rotate: degrees about the up axis"},
       "about_right": {"type": "number",
                       "description": "rotate: degrees about the right axis"},
       "factor": {"type": "number", "exclusiveMinimum": 0},
       "point": dict(_POINT_PROP, description="center: [x, y, z] in mm."),
       "projRight": dict(_VEC_PROP, description="set: the screen's right, in the model"),
       "projUp": dict(_VEC_PROP, description="set: the screen's up, in the model"),
       "offset": dict(_VEC_PROP, description="set: as get gives it"),
       "scale": {"type": "number", "exclusiveMinimum": 0, "description": "set: zoom"}},
      required=("action",))
def _view(args: dict, ctx: Ctx) -> Any:
    action = _str(args, "action")
    if action not in _VIEW_PARAMS:
        raise ToolInputError("action must be one of " + ", ".join(_VIEW_PARAMS))
    extra = [k for k in args if k not in ("action", "target") + _VIEW_PARAMS[action]
             and args[k] is not None]
    if extra:
        raise ToolInputError("%s doesn't go with action %s" % (", ".join(sorted(extra)), action))
    params: list[Any] = []
    if action == "get":
        return ctx.call(args, "view")
    if action == "fit":
        params = ["fit"]
    elif action == "named":
        name = _str(args, "name")
        if name not in _NAMED_VIEWS:
            raise ToolInputError("name must be one of " + ", ".join(_NAMED_VIEWS))
        params = [name]
    elif action == "rotate":
        if args.get("about_up") is None and args.get("about_right") is None:
            raise ToolInputError("rotate needs about_up or about_right (degrees)")
        degs = [args.get(k) or 0 for k in ("about_up", "about_right")]
        if not all(_is_num(d) for d in degs):
            raise ToolInputError("about_up and about_right must be numbers (degrees)")
        params = ["rotate"] + [sb.format_arg(float(d)) for d in degs]
    elif action == "zoom":
        f = args.get("factor")
        if not _is_num(f) or f <= 0:
            raise ToolInputError("factor must be a number > 0")
        params = ["zoom", sb.format_arg(float(f))]
    elif action == "center":
        params = ["center"] + _point(args, "point")
    else:  # set
        params = ["set"]
        for k in ("projRight", "projUp", "offset"):
            if args.get(k) is not None:
                params += [k] + _point(args, k)
        if args.get("scale") is not None:
            s = args["scale"]
            if not _is_num(s) or s <= 0:
                raise ToolInputError("scale must be a number > 0")
            params += ["scale", sb.format_arg(float(s))]
        if len(params) == 1:
            raise ToolInputError("set needs projRight, projUp, offset or scale")
    return ctx.call(args, "view", *params)


@tool("solvespace_settle",
      "Sandbox (headless) only: let what SolveSpace has scheduled play out (playing poses, a "
      "walk through the moves, a drag's slices) until nothing more is due, or for at most "
      "ms (default 5000). A sandbox does what's due between requests too, but only as it "
      "comes due, so call this before checking the result of anything that happens over "
      "time. Answers {settled, ms}.",
      {"ms": {"type": "integer", "minimum": 0, "maximum": sb.MAX_WAIT_MS}})
def _settle(args: dict, ctx: Ctx) -> Any:
    if args.get("ms") is None:
        return ctx.call(args, "settle")
    return ctx.call(args, "settle", _int(args, "ms", 0))


_WATCH = ("selection", "sketch", "view", "screen", "any")


@tool("solvespace_wait",
      "Follow along with the user: blocks until they change something, or until ms is up "
      "(default 30000, at most 600000), then answers {changed: [...], state}, changed "
      "naming what changed (empty if nothing did, i.e. time ran out). watch picks what "
      "counts: selection (what's selected or hovered), sketch (the sketch itself), view, "
      "screen (what the Property Browser shows), any (all; the default). Call it again to "
      "keep following. This server answers nothing else meanwhile, so keep ms modest.",
      {"ms": {"type": "integer", "minimum": 0, "maximum": sb.MAX_WAIT_MS, "default": 30000},
       "watch": {"type": "array", "items": {"type": "string", "enum": list(_WATCH)}}})
def _wait(args: dict, ctx: Ctx) -> Any:
    ms = 30000 if args.get("ms") is None else _int(args, "ms", 0)
    watch = args.get("watch") or []
    if isinstance(watch, str):
        watch = [watch]
    if not isinstance(watch, list) or not all(w in _WATCH for w in watch):
        raise ToolInputError("watch must be a list of " + ", ".join(_WATCH))
    return ctx.call(args, "wait", min(ms, sb.MAX_WAIT_MS), *watch)


# --- sandboxes ----------------------------------------------------------------

_NAME_PROP = {"type": "string",
              "description": ("Sandbox name: letters, digits, _ . - (kept in lower case; not "
                              "ending in '.', and not a Windows device name as con or nul)")}


@tool("solvespace_sandbox_new",
      "Copy what's open in SolveSpace into a new sandbox: a SolveSpace with no window, "
      "loaded with the copy, with the same settings (units, so what's typed is read the "
      "same), window size and view (so the mouse's points pick the same things). Pass the "
      "name as `target` to other tools to work on the copy; changes there are recorded, "
      "and solvespace_sandbox_apply replays them onto the user's sketch. `target` here is "
      "which SolveSpace to copy (default live). warnings say if an older SolveSpace "
      "couldn't give the settings, size or view, or a setting wasn't taken.",
      {"name": _NAME_PROP}, required=("name",))
def _sandbox_new(args: dict, ctx: Ctx) -> Any:
    return sb.sandbox_new(_str(args, "name"), args.get("target") or None)


@tool("solvespace_sandbox_apply",
      "Replay what was done in a sandbox onto the user's SolveSpace, in order, as one step "
      "they can undo. Refused, with nothing changed, if the user's sketch has changed since "
      "the copy was made (the handles might mean other things), or its settings differ "
      "from those the sandbox began with (said which; what was done in the sandbox may "
      "change its own, and is replayed), unless force is true; and refused whatever force "
      "is while the sandbox has a line or curve being drawn (finish it there first: key "
      "esc, or a right-press). While the user is dragging something, it waits for them, up "
      "to 30 s, and says so in warnings. Reports whether the live sketch and its settings "
      "then match the sandbox's; if they don't, or force was needed, the sandbox is marked "
      "diverged, to be reset before it's applied again. `target` is which SolveSpace to "
      "apply to (default: the one copied from).",
      {"name": _NAME_PROP, "force": {"type": "boolean", "default": False}},
      required=("name",))
def _sandbox_apply(args: dict, ctx: Ctx) -> Any:
    result = sb.sandbox_apply(_str(args, "name"), force=bool(args.get("force")),
                              live=args.get("target") or None)
    ctx.heard(result.pop("messages", []), result.pop("codes", None))
    return result


@tool("solvespace_sandbox_list", "The sandboxes: name, whether running, file, steps recorded.",
      target=False)
def _sandbox_list(args: dict, ctx: Ctx) -> Any:
    return sb.sandbox_list()


@tool("solvespace_sandbox_close", "Stop a sandbox and delete its copy and journal.",
      {"name": _NAME_PROP}, required=("name",), target=False)
def _sandbox_close(args: dict, ctx: Ctx) -> Any:
    return sb.sandbox_close(_str(args, "name"))


@tool("solvespace_sandbox_reset",
      "Stop a sandbox, drop what was recorded in it, and copy what's open in SolveSpace "
      "into it again, as solvespace_sandbox_new does. The way to go on with a sandbox that "
      "apply refuses as diverged, or after the user's sketch has changed. `target` is "
      "which SolveSpace to copy (default: the one it was copied from).",
      {"name": _NAME_PROP}, required=("name",))
def _sandbox_reset(args: dict, ctx: Ctx) -> Any:
    return sb.sandbox_reset(_str(args, "name"), args.get("target") or None)


@tool("solvespace_sandbox_journal",
      "The changes recorded in a sandbox, in order, as [verb, args...]: what "
      "solvespace_sandbox_apply would replay.",
      {"name": _NAME_PROP}, required=("name",), target=False)
def _sandbox_journal(args: dict, ctx: Ctx) -> Any:
    return sb.sandbox_journal(_str(args, "name"))


# --- JSON-RPC -----------------------------------------------------------------

class RpcError(Exception):
    def __init__(self, code: int, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


def _text(obj: Any) -> dict:
    return {"type": "text", "text": obj if isinstance(obj, str) else json.dumps(obj, indent=2)}


def call_tool(name: str, args: dict) -> dict:
    spec = TOOLS.get(name)
    if spec is None:
        raise RpcError(-32602, "unknown tool: %s" % name)
    if not isinstance(args, dict):
        raise RpcError(-32602, "arguments must be an object")
    # Answers kept by solvespace_answer_next for this target are this call's,
    # whatever it is, and let go after it, as the server lets go of a
    # connection's after its next request.
    ctx = Ctx(_target_key(args.get("target")) if spec["target"] else None)
    kept = PENDING_ANSWERS.pop(ctx.key, []) if ctx.key is not None else []
    try:
        if kept and name == "solvespace_answer_next":
            ctx.not_taken(kept, "replaced by these")
            kept = []
        elif spec["answers"] and args.get("answers") not in (None, []):
            given = _answers_arg(args)
            if kept:
                ctx.not_taken(kept, "replaced by this call's answers")
                kept = []
            ctx.answers = given
        else:
            ctx.answers, kept = kept, []
        missing = [k for k in spec["required"]
                   if args.get(k) is None or
                   (args.get(k) in ("", []) and k not in spec["may_be_empty"])]
        if missing:
            raise ToolInputError("missing: " + ", ".join(missing))
        out = spec["handler"](args, ctx)
        content = list(out) if isinstance(out, Content) else [_text(out)]
        is_error = False
    except sb.BridgeError as e:
        content = [_text(e.coded_error)]  # starts with its code, if it has one
        ctx.heard(e.messages, e.codes)
        is_error = True
    except ToolInputError as e:
        content = [_text("bad arguments: %s" % e)]
        is_error = True
    except Exception as e:  # a bug here, or the OS; say so rather than die
        log.error("tool %s failed:\n%s", name, traceback.format_exc())
        content = [_text("%s: %s" % (type(e).__name__, e))]
        is_error = True
    unsent = kept + ctx.answers
    if unsent:
        ctx.not_taken(unsent, "this call sent SolveSpace no request for them to go with"
                      if not is_error else "this call failed before its request was sent")
    if ctx.messages:
        content.append(_text("SolveSpace said:\n" +
                             "\n".join(sb.coded_lines(ctx.messages, ctx.codes))))
    result: dict[str, Any] = {"content": content}
    if is_error:
        result["isError"] = True
    return result


def handle(msg: Any) -> dict | None:
    """The answer to one JSON-RPC message, or None for a notification."""
    if not isinstance(msg, dict):
        return {"jsonrpc": "2.0", "id": None,
                "error": {"code": -32600, "message": "invalid request"}}
    method = msg.get("method")
    is_request = "id" in msg
    if not isinstance(method, str):
        return None  # a response to us (we send no requests), or junk
    params = msg.get("params") or {}
    try:
        result = dispatch(method, params)
    except RpcError as e:
        if not is_request:
            return None
        return {"jsonrpc": "2.0", "id": msg["id"],
                "error": {"code": e.code, "message": e.message}}
    except Exception as e:
        log.error("%s failed:\n%s", method, traceback.format_exc())
        if not is_request:
            return None
        return {"jsonrpc": "2.0", "id": msg["id"],
                "error": {"code": -32603, "message": "internal error: %s" % e}}
    if not is_request:
        return None
    return {"jsonrpc": "2.0", "id": msg["id"], "result": result}


def dispatch(method: str, params: Any) -> Any:
    if method == "initialize":
        asked = params.get("protocolVersion") if isinstance(params, dict) else None
        return {"protocolVersion": asked if asked in PROTOCOL_VERSIONS else LATEST_PROTOCOL,
                "capabilities": {"tools": {}},
                "serverInfo": {"name": SERVER_NAME, "version": SERVER_VERSION},
                "instructions": INSTRUCTIONS}
    if method == "ping":
        return {}
    if method.startswith("notifications/"):
        return None  # initialized, cancelled, ...: nothing to do
    if method == "tools/list":
        return {"tools": [{k: t[k] for k in ("name", "description", "inputSchema")}
                          for t in TOOLS.values()]}
    if method == "tools/call":
        if not isinstance(params, dict) or not isinstance(params.get("name"), str):
            raise RpcError(-32602, "tools/call needs a tool name")
        return call_tool(params["name"], params.get("arguments") or {})
    raise RpcError(-32601, "method not found: %s" % method)


def _send(obj: Any) -> None:
    sys.stdout.buffer.write(json.dumps(obj).encode("utf-8") + b"\n")
    sys.stdout.buffer.flush()


def main() -> int:
    logging.basicConfig(stream=sys.stderr, level=logging.INFO,
                        format="slvs_mcp: %(levelname)s %(message)s")
    log.info("started (bridge directory %s)", sb.bridge_dir())
    for raw in sys.stdin.buffer:
        line = raw.strip()
        if not line:
            continue
        try:
            msg = json.loads(line.decode("utf-8"))
        except ValueError:
            _send({"jsonrpc": "2.0", "id": None,
                   "error": {"code": -32700, "message": "parse error"}})
            continue
        if isinstance(msg, list):  # a batch (2025-03-26)
            answers = [a for a in (handle(m) for m in msg) if a is not None]
            if answers:
                _send(answers)
        else:
            answer = handle(msg)
            if answer is not None:
                _send(answer)
    return 0


if __name__ == "__main__":
    sys.exit(main())
