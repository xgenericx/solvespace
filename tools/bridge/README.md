# SolveSpace bridge clients

Python (3; tested on 3.11; standard library only) clients for the SolveSpace bridge, which
lets a tool on this computer see and change a running SolveSpace: what's open,
what's selected, dimensions, points, menu commands, screenshots. The protocol
is in `developer_docs/bridge-protocol.md`.

| file | what |
|---|---|
| `slvs_bridge.py` | the client library: discovery, `connect()`, `Connection.call()`, sandboxes |
| `slvs_ctl.py` | a command line: one request, JSON out |
| `slvs_mcp.py` | an MCP server (stdio), so Claude Code can use it |
| `test_bridge.py` | tests, against a fake server: `python -m unittest test_bridge` |

## Turning the bridge on

- In SolveSpace: *Configuration → bridge for other tools*.
- Without a window: `solvespace-cli serve part.slvs` (this is what sandboxes run).

Each SolveSpace that's listening writes `bridge-<pid>.json` in
`%LOCALAPPDATA%\SolveSpace\bridge` (Windows), `$XDG_RUNTIME_DIR/solvespace-bridge`
or `~/.solvespace-bridge`. `SLVS_BRIDGE_DIR` puts it somewhere else: both
sides honour it, SolveSpace (and `solvespace-cli serve`) writing its file there,
and these tools looking there, so give both the same. A file left by a
SolveSpace that has stopped is ignored, and deleted: one naming a pid that
isn't running, or one written before the process that now has its pid started.

## slvs_ctl

    python slvs_ctl.py instances                      # who's listening
    python slvs_ctl.py state
    python slvs_ctl.py selection                      # what the user has selected
    python slvs_ctl.py describe e:30004 c:1f
    python slvs_ctl.py list constraints g:2 limit 20
    python slvs_ctl.py select e:30004 e:30007
    python slvs_ctl.py command distance-diameter
    python slvs_ctl.py set c:1f 25                    # or "+=2", an expression...
    python slvs_ctl.py move e:30004 10 20 0
    python slvs_ctl.py screenshot view.png 1200x900   # relative paths are made absolute
    python slvs_ctl.py --pid 1234 state               # when several are open

Trying things on a copy first:

    python slvs_ctl.py sandbox new try1               # copy what's open; start a headless serve on it
    python slvs_ctl.py --sandbox try1 set c:1f 30     # changes only the copy, and is recorded
    python slvs_ctl.py --sandbox try1 screenshot try1.png
    python slvs_ctl.py sandbox journal try1           # what's been recorded
    python slvs_ctl.py sandbox apply try1             # replay onto the user's sketch, one undo step
    python slvs_ctl.py sandbox apply try1 --force     # even if the user's sketch has changed since
    python slvs_ctl.py sandbox reset try1             # copy again from what's open now
    python slvs_ctl.py sandbox close try1

The result goes to stdout as JSON; messages SolveSpace would have shown go to
stderr; the exit status is 1 on an error, said in one line (as for an argument
with a line break in it, which can't be sent). Sandbox state is kept in
`<bridge dir>/sandboxes/<name>/`.

A sandbox's name is kept in lower case (`Try1` is `try1`, as Windows would
have the directory); a path separator, a trailing `.`, `live` and the names
Windows keeps for devices (`con`, `prn`, `aux`, `nul`, `com1`-`com9`,
`lpt1`-`lpt9`, with or without an extension) are refused. `--pid <n>` (or
`pid:<n>` as a target) naming a sandbox's serve is that sandbox, recorded as
`--sandbox <name>` is; `sandbox apply` won't take one as the live SolveSpace.

`undo` and `redo` are recorded and replayed too, inside apply's batch: there
SolveSpace takes an `undo` (by verb, `command undo` or `key ctrl+z`) only as
far back as where the batch began. So a sandbox records where its undo
history is as its journal begins (when it's made, and after each apply: its
"floor"), and refuses, without sending it, an undo at or below that ("nothing
in this sandbox to undo"), which would take back what's been applied already,
or nothing; and a redo with nothing undone since the journal began. A no-op
undo or redo is so never journaled. (With the undo history full, at 100, each
step remembered lets go of the oldest; the floor is lowered as `state`'s
`steps` says that's happened.)

Refused in a sandbox, not sent, as what couldn't be applied: `batch-begin` and
`batch-end` (apply makes the batch), and New and Open (`command new`, `open`,
`open-recent`, `key ctrl+n`, `ctrl+o`), which the live SolveSpace leaves to the
user. And, before it's sent, whatever would have the sandbox write the user's
own file, the live one's: a `snapshot` or `screenshot` to it, an `act` export
to it, an `answer-next file` naming it (the same file by `os.path.samefile`
where it's there, else by its absolute path, in the system's case). Its serve
is also started with `--protect <live file>`, which it never writes, even told
to overwrite; a `solvespace-cli` that doesn't know `--protect` (an older one)
is started without it, with a warning, and then this tool's refusal is all
there is. (What the live sketch links or shows, its copy links or shows too,
and the serve refuses to write already.)

A sandbox is given the live one's settings when it's made (each of `config`'s,
sent with `config set`, numbers in fixed notation, not journaled; any it
refuses are said in `warnings`). The settings it then has are what its journal
begins with, kept in `sandbox.json` (`config`), and after each apply they're
the sandbox's as they are then. Apply compares the live one's with *those*,
not with the sandbox's as they are now, which what was recorded may have
changed (`command dimensions-in-inches`, `act set-chord-tolerance`, `command
use-perspective-projection`...) and replaying will change on the live one too:
if they differ (as the units, in which what's typed is read) it's refused,
saying which, unless `--force`. After the replay the live settings and the
sandbox's are compared again, as part of `match`; what changes one in the
sandbox without being recorded (`view set perspective`) makes them differ, and
the sandbox diverged (`settings_differ_after` says which). An older SolveSpace
without `config` is gone on without, with a warning.

Apply is refused, `--force` or not, while the sandbox has a line or curve
being drawn (`state`'s `pending` 3, 4, 5, 6 or 10, the `DRAGGING_NEW_*` of
`src/ui.h`): replayed, its journal would leave the live one drawing as the
batch ends (which the server refuses while "a line or curve is being drawn").
Finish it in the sandbox first, with `key esc` (takes
it away) or a right-press, `context-menu x y z` (ends it there), both recorded.
If the live one is drawing all the same once the steps are replayed, that's
said in `warnings` before `batch-end`.

`sandbox apply` begins its batch first, then compares the fingerprint and the
settings, then sends `home` and replays, then asks `state`, ends the batch, and
asks `fingerprint` and `config`; refused, it ends the batch at once (with
nothing done in it, it leaves no step, and what could be redone as it was).
`batch-begin`, the `home` before the replay, and a step, refused because the
user is dragging something, and `batch-end` refused because they're dragging
or "a line or curve is being drawn", are asked again, after 0.1 s,
then twice as long each time up to 1 s, for up to 30 s (`BUSY_RETRY`), the
connection kept open (a step that came after an `answer-next` has that sent
again first, as a refusal drops the answers); `warnings` say so. A `batch-end`
refused still is left to the server, which ends the batch, folded, as the
connection closes, once the user's let go. An apply that was forced, or after
which the live sketch and the sandbox, or their settings, differ, or either
can't be fingerprinted, marks the sandbox `diverged`. Each recorded step has a
number (kept in `sandbox.json` beside the journal), and apply takes out of the
journal the ones it replayed, by number, so that what's recorded meanwhile
stays. As soon as its `batch-begin` succeeds it records `applying` (the
numbers, its pid and start time, the time, said again every 10 s or so as it
goes on), taken away as the journal's updated, or as it's refused before a
step is sent, or a step fails (the journal kept): an apply stopped in between
(interrupted during the replay, say) leaves it, and a later apply is refused,
and the sandbox marked diverged, rather than applying those steps twice
(unless that apply's process is still running, and said so in the last 300 s,
when it's to be waited for). A step that gets no
answer during apply may or may not have been done; the error says so.

`sandbox.json` is changed only under its lock, `sandbox.json.lock`: made with
O_EXCL, holding its pid, time and a token, and let go of only if it's still
its own. One older than 30 s is taken for left behind: renamed to a name of its
own first, which only one tool can do, and deleted only if it's what was found
stale, else put back, so that two tools finding it stale at once never take
away the lock one of them has just made. `sandbox.json` is written whole, by a
rename, tried again for up to 2 s while Windows refuses it (as a tool reads it).

What writes a file is recorded told it may write over what's there, as the
sandbox's run wrote it: `act export-trajectory g:<n> <path> overwrite`, `act
export-trajectory-as g:<n> <format> <path> overwrite`, and each `file <path>`
of `answer-next` that a dialog took as `file <path> overwrite`. Which it took is
read from what the request after it says (`dialog: choose a file ... -> <path>`)
once it's answered, and the journal's `answer-next` rewritten then; a file a
save's dialog refused (`-> cancel: won't write over ...`, the request still
ok), or that no dialog took, is recorded without `overwrite`, so that the live
one refuses it too, and isn't written over.

A sandbox's copy of the sketch is named as the live file is, but with `copy-`
before it where that would be one of the sandbox's own files (`sandbox.json`,
`serve.log`...). It's made with `snapshot <path>`; refused because something's
there already, once more with `snapshot <path> overwrite`.

What's made absolute before it's sent, as the server's working directory isn't
the tool's: `screenshot`'s and `snapshot`'s path, `answer-next`'s `file
<path>`, the path of `act export-trajectory g:<n> <path>` and `act
export-trajectory-as g:<n> <format> <path>`, and any other `act` argument that
ends with `.csv .svg .step .stp .dxf .stl .png .slvs .txt .json .ngc .gcode
.ino .script .urp` (in any case) and holds a `/` or `\`, or is a bare file name
(no spaces, separators or `:`); so a name given to an action that looks like a
file's, as `notes.txt`, is made a path too.

After an apply, the sandbox is sent `home` too (not recorded), as the live one
is before the next apply, so that what's recorded next is recorded from where
it will be replayed from; `sandbox_home` in the result says it went.

A sandbox is marked `diverged`, and apply refuses it (with `--force` too) until
`sandbox reset`, when it may have been changed by what isn't in its journal: a
recorded request that got no answer (timed out, or the connection was lost), or
one refused that changed it all the same, by `state` asked just before and
after (not between an `answer-next` and the request after it, which would use
up the answers): its `steps` (which count on when the undo history is full),
undo and redo depths, `pending`, `selected`, `entities`, `constraints`,
`editing` or `activeGroup`. But a `context-menu ... choose` refused after its
press changed something (the press selects, or ends a line being drawn) is
recorded as the press, `context-menu x y z`. And a recorded request
interrupted (KeyboardInterrupt, SystemExit) after it was sent and before its
answer was read, or one done but that couldn't be recorded (the journal's lock
held too long, the disk): those are marked without the lock, by a file beside
`sandbox.json`, `sandbox.diverged`, which reading the record takes for
`diverged`. `sandbox list` and `sandbox journal` show it, with why.

`sandbox close` stops the sandbox's serve: asked to quit, and, if it's still
there after 5 s, killed, but only if the pid's process started when the one
that was spawned did (its start time is kept in `sandbox.json`), so that a
process given the pid since is never killed. Where the start time can't be
told, it's never killed.

### Links, edit boxes, the mouse and keys

The Property Browser (`property`) and the motion window (`motion`) can be
clicked as the user clicks them, and the sketch used with the mouse and keys:

    python slvs_ctl.py textwindow motion              # rows, links {row, col, text, n}, edit
    python slvs_ctl.py click property edit 2          # the second link reading "edit"
    python slvs_ctl.py click property @3:6            # whatever is at row 3, column 6
    python slvs_ctl.py type property 25               # into the open edit box, then Enter
    python slvs_ctl.py --answer yes click property delete   # its question answered yes
    python slvs_ctl.py home                           # nothing selected, windows at their first screens
    python slvs_ctl.py mouse click 10 5 0             # mm in the sketch, not pixels
    python slvs_ctl.py mouse drag 0 0 0 10 5 0 steps 20 shift
    python slvs_ctl.py mouse select-box -5 -5 0 15 15 0       # a box dragged from over nothing
    python slvs_ctl.py mouse drag-label c:1 20 10 0           # a dimension's label moved
    python slvs_ctl.py mouse wheel 0 0 0 3                    # three clicks in, about there
    python slvs_ctl.py mouse path 0 0 0 5 5 0 10 0 0          # pressed, dragged through, let go
    python slvs_ctl.py mouse brush 4 0 0 0 20 0 0             # the push brush, 4 mm, stroked
    python slvs_ctl.py key esc                        # or del, f3, ctrl+z, ...

A question that would wait for the user is cancelled (or answered no, or ok)
and reported among the messages as `dialog: <text> -> <answer>`, unless
`answer-next` came just before it on the same connection (`--answer`; see
below). The right mouse button is `context-menu` (below). A request that
fails, even another `answer-next`, or one refused before it's done, uses the
answers up as one that succeeds does (they're said to be `not taken`), so a
sandbox's journal then drops them too.

In a sandbox these are recorded and replayed too. A click is recorded by the
link it hit (its id, or, from an older SolveSpace, its text and `n`), however
it was sent, and both the sandbox and
the user's SolveSpace are sent `home` first (when the sandbox is made, and
before apply), so the same link is found in each. Drawing a line in a sandbox,
then putting it in the user's sketch:

    python slvs_ctl.py sandbox new draw
    python slvs_ctl.py --sandbox draw command line-segment
    python slvs_ctl.py --sandbox draw mouse click 0 0 0
    python slvs_ctl.py --sandbox draw mouse click 40 20 0
    python slvs_ctl.py --sandbox draw key esc         # end the chain
    python slvs_ctl.py --sandbox draw screenshot draw.png fit
    python slvs_ctl.py sandbox apply draw             # one step Undo takes back

If the user's SolveSpace is older and doesn't know `home`, apply goes on
without it and says so in `warnings`.

A sandbox is made with the live window's size and view (`serve --size`, then
`view set`), so the mouse's points pick the same things in both; an older
SolveSpace that can't say or take them is gone on without, with a warning.
`sandbox apply` answers `folded` (how many steps were folded into the one
undo step), and puts in `warnings` what `batch-end` said, as when the undo
history couldn't hold it all.

### File dialogs: saving, exporting, importing

`answer-next` takes several answers, in order; each dialog during the next
request takes the first it can: `yes`, `no`, `ok` or `cancel` for a message,
`file <path>` for a file dialog. A box with only OK takes none, since it asks
nothing: the answers are left for the dialogs after it. A relative path is
made absolute here, before it's sent. Exporting a STEP file, and Save As:

    python slvs_ctl.py --answer file:out\part.step command export-surfaces   # to <here>\out\part.step
    python slvs_ctl.py --answer yes --answer file:C:\x.slvs command save-as  # a question, then the file

Import and link work the same way; only Exit is left to the user. New and
Open ask first if what's open has unsaved changes, and do nothing unless
answered `no` (don't save) or `yes` (save first); in a sandbox they're refused.
`config set` works on the user's SolveSpace too, unless they untick
Configuration's "and change these settings". Answers nothing took are said among the messages, as
`answer-next: not taken: ...` (code `answer-next-not-taken`). In MCP, the
tools that may raise dialogs take `answers: ["yes", "file:C:/out/part.step"]`
(see below). In a sandbox the file is written when the command's done there,
and again by apply.

### What lasts only as long as a connection

SolveSpace keeps two things for the connection they came on, not the tool:

- **What `answer-next` gives** is for the next request on the same connection,
  and only that one: another connection's requests don't take it; the next
  request drops it whether or not a dialog took it (even one refused before
  it's done); and it goes when the connection closes.
- **A batch** is the connection's that began it: till it ends, other
  connections' changes, and their `batch-end`, are refused ("another tool's
  batch is open"); and it ends, folded, when that connection closes.

Each run of `slvs_ctl` is a connection of its own, so `--answer <a>`
(repeatable, in order: `yes`, `no`, `ok`, `cancel`, `file:<path>`) sends
`answer-next` just before the verb, on the same connection. `slvs_ctl
answer-next ...` by itself, or `slvs_ctl batch-begin`, is still sent, with a
warning on stderr that it ends as slvs_ctl exits.

In the library one `Connection` is one connection:
`conn.call_answered(["yes"], "click", "property", "delete")` sends
`answer-next yes`, then the click, on it (and not the click, if `answer-next`
is refused); and a batch is begun, used and ended on one `Connection`.
`sandbox apply` does all it does, from its `batch-begin` to its last
`fingerprint`, on one connection, so that each recorded `answer-next` reaches
the request after it.

In a sandbox's journal an `answer-next` is kept just before the request that
took it. While it waits for that request, another connection's changes are
recorded before it rather than after; if its connection's next request isn't
recorded (it only looked, or failed), or the connection closes first, it's
dropped from the journal, as the server drops it. Two connections'
answer-nexts one after the other, then a request, can't be kept apart: the
sandbox is marked diverged.

Request ids are digits only, without a sign or a 0 before them (but `0`), at
most 18; a `Connection` numbers its requests from 1. SolveSpace takes at most
16 connections at once (another is told so and closed, which may be seen only
as the connection's being reset as it opens), and closes one that hasn't said
hello within 5 s.

### The right button's menu

    python slvs_ctl.py context-menu 10 5 0                       # what it would offer there
    python slvs_ctl.py context-menu 10 5 0 choose "Toggle Construction"

Without `choose` nothing is chosen from the menu, but the press itself does
what the right button does: it may select what's under the mouse, and, while a
line is being drawn, it ends it (which may add a constraint), and no menu
opens. So in a sandbox it's recorded and replayed either way.

### The view, timers, the windows' other parts

    python slvs_ctl.py view                           # projRight, projUp, offset, scale, width, height
    python slvs_ctl.py view iso                       # or fit, top, front, ...; rotate 30 0; zoom 2
    python slvs_ctl.py view set scale 2.5 offset 0 0 -10
    python slvs_ctl.py --sandbox try1 settle 2000     # headless: let playing poses, walks... play out
    python slvs_ctl.py scrub 1.5                      # the motion window's plots, to 1.5 s
    python slvs_ctl.py tips property
    python slvs_ctl.py hover property edit 2
    python slvs_ctl.py icons
    python slvs_ctl.py click-icon workplanes

Changing the view moves the user's view; it isn't undone, and isn't recorded
in a sandbox (nor are `settle`, `resize`, `tips`, `icons`, `hover`, `wait`,
`count`). `scrub`, `click-icon` and `context-menu` are recorded. A sandbox's
serve does what's scheduled between requests, as it comes due; `settle` waits
until nothing more is due.

What's recorded in a sandbox, all told: `select`, `select-add`, `unselect`,
`clear-selection`, `command`, `set`, `move`, `activate`, `undo`, `redo`,
`click`, `type`, `answer-next`, `mouse`, `key`, `home`, `context-menu` (with
`choose` or without), `scrub`, `click-icon`, `act` and `edit`.

### Following the user; big sketches

`wait <ms> [selection] [sketch] [view] [screen] [any]` is answered as soon as
the user changes one of those (any, if none's named), or when the time's up,
with `{"changed": [...], "state": ...}`. The client waits for its answer as
long as `ms`, plus `--timeout`:

    python slvs_ctl.py wait 60000 selection           # tell me when they select something
    python slvs_ctl.py count entities g:2             # {"n": ...}, without listing them
    python slvs_ctl.py list entities g:2 limit 200 offset 400

### Actions, links by id, and codes

What the Property Browser's and the motion window's edit boxes and links do
can be done at once, by name, without clicking and typing: checked as the
user's typing would be, undoable, and not dependent on what the screen shows.
Prefer an action where there's one.

    python slvs_ctl.py actions                        # [{name, params, about}, ...]
    python slvs_ctl.py act rename-group g:2 "arm"     # answers what it did it to, described
    python slvs_ctl.py edit constraint-alias c:1f "width"   # an edit box with no action yet (edit:<meaning>)
    python slvs_ctl.py edit pose-joint i 2 45         # the i-th of several boxes
    python slvs_ctl.py operations                     # how each link, command and gesture is done
    python slvs_ctl.py operations pose-next.t:2       # how this link's done, by its id

Every link has a way to be done by name, which `operations` gives: an action
(`act`), an edit box (`edit`), a setting (`config set`), a menu command,
`select`, `hover`, `set` or `view`; `click` only for what changes only what's
shown, as a page or a tab; and `user` for what's left to the user, as the
bridge's own settings.

Each link in `textwindow`'s `links` has an `id`, what it does and to what,
which doesn't change with the language, the layout or the link's text; click
or hover it by that:

    python slvs_ctl.py click property id:activate-group:2
    python slvs_ctl.py hover property id:constraint-set-alias:1f

Each message comes with a code that doesn't change with the language, printed
before it as `<code>: <text>`, and a failure shows its code too:

    > python slvs_ctl.py act rename-group g:99 "arm"
    error: no-such-group: There's no group g:99.
    no-such-group: There's no group g:99.

(The code names there are examples; `actions` and the answers say what they
are.) In the library, a `BridgeError` has `code` and `codes` (one for each of
`messages`, None for one without), and a `Connection` keeps `last_codes` beside
`last_messages`; in MCP, each message is shown as `<code>: <text>`, and a
failed call's text starts with its code. In a sandbox `act` and `edit` are
recorded and replayed as sent, and a click is recorded by the link's id
(`["click", "property", "id:activate-group:2"]`), however it was sent; by its
text and `n` only where an older SolveSpace gives no id.

## Claude Code (MCP)

Register the server (use the full paths of your Python and of this folder):

    claude mcp add solvespace -- <path to python> <path to>/tools/bridge/slvs_mcp.py

or, for one project, a `.mcp.json` at its root:

```json
{
  "mcpServers": {
    "solvespace": {
      "command": "<path to python>",
      "args": ["<path to>/tools/bridge/slvs_mcp.py"]
    }
  }
}
```

Each tool call is a connection of its own; so `solvespace_answer_next` sends
nothing: it keeps the answers, for its target, and the next tool call on that
target sends `answer-next` just before its request, on its connection, and
lets them go after it, taken or not. Any no dialog took are reported as
`answer-next: not taken: ...`; any never sent (the call failed first, or sent
no request of its own) as `... (not sent: <why>)`. The tools that may raise
dialogs (`solvespace_command`, `solvespace_click_link`, `solvespace_type`,
`solvespace_act`, `solvespace_edit`, `solvespace_mouse`, `solvespace_key`,
`solvespace_context_menu`) take `answers` themselves, which replace any kept:
`solvespace_command` with `name: "export-surfaces"` and
`answers: ["file:C:/out/part.step"]`.

The tools are `solvespace_state`, `solvespace_selection`, `solvespace_describe`,
`solvespace_screenshot`, `solvespace_set_dimension`, `solvespace_click_link`,
`solvespace_type`, `solvespace_mouse`, `solvespace_key`, `solvespace_context_menu`,
`solvespace_view`, `solvespace_wait`, `solvespace_actions`, `solvespace_act`,
`solvespace_edit`, `solvespace_operations`, `solvespace_sandbox_new`, `solvespace_sandbox_reset`, and so on
(`tools/list` has them all, with descriptions). Each takes an optional
`target`: `"live"` (the default; the SolveSpace the user has open), a sandbox
name, or `"pid:<n>"`. The server logs to stderr only, and does one tool call at
a time, so a `solvespace_wait` holds the others until it's answered.
`solvespace_screenshot` has SolveSpace draw to `view.png` in a folder made for
it (`tempfile.mkdtemp`), which isn't there yet, since `screenshot` writes over
nothing that's there unless told to; the folder's removed after.
