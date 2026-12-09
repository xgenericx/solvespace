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
or `~/.solvespace-bridge`. Set `SLVS_BRIDGE_DIR` to look somewhere else.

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
stderr; the exit status is 1 on an error. Sandbox state is kept in
`<bridge dir>/sandboxes/<name>/`.

### Links, edit boxes, the mouse and keys

The Property Browser (`property`) and the motion window (`motion`) can be
clicked as the user clicks them, and the sketch used with the mouse and keys:

    python slvs_ctl.py textwindow motion              # rows, links {row, col, text, n}, edit
    python slvs_ctl.py click property edit 2          # the second link reading "edit"
    python slvs_ctl.py click property @3:6            # whatever is at row 3, column 6
    python slvs_ctl.py type property 25               # into the open edit box, then Enter
    python slvs_ctl.py answer-next yes                # for the next request's question
    python slvs_ctl.py home                           # nothing selected, windows at their first screens
    python slvs_ctl.py mouse click 10 5 0             # mm in the sketch, not pixels
    python slvs_ctl.py mouse drag 0 0 0 10 5 0 steps 20 shift
    python slvs_ctl.py key esc                        # or del, f3, ctrl+z, ...

A question that would wait for the user is cancelled (or answered no, or ok)
and reported among the messages as `dialog: <text> -> <answer>`, unless
`answer-next` came just before. The right mouse button isn't offered.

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
`file <path>` for a file dialog. A relative path is made absolute here, before
it's sent. Exporting a STEP file:

    python slvs_ctl.py answer-next file out\part.step
    python slvs_ctl.py command export-surfaces       # written to <here>\out\part.step

Save As, import and link work the same way; only Exit, New and Open are left
to the user. Answers nothing took are said among the messages, as
`answer-next: not taken: ...`. In MCP, `solvespace_answer_next` takes
`answers: ["yes", "file:C:/out/part.step"]`. In a sandbox the file is written
when the command's done there, and again by apply.

### The right button's menu

    python slvs_ctl.py context-menu 10 5 0                       # what it would offer there
    python slvs_ctl.py context-menu 10 5 0 choose "Toggle Construction"

Without `choose` it only looks, and isn't recorded in a sandbox; with it, it's
recorded and replayed.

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
`count`). `scrub` and `click-icon` are recorded.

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

The tools are `solvespace_state`, `solvespace_selection`, `solvespace_describe`,
`solvespace_screenshot`, `solvespace_set_dimension`, `solvespace_click_link`,
`solvespace_type`, `solvespace_mouse`, `solvespace_key`, `solvespace_context_menu`,
`solvespace_view`, `solvespace_wait`, `solvespace_actions`, `solvespace_act`,
`solvespace_edit`, `solvespace_sandbox_new`, and so on
(`tools/list` has them all, with descriptions). Each takes an optional
`target`: `"live"` (the default; the SolveSpace the user has open), a sandbox
name, or `"pid:<n>"`. The server logs to stderr only, and does one tool call at
a time, so a `solvespace_wait` holds the others until it's answered.
