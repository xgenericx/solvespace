# The bridge: a running SolveSpace, seen and changed by other tools

The bridge lets a tool on this computer (a script, `slvs-ctl`, the MCP server
that Claude Code runs) see what a running SolveSpace has open, what's selected
in it, and change it, as the user would; and lets the same be done to a copy,
in a SolveSpace with no window (`solvespace-cli serve`), with what was done
there applied afterwards to the one the user has open.

It's off until it's turned on: in the GUI, *Configuration → bridge for other
tools*; headless, by `solvespace-cli serve`. It listens on this computer only
(127.0.0.1), and answers only a tool that first gives it a token, which only
the same user can read.

## Finding a running SolveSpace

While it listens, each SolveSpace writes a file describing itself:

    Windows: %LOCALAPPDATA%\SolveSpace\bridge\bridge-<pid>.json
    others:  $XDG_RUNTIME_DIR/solvespace-bridge/bridge-<pid>.json,
             or ~/.solvespace-bridge/bridge-<pid>.json

or, if `SLVS_BRIDGE_DIR` is set, in that folder, for SolveSpace and the tools
alike, as their tests have it.

    {"pid": 1234, "port": 5556, "token": "9f2c...", "headless": false,
     "file": "C:\\Users\\me\\part.slvs", "exe": "C:\\...\\solvespace.exe",
     "cli": "C:\\...\\solvespace-cli.exe", "version": "3.2.eric11~1d827371"}

`file` is what it has open, or null; the file is written again when another
is opened or saved as (`hello` and `state` say it too). The file is written whole, by a
rename, and removed when it stops listening. One left behind by a SolveSpace
that has crashed names a pid that's no longer running; tools ignore and may
delete it.

In the GUI, the setting is kept with the others (`BridgeEnabled`,
`BridgePort`, 5556 by default). Every SolveSpace opened has the same settings,
so the port is only the one preferred: where it's in use, as by another
SolveSpace, any other is listened on, and written in the file above, where
tools find it; *Configuration* says so. With several listening, a tool picks
one by its pid. Headless:

    solvespace-cli serve [--port <port>] [--idle-exit <minutes>] [--size <w>x<h>]
                         [--protect <path> ...] <file.slvs>

listens on the port, or any if it's 0 (the default), and stops when a tool
sends `quit`, or when no tool has been connected or heard from for that many
minutes (60 by default; 0 for never). The process started is the one that
listens. `--size` is the size of the window that isn't there (800x600), so
that a copy can be seen as the user's is. `--protect`, given as many times as
there are files, names a file that's never written for a tool, even with
`overwrite`, as the sketch's own isn't (by `snapshot`, `screenshot`, an
export, or the file chosen in a dialog for saving, Save As's too): as it's
named, or as the same file's named otherwise. A sandbox is given the user's
file it's a copy of, and what that links, so that nothing done to the copy
writes over them; what's refused says `won't write over <path>, which serve
was told to protect`.

## Talking to it

TCP, newline-delimited UTF-8. The first line a tool sends must be

    hello <token>

and is answered like any other request (with id 0). Anything else first, or a
wrong token, is answered with an error, and the connection is closed, once
what was sent is read, so that the error isn't lost. (That also keeps a web
page from driving it: a browser's request starts `GET` or `POST`.) A
connection that hasn't said hello within 5 seconds is closed (a hello that
arrived meanwhile, while SolveSpace was busy, is taken); and at most 16 are
open at once, another being answered with an error and closed. A tool that's
said all it will, closing its side for sending, is still answered what it
asked before that, a `wait` too, for up to 30 seconds, and then let go.

Each request is one line:

    <id> <verb> [arg ...]

`<id>` is a number the tool chooses, echoed in the answer: digits, without a
sign or a 0 before them (but `0` itself), at most 18 of them. Arguments are
separated by spaces; an argument with spaces is put in double quotes, with `\"`
and `\\` inside them for a quote and a backslash. Any other backslash is
itself, so that a Windows path can be quoted as it is.

Each answer is one line of JSON:

    {"id": 7, "ok": true, "result": ..., "messages": [...]}
    {"id": 7, "ok": false, "error": "why", "messages": [...]}

`messages` are what SolveSpace would have shown in a message box while doing
it: they're captured, not shown, so that nothing waits for the user to dismiss
a box. Any error among them makes the answer `ok: false`; and an answer that's
`ok: false` has the first error among them as its `code`, and as its `error`
too unless the verb said why itself, so that `error` is never empty.

Requests are answered in order, one at a time, between the user's own clicks
and keys, so the sketch is never changed under a request, or by one under the
user.

### Handles

Everything in a sketch is named by its kind and number, in hex, as in the
`.slvs` file: `e:30004` (an entity), `c:1f` (a constraint), `g:2` (a group),
`r:3` (a request), `p:30010` (a parameter). The same numbers name the same
things in a copy saved by `snapshot`, and in a SolveSpace that has loaded it.

## Verbs

### Seeing

| verb | result |
|---|---|
| `hello <token>` | `{"version", "pid", "headless", "file"}` |
| `ping` | `"pong"` |
| `state` | the file, whether it's unsaved, the active group and workplane, what the mouse is doing, whether a dialog is up, whether the design sweep is running (`sweeping`), which group's paths are being walked to be drawn as a ghost, if any (`walkingPaths`, a group's handle or null), how many groups, entities and constraints, undo and redo depth, `steps`, and the active group's solve result and degrees of freedom, and `status`, `[{"key", "text"} ...]`, the lines of status the program is showing along the lower edge of the sketch (what it's doing just now, as it was once said in rows of the Property Browser), in the order their keys were first set, all of them, though the sketch has room for the two changed last; `[]` when there's none. `steps` counts every step remembered to undo, undone or redone since the sketch was opened or made, as `undo` stops counting once the history's full: the same twice, no step was remembered, undone or redone between, by the user or a tool, though what isn't remembered to undo may have changed, as a drag still going on, `config set`, playing the moves or scrubbing them; a batch's beginning isn't counted |
| `session` | the poses ticked and the branch flips found, which aren't saved (see the poses' actions); `session set <state>`, headless only, gives them |
| `config` | the settings that change what a request does, or how values are typed and shown, by names that stay the same: `units` (`mm`, `m`, `in`, `ft-in`), `digits-mm`, `digits-inch`, `digits-degree`, `si-prefixes`, `edit-new-dimensions`, `automatic-line-constraints`, `arc-dimension-diameter`, `check-closed-contour`, `snap-grid`, `grid-spacing`, `snap-to-image`, `fit-image-rotates`, `chord-tolerance` (%), `max-segments`, `redundant-timeout` (ms), `obstacle-clearance`, `nudge-angle` (°), `nudge-length`, `perspective`, `perspective-factor`, `explode`, `explode-distance`, `camera-navigation`, `turntable-navigation`, `toolbar`, `show-full-file-path`, `back-faces`, `show-contour-areas`, `export-shaded-triangles`, `export-pwl-curves`, `fix-export-colors`, `export-background-color`, `canvas-size-auto`, `animation-speed` (ms), `near-singular-below` (0 for never), `export-every` (s); lengths in mm, on and off as `true` and `false`. `turntable-navigation` turned on turns the view so that Z is up, at once |
| `selection` | `{"selected": [item...], "hover": item or null, "ghost": ghost or null}`: `ghost`, with nothing else hovered, the group's paths drawn as a ghost under the mouse, `{"group", "set", "step", "s", "tip"}`, `tip` as the tip there names it |
| `describe <h> [<h> ...]` | `[object ...]`, in full: an entity's points, their positions in mm, its parameters and their values; a constraint's entities, its value as shown and as held, whether it's a reference, its alias; a group's type, solve result and degrees of freedom; a text request's `font`, by its file's name, and whether it's kerned, `kerning` |
| `groups` | `[item ...]`, every group, in order |
| `list entities\|constraints\|requests [g:<h>] [limit <n>]` | `[item ...]`, of the group if one's given; at most 1000, or `<n>` |
| `textwindow` | `{"rows": ["...", ...]}`: the Property Browser's text, as shown, its check boxes as `[ ]` and `[x]`, its radio buttons as `( )` and `(o)` |
| `commands` | `[{"name", "label", "menu"} ...]`: every menu command, by the name `command` takes |
| `screenshot <path> [<width>x<height>] [fit] [overwrite]` | `{"path"}`: the view as it is, drawn to a PNG (by software, as `solvespace-cli thumbnail` does), the window's size if no size is given (800x600 headless); with `fit`, zoomed to fit the sketch for the picture only, the user's view left as it is. The path ends in `.png` (in any case); and, as for `snapshot`, it's never the sketch, nor what it links or shows, however it's named, nor anything else that's there already, an empty file too, unless `overwrite` is given |
| `fingerprint` | `{"hash"}`: of the sketch as it would be saved, its numbers to within 1e-9, those that are nothing to within that left out, as nothing is, and without where dimensions' labels are, which a new one's are placed by the view's zoom; what it links and shows by where they are in full; the same for the same sketch, and for what's loaded from a `snapshot` of it, wherever that's saved |

An item is the short form: `{"h", "kind", "type", "desc", "group"}`; and a
whole body selected, as `select-clearance-body` selects it, by its stand-in,
has `"body": true` too.

### Changing

Each change can be undone in SolveSpace, as a change of the user's can.
Changes are refused while something is being dragged (or the view panned or
turned with the middle or right button, or the motion window's plots
scrubbed), and while another
tool's batch is open; and every request but `ping` and `state` while a dialog,
or the menu the user's right button opens, is up. While a line or curve is
being drawn, its last point following the mouse, what would be remembered to
undo is refused (`set`, `move`, `act`, `edit`, `activate`, `undo`, `redo`,
`batch-begin`, `batch-end`, `click`, `type`, `click-icon`, and `command` but
for the View menu's, those that draw, Toggle Construction, Unselect All, which
is Esc, and Anywhere In 3d), since Esc, ending it, undoes the step it was
begun with; and so is `home`, which would end it, the part drawn left; the
mouse and the keys aren't. So too while a spline is being drawn, which Esc
ends, kept as far as it's drawn: its step is of all of it, and none comes
between. The bridge's own setting and
port, on the configuration page, are left to the user.

| verb | does |
|---|---|
| `select <h> ...` | selects these, and nothing else |
| `select-add <h> ...` | selects these too |
| `unselect <h> ...` | unselects these |
| `clear-selection` | selects nothing |
| `command <name>` | as if the menu command were chosen, on what's selected: `command distance-diameter` with two points selected dimensions them. Commands that would open a file dialog, or quit, are refused. |
| `set <c:h> <value>` | types the value into the dimension, as the user would: in the units shown, an expression, `+=2` or `-=2` |
| `move <e:h> <x> <y> <z>` | drags the point to there (mm), as the mouse would, solving as it goes |
| `activate <g:h>` | makes the group the active one |
| `undo`, `redo` | as Edit → Undo and Redo |
| `batch-begin`, `batch-end` | what's done between them is undone in one step; between them, `undo` and `redo` go back and forward as far as where the batch began, and no further, however they're asked for (`command undo` and `key ctrl+z` too). A batch is its tool's: only it changes anything, or ends it, till it's ended, as it is when that tool disconnects. One with nothing done in it leaves no step to undo, and what could be redone before it as it was; one undone past where it began, as by the user meanwhile, folds nothing, and leaves what can be redone. `batch-end` is refused while the user's dragging something, which it would fold in half done, and while a line or curve is being drawn, whose step Esc undoes, or a spline, whose step it would fold in half drawn; a batch whose tool has gone, or ended as the bridge stops, is ended once the drag, or the drawing, is |
| `config set <name> <value>` | sets one of `config`'s, as the configuration screen would, and answers them all; in the user's SolveSpace, only while Configuration's "and change these settings", under the bridge, is ticked (as it is unless they untick it), which only they can change. So too, while it's unticked, whatever else a tool would change the user's settings by: the configuration page's boxes (`edit grid-spacing`, `edit background-color`, ...), the actions that set them (`set-chord-tolerance`, `set-max-segments`, `set-default-clearance`, `analysis-video`, `image-fit rotates`, `factory-default-styles`, which sets the background), a click on their links, and typing into the boxes those open; and the dimension stream, which listens on the network, is left to the user always, as the bridge is. On and off as `on`, `off`, `true`, `false`, `1` or `0`; numbers as plain text; `units` by name |
| `snapshot <path> [overwrite]` | `{"path", "hash"}`: the sketch saved as a copy there; never over the sketch's own file, nor what it links or shows, nor what those link or show, however it's named (another case, a short name, a link to it, a hard link, another drive's name for it); nor over anything else that's there already, unless `overwrite` is given; and on Windows not to a path with a `:` past the drive, as a stream, nor a name that ends in a dot or a space. What's open, and whether it's saved, are left as they were |
| `save` | headless only: saved over the file it loaded |
| `quit` | headless only: stops it |

### The Property Browser and the motion window, as the user clicks them

`<window>` is `property` (the Property Browser) or `motion` (the motion
window; while it's hidden, it isn't shown again, so `textwindow`, `click`,
`type`, `hover` and `tips` refuse it). `textwindow [<window>]` (property if none is given) answers

    {"window": "property", "rows": ["...", ...],
     "links": [{"row": 3, "col": 6, "text": "edit", "n": 2,
                "id": "edit-pose:2"}, ...],
     "edit": null}

with every link on the screen: its row and column, its text, and `n`, which of
the links with that text it is, from the top, counting from 1. `edit`, while
an edit box is open in that window, is `{"row", "col", "value"}`, `value`
being what it was opened with.

| verb | does |
|---|---|
| `click <window> <text> [<n>]` | clicks the link with that text (the `n`th, if there are several); answers `{"clicked": {"text", "n", "row", "col"}, "textwindow": ...}`, the window as it is afterwards |
| `click <window> @<row>:<col>` | clicks what's there, answered the same |
| `type <window> <text>` | types the text into the window's open edit box, and presses Enter; or, as `type sketch <value>`, into the box on the sketch for a dimension's value, which opens as one's made (if *edit newly added dimensions* is on) or double-clicked: `state`, `command` and the mouse's answers say which, as `"editing": "c:2"` |
| `answer-next yes\|no\|ok\|cancel\|file <path> [overwrite] ...` | the dialogs that would wait for the user during the same tool's next request are answered so, where they can be; what none takes is said, `answer-next: not taken`, in that request's answer, a `wait`'s too, which takes none |
| `home` | as the user would start: nothing selected, nothing pending, the Property Browser at its home screen, and the motion window on its first tab |

A dialog that would wait for the user during any request, as a link's asking
whether to go on, isn't shown: it's answered as `answer-next` said, or
otherwise cancelled (or answered no, or ok, whichever it has), and its text is
added to `messages`, as `dialog: <text> -> <answer>`.

`answer-next` takes as many answers as there'll be dialogs, in order: `yes`,
`no`, `ok` and `cancel` for a message, and `file <path> [overwrite]` for a
file dialog, which is then given that file, as if the user had chosen it there
(a relative path is taken from where SolveSpace was started; give it whole).
A dialog for saving, as Save As's or an export's, takes it only where
`snapshot` would write: never the sketch's file, nor what it links or shows,
however it's named, but that Save As may save over the sketch's own file; and
over anything else that's there, only with `overwrite` given after the path.
Otherwise it's cancelled, and what's said says why, as `dialog: choose a file
-> cancel: won't write over C:\proj\part.slvs, which is the sketch, or what it
links or shows`. What an export writes beside the file chosen is held to the
same, the file's `overwrite` for its own: an OBJ's `.mtl`, the motion
window's table's `.svg` of plots, and an analysis's folder for each motion
set beside the page, which, if it has anything in it, is written into only
with `overwrite`, and then not over the sketch, nor what it links or shows,
in it. Otherwise the export's refused, as `no mesh exported: won't write over
C:\out\part.mtl, which is there already, unless told to overwrite it`, `no
trajectory exported: ...`, or `no analysis exported: won't write into
C:\out\1 main, which has files in it already, unless told to overwrite
them`. A dialog for opening a file takes any. Each dialog
takes the first answer it can; but one with only OK takes none, as it asks
nothing. `answer-next file C:\out\part.step` then
`command export-surfaces` exports there; `answer-next yes file C:\x.slvs` then
`command save-as` answers a question and then the file dialog. An answer no
dialog takes is said in `messages`, as `answer-next: not taken: yes`. Without a
file answer, a file dialog is cancelled, as before, and the command does
nothing more. Only Exit is left to the user. New and Open ask first, as they
do the user, if what's open has changes that aren't saved: cancelled, so that
nothing's put away, unless `answer-next` said `yes` (save it first) or `no`
(don't); and they're refused while a batch is open.

### The mouse and the keys, over the sketch

Points are in mm, in the sketch; each is put where it's drawn in the view, as
it is now, and the mouse is moved, pressed and let go there, as the user's
would be, so that what's under it is what's picked, and a point that's drawn
lands where it was given, if that's in the workplane. Each of a point's three
numbers is finite, and less than 1e12. While the sketch's window is minimized
there's nowhere for the mouse to be, and the mouse's verbs are refused.

| verb | does |
|---|---|
| `mouse move <x> <y> <z>` | moves the mouse there, without a button: what's under it is hovered |
| `mouse click <x> <y> <z> [shift] [ctrl]` | moves it there and clicks: selects what's there, or, with a tool from the menus (`command line-segment`), puts a point there |
| `mouse double-click <x> <y> <z>` | as a double click, which edits a dimension that's there |
| `mouse drag <x1> <y1> <z1> <x2> <y2> <z2> [steps <n>] [shift] [ctrl]` | presses at the first, moves to the second in `n` steps (20), and lets go: drags what's there, as the user would, with what holds it, as pins and prods, holding it |
| `mouse wheel <x> <y> <z> <clicks> [shift] [ctrl]` | so many clicks of the wheel there (-100 to 100, positive in; shift a tenth): zooms about there, or with the push brush waiting, sizes it, 1.2 times a click, unless ctrl, though not to 1e10 mm or more; or over the label of a dimension that's selected, in pose mode, steps it, as its spinners do, once whatever the clicks, a tenth as far with shift, unless ctrl; answers `"view"`, as it's left, and `"brush"` (its radius, or null) too |
| `mouse path <x1> <y1> <z1> <x2> <y2> <z2> [<x> <y> <z> ...] [steps <n>] [shift] [ctrl]` | pressed at the first, dragged through each in turn, `n` steps (4) from each to the next, let go at the last; 10000 steps at most, all of it, as for `brush` too |
| `mouse select-box <x1> <y1> <z1> <x2> <y2> <z2> [steps <n>] [shift] [ctrl]` | a drag from over nothing, selecting what's in the box; refused if a press at the first would take something, which it would drag, if the box is 10 pixels or less corner to corner, or while a tool waits for the mouse |
| `mouse drag-label c:<constraint> <x> <y> <z> [steps <n>]` | its label dragged from where it's drawn to there, one step to undo; answers `"label"`, where it's drawn now; refused for one with no label, where a press wouldn't take it, or while a tool waits for the mouse |
| `mouse brush <radius> <x1> <y1> <z1> [<x> <y> <z> ...] [steps <n>] [shift]` | the push brush, begun if it isn't (in pose mode), of that radius in mm (from 1e-6, and less than 1e10), stroked through the points (4 steps from each to the next); with shift, as it's let go, left as a post; then waiting to push again, as after the user's stroke, till `key esc`; answers `"brush"` |
| `key <key>` | as a key pressed in the sketch's window: `esc`, `del`, `enter`, `tab`, `backspace`, `f1` to `f12`, or a character, with `ctrl+` and `shift+` before it, as `ctrl+z` |

Each answers `{"pos": [x, y, z], "hover": item or null, "pending": n,
"editing": ..., "selected": [item ...]}`, `pos` being where the mouse is, in
the sketch, and `pending` what the mouse is doing, as in `state`. The right
button is `context-menu`, below, since what it opens is a menu that would
wait for the user.

A point that's beyond the window's edge, or under the toolbar, where the
user's mouse couldn't press it, is pressed with the view panned, for as long
as that takes, so that it's in the middle; and a drag too long for the window
is done zoomed out, till it fits, which picks what's under the first point
from a little further round it. The view's then put back. Where the window
remembers the mouse was is kept where it was in the sketch, as the view's
changed, since a point being drawn moves as far as the mouse does, from there.

A click on a link, `act`, or any press of the mouse (not `mouse move`, which
only hovers), first closes an edit box that's open, as Esc would, rather than
doing only that, as the user's click would; and
with the box on the sketch open, `key esc` closes it, and other keys are
refused, since they'd be typed into it.

### Timers, the right button, the view, the windows' plots, and waiting

Each part is in its own source file: `src/bridgetimers.cpp`,
`src/bridgemenu.cpp`, `src/bridgeview.cpp`, `src/bridgewatch.cpp`, and for
the windows, `src/bridgewindows.cpp`.

**Timers, headless.** In `solvespace-cli serve`, what SolveSpace schedules to
be done later is done when it's due, between requests, as in the GUI: playing
poses, a walk through the moves done a slice at a time, a drag's slices; but
not autosaving, since a tool saves what it changes, or doesn't. A
headless-only verb waits for it:

| verb | does |
|---|---|
| `settle [<ms>]` | headless only: does what's scheduled, as it comes due, until nothing is due within 50 ms, or for `<ms>` (5000 if not given, 600000 at most); answers `{"settled": true or false, "ms": how long it took}` |

**The menu the right button opens.**

| verb | does |
|---|---|
| `context-menu <x> <y> <z>` | as the right button pressed and let go there (in mm, in the sketch, put in reach as the mouse's points are): the menu it would open, `{"items": [{"label", "enabled", "checked"}, ...], "chosen": null}`, a separator as `{"label": null}`, a submenu with its own as `"items"`, and nothing chosen from it |
| `context-menu <x> <y> <z> choose <label>` | the same, and that item chosen, as if clicked, if it's on the menu or a submenu of it and isn't greyed; answers the items and `"chosen": <label>` |

A label is matched as it's shown, with any `&` taken out. What the press
selects, as the right button may, is as it would be, whatever's chosen. An
item that isn't there is an error that lists those that are; and one that's
greyed, or no menu at all opening there (as when the press ends a line being
drawn), is an error too; in each, nothing's chosen.

**The view.** Changing it changes the user's view, as their mouse would; it
isn't undone, and isn't recorded in a sandbox.

| verb | does |
|---|---|
| `view` | `{"projRight", "projUp", "offset", "scale", "perspective", "width", "height"}`: the view as it is (`perspective` true or false), and the window's size in pixels |
| `view set [projRight <x> <y> <z>] [projUp <x> <y> <z>] [offset <x> <y> <z>] [scale <s>] [perspective on\|off]` | sets those; `projRight` and `projUp` made square to each other, and unit |
| `view fit` | as Zoom to Fit (which fits what's selected, if anything is) |
| `view top\|bottom\|left\|right\|front\|back\|iso` | looking along those, as `solvespace-cli thumbnail --view` has them (`front` is the XY plane), with the middle of what Zoom to Fit would fit put in the middle, and the scale kept |
| `view rotate <degrees about up> <degrees about right>` | as dragging with the middle button would: `projRight` turned about `projUp` (about Z, with turntable navigation), and `projUp` about `projRight`; a drag to the left, or up, is positive |
| `view zoom <factor>` | 2 is in, twice as close, about the middle of the window |
| `view center <x> <y> <z>` | that point in the middle of the window |
| `view full-scale` | as the view's page does it: a mm on the screen a mm, at the window's pixels per inch |
| `resize <width>x<height>` | headless only: the size of the window that isn't there, as `serve --size <width>x<height>` sets it at the start (800x600) |

Each answers the view, as `view` does. It's set at once, without the
animation the menus have; and it's refused while the user's dragging, but
for `view` by itself. Where the window remembers the mouse was is kept where
it was in the sketch, as the mouse's verbs keep it, so that a line begun
before the view's changed ends where it's given after.

**The motion window's plots, the tips, the icons, the colours.**

| verb | does |
|---|---|
| `scrub <seconds>` | as the user pressing on the motion window's timing plots where they start, at the first pose, and dragging along them to that time (past the end, the end), through the moves: it stops the poses playing, and is undone in one step; answers the motion window, as `textwindow motion` does. Only while the plots are shown: on the timing tab, for the active group in pose mode, its moves timed |
| `tips <window>` | what's said when the mouse is over things: `[{"row", "col0", "col1", "text"}, ...]`, from column `col0` to before `col1`, of the row `row` as `textwindow` counts them; for either window, as shown now, so what a screen says in a tip, not in a row, is read here. The Property Browser's are `[]` where its screen says none |
| `hover <window> <text> [<n>]`, `hover <window> @<row>:<col>` | the mouse over that link, without a click, as the user's would be: what it shows in the sketch is hovered. Answers `{"hovered": {"text", "n", "row", "col"}, "hover": item or null, "tip": what's said there, or null, "textwindow": ...}`. Refused while an edit box is open, as the mouse then does nothing over the window |
| `icons` | the Property Browser's icons along its top, in order: `[{"name", "on", "tip"}, ...]`, with `"state"` too for those that go three ways |
| `click-icon <name>` | as if it were clicked; answers `{"clicked": <name>, "icons": [...]}` |

The icons are `workplanes`, `normals`, `points`, `construction`,
`constraints`, `faces`, `shaded`, `edges`, `outlines`, `mesh` and
`occluded-lines`. `on` is whether what it shows is shown; `constraints` goes
`all`, `dimensions`, `none` (off), and round again, `occluded-lines`
`invisible` (off), `stippled`, `visible`. `tip` is what's said over it, which
says what a click does.

An edit box opened with a colour picker, as for a style's colour, shows in
`textwindow`'s `edit` with `"colour": "#rrggbb"`, and `type property` takes a
colour as `#rrggbb` or as three numbers from 0 to 255 (`type property 255 128
0`, or quoted as one); or as the box itself takes it, three from 0 to 1 with
commas (`type property "1, 0.5, 0"`).

**Waiting for what changes, and large sketches.**

| verb | does |
|---|---|
| `wait <ms> [selection] [sketch] [view] [screen] [any]` | answered once any of those changes (all of them, if none's named): what's selected or hovered, the sketch itself, the view, what the Property Browser shows; or after `<ms>` (600000 at most). Answers `{"changed": ["selection", ...], "state": ...}`, `changed` empty if nothing did. Requests after it, on the same connection, wait for it; others are answered meanwhile |
| `count entities\|constraints\|requests [g:<h>]` | `{"n"}`, without listing them |
| `list ... [offset <n>]` | as before, from the `n`th on |

`batch-end` answers `{"folded": <steps>}`; if the undo history couldn't hold
all that was remembered in the batch, `messages` says so, as only the last of
it can then be undone in one step.

### Names that don't change: links, actions and codes

**Links by what they do.** Each link in `textwindow`'s `links` also has an
`id`: what clicking it does, named from the function it calls, and what it
does it to, as `activate-group:2` or `select-constraint:1f` (the number in
hex), with `#2` after it for the 2nd on the screen that's the same, `#3` the
3rd. Where one function does several things, which is meant is told it by a
character, given after a dot, as `show-groups-special.c:0` for "only
unconstrained" and `nudge-constraint.+:1`; but for `l`, which most are told;
and as its number if it's a digit or `.`, `:`, `#`, a quote or backslash.
The names are the function's, without `Screen`, in lower case with dashes;
one of the motion window's named as one of the Property Browser's is
`motion-<name>`. They're made from `src/ui.h` as SolveSpace is built, so
every link function has one; a link whose function had none would be
`link.<character>:<number>`. An id doesn't change with the language, the
screen's layout, or the text of the link. `click <window> id:<id>` and
`hover <window> id:<id>` click and hover it, and answer it in `clicked` and
`hovered` as `"id"`; an id that isn't there is answered with those nearest
it. In a sandbox, clicks are recorded by id, and done again by id.

**Actions.** What the edit boxes and links do, done at once, without clicking
and typing: named, with what they're done to and the value, and checked as the
user's typing would be.

| verb | does |
|---|---|
| `actions` | `[{"name", "params", "about"}, ...]`: every action, `params` saying what it takes, as `g:<group> <text>` |
| `act <name> <arg> ...` | does it; answers what it did to, described, as `describe` would, or for what's only in the motion window, the window, as `textwindow motion` would, or null while it's hidden. The motion window's are done only where it offers them: of the active group, in pose mode, and of what its timing tab shows |
| `edit <meaning> [<handle> ...] [i <n>] <value>` | for what has no action yet: as the edit box for that meaning, opened for those, would take the value. The meanings are listed by `actions` too, as `edit:<meaning>` |

A style is `s:<hex>`, as its name on its page begins: one that's there, or one
of those every sketch has (whose pages don't offer a name or a fill colour to
change, so neither does `act` or `edit`); a pose is its letter,
as `B`, or its alias; `on|off` is how a choice that's ticked is given. What's
typed as the box would take it is too: an expression, in the units shown. An
action on a style answers `{"h", "kind": "style", "name", "width", ...}`, and
one on the configuration `{"kind": "configuration", "chordTolerance", ...}`.
A meaning is the name in `TextWindow::Edit`, lower-case with dashes, as
`ttf-text`; `edit` takes exactly the handles its box is opened for, and `i`,
where the box has one, which for a pose's or a set's is its number in the
group, as the links number them; and is refused where the box wouldn't be
opened, as for the value of a reference dimension, or text on what isn't text.
What `act` answers is described once the sketch is solved again. Any edit box that's open is closed first, as
Esc would; and it answers the window the box is in, as `textwindow` does,
which for those the motion window has is the motion window.

In a sandbox, `act` and `edit` are recorded, and done again.

Of the motion window's actions, a move is named by the pose it goes to, as
`B` for A to B; a motion set or a drive set by its name, or its number from 1,
and the free set as `free`; what's tracked, and the runs of a sweep, by their
number from 1, as they're listed. One on what's in the sketch answers it,
described: the group, the dimension or the point; one on what isn't, as how
fast the moves play, the motion window, as `textwindow motion` does; an
export, `{"path", "group"}`. One that can't be done fails, with why in
`messages`, as the box would have said it.

Of the sketch's actions, `shake-freedoms` and `step-dimension` start what
their links start, on a timer, and answer at once: what's shaking, or what's
being stepped; headless, `settle` runs them on. A shake ends by itself,
everything put back, after `seconds`, and anything that solves the sketch
again stops it sooner; it's only of the active group. `nudge` is one click of
a spinner per time, each its own step to undo, stopped where it can go no
further; a whole step-dimension run is one step, and in a batch, as apply
replays a sandbox's, all its steps are done before it answers, as `settle`
left them in the sandbox, so that what follows finds them done. `paste-transformed` starts
from what Paste Transformed's page starts with, so a tool needn't open that
page first. `image-fit` works on the image last fitted to the sketch, as its
page does, and `image-fit pick` is followed by `mouse click`s on the sketch
and then the image; `image-fit rotates` changes the user's setting, so it's
refused, as `config set` is, while "and change these settings" is off.

Of the styles' actions, a custom style is 0x100 or more; one every sketch has
offers only its stipple pattern and whether it's exported. `set-style-units`
keeps the size a width or text height is drawn at, at the view's zoom, or at
`<pixels per mm>` if that's given, and answers the style with the zoom it
used, `"scale"`; a click on the style page's units links answers that zoom in
`clicked` too. A sandbox records either as the action, at that zoom, so that
apply does it the same at whatever zoom the user's window is at. `assign-style`,
given no handles, is of what's selected; it's refused if any of it is derived
from another, which can't be given a style, rather than given to the rest.
`factory-default-styles` makes the background black, which is the user's
setting, so unless it's black already, it's refused, as `config set` is,
while "and change these settings" is off. Undone, the background is put back as
it was, and redone, black again; no other step's undo changes it.

Of the poses' actions, a pin is named by its pose and what it holds
(`unpin-pose g:2 A e:60002`), and a branch flip by its number from 1, as
listed, of those found last by `command find-branch-flips-of-selected` while
they're still of the sketch as it is; none are, once a sketch is opened or
made new. What takes the selection for the user
takes handles for a tool: `copy-pose-to-ticked g:2 e:<point> [e:<line>]`,
`set-drive-set-dimensions g:2 <set> c:...`. The overlap rules' actions
refuse the rule an obstacle keeps by itself, which isn't drawn, and is its
obstacle's. What isn't saved answers what it changed, not the sketch: `{"kind": "ticked", "group", "poses"}`, `{"kind":
"play", "playing", "group", "loop"}`, `{"kind": "envelope", "group", "shown",
"perBody", "preview"}`, and `{"kind": "branch-flips", "found", "everyPose",
"group", "flips", "arrangement", "flipped"}`, `arrangement` counting from 1 as
the page does. `select-moving` answers the selection, as `selection` does.

A group's paths between its poses are drawn over the sketch whether or not
it's the active group: `set-group-paths g:<group> none|set|sets`, none, those
of the motion set it's in, or of every set but tests, kept with the group,
saved, and undone, as the radios on its page and the tick in the list of
groups; `preview-paths` and `other-motion-sets` set it too, `set` and `sets`.
The active group's, of the set it's in, is the preview; the rest are walked
once each, on a timer, a group a time (`state`'s `walkingPaths`; headless,
`settle` runs them on), and again only when what they're of changes, and drawn
as ghosts. A group after the active one isn't solved, so isn't drawn, which
its page says; unless it isn't built on the active group, by nothing of its
constraints, workplanes or joint angles followed, directly or through a group
between them that is (anything but a sketch is built on everything before
it), when it's shown as it is, solved again only when what it's solved from
changes, not to be picked, and its paths drawn as a ghost:
`show-independent-groups on|off`, a setting, not saved, as the View menu's
Show Independent Later Groups, answers `{"kind": "later-groups", "on",
"shown": ["g:<group>", ...], "hidden": [{"group", "why"}]}`; and `describe`
of a group after the active one, `"afterActive"` (`shown` or `hidden`), with
`"hiddenBecause"` if hidden. `describe g:<group>` answers `"paths"` (`none`, `set` or
`sets`), `"pathColor"` (`#rrggbb`, once it's been drawn), `"motionSets"`
(`[{"name", "own", "test"}]`, with more than one), and `"pathsDrawn"`
(`[{"set", "walked", "steps", "lines", "failedAt"}]`, `failedAt` the S where
it couldn't be solved, or null). `set-motion-set-test g:<group> <set> on|off`
marks a set as a test, of any group, as its tick on the group's page does: a
test is left out of the analysis, of the paths of every set, and of the
clearance between every set's sweeps; `leave-out-of-analysis` is the same.
Ticks, the loop, the envelope and every-pose aren't remembered to undo;
showing only what drives, or only what has an alias, is saved with the group,
and is. The poses ticked and the branch flips found, with every-pose, aren't
saved: `session` answers them, `{"ticked": {"g:<group>": ["<pose>", ...]},
"branchFlips": {"found", "everyPose", "group", "held", "flips"}, "state"}`,
`state` being all of it as one word; and `session set <state>`, headless
only, makes a SolveSpace's those of another with the same sketch, as a
sandbox is given the live one's when it's made (see below).

`act export-analysis g:<group> <path> [overwrite]` writes the analysis as its
link does, a page there and beside it a folder for each motion set not
marked as a test, as `1 main`, but doesn't open it; and answers `{"path", "group"}`. The
page is held to what `snapshot` would write; each set's folder as when the
export's dialog takes a tool's file: written into, if it has anything in it,
only with `overwrite`, and then not over the sketch, nor what it links or
shows, in it. In a sandbox it's recorded with `overwrite` after it. Of the
obstacles, `select-clearance-body` and `go-to-least-clearance` take the
obstacle by any of its lines or curves, and a body by its place under it,
from 1, nearest first; overlays are by the name the motion window lists them
under, "drawn over the sketch". Only what's shown (the video, the
uncertainty, the gaps, the sweeps, the overlays, and where S is) isn't
remembered to undo; marking a set as a test and watching a clearance are,
each once.

**Everything, by name.** `operations` answers how each thing the user does
is done by a tool:

    {"links": [{"link": "pose-teach", "which": "", "how": "act teach-pose",
                "note": ""}, ...],
     "commands": "...", "mouse": [{"name": "mouse drag", "about": "..."}, ...]}

Each link function, by the name its ids begin with; `which`, the characters
after the dot it's meant for, or `""` for all; and `how`, a verb and what it's
given first, as `act teach-pose`, `edit pose-s`, `config grid-spacing`,
`command unselect-all`, `select`, `hover`, `set`, `view` or `activate`,
several with `; ` between, and `note` saying what's given next. `click` is
for what only changes what's shown, as a page or a tab, done by clicking the
link by its id; `user` for what's left to the user, `note` saying why. Every
menu command is done by `command <name>`, as `commands` lists them; and the
mouse's and the keys', as `mouse` lists them. `operations <link id>`, as
`textwindow`'s links have it, answers only what that link does, as
`operations pose-next.t:2`. Every link function has an entry, as the tests
check, as one's added; and each names a verb, action, meaning, setting or
command that's there.

**Codes.** Each message, as what's said by an error, a message or a question,
has a code that doesn't change with the language: what it says in English, in
short, as `bad-selection-for-horizontal-vertical-constraint`. Answers carry
them beside `messages`, in the same order, as `"codes": [...]`; and a request
that fails because of one has its code as `"code"`.

## Doing it to a copy first

`slvs-ctl sandbox new <name>` saves a snapshot of the SolveSpace the user has
open, and starts `solvespace-cli serve` on it. What's sent to the sandbox
(`slvs-ctl --sandbox <name> ...`) changes only the copy, and each change is
recorded. `slvs-ctl sandbox apply <name>` then does the same, in order, to the
one the user has open, as one step they can undo; but only if what they have
open is still what was copied (by `fingerprint`), since the handles in what was
recorded mean what they meant in the copy. Both start as `home` has them, so
that a click on a link, which is recorded by its text and `n`, finds the same
link in each: a sandbox is sent `home` when it's made, and the one the user has
open is sent `home` before what was recorded is done to it. The mouse's points
are in the sketch, not the window, so that they land on the same things,
though the views differ; but what's picked within a few pixels of a point
depends on how far the view is zoomed, so give points on what's meant. So that
it's the same, a sandbox is made with the window's size and the view of the
SolveSpace it's copied from (`serve --size`, then `view set`).

What's recorded in a sandbox, and done again by apply: `select`, `select-add`,
`unselect`, `clear-selection`, `command`, `set`, `move`, `activate`, `undo`,
`redo`, `click`, `type`, `answer-next`, `mouse`, `key`, `home`,
`context-menu` (with or without `choose`: the right press itself selects, and
ends a line being drawn), `scrub`, `click-icon`, `act` and `edit`. Not: what
only looks, the view, `resize`, `settle`, `wait`; but a `settle` that runs a
design sweep (`act sweep`) to its end is recorded as `settle`, and apply,
replaying it, doesn't send it but waits, up to 600 s, till the user's own
sweep, which runs by itself, has ended (`state`'s `"sweeping"`), so that what
came after it in the sandbox, as `apply-sweep` or `clear-sweep`, comes after
it there too. After an apply, the sandbox is sent `home` too, so that both
start the next from there.

A sandbox is given the settings, and the poses ticked and branch flips found
(`session`), of the SolveSpace it's copied from, as it's made; and apply is
refused, saying which, if the user's differ from those its journal began
with, as what's recorded may then mean something else there (unless forced,
which leaves the sandbox diverged), and compares them again after.
