Changelog
=========

3.3 - release date TBD
---
Geometric Modelling Kernel (NURBS)

Thanks to Claude Fable 5
* Numerous bug fixes relating to flat surfaces and edges.
* Some bugs relating to curved surfaces fixed.
* Fixes when edges intersect tangent on the edge of a surface.
* Significant reduction in red lines, naked edges, and missing surfaces.

Solver:
* Improved ability to solve constraints with large dimensions/values.

Constraints:
* Length / Arc Ratio (Z) accepts any number of line segments and arcs,
  locking the ratio of each one to a single reference element.
* Joint angles (Constrain -> Toggle Joint Angle, Shift+U): a signed angle
  between two lines in a workplane, positive counter-clockwise about the
  workplane normal, of any number of turns, for modelling rotating joints.
  In 3d, out of any workplane, a joint angle turns about an axis chosen for
  it: select the angle and a line segment, a normal, or a workplane, whose
  normal it is, and choose Toggle Joint Angle; by the right hand rule about
  it, measured square to it, so that the axis can itself turn, as a joint's
  pin does with the link that carries it. Older versions open these as plain
  angles, with the same geometry, in 3d where the lines are square to the
  axis.
* Dimensions can follow a joint angle: select the joint angle, then other
  dimensions or line segments, and use Length / Arc Ratio (Z) to keep them
  in proportion to it, like gears or a rack and pinion, or for other joint
  angles Length / Arc Difference (J) to keep them at a fixed offset. This
  holds through any number of turns, and for a reference joint angle too.
  A line segment follows by the signed distance of its end from its start
  along a rail, a locked construction line, so it can pass back through
  zero; and a follower by a ratio can be given its value at zero, as
  "ratio, value".
  A follower can be paused and resumed (select it alone and use Z or J, or
  from the list of dimensions), without anything moving.
* The dimensions of the active group are listed on the home screen, where
  they can be edited, made reference or driving, and deleted; and stepped
  down or up by spinners, the others staying as they are, by a step for
  angles and one for lengths, which can be changed there.
* Constraints anywhere along a cubic spline, not only at its ends, in a
  workplane or in 3d: a point on a spline (On Point / Curve / Plane, or by
  placing a point on one); a line, a circle or arc, or another spline
  tangent to it where they touch (Parallel / Tangent, for ones that don't
  share an endpoint); and a line normal to it where it meets it
  (Perpendicular). Where along the spline is solved for, starting from where
  it's nearest, and goes on from segment to segment as things move, and
  round a closed spline. A spline goes on past its ends as its end segments
  carried on, as a line goes on past its points. These are in libslvs too,
  as SLVS_C_PT_ON_CUBIC, SLVS_C_CUBIC_LINE_TANGENT_AT, SLVS_C_CUBIC_LINE_NORMAL,
  SLVS_C_CUBIC_CIRCLE_TANGENT and SLVS_C_CUBIC_CUBIC_TANGENT, with
  Slvs_TangentAnywhere. Files using them can't be opened by older versions.

Poses:
* A group can be taught a list of up to 20 poses, A, B, C and so on, each
  the values of all of its dimensions (Analyze -> Teach New Pose,
  Ctrl+Shift+J; Re-teach This Pose, Ctrl+Shift+K; or on the group's page,
  where poses can also be inserted and deleted). In pose mode (Analyze ->
  Toggle Pose Mode, Ctrl+Shift+M) the group moves from each pose to the next
  as S goes from 0 at A to 1 at B, 2 at C, and beyond the first and last.
* Each move is made by the dimensions chosen to drive the move to its pose,
  each set by S, going in proportion from its value in the pose before to
  that in the pose after: by joint angles, a move in joint space; by the
  position of a tool, a straight line. A dimension that doesn't drive a move
  is held at its own value through it, like the length of a link, or a
  joint locked for it; or it's free, and only measures. In pose mode the
  list of dimensions chooses which, drives, held or free, for each
  dimension, for the move that it names: the one that S is in, or at a pose,
  the move to it, forward from the pose before, leaving the other moves as
  they were. A new pose is moved to as the move that the group is in when
  it's taught is, or from the second pose, by the joint angles and whatever
  else has changed, the rest held, and references free. A drag from a pose
  goes on into whichever move it's dragged along. The list says whether the
  move is fully driven, or how many degrees of freedom are left in it, or
  which of those driving or held to make free, when there are too many. Its
  rows for what drives the move are highlighted, and showing only what
  drives hides the others; and each dimension's name is coloured by its
  kind: distances, angles, joint angles, diameters, and ratios.
* The moves are timed, in seconds, each from rest to rest along a trapezoidal
  profile: speeding up evenly, at a steady speed, then slowing down evenly.
  Each move takes the time typed for it, with how long it speeds up for, or
  else as little as the limits allow: a dimension can be given a maximum
  speed and acceleration, in its units per second; those driving the move
  start and stop together, and those free in it, like the joints of an arm
  moved by the position of its tool, are kept to theirs too, by taking
  longer. Playing goes in real time, at a speed that can be changed.
* The motion window (View -> Show Motion Window, Shift+Tab, or from the play
  row of the poses) shows how the active group's moves go in time: playing
  them, and going to a time; a table of the moves, each one's time and how
  long it speeds up for, and what set them, all of which can be changed
  there; a table of the dimensions that drive any move, their limits, and
  how fast each goes, and speeds up or slows down, in the move that S is in
  and the most in any; and a table of plots, a row for each of those
  dimensions, of its value, speed and acceleration against time, with the
  poses, its limits, and where S is, marked, along which S is moved by
  clicking or dragging. In a move with its time typed, the top speed or the
  acceleration of one that drives it can be set instead of how long the
  move speeds up for, which is then found for it, keeping the time; or what
  it could be in that time is said. What can be changed is in the colour of
  a link, and hovering over anything in the tables says what it is. A point
  that two or more of those dimensions place, as x and y place the tip of a
  tool, has a row of its own in both tables: how far it has gone along its
  path, and how fast it goes, and speeds up, itself, in whatever direction;
  for distances square to each other, the root of the sum of the squares of
  theirs. Any point of the group can be followed there too, as the tip of an
  arm moved only by its joints: select it, and in the property browser,
  follow its motion. How fast a point itself goes, and speeds up, can be
  limited, which moves timed auto keep to: along a straight line, as quick as
  a trapezoid can go within both; along a path that bends, scaled so that
  where it's nearest either, it meets it. And in a move with its time typed,
  its top speed or acceleration can be set, as for a dimension, how long the
  move speeds up for found by trying, which solves nothing again. Moves timed
  auto are as quick as all of their limits allow, of dimensions free in them
  too, whether that's quicker or slower than their drivers alone would have
  them. The plots come from walking the moves, without solving again, and
  follow S as the moves play. It exports, through all of the moves, a table
  of the time, S, and each one's value, speed and acceleration, and plots of
  those against time, with the poses and limits marked.
* S can be set, stepped and played from the group's page, or from the home
  screen, which shows the poses above the dimensions they're taught from;
  dragging the sketch moves along the moves, from one to the next, stopping
  at the first and last pose: what's dragged goes along the path it takes,
  S moving to where that comes nearest the mouse, searched for from where S
  is, so a path that crosses itself doesn't jump, and the group solved there
  with nothing pulled toward the mouse; a line segment by the place on it
  that was grabbed, a curve by its nearest point. What doesn't move with S,
  or anything while a pose is edited, is dragged as before. The dimensions
  driving the move that the group
  is in are highlighted in the sketch and labelled DRIVES, and everything
  else can be hidden.
  The group's page shows for each move how many dimensions drive it, and
  warns of any degrees of freedom left, of moves that can't be solved, and
  of poses that a move arrives at differently from how the next one leaves,
  as with an elbow that flips. Analyze -> Preview Pose Paths (Ctrl+Shift+R)
  shows, faintly, the lines and curves that move at each step, and the
  paths of the selected points, if any, a tick at each step, red where the
  sketch can't be solved or would jump. Shaping a pose by dragging walks all
  of the moves again as it goes, as often as leaves the drag time to follow
  the mouse, so that the paths, the moves' timing, and the motion window's
  tables and plots show what it does to all of them; and so does dragging
  anything else that changes the moves, as a point that what's followed is
  measured from, which is told by the group no longer being where the walk
  found it at S. Moving along the moves by dragging doesn't. Joint angles keep
  counting turns through the moves, and one that only measures keeps its
  count, one solve to the next, even where the geometry is nearly singular,
  and at a pose is counted from where it was taught. Plain angles don't
  move, and dimensions that follow a joint angle follow it. Older versions
  open the sketch as it was saved.
* Poses can be taught and changed by dragging. Edit beside a pose goes to
  it and holds the group there, its dimensions its own, to type or make
  reference or driving, as out of pose mode, and whatever is done is
  recorded in the pose, until done, or S is moved. A drag then moves what
  drives the move to the pose, while what's held holds, instead of moving
  along the moves; and which dimensions drive it can be chosen then too.
  A value typed for one held in every move is its value in every pose. In pose mode, a new pose
  is edited as soon as it's taught, starting where the group is, and typing
  a dimension's value at a pose edits that pose. Pose mode can be turned on
  with fewer than two poses, which the poses then say; until there are two,
  drags turn the joints, to shape each pose before it's taught.
* A move can speed up and slow down along an S-curve instead of a trapezoid
  (the motion window's "smooth", for each move): its acceleration goes up
  and back down evenly for that fraction of the time it speeds up for, from
  0, the trapezoid, whose acceleration jumps, to 1, never still, so that the
  acceleration never jumps, only how fast it changes. It takes as long, and
  speeds up for as long, as the trapezoid, and goes as fast, but speeds up
  harder at most, twice as hard at 1; and timed by limits, it takes longer,
  to speed up no harder than they allow.
* Moves can be blended at a pose between two, instead of stopping there, as
  a robot controller blends them (Lloyd and Hayward): in the motion window,
  a fraction from 0, to stop, of the shorter of the time the move to the
  pose slows down for and the move from it speeds up for, 1 for all of it,
  or more, up to half of either move. The two moves overlap for that long,
  each at its own time, and the joints go smoothly from the one to the
  other, along an S-curve that adds no jump in their speed, nor in their
  acceleration. They're blended in the joints, the dimensions driving the
  moves made by the joints, even where one of the moves is along a line;
  and a move along a line is counted as if made by the joints, so a blend
  takes as long either way, and the path is the same backward as forward.
  Through each blend, the joints along each move, and everything in the
  blend, are solved for: so the blend, its plots, how far the points
  followed miss the pose, and the most each dimension and point goes and
  speeds up in it are as the motion is, and a blend that goes past a limit
  is shown in red. Blending takes acceleration, more the shorter the
  overlap, which overlapping for longer lessens. Playing, scrubbing, the
  plots and the export go through the blends.
* The paths of several groups can be drawn at once, whether or not each is
  the active group: ticked in the path column of the list of groups, beside
  the colour each group's drawn in, kept with it; or on the group's page,
  none, those of the motion set it's in, or of every set but tests. The
  active group's are the preview, as before; the groups before it are drawn
  as ghosts, walked a group at a time, and again only when what each is built
  on changes, where the groups it's built on are now. A ghost under the mouse
  is lit, and named in a tip: the group, the set and the step. A group after
  the active one isn't solved, so isn't drawn, which its page says. A motion
  set can be marked as a test, on the group's page whichever group is active:
  tests are left out of the paths of every set, the analysis, and the
  clearance between every set's sweeps. Which paths are drawn, each group's
  colour, and which sets are tests are saved, and undone.

* The groups after the active one that aren't built on it stay shown, as
  they are, with their paths, rather than hidden as the rest after it are: two
  arms each tied only to the reference planes or to a drawing linked in, say,
  whichever comes later. Solved again only when what each is built on
  changes, not to be picked, and their pages say why the others are hidden.
  View -> Show Independent Later Groups turns it off. Such a group, its
  paths shown, is no longer solved again and its paths walked again at
  every frame of the moves played, from what it only measures coming out a
  digit off in the last place each time it's solved.

Misc:
* With a large drawing linked in, as a STEP model of a cell, playing the
  moves, scrubbing the plots, and dragging are several times faster: the
  sketch's own lines are no longer slotted in among the drawing's at every
  frame, nor the drawing gone through to put them away again.
* Every SolveSpace open can be reached by the bridge for other tools, not
  just the first: where its port's taken, as by another SolveSpace, it
  listens on another, found by tools as before, and what each has open is
  kept up to date for a tool choosing among them.
* Initialize the color picker to the current color instead of black.
* Fix some file dialog issues.
* small fixes in the web version

3.2
---

Geometric Modelling Kernel (NURBS)

* Improve the difference boolean operations.
* Extrude groups have a checkbox to allow skewing - 3 DoF for the extrude direction.

Constraints (new and improved):

* Add Parallel and Perpendicular constraints for 2 faces.
* The equal angle constraint is moved to the `N` shortcut and menu item to allow equal length (`Q`) to be applied to three or four lines.
* Allow tangent on arcs/lines/splines without coincident endpoints.

Allow these constraints to be applied to more entities at once:

* More than two line Segments - equal length.
* More than two Arcs and/or circles - equal diameter/radius.
* Any number of Lines - horizontal or vertical.
* More than two points - horizontal or vertical.
* Point on face can be applied to a point and 1-3 faces at once.
* More than two points coincident.

Sketching

* `Image` sketch elements are not copied in 3d groups (extrude, lathe, revolve, helix) by default. `Toggle Construction` for an image to get the old behavior.
* New option to use radius instead of diameter for circle and arc dimensions.
* Dimensions on arcs default to radius instead of diameter. Uncheck `use radius` in the Property Browser to get diameters.
* `Text in True Type Font` elements now support basic kerning. Enable it with `apply kerning` in the Property Browser.

Translations (now in 10 languages!)

* Added Czech  cs_CZ.
* Added Japanese ja_JP.
* Update translation for French fr_FR, Russian ru_RU, Chinese zh_CN and Ukrainian uk_UA.

Other User interface changes:

* `CTRL+Tab` hides/shows the toolbar.
* Marquee selection of line segments is now precise.
* Speed up the animation when moving the view, for example when pressing `F2` or `F3`.
* The animation speed when changing the 3D view is configurable.
* Pressing ESC while drawing a sketch entity now deletes the entity rather than completing it.
* `CTRL+Shift+S` shortcut for "Save As..."
* New option "use camera mouse navigation" for camera (instead of the default model) rotation navigation.
* Sketches can be displayed with only dimensions visible (the button controlling visibility of constraints in the Property Browser has a new state).
* More entity types described in the text screens.
* A new option to `display the full path in the title bar`; or not.
* Handle smooth scrolling (mouse wheel zoom) on GTK/Linux.
* The embedded vector font (used for the UI and labels):
	* now has many new and improved Chinese characters
	* includes the Greek alphabet
	* improved "є"
	* added superscript 5 "⁵"
	* fixed crash when typing "£"
* Add an 'only unconstrained' option on the Property Browser home screen that shows only unconstrained groups.
* Some faces can be gragged. Linked objects can be moved by gragging their faces.

Solver

* Merged Python bindings for the geometric constraint solver to master.

Other

* STEP files now export as solid model(s).
* Merged a QT front end as an option for Linux builds.
* Merged and improved the experimental Web version (Emscripten port).
* Better Flatpack support.
* Several bug fixes and usability improvements.
* Allow 32 bit SolveSpace to access up to 4GB of RAM to allow working on larger projects.

Bug fixes:

* `Paste Transformed` on elements that contain a point-line distance does not flip any more.
* Fix saving assemblies when opened with a relative path on the command line.
* Windows: The Property Browser remains visible when going full screen (CTRL-F11).
* Fix crash when linking .STL and .EMN files with extensions in capital letters.
* Mac: Don't crash on file ops without changing dir.
* Fix incorrect arc handling when linking IDF files.
* Windows: avoid (sometimes) showing multiple messages when deleting an entity causes other entities to be removed.
* "Split Curves at Intersection" fixes:
	* Does not create a zero length edge when splitting lines intersecting in a T shape
	* Does not create an invisible zero length edge and jump the intersection point to (0, 0, 0) when splitting lines with coincident end points.
* Fix IDF import with THOU units.
* macOS: Fix some points not draggable on macOS 26 (Tahoe).
* Windows 10/11: Fix the button click area in the property browser shifting because the contents were rendered stretched or compressed.

3.1
---

Constraints:

* Arcs length ratio and difference.
* Arc & Line length ratio and difference.
* Allow comments to be associated with point entities.

Sketching:

* Support for pan, zoom and rotate trackpad gestures on macOS
* Add "exploded view" to sketches via "\\" key. Shows sketch elements separated
  by a configurable distance perpendicular to the sketch plane.
* Added Feet-Inches as a unit of measure. Inputs are still in inches.
  But the display shows feet, inches, and fraction of an inch.
* Added an optional "pitch" parameter to helix extrusions (in the text window)
* Allow use of Point & Normal to define "sketch-in-new-workplane".
* Update "Property Browser" live while dragging the sketch.

MISC:

* Add a link to the GitHub commit from which SolveSpace was built in the Help
  menu.
* Make all points, vectors and normals shown in the Property Browser into
  active links. This makes them explorable and selectable.
* Load 16bit PNG images correctly by re-scaling to 8bit.
* Fixed hang when trying to display characters missing from the embedded font.
* The main window vertical size can be as small as the toolbar.
* Configurable "SafeHeight" parameter instead of the fixed 5mm for G-code export.
* Add Spanish / Argentina translation.
* Move "perspective factor", "lighting direction" and "explode distance" from
  the "configuration" screen to the "view" screen.
* Add a "∆" suffix to groups which have "force to triangle mesh" ticked
* Gray the group name in the text window for groups with suppressed solid model.
* Added the ability to Link STL files.
* When linking circuit boards (IDF .emn files) show keepout regions as construction entities.

Performance:

* Speed up sketches with many constraints by roughly 8x by using the Eigen
  library in the solver. The maximum unknowns increased from 1024 to 2048.
* Add a "suppress dof calculation" setting to groups - increases performance for
  complex sketches.
* More changes to the ID list implementation.

3.0
---

New sketch features:

* New intersection boolean operation for solid models.
* New groups, revolution and helical extrusion.
* Extrude, lathe, translate and rotate groups can use the "assembly"
  boolean operation, to increase performance.
* The solid model of extrude and lathe groups can be suppressed,
  for splitting a single model in multiple parts to export,
  or if only the generated entities are desired, without the mesh.
* Translate and rotate groups can create n-dimensional arrays using
  the "difference" and "assembly" boolean operations.
* A new sketch in workplane group can be created based on existing workplane.
* TTF text request has two additional points on the right side, which allow
  constraining the width of text.
* Image requests can now be created, similar to TTF text requests.
  This replaces the "style → background image" feature.
* Irrelevant points (e.g. arc center point) are not counted when estimating
  the bounding box used to compute chord tolerance.
* When adding a constraint which has a label and is redundant with another
  constraint, the constraint is added as a reference, avoiding an error.
* Datum points can be copied and pasted.
* "Split Curves at Intersection" can now split curves at point lying on curve,
  not just at intersection of two curves.
* Property browser now shows amount of degrees of freedom in group list.
  It also shows a yellow "err" if the sketch has problems (e.g. self
  intersecting) that would propagate in subsequent groups.
* It is now possible to press "g" to toggle construction on new objects while
  they are still being drawn.
* Allow right click to end sketching of all entities.

New constraint features:

* When dragging an arc or rectangle point, it will be automatically
  constrained to other points with a click.
* When selecting a constraint, the requests it constraints can be selected
  in the text window.
* When selecting an entity, the constraints applied to it can be selected
  in the text window.
* Distance constraint labels can now be formatted to use SI prefixes.
  Values are edited in the configured unit regardless of label format.
* When creating a constraint, if an exactly identical constraint already
  exists, it is now selected instead of adding a redundant constraint.
* It is now possible to turn off automatic creation of horizontal/vertical
  constraints on line segments.
* Automatic creation of constraints no longer happens if the constraint
  would have been redundant with other ones.
* New option to open the constraint editor for newly created constraints
  with a value.
* New "redundant constraint timeout (in ms)" option to prevent UI freeze
  when looking for redundant constraints.
* Swap vertical and horizontal constraints when pasting rotated by 90/270
  degrees.

New export/import features:

* Link IDF circuit boards in an assembly (.emn files)
* Three.js: allow configuring projection for exported model, and initially
  use the current viewport projection.
* Wavefront OBJ: a material file is exported alongside the model, containing
  mesh color information.
* DXF/DWG: 3D DXF files are imported as construction entities, in 3d.
* VRML (WRL) triangle meshes can now be exported, useful for e.g. [KiCAD](http://kicad.org).
* Export 2d section: custom styled entities that lie in the same
  plane as the exported section are included.
* Added ExportBackgroundColor in configuration for EPS, PDF, and SVG files.
* STEP export includes object colors and transparency.
* Default "line styles" have a new "export these objects" option.

New rendering features:

* The "Show/hide hidden lines" button is now a tri-state button that allows
  showing all lines (on top of shaded mesh), stippling occluded lines
  or not drawing them at all.
* The "Show/hide outlines" button is now independent from "Show/hide edges".
* "View | Darken Inactive Solids" added. When turned off and a "sketch in plane"
  group is active solids form previous groups will not be "darkened" (have the
  s000d-#def-dim-solid style applied to them).

New measurement/analysis features:

* New choice for base unit, meters.
* New command for measuring total length of selected entities,
  "Analyze → Measure Perimeter".
* New command for measuring center of mass, with live updates as the sketch
  changes, "Analyze → Center of Mass".
* New option for displaying areas of closed contours.
* When calculating volume of the mesh, volume of the solid from the current
  group is now shown alongside total volume of all solids.
* When calculating area, and faces are selected, calculate area of those faces
  instead of the closed contour in the sketch.
* When selecting a point and a line, projected distance to current
  workplane is displayed.

Other new features:

* Improvements to the text window for selected entities and constraints.
* Ambient light source added in text window to allow flat shaded renderings.
* New command-line interface, for batch exporting and more.
* The graphical interface now supports HiDPI screens on every OS.
* New option to lock Z axis to be always vertical when rotating the view,
  a.k.a. "turntable navigation".
* New button to hide all construction entities.
* New link to match the on-screen size of the sketch with its actual size,
  "view → set to full scale".
* When zooming to fit, constraints are also considered.
* Ctrl-clicking entities now deselects them, as the inverse of clicking.
* When clicking on an entity that shares a place with other entities,
  the entity from the current group is selected.
* When dragging an entity that shares a place with other entities,
  the entity from a request is selected. For example, dragging a point on
  a face of an extrusion coincident with the source sketch plane will
  drag the point from the source sketch.
* The default font for TTF text is now Bitstream Vera Sans, which is
  included in the resources such that it is available on any OS.
* In expressions, numbers can contain the digit group separator, "_".
* The "=" key is bound to "Zoom In", like "+" key.
* The numpad decimal separator key is bound to "." regardless of locale.
* On Windows, full-screen mode is implemented.
* On Linux, native file chooser dialog can be used.
* New edit menu items "Line Styles", "View Projection" and "Configuration"
  that are shortcuts to the respective configuration screens.
* New cmake build options using -DENABLE_OPENMP=yes and -DENABLE_LTO=yes
  to enable support for multi-threading and link-time optimization.
* "Shift+Scroll" for ten times finer zoom.
* Translations: Chinese, French, German, Russian, Turkish, Ukrainian.

Bugs fixed:

* Fixed broken --view options for command line thumbnail image creation.
* Some errors in Triangulation of surfaces.
* Some NURNS boolean operations that failed particularly on surfaces
  created with Lathe, Revolve, or Helix.
* Segfault in Remove Spline Point context menu.
* A point in 3d constrained to any line whose length is free no longer
  causes the line length to collapse.
* Curve-line constraints (in 3d), parallel constraints (in 3d), and
  same orientation constraints are more robust.
* Adding some constraints (vertical, midpoint, etc) twice errors out
  immediately, instead of later and in a confusing way.
* Constraining a newly placed point to a hovered entity does not cause
  spurious changes in the sketch.
* Points highlighted with "Analyze → Show Degrees of Freedom" are drawn
  on top of all other geometry.
* A step rotate/translate group using a group forced to triangle mesh
  as a source group also gets forced to triangle mesh.
* Paste Transformed with a negative scale does not invert arcs.
* The tangent arc now modifies the original entities instead of deleting
  them, such that their constraints are retained.
* When linking a sketch file, missing custom styles are now imported from
  the linked file.
* 3Dconnexion SpaceMouse should now work (on Windows and macOS X).
* Improved NURBS boolean operations on curved surfaces in some cases.
* Show only usable fonts in the font selector.

2.x
---

Bug fixes:

* Do not crash when changing an unconstrained lathe group between
  union and difference modes.

2.3
---

Bug fixes:

* Do not crash when applying a symmetry constraint to two points.
* Fix TTF font metrics again (properly this time).
* Fix the "draw back faces in red" option.
* Fix export of wireframe as 3D DXF.
* Various minor crashes.

2.2
---

Other new features:

* OS X: support 3Dconnexion devices (SpaceMouse, SpaceNavigator, etc).
* GTK: files with uppercase extensions can be opened.

Bug fixes:

* Do not remove autosaves after successfully opening a file, preventing
  data loss in case of two abnormal terminations in a row.
* Do not crash when changing autosave interval.
* Unbreak the "Show degrees of freedom" command.
* Three.js: correctly respond to controls when browser zoom is used.
* OS X: do not completely hide main window when defocused.
* GTK: unbreak 3Dconnexion support.
* When pasting transformed entities, multiply constraint values by scale.
* Fix TTF font metrics (restore the behavior from version 2.0).
* Forcibly show the current group once we start a drawing operation.
* DXF export: always declare layers before using them.
* Do not truncate operations on selections to first 32 selected entities.
* Translate and rotate groups inherit the "suppress solid model" setting.
* DXF: files with paths containing non-ASCII or spaces can be exported
  or imported.
* Significantly improved performance when dragging an entity.
* Various crashes and minor glitches.

2.1
---

New sketch features:

* Lathe groups create circle and face entities.
* New toolbar button for creating lathe groups.
* Chord tolerance is separated into two: display chord tolerance (specified
  in percents, relative to model bounding box), and export chord tolerance
  (specified in millimeters as absolute value).
* Bezier spline points can be added and removed after the spline is created.
* When an unconstrained extrusion is switched between "union" and
  "difference", its normal is flipped.
* Groups can be added in the middle of the stack. Note that this results
  in files incompatible with version 2.0.
* Active group can be removed.
* Removing an imported group does not cause all subsequent groups to also
  be removed.
* When a new group with a solid is created, the color is taken from
  a previous group with a solid, if any.
* Entities in a newly active group do not become visible.
* When entities are selected, "Zoom to fit" zooms to fit only these
  entities and not the entire sketch.
* Zero-length edges are reported with a "zero-length error", not
  "points not all coplanar".

New constraint features:

* Height of the font used for drawing constraint labels can be changed.
* New constraint, length difference, placed with J.
  (Patch by Peter Ruevski)
* Horizontal/vertical constraints are automatically added if a line segment
  is close enough to being horizontal/vertical. This can be disabled by
  holding Ctrl.
* Reference dimensions and angles can be placed with Shift+D and Shift+N.
* Copying and pasting entities duplicates any constraints that only involve
  entities in the clipboard, as well as selected comments.
* Diameter constraints can be shown as radius.
* The "pi" identifier can be used in expressions.
* Constraint labels can be snapped to grid.
* Integer angles are displayed without trailing zeroes.
* Angle constraints have proper reference lines and arrowheads.
* Extension lines are drawn for point-line distance constraints.

New solver features:

* Sketches with redundant and unsolvable constraints are distinguished.
* New group setting, "allow redundant constraints". Note that it makes
  the solver less stable.

New rendering and styling features:

* New line style parameter: stippling, based on ISO 128.
* Outlines of solids can be drawn in a particular style (by default, thick
  lines) controlled by the "Show outline of solid model" button.
* Occluded edges can be drawn in a particular style (by default, stippled
  with short dashes) controlled by the "Show hidden lines" button.
* Solids can be made transparent.

New export/import features:

* The old "import" command (for .slvs files) is renamed to "link".
* If a linked .slvs file is not found, first the relative path recorded
  in the .slvs file is checked and then the absolute path; this is
  an inversion of the previously used order. If it is still not found,
  a dialog appears offering to locate it.
* DXF and DWG files can be imported, with point-coincident, horizontal and
  vertical constraints automatically inferred from geometry, and distance
  and angle constraints created when a dimension placed against geometry
  exists.
* Triangle mesh can be exported for viewing in the browser through WebGL.
* Export dialogs remember the last file format used, and preselect it.
* Exported DXF files have exact circles, arcs and splines instead of
  a piecewise linear approximation (unless hidden line removal was needed).
* Exported DXF files preserve color and line thickness.
* In exported DXF files, constraints are represented as DXF dimensions,
  instead of piecewise linear geometry.
* When exporting 2d views, overlapping lines are removed.

Other new features:

* Native Linux (GTK 2 and GTK 3) and Mac OS X ports.
* Automatically save and then restore sketches if SolveSpace crashes.
  (Patch by Marc Britten)
* Unicode is supported everywhere (filenames, group names, TTF text,
  comments), although RTL scripts and scripts making heavy use of ligatures
  are not rendered correctly.
* The vector font is grid-fitted when rendered on screen to make it easier
  to read regardless of its size.

2.0
---

Initial public release.
