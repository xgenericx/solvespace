# Feature ideas: motion and trajectory synthesis

Goal: easy synthesis and tweaking of arbitrary motions and trajectories of
arbitrary mechanisms and robots, in this SolveSpace fork (3.2.ericN).

Each idea has an ID, a rough **value** (V, 1–5, for that goal) and **effort**
(E, 1–5, given what exists), what it depends on, and how it could be built
into SolveSpace. The ROI ranking at the end is a starting point for
discussion. Re-rank as priorities change.

---

## What exists to build on

| Piece | Where |
|---|---|
| Poses A–T (20), moves between them, S as a solver parameter, steps per move | `Group::pose*` in `sketch.h`; `pose.cpp` |
| Per-move drive / hold / free state of each dimension; linear interpolation in S | `ConstraintBase::ValueExpr`, `poseFree`/`poseHeld` in `constrainteq.cpp` |
| Joint angles with turn counting; joint followers (ratio and offset) | `jointAngle`, `jointLeader`/`jointRatio`/`jointOffset`; `CountJointTurns` in `generate.cpp` |
| Dimension limits, flagged when defeated and held during drags | `limits`, `limitMin`, `limitMax`, `limitHeld`; `SolveGroupOnce` |
| Timing: typed or auto from speed/acceleration limits, ramps, S-curve smoothing, blends at poses | `PoseMoveTiming`, `poseTiming`, `TimePoseBlends`, `ProfileOf` in `trajectory.cpp` |
| Point speed/acceleration limits and followed points | `Group::PointMotion` |
| The walk: the group solved along every move, cached per step, sliced over frames | `WalkPoseMoves`, `walkCache`, `UpdatePoseWalk` in `pose.cpp` |
| Fast re-solving along a move (tape, auto-diff Jacobian, kept QR) | `System::SolveAgain`, `ExprTape`, `ExprJacobian`, `KeptQR` |
| Path preview: ghost frames at every step, point paths, flags (failed, mismatch, past limit, extrapolated) | `posePreview`, `DrawPosePreview` |
| Motion window: moves/dimensions/points tables, value/speed/accel plots, scrub, play/step/loop | `motionwin.cpp` |
| Trajectory sampling and CSV/SVG export | `SamplePoseTrajectory`, `PoseCurves`, `ExportPoseTrajectory` |
| Drag along a path; drag S; edit a pose by dragging; linked poses; pose page; aliases | `mouse.cpp`, `textscreens.cpp` |
| Points on splines (curve parameter as a solver parameter, with segments) | `ConstraintBase::OnCurve`, `PlacesOnCurves` |
| Image fit and snap-to-image | `imagefit.cpp`, `FitImageToSketch` |
| Headless rendering (Cairo) for pictures | test harness, `feature_docs` |
| Python bindings of the solver library | `python/` (upstream slvs) |

---

## Where things are (UI map, 3.2.eric4)

Each feature has one home; other entry points only link to it. New features go
where this says, and get a line here.

| Feature | Home | Also from |
|---|---|---|
| Poses: teach, re-teach, edit, insert, delete, links, aliases | Property Browser, the group's poses | Motion menu (teach, re-teach) |
| Pose mode, path preview | Property Browser pose row | Motion menu; right-click a point or line (preview) |
| Envelope: outline of all the preview sweeps, or per body | Property Browser pose row, beside path preview | — |
| Play / step / loop / speed | Motion window, timing tab | Property Browser pose row; Motion menu |
| Move time, speeds up, shape (laws), blend, freedom, near-singular row | Timing tab, moves table | — |
| Limits on speed and acceleration, peaks | Timing tab, dimensions table | — |
| Plots | Timing tab | — |
| Watch a dimension | Checks tab, watched | Dimension page checkbox; right-click; Motion menu |
| Clearance (the dimension) | Constrain menu | Motion menu; right-click two things; checks tab button |
| Near singular | Checks tab | orange paths; timing tab row |
| Clearance between sweeps, gap under the mouse | Checks tab | — |
| Design variables | Design tab | Dimension page checkbox; right-click; Motion menu |
| Sweep | Design tab | — |
| Table and plots export, controller exports | Output tab | Motion menu (opens the tab) |
| Paths as splines | Output tab | Motion menu |
| Overlays (drawn over the sketch) | Bottom of every motion window tab | — |
| Motion sets: new, copy, switch, rename, delete, show the others | Property Browser, motion set row above the poses | Motion menu (new, copy, next, show/hide others) |
| Sweep / clearance between sweeps over every motion set | Design tab / checks tab checkbox | — |
| Drive sets: new from selected, switch (free, or a set), members, rename, delete; complete or not, singular here; in pose mode, the set that drives the chosen move (its path) | Property Browser, drive sets rows above the dimensions; "(set)" on each pose row | Motion menu (new from selected, next); right-click selected dimensions: New Drive Set, Drive By ▸ (greyed with the reason) |
| Rail position: distance made signed along its line; signed checkbox | Dimension page | Right-click the distance; Motion menu |
| Rigid drawing: a DXF/DWG linked as one rigid body, just before the active group, held in its plane, to constrain both ways | File > Import, "Rigid drawing" | — |
| Overlap rules: keep inside / overlapping / apart / not inside, held as stops in solves and drags, checked along the moves | Constrain menu | Right-click two things, Overlap Rule; the rule's page |
| A group's own display: its points, normals, construction and workplane, as the toolbar, always or never; saved with it | Property Browser, group page, under "show entities from this group" | Toolbar tooltips say how many groups set their own |
| Dimension a drawn arm as a chain (lengths, joint angles, base) | Motion menu | Right-click a point |
| Lock dimensions against pose drags | Property Browser, lock column in pose mode | Right-click a dimension; Motion menu |
| Make rigid / unrigid; shape freedoms | Property Browser, selection page (shape line) | Right-click lines; Motion menu |
| Fully dimension a shape | Property Browser, selection page (shape line) | Right-click lines; Motion menu |
| Branch flips: how many, step through them, flip one; in every pose | Property Browser, selection page (branches row) | Right-click points or lines; Motion menu |
| Teach poses by dragging: driving dimensions added from what moved | Automatic at teach / [done] in pose mode with freedom left; [add them now] on the poses' freedoms row | Pose label shows freedoms left; moved lines and free points highlighted |
| What defines each pose (grey = default: joints + what drives); arrives off, freedom left, can't all be | Property Browser, defines column in pose mode; pose rows | Motion window, moves table ("arrives off") |
| The guide | Help menu | Motion menu; `[guide]` on the motion window |

Rules: every section shows even when empty, with one line saying how to start;
each row of the motion window has a hover tip; tabs and menus open the same
places.

---

## H. Shared infrastructure (enablers)

Many ideas below need the same few pieces. Building these first makes the rest
cheap.

### H1. Toolbox window ("Motion tools") — V4 E2
A home for generate / synthesize / check / analyze / export tools, so the
motion window stays about timing and plots.
- **How:** a new `TextGridWindow` subclass like `MotionWindow` (`Platform::Window::Kind::TOOL`), toggled from the View menu and from links on the group and motion pages. Sections: Generate, Synthesize, Check, Analyze, Export.
- **Tool rows:** each tool is a row of settings (blue links that edit in place, as in the motion window), then `[run]` / `[stop]`, a progress row, and a one-line result.
- **Long jobs:** sweeps, optimization, workspace scans and checks run time-sliced from a timer, as walks are now, so the UI never blocks.
- **Results:** shown as overlays in the graphics window (its own cached batch, like the preview's). Anything that changes the sketch goes through `[apply]`, with `UndoRemember()` first.
- **Saving:** tool settings save with the group, as new `Group.tool*` keys in `file.cpp` (or a small "study" record per group).
- **Status (3.2.eric4):** `ToolboxWindow` (`SS.TB`, `src/toolbox.cpp`), View → Show Motion Tools, or `[tools]` on the group's pose row; position and shown-ness saved in the settings like the motion window's. Refreshed whenever the property browser or the motion window is. Sections so far: watched dimensions (with least / most in the moves and when, red past their limits, `[watch selected]`, `[measure clearance between the two selected]`, `[unwatch]`), export, and what's drawn over the sketch (show / hide / remove each overlay). Further tools add sections.

### H2. Probes: measure anything along the motion — V5 E2
A probe is a measured quantity sampled at every step of the walk and plotted or
checked like the drivers are:
- a reference dimension;
- a point's x, y, z;
- the distance between two entities;
- the angle between two lines;
- an expression of those.
- **How:** generalize `captured` / `capturedAt` in `WalkPoseMoves` into a list of probes, each with an evaluator `double Evaluate()` reading the solved sketch.
- **Caching:** results cache per step in `walkCache`, so only re-solved steps are re-measured. Timing then gives each probe's speed and acceleration by the same finite differences used for drivers (`UpdatePoseTiming`).
- **Used by:** watch list (C1), clearance (C2), transmission angle (C7), heat maps (C9), and optimizer objectives (B2).
- **Status (3.2.eric4):** built as *watched* dimensions rather than a separate probe list. Any labelled dimension (a reference one included) can be watched from its page (`Constraint.watched`); watched dimensions join `poseTiming.dims` without driving, so they get values per step, speed and acceleration, plots, export and blends from the existing pipeline. `Constraint::TimedStateIn` keeps them from ever counting as drivers. Distances between curves come as the clearance dimension (C2); a point's x, y, z and expressions are still to do.

### H3. Bodies: rigid links with outlines and mass — V4 E3
- **What:** group entities into named bodies, each with a closed outline (an existing loop of lines and arcs, or picked entities) and optional mass, centroid and inertia (from the outline's area and a density, or typed).
- **Auto-proposal:** find connected rigid sets with SolveSpace's dof analysis: entities whose relative positions are fixed, with no free relative dof.
- **How:** stored as a group-level list (`Group::bodies`), each a list of `hEntity` plus properties, saved in the file.
- **Used by:** collisions (C3), swept envelope (C4), dynamics (C11), path planning (A8).
- **Status (3.2.eric4):** rigid bodies built; named outlines and mass not yet.
  - **Make Selected Rigid** (`SolveSpaceUI::MakeRigid`, `src/rigid.cpp`): a new constraint type `RIGID` (240), one per point but the frame's first. Each holds the point's coordinates in a body frame drawn from the two points furthest apart (`ptB` toward `entityA`), and in 3d a third (`entityB`) off their line; so exactly 2n−3 (3n−6) equations by construction, no rank test needed. Coordinates in `valA` and `rigid[5]` (across, out, span, lift, arc tangent); saved as `Constraint.rigid*`. The end of an arc, whose radius the arc already keeps, holds only its tangential coordinate; a circle's radius is its own member (`entityC`, no point). Bodies are identified by their frame (`SameRigidBody`), so deleting the label or any point takes the right part with it.
  - While rigid, the body's own shape-invariant constraints (`IsShapeInvariant`, all of whose points/curves the body holds) only measure: `MarkHeldByRigid` flags them (`heldByRigid`) at the start of every `WriteEquationsExceptFor`; any own parameters they have (PT_ON_LINE in 3d, PT_ON_CUBIC) are pinned. Horizontal, vertical, where-dragged and constraints to outside still hold.
  - Refused: a joint angle, a follower, or a dimension that changes between poses inside the selection; redundancy with what it's joined to (rank before/after, `TestRankForGroup`); all points in one place / on one line in 3d; circles and arcs free in 3d.
  - **Unrigid**, **delete label** (`TagWholeRigidBodies`), merging when made rigid with more of a body, RIGID label drawn at the body's centroid with leader lines when hovered, group page lists a body once.
  - **Shape freedoms** (`ShapeFreedoms`): numeric Jacobian rank of the selection's own invariant constraints and curve equations over its own parameters, minus whole-body motions (3 / 6, or 5 for a 3d line); shown in the Property Browser for a selection, with links.
  - **Fully Dimension Selected** (`FullyDimension`): greedy over line lengths, radii, angles where lines meet (not near-parallel), then point distances furthest first; each accepted if it raises the own-constraint rank (a strict pass at 1e-3 relative, then 1e-8) and isn't redundant in the whole group (rank test). Stops at determined.
  - The per-body envelope (C4) uses rigid bodies where defined: `PreviewBodies` takes a `defined` id per moving curve (`posePreview.curves`), joins each body's curves and never joins two bodies, even through curves that move with both. Inference remains for the rest.
  - Paste keeps rigidity: each pasted body's RIGIDs are rebuilt from the pasted geometry (`RigidConstraintsFor`, shared with Make Rigid), so turning, mirroring (which swaps arc ends) and scaling need no arithmetic on the stored coordinates.
  - Tests: `test/group/rigid` (8), and the envelope's `bodies_from_the_motion`.
  - Not yet: named bodies with outlines, mass, inertia; circles/arcs free in 3d; libslvs exposure of RIGID (the library builds and solves files' RIGIDs, but has no API to make them).

### H4. Walk with overrides: evaluate what-ifs — V5 E2
Run a walk with some dimension values, pose values or timings overridden,
without touching the sketch or the shown preview. Return the samples: probes,
point paths, flags and timing.
- **How:** factor `WalkPoseMoves` so its outputs go to a result struct, not `posePreview` / `poseWalk`, and apply overrides inside its existing `saved` / `putSolvedBack` bracket.
- **Scheduling:** time-sliced, one walk per slice or less, cached by fingerprint like the walk cache.
- **Used by:** design sweeps (B4), optimizer (B2), sensitivity (B5), Monte Carlo (C12), auto-blend (A6), workspace (C5).
- **Status (3.2.eric4):** `SolveSpaceUI::WalkPoseWith(hg, overrides, &result)` in `pose.cpp`. Each override is a dimension and a value, everywhere (pose -1, its own value and every pose's) or at one pose. It sets those, walks the whole of the moves from scratch with the walk cache, preview, walk and timing set aside, collects each move's dof / solved / mismatch / past-limit dimensions, every group point's place at every step, the timed dimensions' values and the moves' timing and total time, then puts all of it and the values back. Not sliced yet: one call is one whole walk (tens of ms on the triamp sketch), so callers slice by walks. Overriding timings is still to do.

### H5. Overlay layers in the graphics window — V3 E1
- **What:** extra cached batches drawn after the preview: sweep families, workspace clouds, collision markers, vectors, heat-mapped paths. Each can be toggled.
- **How:** the same pattern as `previewCanvas` / `previewEditedCanvas`, a list of `(BatchCanvas, visible, dirty)`.
- **Status (3.2.eric4):** `GraphicsWindow::overlays`, set by name with `SetOverlay(name, lines, marks)` (polylines with a colour and pixel width; marks drawn as screen-sized crosses), `ShowOverlay`, `RemoveOverlay`, `FindOverlay`. Each overlay's lines are cached in a batch of their own, rebuilt only when set again; cleared when a file is opened.

---

## A. Path generation

### A1. Follow a sketch curve — V5 E3 (needs: none; better with H1)
A move in which a chosen point travels along a line, arc, circle or spline
from its place at one pose to its place at the next, with the rest of the
mechanism following.
- **How:** a point-on-curve constraint (`PT_ON_LINE`, `PT_ON_CIRCLE`, `PT_ON_CUBIC`) gets a pose-able curve parameter. Its parameter (`OnCurve::param`) gets an equation `t = t_k + (S−k)(t_{k+1} − t_k)` in moves where it drives. `t_k` is recorded per pose like `poseValue`, in a new `poseParamValue` array on the constraint.
- **Even speed:** arc-length reparametrization from a per-curve length table, so equal steps of S are equal distances.
- **Multi-segment splines:** `PlacesOnCurves` and segment handling already exist for points on cubics.
- **UI:** in the constraint's page, "drives the move along the curve", with states like other drivers.
- **Pressure test (2026-10-06, prototype on branch `proto/a1a2`, worktree `C:/Dev/ss_wt/proto-a1a2`, commit 2ee22190, `pressure_a*` tests):**
  - The test was an arm's tip on a locked spline with uneven segments (2.6, 8.1 and 2.1 mm), driven across all three. Its `PT_ON_CUBIC` curve parameter t was taught per pose and driven by an extra equation `t − ValueExpr()`, the on-curve equations always kept.
  - It solves with 0 dof and the tip stays on the curve (worst 6e-15). Crossing segments works through `PlacesWentOff`.
  - t linear in S gives steps 9.5× apart in length along the curve. Driving by length, from a cached per-curve length table evaluated at the S being solved, makes them even (1.00×). One polynomial in S can't stand in for that: degree 9 still misses by 0.09 mm, since t(L) bends where segments join.
  - Cost: walks are ~12× slower per step (3.7–4.5 ms against 0.3 ms for 21 steps), every step solved in full, because `System::Solve` turns off the `SolveAgain` fast path whenever any point is on a spline.
  - To get that back, `SolveAgain` would change two parameters (S and a fixed target-t parameter, refreshed per step) and fall back to a full solve if a point leaves its segment.
  - The motion window would show the driver as length along the curve, in mm, not t.
  - Not yet tried: the curve in an earlier group.
  - Estimate: 1–1.5 days, plus ~1 day for the fast path.

### A2. Smooth paths through several poses (via poses) — V5 E3
Instead of straight-line moves with blends, drivers follow a C¹/C² spline
through a run of poses, with continuous speed through the middle ones.
- **How:** in `ValueExpr`, replace the linear `p_k + (S−k)(p_{k+1} − p_k)` with a cubic Hermite in local `u = S−k`, `h00 p_k + h10 m_k + h01 p_{k+1} + h11 m_{k+1}`. Tangents `m` come from neighbours (Catmull-Rom or a natural spline solved per driver). It's still a polynomial in the S parameter, so the solver, walk and AD all just work.
- **Per pose:** "stop" (as now) or "pass through".
- **Timing:** a pass-through pose has nonzero speed. The time law spans the run, not each move; see A3, or keep per-move times with matched end speeds.
- **Blends:** become optional, since pass-through is the smooth alternative.
- **Pressure test (2026-10-06, same prototype):** Catmull-Rom / Hermite drive in `ValueExpr` and `ValueAtPose`, five poses by the joints.
  - The path's turn at the middle poses fell from 19.9°/6.9°/1.3° to 1.0°/2.3°/1.3°, no more than between ordinary steps. It still passes through every pose exactly, and walks cost the same.
  - `UpdatePoseTiming` assumes a driver's peak is its change times the profile's top speed; smoothed, the real peak is up to 1.54× that. Smoothed drivers must be timed like free dimensions, from the walk's values.
  - A joint reversing at a via pose overshoots slightly (0.02°). Monotone tangents (Fritsch–Carlson) would stop it.
  - Timing A→E without stopping: stopping at each pose (now) takes 6.0 s. One trapezoid in S over the whole span is slower, 6.6 s, because the elbow reverses at B and must slow there. Time-optimal along the smooth path takes 4.23 s, stopping only at A and E; 5.69 s if it stops at each pose too. So a run of moves joined by via poses should share one span profile, found by A3, with each move's profile a window of it (through `ProfileOfMove`, `TimePoseBlends`/`start[k]`, `WhenAt`, `PoseSAlong`, `PoseTimeAtS`, `PoseCurves`), and no blends at via poses.
  - Estimate: ~1 day for the Hermite drive with a via/stop flag per pose; ~2 days for span timing, on top of A3.

### A3. Fastest timing along the whole path (time-optimal) — V4 E3
- **What:** given the path in S, find s(t) that's as fast as possible subject to every driver's and point's speed and acceleration limits, across moves and through pass-through poses.
- **How:** the classic phase-plane method (forward / backward integration of max acceleration, or TOPP-RA's reachability analysis). It runs on the walk's samples of dq/ds and d²q/ds², which `poseTiming.values` already gives per step.
- **Output:** a table s(t) replacing per-move trapezoids for timing. `PoseWhenAt`, playback, plots and export read from it.
- **UI:** timing mode "fastest along path", per group or per run of moves.
- **Pressure test (2026-10-06, `pressure_time_optimal`):** phase plane on the walk's samples, x = ṡ², u = s̈. Limits are linear in (u, x) at both ends of each step; a backward pass finds the most x that can still stop, a forward pass goes as fast as that allows, each step a 2-variable LP solved by its vertices.
  - For the arm's line move by the tip, its joints limited to 30°/s and 60°/s², it takes 73–76% of the time the current trapezoid scaling gives (1.58 against 2.09 s), within every limit at every step.
  - Joint-driven moves come out exactly as now, as they should.
  - Checking the limits only at the start of each step overshot them by up to 26% at 20 steps; checking both ends fixed that.
  - Still to design: point limits (|p′u + p″x| is a norm; approximate by 8–16 directions), jerk (TOPP is bang-bang), and the profile as a table in `Profile` (s(τ) in closed form per step, u constant).

### A4. Minimum-jerk / minimum-snap profiles — V3 E1
- **What:** 5th / 7th order polynomial time laws per move, rest to rest.
- **How:** part of A5.
- **Status (3.2.eric4):** done with A5: 3-4-5 is the minimum-jerk rest-to-rest law, 4-5-6-7 the minimum-snap one ("min jerk" / "min snap" are accepted names).

### A5. Motion laws library — V4 E2
Per move, a choice of time law:
- trapezoid (now), S-curve (now);
- cycloidal, modified trapezoid, modified sine;
- 3-4-5 and 4-5-6-7 polynomials;
- min-jerk.
- **How:** `ProfileOf` in `trajectory.cpp` becomes a switch on `Group::poseLaw[MAX_POSES]` (new, saved), each law a normalized position / velocity / acceleration / jerk function.
- **Timing from limits:** use each law's peak coefficients (Cv, Ca), so "auto" stays correct.
- **UI:** a "law" column in the moves table, or a choice in the "smooth" cell.
- **Status (3.2.eric4):** `Group::poseLaw[]` (saved as `Group.poseLawB`…`T`, shifted with inserted and deleted poses): trapezoid (with its smoothness, so also S-curve), cycloidal, harmonic, modified sine, modified trapezoid, 3-4-5, 4-5-6-7. `Profile` carries the law; `LawAt` gives f, f′, f″ in closed form, each law symmetric about half way, and `LawPeaks` finds Cv and Ca once, finely. Auto timing is T = max(Cv/V, √(Ca/A)), the binding limit is reported, and the free-dimension and point refinement works unchanged through `ProfileOfMove`. A law move "speeds up for" half its time (used by blends), and its peaks can't be set by a ramp. The moves table's "smooth" column became "shape", edited by name or by a number for an S-curve. "Near singular" got a row of its own under the move, as the table had no room.

### A6. Automatic blends within limits — V3 E2 (needs: H4 helpful)
- **What:** "auto" as a blend value: the largest blend at each pose whose `blendWindows` peaks stay within limits and whose `blendMiss` stays under a tolerance.
- **How:** bisection on the blend fraction with `TimePoseBlends` / `SolvePoseBlends` per trial. A few trials per pose, cached.
- **UI:** "auto" in the "blend at next" column, with the chosen value shown greyed.

### A7. Reach a target (IK poses) — V3 E1–2
- **What:** place a target point, or pick a point, and "teach pose here". The mechanism is solved with its tip coincident to the target, joints free.
- **Branch choice:** offer the other one by seeding from a mirrored configuration (negated joint angles) and solving again.
- **How:** a temporary `POINTS_COINCIDENT`, solve, `TeachPose`, remove it. This is the same machinery as edit-drag, which is already IK by dragging.

### A8. Collision-free path planning — V3 E5 (needs: H3, C3)
- **What:** an RRT-Connect or PRM in joint space between two poses, avoiding body–body and body–obstacle collisions. The result is shortcut-smoothed, then turned into via poses (A2) and timed (A3).
- **How:** each sample sets the joints as drivers and solves (the walk's solve machinery), then a collision check (C3). It's heavy, so run it time-sliced in the toolbox.

### A9. Poses from a desired path — V4 E2 (needs: A1 or A7)
- **What:** draw a curve, or trace one with image fit, as the path a point should follow. Generate either one follow-the-curve move (A1), or N poses by IK along it (A7), as a smooth run (A2).
- **Spacing:** by arc length or by curvature.

---

## B. Mechanism synthesis (choosing dimensions)

### B1. Design variables — V5 E1
- **What:** mark dimensions as design variables, with a range: their limits, or a separate range.
- **How:** a flag on `Constraint`, saved, with a row on the constraint page and in the toolbox. Design variables are only changed by synthesis tools and sweeps, never by motion.
- **Status (3.2.eric4):** `Constraint.designVar`, toggled on the dimension's page or by `[mark selected]` in the motion tools. Only for what sets the mechanism (`CanBeDesignVariable`: labelled, not reference, not a clearance or joint follower, the same at every pose). Its range is its limits, or a fifth either way (`DesignRange`). `SetDesignValue` gives it a value everywhere, at every pose too; the toolbox lists each with `[change]`.

### B2. Optimizer — V5 E4 (needs: B1, H2, H4)
- **Objectives** (weighted sum):
  - path error of a point to a target curve or point set;
  - peak acceleration or jerk;
  - cycle time;
  - minimum transmission angle;
  - minimum clearance;
  - pass-through error at precision points.
- **Constraints:**
  - every move solvable;
  - no "arrives differently";
  - limits respected;
  - clearance at least d.
- **How:** Nelder-Mead to start; it needs no gradients, and a walk costs 30–50 ms. Then Levenberg-Marquardt with gradients by finite differences of walks, or exactly through the solver (dx/dp = −J_x⁻¹ J_p at each step, using the AD Jacobian), for fast convergence.
- **Scheduling:** time-sliced, with a live preview of the best-so-far, `[stop]`, and `[apply]` (undoable).
- **Pressure test (2026-10-06, `pressure_optimizer`, run with `PRESSURE_TESTS=1`):** Nelder-Mead over an arm's two link lengths, each try one `WalkPoseWith`, recovered a target design (11, 7 from 10, 8) exactly in 99 walks, ~1.9 ms each, 0.2 s in all.
  - That held both by step-to-step path error and by shape alone (symmetric chamfer distance to a 3× finer "traced" polyline, as B6 needs), and from far off (6, 4) in 111 walks.
  - On the triamp sketch a what-if walk costs ~33 ms (`pressure_optimizer_cost`, 16 walks at ±1%), so a few hundred tries is 3–10 s, time-sliced; one of those 16 couldn't be solved, so failed walks must be a penalty, not an error.
  - Mixing joint-driven and tip-driven moves makes most tries "arrive differently" at poses whose tip position was taught (140 of 251 failed), so the "no arrives differently" constraint matters. A design that moves the tip must re-teach the tip-driven poses, or the optimizer must vary the poses too.

### B3. Classic four-bar synthesis — V3 E3
- **Burmester:** 2/3/4/5 precision positions, giving candidate ground and moving pivots (circle-point and center-point curves).
- **Freudenstein:** function generation, input-output angle pairs.
- **Path generation:** coupler point through 3–5 points.
- **How:** closed-form or small root-finding solvers, a list of candidates in the toolbox, and the chosen one generated as a new sketch (requests and constraints) in a new group.

### B4. Design sweeps (families of paths) — V4 E2 (needs: H4, H5)
- **What:** vary one design variable across N values, walk each, and overlay the resulting paths color-ramped, with the value under the cursor shown. Click one to apply it.
- **How:** N walks with overrides, drawn as an overlay layer.
- **Status (3.2.eric4):** in the motion tools' sweep row: a design variable (`[other]` cycles them), from / to (its range by default), 2–50 values, `[run]` / `[stop]`. `SolveSpaceUI::designSweep`, in `motiontools.cpp`, does one `WalkPoseWith` per timer tick, recording for each value whether it walked, solved, went past a limit, its cycle time, and the paths of the followed points (those previewed, or else those the moves are timed by). They're drawn as the overlay "sweep of …", blue to red, and listed with a colour swatch and `[apply]`. Still to do: the value under the cursor in the graphics window.

### B5. Sensitivity — V3 E2–3 (needs: H4 or solver derivatives)
- **What:** how much each design dimension moves each followed point's path, as a table (mm per unit, max over path) or arrows on the path.
- **How:** implicit differentiation per sample (dx/dp = −J_x⁻¹ J_p, J from the AD Jacobian, J_p from ∂equations/∂dimension value), or central differences of two walks.

### B6. Fit a linkage to a traced curve — V4 E1 (needs: B2, image fit)
- **What:** target points from an image-fit trace or a sketch curve become the B2 path-error objective.
- **Pressure test:** with B2 above, shape-only matching (chamfer distance, no step correspondence) converges as well as step matching.

---

## C. Analysis along the motion

### C1. Watch list — V4 E1–2 (needs: H2)
- **What:** any probe plotted in the motion window, with value, speed and acceleration rows like drivers, plus optional limits and red over-limit marks.
- **How:** probes added to `poseTiming` alongside `dims`, and plotted by the existing `PlotRow` code.
- **Status (3.2.eric4):** done with H2's watched dimensions: rows in the motion window's dimensions table, plots, limits flagged past along the path.

### C2. Clearance — V4 E2 (needs: H2)
- **What:** minimum distance between two picked entities, or two bodies, over the motion. Plotted, with the closest step marked in the graphics window and red where below a threshold.
- **How:** distance evaluators for point / line / arc / circle / cubic pairs, sampled per step.
- **Status (3.2.eric4):** a new reference-only dimension, `Constraint::Type::CLEARANCE` (Constrain → Measure Clearance), between any two points or curves: sampled coarsely along each curve's Béziers, then refined along both at once by damped Gauss-Newton (`ConstraintBase::ClearanceBetween`, in `constraint.cpp` as it needs the curves). Drawn between the two nearest places. Being a dimension it gets aliases, limits (which only check, so may be set past what it is now), watching, plots and past-limit flags on the path for free. Bodies wait on H3.

- **Clearance between sweeps (3.2.eric4, asked for 2026-10-06):** the least gap between the space the active group's lines and curves sweep through, over all its moves, and another group's, over its own moves (or as it is, if it doesn't move). It doesn't depend on timing, so a gap here is safe whatever each does when.
  - Each group is walked by `WalkPoseWith`, with the other group made active for its own walk; a `sweepCollect` hook in the walk's `sample` keeps every non-construction curve's pieces at each step, and static curves once.
  - The nearest pair is found by dual traversal of two bounding-box trees of segments (`LeastGap` in `motiontools.cpp`). The result is drawn as an overlay (blue and orange sweeps, the least gap in red) and reported with S and the move for each.
  - "The gap under the mouse": the shortest straight line through the cursor from one sweep to the other, found by casting rays both ways from the cursor through 360 directions, refined by golden section. It works in the active group's workplane, or the screen plane in 3D, and is drawn in yellow with its length.
  - Not yet: time-synchronized clearance (needs E1); solids and bodies (H3).

### C3. Collisions and interference — V4 E3 (needs: H3)
- **What:** at each step, intersect bodies' outlines with each other and with obstacles. Flag colliding steps (a new `POSE_SAMPLE_COLLIDES`, drawn red) and the colliding bodies.
- **How:** `SPolygon` / `SBezier` intersection code in `polygon.cpp` / `srf`, with bounding boxes first. Cached per step like the frames.

### C4. Swept envelope as geometry — V3 E3 (needs: H3)
- **What:** the union of a body's outlines over all steps, offset optionally by a clearance, made into sketch entities or exported as DXF / SVG, for housings, guards and clearance cuts.
- **How:** polygon union with `SPolygon` booleans, then simplification.
- **Status (3.2.eric4):** shown, not yet geometry. The **envelope** checkbox beside path preview outlines everything the preview's frames sweep through: bold round the outside, thinner round holes. `SolveSpaceUI::SweptOutline` in `motiontools.cpp` fills the quads between consecutive frames (leaving out failed and extrapolated samples) into a grid of about 600 cells across, in the workplane or, in 3d, the screen plane. It traces the boundary by marching squares (corner-touching cells joined), then straightens it (Douglas–Peucker, 0.75 cell). Found again when a hash of the frames and plane changes; 300 cells while dragging. Drawn in front, uncached. **Per body** (checkbox beside it): one outline per inferred body (H3), coloured from a palette of six; each body's frames are outlined to its own size. Tests: `test/group/envelope`. Not yet: offset by a clearance, made into sketch entities, exported as DXF/SVG, or over every motion set.

### C5. Workspace map — V3 E2 (needs: H4)
- **What:** sample the joints across their limits in a grid, or randomly; solve each; plot the reachable positions of the tip as a cloud or hull overlay, with the current path on top.
- **How:** time-sliced solves with joints set as drivers, drawn as an overlay (H5).

### C6. Singularity warnings — V4 E2
- **What:** at each step, a measure of nearness to a singular configuration: the smallest R diagonal from the rank QR, or a condition estimate. Plotted, with near-singular steps marked orange on the path.
- **How:** `TestRank` already factors the Jacobian per step. Record `min|R_ii| / max|R_ii|` in the walk cache per step.
- **Status (3.2.eric4):** the pivot ratio proved useless: it's dominated by unit scaling (degrees against mm) and stayed flat as an arm straightened. Built instead as the least singular value of the Jacobian with its columns scaled to unit length (`System::FindConditioning`). It reuses the rank test's factoring: Q keeps lengths, so R's column lengths are A's, and a few warm-started inverse-iteration triangular solves on R give σ_min. It's computed only while walking (`sys.findConditioning`), costing about 0.1 ms a frame on the triamp sketch. Recorded per step (`poseWalk.conditionAt`, cached with the walk) and compared with its median through the moves. Steps below `singularBelow` (default 0.1) of that are flagged `POSE_SAMPLE_NEAR_SINGULAR` and drawn orange on the paths. The motion window's moves table says "near singular", and the motion tools list each move's least against usual and when, with the threshold editable ("never" turns it off).

### C7. Linkage quality — V3 E1 (needs: C1)
- **What:** transmission angle and pressure angle as watched angle probes, and mechanical advantage as the ratio of input and output speeds (from probe speeds), with presets in the toolbox.

### C8. Velocity and acceleration vectors, instant centers — V3 E2
- **What:** at the current S or time, arrows for chosen points' velocity and acceleration (from timing and the walk's samples), and instant centers of chosen links (from two points' velocities).
- **How:** an overlay in `DrawPosePreview(cached=false)`.

### C9. Heat-mapped paths — V3 E1
- **What:** color each path segment by speed, acceleration or a probe's value, with a legend.
- **How:** per-step values from timing, and strokes binned by color in `DrawPosePreview`.

### C10. Static loads — V3 E3
- **What:** a force (and torque) applied at a point or body. Joint torques by τ = Jᵀ F at each step, plotted per joint.
- **How:** the point's Jacobian with respect to the joint parameters, by implicit differentiation as in B5.

### C11. Dynamics (inverse dynamics, motor sizing) — V4 E4 (needs: H3, C10)
- **What:** with masses and inertias per body, and gravity, the joint torques and powers along the timed trajectory (virtual power, using velocities and accelerations from timing). RMS and peak torque per actuator.
- **Motor limits:** a torque-speed curve as a limit, with red where exceeded.

### C12. Tolerance Monte Carlo — V2 E3 (needs: H4)
- **What:** tolerances on dimensions (new fields). N randomized walks give an envelope band around each followed path, and spreads of key probes.

### C13. Cycle summary — V2 E1
- **What:** cycle time, dwell share, and per-actuator duty and RMS speed, in the motion window header.

---

## D. Editing poses and timing

### D1. Timeline editor — V4 E3
- **What:** a horizontal track in the motion window with poses as keyframes: drag a boundary to retime a move (sets `poseTime`), with dwell bars (D2) and blend overlaps drawn.
- **How:** builds on the plot scrub code (`PlotTimeAt`, `ScrubTo`).

### D2. Dwell at poses — V3 E1–2
- **What:** a hold time at each pose, `Group::poseDwell[MAX_POSES]`, saved.
- **How:** timing inserts the intervals (`PoseWhenAt`, `start[]`), so plots go flat and playback waits. It's exclusive with blending at that pose.

### D3. Expressions in poses — V3 E2–3
- **What:** a pose value written as an expression of other pose values or named parameters (B = A + 10°, `stroke/2`).
- **How:** stored per constraint per pose as text, evaluated with `Expr::From` on change, recorded into `poseValue`, re-evaluated on dependencies, and shown in the pose page.

### D4. Drag a path to bend it — V4 E2
- **What:** drag a point on a previewed path. A pose is inserted at that S (`InsertPose`) and edit-dragged, so the path bends through the dragged point.
- **How:** composes `StartDraggingAlongPath`, `InsertPose` and the edit-drag shaping. With A2 the result stays smooth.

### D5. Pose operations — V3 E2
- **What:** reverse a sequence, mirror values about a pose, and close the loop: a cyclic flag that adds a move from the last pose back to the first, with blending across the wrap. Copy and paste a pose's values.
- **How:** operations on `poseValue` arrays and pose metadata (`InsertPose` / `DeletePose` patterns).

### D6. Several sequences per group — V4 E4
- **What:** poses as a library, with named sequences (programs) listing pose ids, each with its own timing, blends and preview. Linked poses already show the reuse.
- **How:** a data model change, with moves keyed by (sequence, index) and `poseTime` etc. per sequence. A big change; do it after the core tools.

### D7. Branch lock — V3 E3
- **What:** keep a configuration branch (elbow up or down) per move. Detect flips with a sign test (the orientation of joint triangles, or the sign of a chosen angle) and flag them, or force the solve to the branch by seeding.
- **How:** "arrives differently" already detects mismatches at poses. Extend it to per-step sign tracking.
- **Status (3.2.eric4): branch flips found and chosen; the drag lock itself not yet.** `src/flips.cpp`.
  - **Finding:** the group's points as places (coincident points merged), joined by each entity's and constraint's points; a ground place for other groups, `WHERE_DRAGGED` and axis constraints (horizontal, vertical, symmetric about them). Each part that hangs from just two places is a candidate, found per place `a` as the articulation points of the place–join graph without `a`; O(P·(P+J)). The selection is held: only parts that don't contain a selected place are tried. Grounded parts stay put; with nothing grounded, the largest part with the selection. Smallest parts are tried first.
  - **Checking:** mirror across the line `ab`, but turn each rigid body and arc instead (reflect across its own attachment line, then `ab`; refused if it's attached at 3+ places off a line, or turning moves nothing); seed joint angles; solve. It's a flip only if it solves where it was mirrored to (within 1e-5 of the size), the witness changes side, and it's new. With freedom left, the witness must also be held by the whole sketch, with the selected points pinned (its gradient in the row space of J plus a unit row per selected point param, by sparse QR of the transpose). That's strict: a free crank's rocker crossing isn't listed unless the crank is selected, since a free crank can swing the coupler joint across the line from its pivot to the rocker's end.
  - **Nesting:** each flip's witness is the furthest held point in its core (its part minus nested parts). Its state is its witness's side, XOR the states of the flips it's within, since a parent's mirror reverses the child's orientation. Stepping is a Gray code over those bits.
  - **Joint angles:** between two lines that both flip, exactly −θ, turns and all; others the nearest value within limits.
  - **Every pose:** `FlipInEveryPose` (pose.cpp) flips at the nearest pose as taught, then walks the moves both ways, re-teaching each pose. Just short of each pose, it teaches the non-driving joint angles their continued values, since `CountJointTurns` counts turns from the taught value at a pose. It reports poses where the flip didn't carry, e.g. through a singularity. While a pose is edited, only that pose, unless "in every pose" is ticked.
  - **Tests:** `test/group/branches` (9): elbow; triangle strip through all 8; four-bar, plain and joint crank; free crank, flips only once the crank or rocker is held; rigid link turned, rigid triangle refused; every pose with a whole turn; 50 arms (61 ms) and 30 nested triangles (22 ms).
  - **Not yet:** 3d; flips only of a closed loop together (no two-point hinge, e.g. 3-RPR); the drag lock (adaptive sub-steps plus sign vector) and stepped typed edits; listing free parts' circuits.

### D8. Motion capture from video — V3 E3
- **What:** an image sequence or video as a backdrop with a frame index; image fit run per frame to capture a pose per frame (or every Nth), giving poses or a follow path.
- **How:** an image request with a frame list, and `FitImageToSketch` per frame (time-sliced).

### D9. Units for timing — V1 E1
- **What:** milliseconds, radians, and per-joint display units.

### D10. Copy poses between groups or files — V2 E2

### D11. Dimension a drawn arm as a chain — V4 E2–3
- **What:** draw an arm with no dimensions, select its base point, and one command dimensions it so it can be posed: one length per link (held, the structure), one joint angle per joint (the first from the workplane's x-axis or a picked base line, each later one from the link before, so it moves in joint space), and the base point's x and y from the origin as distances signed so they pass through 0. A planar chain of N links has 2N+2 coordinates, and these are exactly 2N+2 dimensions: fully determined, nothing redundant. The existing defaults then do the rest: joint angles drive and define every pose, a base coordinate drives where it changes between poses and is held where it doesn't, lengths are held.
- **How:** walk out from the base through coincident endpoints (what drawing with snaps leaves), as a tree. Add only what is missing: after each dimension added, skip it if it conflicts or is redundant with what is there, so a sketch already partly dimensioned is completed rather than over-constrained. End with "fully determined" or what is still free. Undoable as one step.
- **Refused or asked, never guessed:**

  | Case | Why it can't guess | What it does |
  |---|---|---|
  | Closed loops (four-bar, parallel or frog-leg arms) | which joints are motors is a design choice | says so; later, asks for the driven joints |
  | A link drawn as several lines (an outline) | nothing says those lines are one body | says so; later, select a link's lines to make them rigid |
  | Sliding joints (a point on a line) | needs a distance along the line, not an angle | a signed distance along the rail |
  | Branches (several arms off one base) | fine as a tree | each branch its own chain; rejoining is a loop |
  | Arcs or curves in the chain | which points are the joints | the arc's ends; refuses what's ambiguous |
  | Endpoints that only touch, not coincident | maybe not a joint | unconnected, and says so |
  | 3D chains | each joint needs an axis, maybe two angles | not in the first version |
  | No clear base | any end could be ground | the base point is selected, and settles the angle reference |

- **Status (3.2.eric4):** planar first version done. `SolveSpaceUI::DimensionAsChain` in `motiontools.cpp`, from Motion > Dimension Arm as a Chain From Point, or right-clicking a point (with a line, optionally, as the reference). Serial chains and trees from the base; the reference is the selected line, else the rail the base is on (`PT_ON_LINE`), else the reference planes' normals along the workplane's u and v (refused if it isn't square to them). The base: signed `PROJ_PT_DISTANCE`s from the workplane origin, or along the rail from its second point; across a selected line, a `PT_LINE_DISTANCE`. Joint angles measured forward, so straight is 0; one from a reference that isn't a line there is drawn at its `ptA`, the joint (`DoJointAngle`). Each addition rank-tested as `TryConstrain` does, with `allowRedundant` off meanwhile, and left out if redundant; a plain angle between the same two links is made a joint angle. Refuses loops (selecting the closing line), curves joined to the chain, sliding joints past the base, 3d and pose mode. One undo step. Tests: `test/group/chain`. Not yet: loops with chosen drivers, multi-line links made rigid, 3d.

### D12. Lock dimensions against pose drags — V4 E1
- **What:** while a pose is edited, a drag frees everything that drives the move to it, so it changes any of them; the only way to protect one was to hold it, which stops it driving. A per-dimension lock keeps it as it is during those drags while it still drives, holds or is free in the moves as before. Typing and spinners still change it. Locking something that only measures (the tip's x or y) holds it during the drag too, so the drag reshapes the arm around a fixed tip.
- **Status (3.2.eric4):** done. `Constraint.poseLocked` (saved only when set; not per pose or per motion set; undoable). `FreeWhileShaping` is false for a locked dimension, and `LockedWhileShaping` keeps a locked reference's equation during an edit-drag (`ActsAsReference`, with `ActsAsReferenceApartFromDrag` for the label). Lock column in the pose-mode dimensions table (shown from pose mode on, before two poses too), `LOCKED` on the label while shaping, a table line when everything a drag could change is locked; right-click Lock Against Pose Drags / Unlock for Pose Drags; Motion > Lock Selected Against Pose Drags / Unlock Selected for Pose Drags. Tests: `test/group/poselock`.
- **Not yet, if still wanted:** drags that free only the selected dimensions, for one-off edits with no saved state; drags that know about the chain, freeing only the joints between the base and the dragged point.

### D13. Teach poses by dragging, dimensioned afterward — V5 E3
- **What:** a new group is dragged around undimensioned to see how it moves, but poses needed its driving dimensions decided first. Instead, the drags between poses say what moves, and the dimensions that drive it are added (joint angles by default) as the poses are taught.
- **Status (3.2.eric4):** planar first version done. `src/drivers.cpp`.
  - **Drag trail:** `RecordPoseTrail` (after each solve, in `GenerateAll`) keeps the group's config at each step while a pose is edited, from the pose before; decimated past 600 frames. A trail is used only if it still starts at the previous pose's config and ends at this one's.
  - **Candidates:** places = points merged by coincident constraints; ground = other groups' points and `WHERE_DRAGGED`; depth by BFS over entities and `PT_ON_LINE`, a component with no ground rooted at its least-moving place. Joint angles between each pair of lines at a place (from the line nearer ground, straight = 0) and from the workplane x axis at ground places; slides (`PROJ_PT_DISTANCE` along the rail, signed); line lengths and circle/arc diameters; a line's angle from the axis; each place's x and y from the origin. Square workplanes only, as for chains.
  - **Measuring:** every candidate at every pose config and trail frame (`PutConfig`); joint angles unwrapped frame to frame, so turns follow the drag.
  - **Choosing:** moved before not; by kind (joint, slide, length, turn, place); among moved, well-conditioned first, where conditioning = the slowest rate of change per unit of overall motion along the drags divided by the mean rate, > 0.05 (a rocker near a dead point scores ~0); non-construction, nearer ground, larger range. Greedy rank test (`TestRankForGroup`, as `tryAdd` in chains) until the group's dof is used up. Rejected candidates' params are removed too (`AddConstraint` makes them at once, and the next would reuse the handle).
  - **Teaching:** each added is `poseAuto`, taught in every pose, and DRIVES every move, so unmoved ones drive between equal values. HELD would hold at the current `valA` in every move, which breaks once it changes in a later pose. `RecordPose` makes `poseAuto` dims drive new poses too, so shaping drags free them (`IsPoseEditable`). Triggered by `FinishPoseShaping` from `TeachPose` (inside its undo step) and `StopPoseEdit` (own undo step), only with dof > 0, ≥ 2 poses, and something moved; or `[add them now]`.
  - **Showing:** lines moved since the previous pose in the ANALYZE colour (`poseTrail.moved`); free points marked via `andFindFree` while shaping and not dragging (≤ 60 points); "(N free: dimensioned as it's taught)" on the pose label; a freedoms-left row in the pose section.
  - **Teaching is a snapshot:** in pose mode, a new pose taught puts the group in `Group::POSE_NEXT` (`poseEditing` sentinel, so every save/restore of `poseEditing` keeps it; `PoseNext()`, and `PosesMove()` is false while it's set): shaping the next pose, not yet taught. Teach again with nothing changed since the last pose (`AtPoseAsTaught`, config compared) makes no copy. `[done]` (`StopPoseEdit`) teaches it if changed. Editing an existing pose is only by `[edit]`; Insert still edits what it inserts. Trails are kept for the next pose in pose mode and between teaches out of it, and the finished trail is kept (`poseTrailBefore`) as the next begins. Drivers are added after the new pose's regenerate (the S param must exist once there are two poses). They're added only if a moved candidate takes a free freedom, so poses taught by typing dimensioned values add nothing.
  - **Tests:** `test/group/dragposes` (7): arm gets shoulder + elbow joint angles and the move arrives where dragged; nothing moved adds nothing; crank-rocker driven by its crank (¾ turn, rocker reverses); 540° swing counted as 540; slider unmoved at B still drags at C, and B is restored going back; out of pose mode, the same (270° counted); typed poses with a loose line add nothing. `test/group/poses` teach_by_dragging is rewritten for snapshots (no copy, the drag goes into the next pose).
  - **Not yet:** choosing a different driver by clicking (delete and add your own works); ghost previews of the proposal before teaching; 3d; non-square workplanes; conditioning only decides ties within a kind and isn't tested on its own (the four-bar test's crank also wins on range).

---

## E. Coupled and multi-mechanism motion

### E1. Shared timeline across groups — V3 E4
- **What:** several pose groups on one timeline, each with an offset or start trigger. Playback and export cover them together.
- **How:** walk and timing per group (each walk is per group now), and a coordinator for time.

### E2. Profile following (electronic cams and gears) — V3 E2
- **What:** a follower's value as a function of its leader: a table or spline, not just a ratio and offset.
- **How:** `ValueExpr` for followers becomes a piecewise cubic Expr in the leader's value, with the profile stored per constraint.

### E3. Cam design from follower motion — V3 E3 (needs: E2 or poses)
- **What:** generate the cam outline (pitch curve and offset profile) from the follower's motion against cam angle, as a spline entity, with pressure angle and undercut checks.

### E4. More couplings (rack and pinion, screw, belt) — V2 E1
- **What:** follower presets, with linear dimensions following angles (mm per degree) and named presets for common couplings.
- **How:** check whether followers already accept distances; if so this is mostly UI.

### E5. Gear geometry — V2 E3
- **What:** involute tooth outlines generated for gear-ratio couplings, as splines.

### E6. Motion sets: several motions of one mechanism — V4 E2
- **What:** one group, the same mechanism, with several named motions (as a cell robot's several accesses), each its own poses, moves, timing, laws, blends, aliases and followed points; the mechanism's own dimension values, design variables and limits shared. One set at a time is the group's own; the others can be drawn over the sketch. Chosen over group duplicates and template/instance groups: several arms stay separate groups, not linked.
- **Status (3.2.eric4):** done. `Group::motionSets` / `activeMotionSet` in `sketch.h`; the group's own set lives in the usual fields (`posesTaught`, `pose*[]`, `pointMotion[]`, and each constraint's `poseValue` / `poseTaught` / `poseFree` / `poseHeld`), the others as `MotionSet`s, swapped by `KeepMotionSet` / `UseMotionSet` (`motionsets.cpp`). Switching goes into the new set as turning pose mode on does (`GoIntoPoseMode`, stepping joints), and puts a dimension that moved in the old set but is held in the new at the new set's value. `WalkMotionSet` walks another set, approaching its moves from the sketch as it is (`WalkPoseWith(..., approach)`), for the others' overlays (`ShowOtherMotionSets`, paths bold, every step faint, re-walked after the group's own walk), design sweeps over every set (`designSweep.everySet`) and the clearance between sweeps over every set (`sweepGap.everySet`, `SweepOfEverySet`, `SweptPiece::set`). Saved as `MotionSet.*` lines after the styles, plus `Group.activeMotionSet`; older versions warn and keep the group's own set. Undoable as one step each. Tests: `motion_sets_*`, `other_motion_sets_shown`.

### E7. Drive sets: several complete ways of driving one mechanism (JMOVE / LMOVE) — V5 E2–3
- **What:** a group's named sets of driving dimensions, each complete: an arm's joint angles, say, or where its tip is and the way its tool points. One set drives at a time, and the dimensions of the other sets only measure, so a switch moves nothing; the new set's dimensions take the values they measured. It's a pendant's JOINT and BASE jog modes. The main use is the moves: each move driven by a set, the joints (JMOVE) or the tip, in a straight line (LMOVE).
- **Decided with the user (2026-10-31):**
  - The main use is JMOVE / LMOVE per move; switching a set to type in it, as to set a pose exactly before teaching it, comes with it.
  - Every set must be complete: with it driving, the group has no freedom left, and nothing redundant.
  - The **free set**, where every dimension of the sets only measures, so the group can be dragged, exists only once a set is defined, and frees only the sets' dimensions. Those in no set, as link lengths, stay as they are.
  - Per group, as poses are; nothing spans groups.
  - Blends stay as they are today: the joints drive where two moves are blended.
  - (Later the same day) Switching in pose mode is the point of it, since which set drives a move changes its approach path. So in pose mode a switch is per move, not refused.
- **Part 1, the sets (done, 3.2.eric5 dev):**
  - **Data:** `Group::driveSets` (each a name and its dimensions' handles), `activeDriveSet` (index + 1, 0 for the free set) and `lastDriveSet` (the one that drove last) in `sketch.h`; the logic in `drivesets.cpp`. A dimension drives while it's in the set that drives, and only measures otherwise: the sets set each dimension's `reference`. Those in no set are left alone.
  - **What can be in a set:** `CanBeInDriveSet`, any dimension that can drive the moves (`CanBePosed`), but not a joint follower, a design variable, or what a rigid body holds. A set member can't be made a design variable (`CanBeDesignVariable`) or a follower (`CoupleToJointAngle`). Its own reference toggle (the dimension table's ref column, its page, Constrain > Toggle Reference) is refused with a message, by `DriveSetsDecide`.
  - **A switch moves nothing** (`SwitchDriveSet`, `PutDriveSetFlags`). Each newly driving dimension takes the value it measured (`ModifyToSatisfy`), and a joint angle that only measured has kept counting its turns. It's one undo step. In pose mode it switches a move instead (below).
  - **Completeness** (`CheckDriveSet`): the set's dimensions are flipped for a moment, and the group's Jacobian is rank-tested where it is (`SolveRank`). Full rank and 0 dof means complete; freedom left or too many are refused. If the rank is short, it's tested again at a nearby, slightly moved point: full rank there means **singular here** (an arm straight out), which is allowed to exist but not switched to. A new joint angle parameter starts at its value (`WriteEqSystemForGroup` no longer assumes every parameter exists). `DriveSetChecks` caches the checks for the Property Browser, keyed by the sets, the dimensions and every parameter, and doesn't redo them while dragging or walking. The rank test finds its Jacobian by AD (`sys.jacobianByAD`), as the walk does, rather than writing each derivative out. For the two-link arm, two sets' checks take about 120 µs out of pose mode (260 µs symbolically) and 180 µs in pose mode (460 µs), against a regenerate's 210 µs and 410 µs. A regenerate costs the same with sets as without.
  - **Editing:** new from selected, set to selected, rename, delete. A set is called `joints` if it's all joint angles. Sets that are the same are refused, and "free" is reserved. After an edit, `SettleDriveSets` keeps the set the dimensions say drives, or the one preferred if it's complete here, or else goes to the free set. A deleted dimension is pruned from its sets (`PruneDriveSets`), and a set left empty goes.
  - **Moves taught out of pose mode** (`RecordPose`) are driven by the set that drives: its dimensions drive the move and the rest of the sets' are free, so the joints give a JMOVE and the tip gives a straight LMOVE. In the free set, it's the set that drove last. `AddPoseDrivers` adds nothing in the free set, and the poses' freedoms row says which set drives instead.
  - **UI:** drive sets rows on the group page (and on the home screen once there are any): the free set, then each set with complete / singular here / n freedoms left / too many / can't drive, its dimensions, [set to selected] [rename] [delete], and switching by name. A dimension's page says which sets it's in. Motion menu: New Drive Set from Selected, Next Drive Set (skips sets that can't drive here). The guide has section 18 with two pictures (`docs_drive_sets`).
  - **File:** `DriveSet.group` / `.name` / `.dims` / `AddDriveSet` lines after the pose configs, plus `Group.activeDriveSet` / `Group.lastDriveSet`. Linked files skip them. Older versions warn and keep each dimension as the driving set had it.
  - **Tests:** `test/group/drivesets` (made, switch moves nothing, free set drags, must be complete, singular here, next, undone and saved, changed and deleted, decides whether it drives, drives the moves taught, listed).
- **Part 2a, a move's set, in pose mode (done, 3.2.eric5 dev):**
  - **Data:** nothing new. Which set drives a move is read from the move's drives / held / free bits (`Group::MoveDriveSet`): the set whose dimensions all drive it, with the rest of the sets' free in it, or none (-1) if a set's dimension is held, or the mix is no set's.
  - **Switch** (`SwitchDriveSet` → `SwitchMoveDriveSet`, `PutMoveDriveSet`): sets the bits of the move whose drivers are chosen, as the dimensions table does one at a time. It's the move S is in, or at a pose the move that arrives there, or the one to the pose being edited or shaped next. The poses don't change, only the path between them; at a pose, nothing moves (to within the solver's tolerance, since the new set's values there are as taught). The free set is refused, since it drives no move. Next Drive Set cycles the move's sets without it. Out-of-pose-mode `activeDriveSet` and the reference flags aren't touched. One undo step.
  - **Check in pose mode** (`CheckDriveSet`): flips the chosen move's bits instead of `reference` (for dimensions with every pose), with any blend let go of for the moment, and rank-tests where the group is in the move. So singular here refuses a tip set at a straight-arm pose, while part way along the move is fine. The cache key adds the pose bits, the chosen move and pose editing; the checks aren't redone while playing.
  - **Editing in pose mode:** new from selected and set to selected are allowed, checked against the chosen move. A new set drives the chosen move only if no set did. A changed set goes on driving the moves it drove (`SetDriveSetDimensions`). Leaving pose mode settles the out-of-pose flags (`SettleDriveSetsOutOfPoseMode`, from `SetPoseMode`) if they then match no set.
  - **Teaching on:** a pose taught in pose mode copies the chosen move's bits (`driversOf`), so after switching a move to the tip, the next is an LMOVE too.
  - **UI:** in pose mode the drive sets rows are for "the move A to B": the set that drives it is marked, another is a link, and the free set is grey ("drives no move"). A move driven by no set says so in red. Each pose row says which set drives the move to it, as "2 driving (tip)", in or out of pose mode. The guide's section 18 has a pose-mode subsection with two more pictures.
  - **Tests:** `drive_set_switches_a_move_in_pose_mode`, `drive_set_of_a_move_taught_on`, `drive_sets_made_in_pose_mode`, `drive_set_singular_in_a_move`, `drive_sets_listed_in_pose_mode`; 16 cases in all. Mutation checks: no bits put, no follow on change, no settle on leaving, and the check flipping `reference` in pose mode each fail a test.
- **Part 2b, from the right-click menu (done, 3.2.eric5 dev):** dimensions of the active group selected, right-clicked: **New Drive Set**, greyed if one can't be made, with the reason in a few words (`NewDriveSetWhyNot`: "1 freedom left", "too many would drive", "“set 1” already", "“c008” can't drive"); and of the sets any is in, **Drive By ▸**, or in pose mode **Drive the Move A to B By ▸**, a radio item per set plus the free set out of pose mode, the one driving marked, the rest greyed with the reason (`DriveSetChoices`, from the cached checks; "singular here", "“c007” isn't posed"). Sets are numbered "set N" now, no longer called "joints" by guessing. Test: `drive_sets_from_the_menu`; 17 cases in all.
- **Part 2, still deferred until it's discussed:** a "driven by" column in the motion window's moves table; a speed limit along the path for a tip set, since per-dimension limits make the speed along a line depend on its direction; and flags on an LMOVE that a controller would refuse, through a singularity or past a joint limit.

---

## F. Export and integration

### F1. Trajectory export formats — V4 E1–2 each
- **Formats:**
  - JSON for ROS `JointTrajectory`;
  - CSV variants (by time, or by S);
  - Arduino and servo arrays;
  - G-code for followed points;
  - robot languages: KUKA KRL, ABB RAPID, UR script.
- **How:** writers over `SamplePoseTrajectory`, alongside `ExportPoseTrajectory`, chosen in the toolbox's Export section.
- **Status (3.2.eric4):** `SolveSpaceUI::PoseTrajectoryText` / `ExportPoseTrajectoryAs`, a row in the motion tools ("for a controller, every 0.01 s"):
  - ROS `trajectory_msgs/JointTrajectory` as JSON: SI units, positions, velocities and accelerations, `time_from_start` as sec / nanosec.
  - An Arduino / C header: a `PROGMEM` float table in degrees and mm, with `TRAJECTORY_DT`.
  - A URScript: `movej` to the start, then `servoj` per sample, six joints, padded with zeros.
  - G-code of the first followed point's path: G21 / G90, in the group's workplane if it has one, with the feed from its speed.
  - The joints exported are the joint angles that drive any move, or else every driver.
  - Sampled evenly in time by the new `SamplePoseTrajectoryEvery`, which solves at each sample, as `SamplePoseTrajectory` does (now both go through `SolvePoseTrajectoryAt`, which also tracks any points asked for).

### F2. Animation export — V3 E2
- **What:** GIF, MP4 (through ffmpeg if present, or a PNG sequence) or animated SVG (SMIL) of the motion.
- **How:** render frames at timeline samples, with the Cairo renderer used for the docs pictures, or with `ReadFrame`.

### F3. Paths as geometry — V4 E1–2
- **What:** a followed point's path (walk samples) made into a spline request in a new group, for slots, guides, cams and clearance.
- **How:** a cubic fit through the samples, reducing points to a tolerance.
- **Status (3.2.eric4):** `SolveSpaceUI::MakePathsIntoSplines`, `[paths as splines, in a sketch of their own]` in the motion tools. It makes a "paths" sketch-in-3d group after the pose group, made active, in the pose group's workplane if it has one, and undoable at once. Each followed point's path along each move becomes a chain of splines through every walk step, at most 10 on-curve points per spline (SolveSpace's 12-point limit, less the two handles). Handles come from the walk's own finite differences, so joins within a move are smooth and joins at stop poses keep their corners. Joins are coincident constraints in that workplane; failed steps break the chain. Points are left free (no locks) for editing.

### F4. Imports — V3 E2 (CSV) / E4 (URDF, DH)
- **CSV:** a joint trajectory, with a pose taught per row (or every Nth) of driver values.
- **URDF / DH:** generate a planar or 3D robot sketch from link lengths and joint axes.

### F5. Live hardware — V4 E3
- **Out:** stream driver values over serial or UDP during playback or scrubbing (new platform serial support for Windows, Linux and macOS).
- **In:** read encoder values into dimensions, then teach (a teach pendant).

### F6. Scripting — V3 E3
- **What:** pose, walk and timing APIs exposed to Python, either extending the upstream `python/` slvs bindings with a pose module, or as `solvespace-cli` commands (`walk`, `export-trajectory`, `optimize`) for batch studies.

---

## G. 3D

### G1. 3D motion — V3 E3–4
- **What exists:** poses and walks work in 3D groups (`test/group/in_3d`).
- **To add:**
  - path previews drawn and checked in 3D;
  - end-effector orientation drivers interpolated by slerp (quaternion drivers, not per-component linear);
  - 6-axis arm presets;
  - swept volumes (from C4 in 3D, through mesh unions).

---

## ROI ranking (for discussion)

ROI is roughly value per effort, with enablers credited for what they unlock.

| Rank | ID | Idea | V | E | Notes |
|---|---|---|---|---|---|
| 1 | H2 + C1 | Probes and watch list | 5 | 2 | unlocks C2, C6, C7, C9, B2; **done in 3.2.eric4** |
| 2 | A5 (+A4) | Motion laws library | 4 | 2 | self-contained, in `trajectory.cpp`; **done in 3.2.eric4** |
| 3 | F3 | Paths as geometry | 4 | 1–2 | samples exist; spline fit; **done in 3.2.eric4** |
| 4 | B1 | Design variables | 5 | 1 | tiny; prerequisite for synthesis; **done in 3.2.eric4** |
| 5 | H4 | Walk with overrides | 5 | 2 | unlocks B2, B4, B5, C5, C12, A6; **done in 3.2.eric4** |
| 6 | B4 | Design sweeps | 4 | 2 | needs H4, H5; **done in 3.2.eric4** |
| 7 | C6 | Singularity warnings | 4 | 2 | rank QR already per step; **done in 3.2.eric4** |
| 8 | C2 | Clearance | 4 | 2 | needs H2; **done in 3.2.eric4** |
| 9 | H1 | Toolbox window | 4 | 2 | the place for everything below; **done in 3.2.eric4** |
| 10 | F1 | Export formats | 4 | 1–2 | one writer at a time; **done in 3.2.eric4** |
| 11 | C9 | Heat-mapped paths | 3 | 1 | |
| 12 | D2 | Dwell at poses | 3 | 1–2 | |
| 13 | A7 | Reach a target | 3 | 1–2 | |
| 14 | D4 | Drag a path to bend it | 4 | 2 | |
| 15 | A9 | Poses from a desired path | 4 | 2 | needs A1 or A7 |
| 16 | C7 | Linkage quality | 3 | 1 | needs C1 |
| 17 | D11 | Dimension a drawn arm as a chain | 4 | 2–3 | planar serial chains and trees first |
| 18 | B2 + B6 | Optimizer, fit to traced curve | 5 | 4 | big value; needs B1, H2, H4 |
| 19 | A1 | Follow a sketch curve | 5 | 3 | |
| 20 | A2 | Smooth paths through poses | 5 | 3 | |
| 21 | A6 | Auto blends | 3 | 2 | |
| 22 | A3 | Fastest timing along path | 4 | 3 | pairs with A2 |
| 23 | D1 | Timeline editor | 4 | 3 | |
| 24 | E2 | Profile following | 3 | 2 | |
| 25 | C8 | Vectors, instant centers | 3 | 2 | |
| 26 | F2 | Animation export | 3 | 2 | |
| 27 | B5 | Sensitivity | 3 | 2–3 | |
| 28 | D5 | Pose operations, closed loops | 3 | 2 | |
| 29 | C5 | Workspace map | 3 | 2 | needs H4, H5 |
| 30 | H3 | Bodies | 4 | 3 | unlocks C3, C4, C11, A8 |
| 31 | C3 | Collisions | 4 | 3 | needs H3 |
| 32 | F5 | Live hardware | 4 | 3 | |
| 33 | C11 | Dynamics, motor sizing | 4 | 4 | needs H3 |
| 34 | D3 | Expressions in poses | 3 | 2–3 | |
| 35 | B3 | Four-bar synthesis | 3 | 3 | |
| 36 | D7 | Branch lock | 3 | 3 | |
| 37 | C4 | Swept envelope | 3 | 3 | needs H3 |
| 38 | C10 | Static loads | 3 | 3 | |
| 39 | E3 | Cam design | 3 | 3 | |
| 40 | D8 | Motion capture from video | 3 | 3 | |
| 41 | F4 | Imports | 3 | 2–4 | |
| 42 | F6 | Scripting | 3 | 3 | |
| 43 | G1 | 3D motion | 3 | 3–4 | |
| 44 | D6 | Several sequences | 4 | 4 | data model change |
| 45 | E1 | Shared timeline across groups | 3 | 4 | |
| 46 | E4 | More couplings | 2 | 1 | maybe mostly UI |
| 47 | C13 | Cycle summary | 2 | 1 | |
| 48 | C12 | Tolerance Monte Carlo | 2 | 3 | |
| 49 | D10 | Copy poses across groups or files | 2 | 2 | |
| 50 | E5 | Gear geometry | 2 | 3 | |
| 51 | D9 | Units for timing | 1 | 1 | |
| 52 | A8 | Collision-free planning | 3 | 5 | needs H3, C3 |
| — | H5 | Overlay layers | 3 | 1 | build alongside B4, C5, C8 |
| — | E7 | Drive sets, JMOVE / LMOVE | 5 | 2–3 | the user's main use; the sets, and a move's set in pose mode, done; the rest of part 2 once discussed |

### A possible order

1. **Foundations:** H2 probes, H4 walk with overrides, H5 overlays, H1 toolbox skeleton.
2. **Quick wins:** C1 watch list, A5 motion laws, F3 paths as geometry, C6 singularities, C2 clearance, C9 heat maps, D2 dwell, F1 one or two exporters.
3. **Synthesis:** B1 design variables, then B4 sweeps, then B2 optimizer (Nelder-Mead first), then B6 fit to traced curve.
4. **Path generation:** A1 follow a curve, then A2 through poses, then A3 fastest timing, with A9 and D4 on top.
5. **Physical:** H3 bodies, then C3 collisions and C4 envelopes, then C11 dynamics; F5 hardware when there's a rig to drive.
6. **Later:** D6 sequences, E1 multi-group, G1 3D, A8 planning, the rest.
