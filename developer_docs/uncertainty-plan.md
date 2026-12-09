# Uncertainty: implementation plan

Status: plan, backed by prototype tests run against the real solver
(2026-12-08). Nothing here is implemented yet. The prototype code is kept
outside the repo (scratchpad `unc\`): `uncertainty_prototype_test.cpp`,
`uncertainty_two_levels_test.cpp`, `uncertainty_engine_probes.cpp`.

## 1. The model

**Inputs** are dimensions given a ± by the user, in two tables:

| table | what | typically |
|---|---|---|
| actuated | the axes the robot drives: joint angles, a track | a ± that repeats on every move, and optionally a fixed one (zero offset) |
| physical | the robot's own geometry, and what's around it: link lengths, offsets, stations, obstacles | a fixed ± |

Each ± row has:
- **a value**, in the dimension's own units (degrees or mm);
- **a kind:** *repeats* (a fresh draw at every arrival) or *fixed* (one draw per robot or cell);
- **a shape:** normal, with the ± read as 99% (3σ), or uniform.

No materials. A link that may grow with heat just gets a wider ±.

**Outputs** are what's measured:
- every reference dimension (the tip's X/Y, distances, gaps), as value ± spread;
- tracked points, as ellipses;
- tracked rigid bodies, as the spread of their frame, shown as ghosts or a fuzzy outline;
- clearances, as a chance of contact.

**The calculation, at a pose:** hold the mechanism as the robot reaches it, nudge each input, re-solve, and see how each output moves (J). Then combine: Σ_out = J Σ_in Jᵀ, with the shared (fixed) and per-move (repeats) parts kept apart across poses.

## 2. What the prototypes established

| # | Check | Result | Consequence for the design |
|---|---|---|---|
| 1 | J by re-solving vs the closed form (2-link arm) | max error 1.4e-9 | the solver route is exact |
| 2 | linear ellipse vs Monte Carlo, joints 0.1° | covariances within 2%; 86.5% of samples inside 2σ (ideal 86.5%) | linear is enough at realistic errors |
| 3 | same, joints 3° | covariance 4–6% larger, mean shift 0.03 mm | Monte Carlo as an optional check, not the default |
| 4 | rigid body: tool corners from the frame's 3×3 covariance | 85.3–85.8% inside 2σ | a body needs only its frame's covariance |
| 5 | shared robot errors across two poses | A/B errors correlated 0.60; A-to-B error 0.066 mm shared vs 0.103 mm if wrongly independent | fixed and per-move errors must be stacked apart |
| 6 | pose taught on the robot | at the station 0.006 mm (noise only), half way 0.075 mm | taught poses cancel fixed errors at the pose only |
| 7 | **tip-driven pose, naive nudge of the pose values** | tip moves 9e-14 mm per degree, i.e. nothing | **the pose must be held as executed, never nudged as stored** |
| 8 | tip-driven pose, held as executed | 0.29545 mm/deg; closed-form error 3.4e-7; tip X/Y dims match to 1.3e-11 | the hold rule works; measured dims come for free |
| 9 | **triamp, joint angles only as actuated** | the track was released, leaving dof 1 | **"actuated" must come from the user's table**; joint angles alone aren't enough |
| 10 | **triamp, all joints held** | redundant: jt2, jt4, jt6, theta_1 with **c048 vertical** | **targets can be geometric constraints, not only dimensions** |
| 11 | redundant hold, then nudged | 1,170 ms per re-solve (and the sensitivities would be wrong) | the hold must come out non-redundant, never "allowed redundant" |
| 12 | triamp with targets released | OKAY, dof 0; 26 inputs, 53 re-solves, 406 ms (7.7 ms each); hold/restore exact to 4.6e-13 / 3.7e-12 mm | a pose costs about 0.4 s with finite differences |
| 13 | finding the redundant set once | about 1,000 ms | cache it per motion set, drive set and pose |

## 3. The hold rule (verified in #8 and #12)

At the pose the group is at, with pose mode switched off for the duration:

1. **Hold** every dimension that's actuated (from the table), at its value now (`JointAngleValue()` for joints, `MeasuredValue()` otherwise).
2. **Hold** every dimension the pose's own solve uses (`!ActsAsReference()`) whose value is the same at every pose: the robot's own geometry.
3. **Release** (make measuring) every other dimension. That covers what aims the pose, like the tip's X/Y.
4. Solve. If the result is REDUNDANT_OKAY, release the **non-dimension** constraints in `solved.remove` (a vertical, a parallel): they're targets the controller meets by actuating. Solve again.
5. **Require** how == OKAY and dof == 0. Otherwise report which constraints remain redundant, or what's free, and stop. Never nudge a redundant hold.
6. **Restore** by putting back each `valA` and `reference`, `poseMode`, and every param value. Then regenerate once.

Setting `reference` switches off any constraint's equations (`src/constrainteq.cpp:1970`). Never use `ApplyEditedValue`: it edits poses and jogs (`src/mouse.cpp:1974`). Set `valA` directly.

## 4. Phases

### Phase 1: data and file
- `Constraint`: `uncValue` (double, the ± in its units), `uncKind` (0 none, 1 repeats, 2 fixed), `uncFixed` (an optional second ±, the fixed part of an actuated axis such as its zero), `uncShape` (normal 99% or uniform), `actuated` (bool).
- Default `actuated` is true for joint angles, false otherwise. The user marks a track and the like (check #9).
- Save and load: add rows to the table at `src/file.cpp:381` (`Constraint.unc…`). Builds since eric4 skip lines they don't know. These are properties of the robot, so they are **not** per motion set: don't add them to `KeepMotionSet`.
- Undo: the constraint is copied whole (`src/undoredo.cpp:98`), so nothing is needed.
- Tracked items: `Group.uncTracked`, a list of entities (points, or the defining point of a rigid body), saved like pins.
- Tests: save/load round trip; an old file opens with no uncertainty.

### Phase 2: the engine, at one pose (`src/uncertainty.cpp`)
- `UncHold Hold(hg)`, `Restore(const UncHold &)`, with the rule above (the probe code is the starting point).
- `Sensitivities(inputs, outputs)`: central differences, with h a small fraction of the spinner step (`StepOf`, `src/jog.cpp:19`) so degrees and mm get sensible steps. Each nudge is `SolveGroup(hg, false)`.
- Outputs:
  - a point: 2 or 3 numbers;
  - a rigid body: its frame, 3 numbers in a plane or 6 in 3D, from `RigidBodiesOf` (`src/solvespace.h:1566`);
  - a measured dimension: 1 number.
- Assembly:
  - Σ from the rows, with ± read as 3σ, or σ = ±/√3 if uniform;
  - each output's share from each input (squared J column × variance);
  - ellipse axes from a 2×2 or 3×3 eigen-decomposition.
- Cache the released target set per (motion set, drive set, pose). It costs about 1 s to find (#13).
- Tests:
  - the tip-driven test (#7, #8);
  - a linear-vs-Monte-Carlo test (#2);
  - a rigid-tool test (#4);
  - a redundant-hold test that refuses with names (#10, #11);
  - a track-not-actuated test that refuses, reporting the free direction (#9).

### Phase 3: the tables (text window)
- The dimension page (`src/describescreen.cpp`, beside the limits) gets a row: `± 0.05 mm  [repeats / fixed]  [normal 99% / uniform]  [actuated]`.
- A motion window tab, *uncertainty*:
  - the input tables (actuated, physical) with each ±;
  - the outputs: each measured dimension's value ± spread and its top contributors;
  - a link to track the selected point or body, like Motion → Watch (`Command::MOTION_WATCH`).
- Tests: set and clear a ±, toggle actuated, and track and untrack. All undoable.

### Phase 4: drawing, at the current pose
- In the overlay pass beside `DrawPosePreview` (`src/draw.cpp:1070`):
  - **a point:** ellipses at 50/90/99%. In 2D the radius multipliers are k = √(−2 ln(1−p)) = 1.18 / 2.15 / 3.03. Ellipsoids in 3D are drawn as their three principal ellipses.
  - **a rigid body:** ghost outlines at nominal ± k along each principal axis of its frame covariance (6 ghosts), or the fuzzy outline (their union).
- Measured dimension labels gain "± x (99%)".
- Recompute only when the pose, a ±, or the tracked list changes.
- Tests: screenshot tests like the docs_ ones.

### Phase 5: kinds across poses, and taught poses
- Stack poses: fixed inputs get one column shared by every pose; repeating inputs get a column per pose (#5). This is needed for A-to-B, repeatability, and gaps between two parts of one robot.
- A **"taught on the robot"** flag per pose:
  - at such a pose, the fixed inputs cancel, and only repeating inputs plus a "since teaching" ± remain (#6);
  - between taught poses, the commanded joints are interpolations of the taught ones, which compensated for the fixed errors. The error mid-move is then J_g δg + J_q · interp(δq_comp) with δq_comp = −J_q⁻¹ J_g δg at each end. Check #6 computed this numerically: 0.075 mm half way.
- Tests: the two-level Monte Carlo (#5, #6) as a regression check against the linear stack.

### Phase 6: along the moves (the tube)
- **Finite differences are too slow along a walk:** about 0.4 s a step on the triamp, so about 2 minutes for 300 steps.
- So switch to the **analytic Jacobian** for walks:
  - at each solved step, factor the solver's Jacobian of equations in unknowns once (`mat.A`, `src/solvespace.h:116`);
  - then dq/dp_k = −A⁻¹ ∂F/∂p_k, one back-substitution per input;
  - ∂F/∂p_k is the derivative of the held dimension's equation in its value. Get it by making `valA` a temporary parameter (joint angles already have `valP`), or tabulate it by constraint type and verify each against finite differences.
  - Expected: about one factorization per step, roughly 1 s for 300 steps.
- Draw the tube: the ellipse at each step, swept along the path preview. For a body, the swept envelope widened by its fuzzy outline.
- Tests: analytic vs finite-difference J at several poses of the triamp copy, agreeing to 1e-6 relative.

### Phase 7: clearance and Monte Carlo
- Chance of contact for each gap in the Checks tab's obstacles list: σ_g from the gap's own sensitivity row; P = Φ(−g/σ_g), shown beside the least gap and when it occurs.
- A **[Monte Carlo check]** button: two-level (outer loop robots, inner loop moves), N chosen by time. At 7.7 ms a solve, 2000 samples take about 15 s per pose. It reports coverage of the linear 99% and the mean shift. Samples whose elbow flips are counted, not averaged in.
- Analysis export: a covariance table per pose (CSV), and the bundle of sampled paths as an image.

## 5. Open items to check while building
- **Followers:** a joint following another (`JointLeader`) shouldn't be an input of its own. The triamp's FANOUT came out measuring; confirm what it is.
- **Limits held** at a pose (`limitHeld`), and pins, during the hold.
- **Later groups:** `SolveGroup` solves only the active group. A tracked point in a later group, such as a tool in its own group, needs a regenerate per nudge, which is slower. Measure it.
- **3D groups:** frame covariance of 6×6; ellipsoid drawing.
- **Units:** sensitivities per degree as entered. The display converts.
