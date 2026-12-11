#include "solvespace.h"
#include "actions.h"

#include "harness.h"

// Dimensions locked against a drag that shapes a pose: the drag changes the
// rest, and they're kept as they are, though they still drive the moves.

// The headless build has no menus, but the menu commands record undo state,
// which updates the Undo and Redo menu items.
class NullMenuItem : public Platform::MenuItem {
public:
    void SetAccelerator(Platform::KeyboardEvent accel) override {}
    void SetIndicator(Indicator type) override {}
    void SetEnabled(bool enabled) override {}
    void SetActive(bool active) override {}
};

static void StubUndoMenus() {
    if(!SS.GW.undoMenuItem) SS.GW.undoMenuItem = std::make_shared<NullMenuItem>();
    if(!SS.GW.redoMenuItem) SS.GW.redoMenuItem = std::make_shared<NullMenuItem>();
}

static Vector PointAt(hEntity he) {
    return SK.GetEntity(he)->PointGetNum();
}

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

static hConstraint AddConstraint(Constraint::Type type, hEntity ptA, hEntity ptB,
                                 hEntity entityA, hEntity entityB, double value) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = type;
    c.ptA = ptA;
    c.ptB = ptB;
    c.entityA = entityA;
    c.entityB = entityB;
    c.valA = value;
    return Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
}

static void RunCommand(std::vector<hConstraint> constraints, Command cmd) {
    StubUndoMenus();
    SS.GW.ClearSelection();
    for(hConstraint hc : constraints) SS.GW.MakeSelected(hc);
    Constraint::MenuConstrain(cmd);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static Constraint *Get(hConstraint hc) {
    return SK.GetConstraint(hc);
}

static void SetValue(hConstraint hc, double value) {
    Get(hc)->ApplyEditedValue(ssprintf("%.17g", value));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static Group *G() {
    return SK.GetGroup(SS.GW.activeGroup);
}

static bool Solved() {
    return G()->IsSolvedOkay();
}

static bool Close(double a, double b) {
    return fabs(a - b) < 1e-3;
}

static bool CloseTo(Vector a, Vector b) {
    return a.Minus(b).Magnitude() < 1e-3;
}

static bool Locked(hConstraint hc) {
    return Get(hc)->Label(/*marked=*/false).find(" LOCKED") != std::string::npos;
}

namespace {
// A planar arm, fully constrained: a fixed base line along x to the shoulder
// at the origin, then two links, each with a length, and at each joint a
// joint angle, measured from straight on.
struct Arm {
    hEntity shoulder, elbow, tip, baseLine;
    hConstraint shoulderAngle, elbowAngle, upperLength, lowerLength;
    hConstraint tipX, tipY;
};
}

static Arm MakeArm(double shoulderDegrees, double elbowDegrees, double upper, double lower) {
    // Without the fixture's two lines, which are free, so that the arm is
    // all there is and has no degrees of freedom.
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    Arm arm = {};
    hRequest base  = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0));
    double a1 = shoulderDegrees * PI / 180, a2 = (shoulderDegrees + elbowDegrees) * PI / 180;
    Vector elbow = Vector::From(upper * cos(a1), upper * sin(a1), 0);
    Vector tip = elbow.Plus(Vector::From(lower * cos(a2), lower * sin(a2), 0));
    hRequest link1 = AddLine(Vector::From(0, 0, 0), elbow);
    hRequest link2 = AddLine(elbow, tip);
    arm.shoulder = link1.entity(1);
    arm.elbow = link1.entity(2);
    arm.tip = link2.entity(2);
    arm.baseLine = base.entity(0);

    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(base.entity(2), link1.entity(1));
    Constraint::ConstrainCoincident(link1.entity(2), link2.entity(1));

    arm.upperLength = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                    link1.entity(1), link1.entity(2), {}, {}, upper);
    arm.lowerLength = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                    link2.entity(1), link2.entity(2), {}, {}, lower);
    arm.shoulderAngle = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                      base.entity(0), link1.entity(0), 0);
    arm.elbowAngle = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                   link1.entity(0), link2.entity(0), 0);
    Get(arm.shoulderAngle)->ModifyToSatisfy();
    Get(arm.elbowAngle)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ arm.shoulderAngle }, Command::JOINT_ANGLE);
    RunCommand({ arm.elbowAngle }, Command::JOINT_ANGLE);
    return arm;
}

// Where the tip of the arm is, in x and y, as reference dimensions, which
// only measure: the signed distances from it to the base line and to a fixed
// line through the shoulder across it.
static void AddTipCoordinates(Arm *arm) {
    hRequest across = AddLine(Vector::From(0, -5, 0), Vector::From(0, 5, 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, across.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    arm->tipY = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, arm->tip, {},
                              arm->baseLine, {}, 0);
    arm->tipX = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, arm->tip, {},
                              across.entity(0), {}, 0);
    for(hConstraint hc : { arm->tipX, arm->tipY }) {
        Get(hc)->reference = true;
        Get(hc)->ModifyToSatisfy();
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

// Where the tip of the arm is for these joint angles and lengths.
static Vector Reach(double shoulderDegrees, double elbowDegrees, double upper, double lower) {
    double a1 = shoulderDegrees * PI / 180, a2 = (shoulderDegrees + elbowDegrees) * PI / 180;
    return Vector::From(upper * cos(a1) + lower * cos(a2), upper * sin(a1) + lower * sin(a2), 0);
}

// The arm taught pose A at 30, 45, 10, 8 and pose B at 100, -60, 10, 12: so
// the joints and the lower link's length drive the move, and the upper
// link's length is held.
static Arm TaughtArm(bool tip = false) {
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    if(tip) AddTipCoordinates(&arm);
    SS.TeachPose(SS.GW.activeGroup, 0);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, -60);
    SetValue(arm.lowerLength, 12);
    SS.TeachPose(SS.GW.activeGroup, 1);
    return arm;
}

// Drag a point to another, a little at a time, as by the mouse, until it's
// there or can get no nearer; then let go.
static void DragPointTo(hEntity he, Vector target) {
    SS.GW.pending.point = he;
    Vector from = PointAt(he);
    for(int i = 1; i <= 40; i++) {
        double t = min(1.0, i / 20.0);
        SK.GetEntity(he)->PointForceTo(from.Plus(target.Minus(from).ScaledBy(t)));
        SS.MarkGroupDirty(SS.GW.activeGroup);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    SS.GW.pending.point = {};
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static void DragTipTo(const Arm &arm, Vector target) {
    DragPointTo(arm.tip, target);
}

// A length that drives the move, locked, is kept by a drag that edits a pose,
// which turns the joints alone; and still drives the move. Unlocked, the drag
// changes it again.
TEST_CASE(locked_driver_kept_by_drag) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 0);
    CHECK_TRUE(G()->PoseEditing() == 0);
    CHECK_TRUE(Get(arm.lowerLength)->DrivesChosenMove());

    CHECK_TRUE(SS.LockAgainstShaping({ arm.lowerLength }, true));
    CHECK_TRUE(Get(arm.lowerLength)->poseLocked);
    CHECK_TRUE(Locked(arm.lowerLength));
    // Locked already, there's nothing to do.
    CHECK_FALSE(SS.LockAgainstShaping({ arm.lowerLength }, true));

    // Further than the arm reaches with the lower link as it is, so that the
    // drag, if it could, would lengthen it.
    Vector target = Reach(40, 20, 10, 10);
    CHECK_TRUE(target.Magnitude() > 18.5);
    DragTipTo(arm, target);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->PoseEditing() == 0);
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, 8);
    CHECK_EQ_EPS(Get(arm.lowerLength)->poseValue[0], 8);
    CHECK_FALSE(CloseTo(PointAt(arm.tip), target));
    // The joints turned toward it, and are what the pose records.
    CHECK_FALSE(Close(Get(arm.shoulderAngle)->poseValue[0], 30));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], Get(arm.shoulderAngle)->valA);
    CHECK_TRUE(Get(arm.lowerLength)->DrivesChosenMove());

    // Still driving the move, from 8 at A to 12 at B.
    SS.StopPoseEdit(hg);
    CHECK_FALSE(Locked(arm.lowerLength));
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(Close(Get(arm.lowerLength)->valA, 10));

    // Unlocked, the drag reaches, changing the length.
    SS.EditPose(hg, 0);
    CHECK_TRUE(SS.LockAgainstShaping({ arm.lowerLength }, false));
    CHECK_FALSE(Get(arm.lowerLength)->poseLocked);
    DragTipTo(arm, target);
    CHECK_TRUE(Solved());
    CHECK_TRUE(CloseTo(PointAt(arm.tip), target));
    CHECK_TRUE(Get(arm.lowerLength)->poseValue[0] > 8.5);
}

// A joint locked, the drag shapes the pose by the rest.
TEST_CASE(locked_joint_kept_by_drag) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 0);
    SS.LockAgainstShaping({ arm.shoulderAngle }, true);

    Vector target = Reach(30, 70, 10, 9);
    DragTipTo(arm, target);
    CHECK_TRUE(Solved());
    CHECK_TRUE(CloseTo(PointAt(arm.tip), target));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], 30);
    CHECK_TRUE(Close(Get(arm.elbowAngle)->poseValue[0], 70));
    CHECK_TRUE(Close(Get(arm.lowerLength)->poseValue[0], 9));
    // Not B.
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 100);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[1], -60);
}

// What only measures, locked, is kept as it measured: the tip's height, so
// that the drag moves the tip only across, by the joints.
TEST_CASE(locked_reference_kept_by_drag) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm(/*tip=*/true);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 0);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Get(arm.tipY)->ActsAsReference());
    Vector tip = PointAt(arm.tip);
    double height = Get(arm.tipY)->valA;

    SS.LockAgainstShaping({ arm.tipY }, true);
    Vector target = tip.Plus(Vector::From(1, 1, 0));
    DragTipTo(arm, target);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Close(PointAt(arm.tip).y, tip.y));
    CHECK_TRUE(Close(PointAt(arm.tip).x, target.x));
    CHECK_TRUE(Close(Get(arm.tipY)->valA, height));
    // And between drags, it only measures again.
    CHECK_TRUE(Get(arm.tipY)->ActsAsReference());
    std::string label = Get(arm.tipY)->Label(/*marked=*/false);
    CHECK_TRUE(label.find(" REF") != std::string::npos);
    CHECK_TRUE(label.find(" LOCKED") != std::string::npos);
}

// What only measures, locked, is kept as what drives the pose is typed or
// stepped, as a drag keeps it: the shoulder turned, and the rest of what
// drives the pose follows, so that the tip's x stays. It was moved, as the
// shoulder turned with the rest as they were. Unlocked, they are again.
TEST_CASE(locked_reference_kept_as_a_driver_is_stepped) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm(/*tip=*/true);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 0);
    CHECK_TRUE(Solved());
    double x = Get(arm.tipX)->valA, elbow = Get(arm.elbowAngle)->valA;

    SS.LockAgainstShaping({ arm.tipX }, true);
    CHECK_TRUE(Get(arm.shoulderAngle)->JogsDrivers());
    SetValue(arm.shoulderAngle, 35);
    CHECK_TRUE(Solved());
    CHECK_FALSE(SS.jogStalled);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 35);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], 35);
    CHECK_TRUE(Close(Get(arm.tipX)->valA, x));
    CHECK_FALSE(Close(Get(arm.elbowAngle)->valA, elbow));

    // By its spinners, the same.
    double nudgeWas = SS.nudgeAngle;
    SS.nudgeAngle = 1;
    CHECK_TRUE(Get(arm.shoulderAngle)->Nudge(1));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.nudgeAngle = nudgeWas;
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 36);
    CHECK_TRUE(Close(Get(arm.tipX)->valA, x));

    // More locked than the rest can keep: it's still as typed, the rest as
    // near as they come, and that's said.
    double lower = Get(arm.lowerLength)->valA;
    SS.LockAgainstShaping({ arm.tipY, arm.lowerLength }, true);
    SetValue(arm.shoulderAngle, 40);
    CHECK_TRUE(Solved());
    CHECK_TRUE(SS.jogStalled);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 40);
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, lower);

    // Unlocked, only the shoulder turns, and the tip with it.
    SS.LockAgainstShaping({ arm.tipX, arm.tipY, arm.lowerLength }, false);
    CHECK_FALSE(Get(arm.shoulderAngle)->JogsDrivers());
    x = Get(arm.tipX)->valA;
    elbow = Get(arm.elbowAngle)->valA;
    SetValue(arm.shoulderAngle, 45);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 45);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, elbow);
    CHECK_FALSE(Close(Get(arm.tipX)->valA, x));
}

// A length held through every move, typed with what's locked kept: held at
// its new value at every pose, as it is with nothing locked. It was left as
// it was at the other poses.
TEST_CASE(held_typed_with_locked_kept_at_every_pose) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm(/*tip=*/true);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 0);
    SS.LockAgainstShaping({ arm.tipX }, true);
    double x = Get(arm.tipX)->valA;
    SetValue(arm.upperLength, 11);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.upperLength)->valA, 11);
    CHECK_TRUE(Close(Get(arm.tipX)->valA, x));
    CHECK_EQ_EPS(Get(arm.upperLength)->poseValue[0], 11);
    CHECK_EQ_EPS(Get(arm.upperLength)->poseValue[1], 11);
}

// With nothing else that drives the pose left free, what's locked can't be
// kept: the shoulder is as typed, and that's said. It was moved silently.
TEST_CASE(locked_reference_not_kept_with_nothing_free) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm(/*tip=*/true);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 0);
    SS.LockAgainstShaping({ arm.tipX, arm.elbowAngle, arm.lowerLength }, true);
    double elbow = Get(arm.elbowAngle)->valA, lower = Get(arm.lowerLength)->valA;
    CHECK_TRUE(Get(arm.shoulderAngle)->JogsDrivers());
    SetValue(arm.shoulderAngle, 40);
    CHECK_TRUE(Solved());
    CHECK_TRUE(SS.jogStalled);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 40);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, elbow);
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, lower);
}

// A joint typed far, with what's locked kept, turns there through the values
// in between, as it does with nothing locked: where the rest end up is where
// stepping it there a little at a time leaves them, the elbow bent the same
// way, not flipped by one solve from so far away.
TEST_CASE(locked_kept_as_a_joint_turns_far) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm(/*tip=*/true);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 0);
    // The lower link's length locked too, so that only the elbow can keep
    // the tip's height: there, bent one way or the other.
    SS.LockAgainstShaping({ arm.tipY, arm.lowerLength }, true);
    double y = Get(arm.tipY)->valA;

    SetValue(arm.shoulderAngle, 90);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 90);
    CHECK_TRUE(Close(Get(arm.tipY)->valA, y));
    double elbowAtOnce = Get(arm.elbowAngle)->valA, lowerAtOnce = Get(arm.lowerLength)->valA;
    // Undone as one step.
    SS.UndoUndo();
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 30);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, 45);

    double nudgeWas = SS.nudgeAngle;
    SS.nudgeAngle = 5;
    for(int i = 0; i < 12; i++) {
        CHECK_TRUE(Get(arm.shoulderAngle)->Nudge(1));
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    SS.nudgeAngle = nudgeWas;
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 90);
    CHECK_TRUE(Close(Get(arm.tipY)->valA, y));
    CHECK_TRUE(fabs(Get(arm.elbowAngle)->valA - elbowAtOnce) < 1e-3);
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, lowerAtOnce);
    // Held down, the steps undone as one.
    SS.UndoUndo();
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 30);
}

// Stepped to a value over time, as the Step Dimension screen does: as if
// typed at each step, so what's locked is kept, and undone as one. It wrote
// the value straight in, and the locked tip moved.
TEST_CASE(locked_kept_as_a_dimension_is_stepped_over_time) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm(/*tip=*/true);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 0);
    SS.LockAgainstShaping({ arm.tipX }, true);
    double x = Get(arm.tipX)->valA;

    CHECK_TRUE(Act::StepDimension(arm.shoulderAngle, 40, 4));
    for(int i = 0; i < 5; i++) SS.TW.stepDim.timer->onTimeout();
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 40);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], 40);
    CHECK_TRUE(Close(Get(arm.tipX)->valA, x));
    SS.UndoUndo();
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 30);
    CHECK_TRUE(Close(Get(arm.tipX)->valA, x));
}

// What drives the move, typed at a pose the group is at but isn't editing:
// the pose edited and the value given, undone together as one step, not
// two. Between poses, something that can't be taken, refused, leaves pose
// mode on, and nothing to undo; taken, it turns pose mode off, undone with it.
TEST_CASE(driver_typed_at_and_between_poses_undone_as_one) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(G()->PoseEditing() < 0);
    SetValue(arm.shoulderAngle, 35);
    CHECK_TRUE(G()->PoseEditing() == 0);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], 35);
    SS.UndoUndo();
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 30);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], 30);
    CHECK_TRUE(G()->PoseEditing() < 0);

    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    int undoWas = SS.undo.cnt;
    double shoulder = Get(arm.shoulderAngle)->valA;
    CHECK_FALSE(Get(arm.shoulderAngle)->ApplyEditedValue("-"));
    CHECK_TRUE(G()->poseMode);
    CHECK_TRUE(SS.undo.cnt == undoWas);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, shoulder);

    SetValue(arm.shoulderAngle, 70);
    CHECK_FALSE(G()->poseMode);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 70);
    SS.UndoUndo();
    CHECK_TRUE(G()->poseMode);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, shoulder);
}

// With everything that drives the move locked, a drag can't shape the pose,
// and leaves it as it was.
TEST_CASE(everything_locked) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 0);
    SS.LockAgainstShaping({ arm.shoulderAngle, arm.elbowAngle, arm.lowerLength }, true);
    Vector tip = PointAt(arm.tip);

    DragTipTo(arm, Reach(40, 60, 10, 9));
    CHECK_TRUE(Solved());
    CHECK_TRUE(CloseTo(PointAt(arm.tip), tip));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], 30);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[0], 45);
    CHECK_EQ_EPS(Get(arm.lowerLength)->poseValue[0], 8);
    // Typing still changes one.
    SetValue(arm.elbowAngle, 50);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[0], 50);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), Reach(30, 50, 10, 8)));
}

// In pose mode before there are two poses, a drag turns the joints; but not
// one that's locked.
TEST_CASE(locked_before_two_poses) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->PoseShaping());
    SS.LockAgainstShaping({ arm.shoulderAngle }, true);
    CHECK_TRUE(Locked(arm.shoulderAngle));

    Vector target = Reach(30, 60, 10, 8);
    DragTipTo(arm, target);
    CHECK_TRUE(Solved());
    CHECK_TRUE(CloseTo(PointAt(arm.tip), target));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 30);
    CHECK_TRUE(Close(Get(arm.elbowAngle)->valA, 60));
}

// An arm of three links, with its tip's position locked: dragging the elbow
// changes how the arm bends, and the tip stays where it is.
TEST_CASE(locked_tip_while_the_elbow_is_dragged) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    hRequest base = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0));
    std::vector<Vector> at = { Vector::From(0, 0, 0), Vector::From(8, 6, 0),
                               Vector::From(14, 12, 0), Vector::From(18, 8, 0) };
    std::vector<hRequest> links;
    for(int i = 0; i < 3; i++) links.push_back(AddLine(at[i], at[i + 1]));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(base.entity(2), links[0].entity(1));
    std::vector<hConstraint> joints;
    hEntity before = base.entity(0);
    for(int i = 0; i < 3; i++) {
        if(i > 0) Constraint::ConstrainCoincident(links[i - 1].entity(2), links[i].entity(1));
        AddConstraint(Constraint::Type::PT_PT_DISTANCE, links[i].entity(1), links[i].entity(2),
                      {}, {}, at[i + 1].Minus(at[i]).Magnitude());
        hConstraint angle = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                          before, links[i].entity(0), 0);
        Get(angle)->ModifyToSatisfy();
        joints.push_back(angle);
        before = links[i].entity(0);
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    for(hConstraint hc : joints) RunCommand({ hc }, Command::JOINT_ANGLE);
    Arm arm = {};
    arm.tip = links[2].entity(2);
    arm.baseLine = base.entity(0);
    AddTipCoordinates(&arm);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);

    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    hEntity elbow = links[0].entity(2);
    Vector tip = PointAt(arm.tip), from = PointAt(elbow);
    double shoulder = Get(joints[0])->valA;

    SS.LockAgainstShaping({ arm.tipX, arm.tipY }, true);
    Vector target = from.Plus(Vector::From(-1, 1, 0));
    DragPointTo(elbow, target);
    CHECK_TRUE(Solved());
    CHECK_TRUE(CloseTo(PointAt(arm.tip), tip));
    CHECK_FALSE(Close(Get(joints[0])->valA, shoulder));
    CHECK_TRUE(PointAt(elbow).Minus(from).Magnitude() > 0.5);

    // Not locked, the drag takes the tip with it.
    SS.LockAgainstShaping({ arm.tipX, arm.tipY }, false);
    DragPointTo(elbow, from);
    CHECK_TRUE(Solved());
    CHECK_FALSE(CloseTo(PointAt(arm.tip), tip));
}

// An arm of three links, with drive sets: its joints, driving; and its tip's x
// and y and the way its last link points, a joint angle from the base line,
// which only measure. Taught at A, and at B with the first two joints turned.
struct ThreeLinks {
    hEntity elbow, tip, shoulder;
    std::vector<hConstraint> joints;
    hConstraint tipX, tipY, tool;
    hRequest last, base;
    bool sets;
};

static ThreeLinks TaughtThreeLinks() {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    ThreeLinks arm = {};
    arm.base = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0));
    std::vector<Vector> at = { Vector::From(0, 0, 0), Vector::From(8, 6, 0),
                               Vector::From(14, 12, 0), Vector::From(18, 8, 0) };
    std::vector<hRequest> links;
    for(int i = 0; i < 3; i++) links.push_back(AddLine(at[i], at[i + 1]));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, arm.base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(arm.base.entity(2), links[0].entity(1));
    hEntity before = arm.base.entity(0);
    for(int i = 0; i < 3; i++) {
        if(i > 0) Constraint::ConstrainCoincident(links[i - 1].entity(2), links[i].entity(1));
        AddConstraint(Constraint::Type::PT_PT_DISTANCE, links[i].entity(1), links[i].entity(2),
                      {}, {}, at[i + 1].Minus(at[i]).Magnitude());
        hConstraint angle = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                          before, links[i].entity(0), 0);
        Get(angle)->ModifyToSatisfy();
        arm.joints.push_back(angle);
        before = links[i].entity(0);
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    for(hConstraint hc : arm.joints) RunCommand({ hc }, Command::JOINT_ANGLE);
    arm.shoulder = links[0].entity(1);
    arm.elbow = links[0].entity(2);
    arm.last = links[2];
    Arm two = {};
    two.tip = links[2].entity(2);
    two.baseLine = arm.base.entity(0);
    AddTipCoordinates(&two);
    arm.tip = two.tip;
    arm.tipX = two.tipX;
    arm.tipY = two.tipY;
    arm.tool = AddConstraint(Constraint::Type::ANGLE, {}, {}, arm.base.entity(0),
                             links[2].entity(0), 0);
    Get(arm.tool)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ arm.tool }, Command::JOINT_ANGLE);
    Get(arm.tool)->reference = true;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    hGroup hg = SS.GW.activeGroup;
    arm.sets = SS.NewDriveSet(hg, arm.joints) &&
               SS.NewDriveSet(hg, { arm.tipX, arm.tipY, arm.tool });
    SS.TeachPose(hg, 0);
    SetValue(arm.joints[0], Get(arm.joints[0])->valA + 20);
    SetValue(arm.joints[1], Get(arm.joints[1])->valA - 15);
    SS.TeachPose(hg, 1);
    return arm;
}

// Dragged as by the mouse, as DragPointTo; and whether the drag shaped the
// pose, solved, at every step.
static bool DragShapingPointTo(hEntity he, Vector target) {
    bool solved = true;
    SS.GW.pending.point = he;
    Vector from = PointAt(he);
    for(int i = 1; i <= 40; i++) {
        double t = min(1.0, i / 20.0);
        SK.GetEntity(he)->PointForceTo(from.Plus(target.Minus(from).ScaledBy(t)));
        SS.MarkGroupDirty(SS.GW.activeGroup);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        solved = solved && Solved() && G()->poseEditDrag;
    }
    SS.GW.pending.point = {};
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return solved && Solved();
}

// Locked, more than a drag could change: the tip's x and y, and its reach from
// the shoulder, which they set already. Redundant, but all as it was, so the
// drag shapes the pose by what's left free, the elbow, the tip staying put;
// and with the way the tool points and a joint locked too, nothing's left, so
// nothing moves. It was refused, as redundant, at the drag's first step.
TEST_CASE(locked_more_than_a_drag_can_change) {
    CHECK_LOAD("workplane.slvs");
    ThreeLinks arm = TaughtThreeLinks();
    CHECK_TRUE(arm.sets);
    hGroup hg = SS.GW.activeGroup;
    hConstraint reach = AddConstraint(Constraint::Type::PT_PT_DISTANCE, arm.shoulder, arm.tip,
                                      {}, {}, 0);
    Get(reach)->reference = true;
    Get(reach)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 0);
    CHECK_TRUE(Solved() && G()->PoseEditing() == 0);

    CHECK_TRUE(SS.LockAgainstShaping({ arm.tipX, arm.tipY, reach }, true));
    Vector tip = PointAt(arm.tip), from = PointAt(arm.elbow);
    Vector target = from.Plus(Vector::From(-1, 1, 0));
    CHECK_TRUE(DragShapingPointTo(arm.elbow, target));
    CHECK_TRUE(CloseTo(PointAt(arm.tip), tip));
    CHECK_TRUE(PointAt(arm.elbow).Minus(from).Magnitude() > 0.5);
    CHECK_TRUE(PointAt(arm.elbow).Minus(target).Magnitude() < 0.2);

    // All of it locked, and a joint.
    std::vector<double> was;
    for(hConstraint hc : arm.joints) was.push_back(Get(hc)->poseValue[0]);
    CHECK_TRUE(SS.LockAgainstShaping({ arm.tool, arm.joints[0] }, true));
    from = PointAt(arm.elbow);
    tip = PointAt(arm.tip);
    CHECK_TRUE(DragShapingPointTo(arm.elbow, from.Plus(Vector::From(1, -1, 0))));
    CHECK_TRUE(CloseTo(PointAt(arm.elbow), from) && CloseTo(PointAt(arm.tip), tip));
    for(size_t i = 0; i < arm.joints.size(); i++) {
        CHECK_TRUE(Close(Get(arm.joints[i])->poseValue[0], was[i]));
    }
}

// A plain angle, which can't be posed, can be locked, as it needs no value at
// each pose: the way the last link points, held as the tip is dragged about.
// It couldn't be, and the menu said it couldn't take part in the moves.
TEST_CASE(locked_plain_angle_kept_by_drag) {
    CHECK_LOAD("workplane.slvs");
    ThreeLinks arm = TaughtThreeLinks();
    CHECK_TRUE(arm.sets);
    hGroup hg = SS.GW.activeGroup;
    hConstraint pointing = AddConstraint(Constraint::Type::ANGLE, {}, {}, arm.base.entity(0),
                                         arm.last.entity(0), 0);
    Get(pointing)->reference = true;
    Get(pointing)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_FALSE(Get(pointing)->CanBePosed());
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 0);
    double angle = Get(pointing)->valA;

    SS.GW.ClearSelection();
    SS.GW.MakeSelected(pointing);
    MotionWindow::MenuMotion(Command::MOTION_LOCK);
    CHECK_TRUE(Get(pointing)->poseLocked);
    CHECK_TRUE(Locked(pointing));
    Vector target = PointAt(arm.tip).Plus(Vector::From(-1.5, -1, 0));
    CHECK_TRUE(DragShapingPointTo(arm.tip, target));
    CHECK_TRUE(CloseTo(PointAt(arm.tip), target));
    CHECK_EQ_EPS(Get(pointing)->valA, angle);

    // Unlocked, the drag turns it.
    CHECK_TRUE(SS.LockAgainstShaping({ pointing }, false));
    CHECK_TRUE(DragShapingPointTo(arm.tip, target.Plus(Vector::From(-1, 0.5, 0))));
    CHECK_FALSE(Close(Get(pointing)->valA, angle));
}

// Locked by the menu, from what's selected; undone; and saved.
TEST_CASE(locked_by_menu_undone_and_saved) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);

    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.shoulderAngle);
    SS.GW.MakeSelected(arm.lowerLength);
    MotionWindow::MenuMotion(Command::MOTION_LOCK);
    CHECK_TRUE(Get(arm.shoulderAngle)->poseLocked);
    CHECK_TRUE(Get(arm.lowerLength)->poseLocked);
    CHECK_FALSE(Get(arm.elbowAngle)->poseLocked);

    SS.UndoUndo();
    CHECK_FALSE(Get(arm.shoulderAngle)->poseLocked);
    CHECK_FALSE(Get(arm.lowerLength)->poseLocked);
    SS.UndoRedo();
    CHECK_TRUE(Get(arm.shoulderAngle)->poseLocked);

    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.lowerLength);
    MotionWindow::MenuMotion(Command::MOTION_UNLOCK);
    CHECK_FALSE(Get(arm.lowerLength)->poseLocked);

    Platform::Path path = helper->GetAssetPath(__FILE__, "locked.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    std::string data;
    CHECK_TRUE(ReadFile(path, &data));
    // Written only for what's locked.
    size_t at = data.find("Constraint.poseLocked=1");
    CHECK_TRUE(at != std::string::npos);
    CHECK_TRUE(data.find("Constraint.poseLocked", at + 1) == std::string::npos);
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_TRUE(Get(arm.shoulderAngle)->poseLocked);
    CHECK_FALSE(Get(arm.lowerLength)->poseLocked);
}
