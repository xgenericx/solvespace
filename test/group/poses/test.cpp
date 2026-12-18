#include <array>
#include <chrono>
#include <thread>
#include "solvespace.h"
#include "actions.h"
#include <Eigen/QR>

#include "harness.h"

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

// A group's paths of a set, drawn as a ghost, if they are.
static const SolveSpaceUI::GroupPath *Ghost(hGroup hg, int set) {
    for(const SolveSpaceUI::GroupPath &ghost : SS.groupPaths.ghosts) {
        if(ghost.group == hg && ghost.set == set) return &ghost;
    }
    return NULL;
}

static bool Solved() {
    return G()->IsSolvedOkay();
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

// Where the tip of the arm is, in x and y, as the signed distances from it to
// the base line and to a fixed line through the shoulder across it. These are
// reference dimensions, which only measure, until chosen to drive a move.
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

// Choose what a dimension does in the move that its group's drivers are
// chosen for, as by its buttons: drives, held, or free.
static const int DRIVES = Constraint::POSE_DRIVES, HELD = Constraint::POSE_HELD,
                 FREE = Constraint::POSE_FREE;
static void SetState(hConstraint hc, int state) {
    TextWindow::ScreenPoseState((state == DRIVES) ? 'd' : (state == HELD) ? 'h' : 'f', hc.v);
}

// Make that move by the tip's position: the joints free, the tip driving.
static void DriveByTip(const Arm &arm) {
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) SetState(hc, FREE);
    for(hConstraint hc : { arm.tipX, arm.tipY }) SetState(hc, DRIVES);
}

// Where the tip of the arm is for these joint angles and lengths.
static Vector Reach(double shoulderDegrees, double elbowDegrees, double upper, double lower) {
    double a1 = shoulderDegrees * PI / 180, a2 = (shoulderDegrees + elbowDegrees) * PI / 180;
    return Vector::From(upper * cos(a1) + lower * cos(a2), upper * sin(a1) + lower * sin(a2), 0);
}

static bool Near(Vector a, Vector b) {
    return a.Minus(b).Magnitude() < 1e-5;
}

// The arm taught pose A at 30, 45, 10, 8 and pose B at 100, -60, 10, 12.
static Arm TaughtArm() {
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    SS.TeachPose(SS.GW.activeGroup, 0);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, -60);
    SetValue(arm.lowerLength, 12);
    SS.TeachPose(SS.GW.activeGroup, 1);
    return arm;
}

// In pose mode every dimension moves in proportion between the poses, as S
// goes from 0 at A to 1 at B, and beyond.
TEST_CASE(move_between_poses) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->poseS == 1);
    CHECK_TRUE(SS.PoseDimensionsThatDiffer(SS.GW.activeGroup) == 3);

    // Taught at B, so turning pose mode on moves nothing.
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(G()->PoseModeActive());
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(100, -60, 10, 12)));

    for(double s : { 0.5, 0.0, 0.25, 1.0, 1.5, -0.5 }) {
        CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, s));
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(G()->poseS, s);
        double shoulder = 30 + s * 70, elbow = 45 - s * 105, lower = 8 + s * 4;
        CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, shoulder);
        CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, elbow);
        CHECK_EQ_EPS(Get(arm.lowerLength)->valA, lower);
        CHECK_EQ_EPS(Get(arm.upperLength)->valA, 10);
        CHECK_TRUE(Near(PointAt(arm.tip), Reach(shoulder, elbow, 10, lower)));
    }
}

// Pose mode doesn't change the degrees of freedom: S is fixed where it's put.
TEST_CASE(pose_mode_keeps_dof) {
    CHECK_LOAD("workplane.slvs");
    TaughtArm();
    int dof = G()->solved.dof;
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.5));
    CHECK_TRUE(G()->solved.dof == dof);
}

// A joint angle keeps counting turns through a move: from 0 to 720 it turns
// twice, and half way it has turned once, all the way round.
TEST_CASE(joint_turns_through_move) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(0, 20, 10, 8);
    SS.TeachPose(SS.GW.activeGroup, 0);
    SetValue(arm.shoulderAngle, 720);
    SS.TeachPose(SS.GW.activeGroup, 1);
    SS.SetPoseMode(SS.GW.activeGroup, true);

    for(double s : { 0.5, 0.25, 0.0, 0.625 }) {
        CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, s));
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 720 * s);
        CHECK_TRUE(Near(PointAt(arm.tip), Reach(720 * s, 20, 10, 8)));
    }
}

// Turning pose mode on goes to S from wherever the dimensions were, turning
// joints the right way there, however far that is.
TEST_CASE(pose_mode_on_from_elsewhere) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(0, 20, 10, 8);
    SS.TeachPose(SS.GW.activeGroup, 0);
    SetValue(arm.shoulderAngle, 720);
    SS.TeachPose(SS.GW.activeGroup, 1);
    SetValue(arm.shoulderAngle, 90);
    CHECK_TRUE(G()->poseS == 1);

    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 720);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(0, 20, 10, 8)));
}

// Plain angles, reference dimensions, and dimensions that follow a joint angle
// don't move between the poses by themselves; a follower follows its leader.
TEST_CASE(what_moves) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    // A second arm, whose elbow follows the first's shoulder.
    hRequest l1 = AddLine(Vector::From(30, 0, 0), Vector::From(40, 0, 0));
    hRequest l2 = AddLine(Vector::From(40, 0, 0), Vector::From(40, 10, 0));
    Constraint::ConstrainCoincident(l1.entity(2), l2.entity(1));
    hConstraint follower = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                         l1.entity(0), l2.entity(0), 0);
    Get(follower)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ follower }, Command::JOINT_ANGLE);
    RunCommand({ arm.shoulderAngle, follower }, Command::RATIO);
    CHECK_EQ_EPS(Get(follower)->jointRatio, 3);
    // And a plain angle, and a reference dimension.
    hConstraint plain = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                      l1.entity(0), arm.shoulder.request().entity(0), 0);
    Get(plain)->ModifyToSatisfy();
    hConstraint measured = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                         arm.shoulder, arm.tip, {}, {}, 0);
    Get(measured)->reference = true;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    SS.TeachPose(SS.GW.activeGroup, 0);
    SetValue(arm.shoulderAngle, 60);
    SS.TeachPose(SS.GW.activeGroup, 1);
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.5));
    CHECK_TRUE(Solved());

    CHECK_FALSE(Get(plain)->IsPosed());
    CHECK_TRUE(Get(measured)->ActsAsReference());
    CHECK_FALSE(Get(measured)->IsPoseDriver());
    CHECK_FALSE(Get(follower)->IsPosed());
    CHECK_TRUE(Get(arm.shoulderAngle)->IsPosed());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 45);
    CHECK_EQ_EPS(Get(follower)->valA, 135);
    // The reference dimension measures the arm as it is.
    CHECK_EQ_EPS(Get(measured)->valA, Reach(45, 45, 10, 8).Magnitude());
}

// A dimension that can't be negative isn't asked to be.
TEST_CASE(refuses_negative_length) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    SS.TeachPose(SS.GW.activeGroup, 0);
    SetValue(arm.lowerLength, 2);
    SS.TeachPose(SS.GW.activeGroup, 1);
    SS.SetPoseMode(SS.GW.activeGroup, true);

    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 1.2));
    CHECK_FALSE(SS.MovePoseTo(SS.GW.activeGroup, 1.4));
    CHECK_EQ_EPS(G()->poseS, 1.2);
    CHECK_TRUE(Solved());
}

// Dragging in pose mode moves along the move: S is solved for, and every
// dimension stays at its value for that S.
TEST_CASE(drag_moves_along) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0));
    int dofBefore = G()->solved.dof;

    // Drag the tip towards where it is at S = 0.4, as by the mouse.
    Vector target = Reach(30 + 0.4 * 70, 45 - 0.4 * 105, 10, 8 + 0.4 * 4);
    SS.GW.pending.point = arm.tip;
    for(int i = 1; i <= 10; i++) {
        Vector at = PointAt(arm.tip);
        SK.GetEntity(arm.tip)->PointForceTo(at.Plus(target.Minus(at).ScaledBy(0.5)));
        SS.MarkGroupDirty(SS.GW.activeGroup);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        CHECK_TRUE(Solved());
    }
    SS.GW.pending.point = {};
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    double s = G()->poseS;
    CHECK_TRUE(fabs(s - 0.4) < 0.05);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 30 + s * 70);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, 45 - s * 105);
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, 8 + s * 4);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(30 + s * 70, 45 - s * 105, 10, 8 + s * 4)));
    // And once the drag is over, S is fixed where it was left, so there are
    // no more degrees of freedom than before.
    CHECK_TRUE(G()->solved.dof == dofBefore);
}

// A drag goes on from one move to the next, but stops at the first and last
// pose, however much further the point is dragged.
TEST_CASE(drag_across_moves_to_the_ends) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(0, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 120);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0));

    // The tip goes round the shoulder as the shoulder turns.
    double r = Reach(0, 45, 10, 8).Magnitude(),
           offset = atan2(Reach(0, 45, 10, 8).y, Reach(0, 45, 10, 8).x) * 180 / PI;
    auto dragTo = [&](double shoulderDegrees) {
        double a = (shoulderDegrees + offset) * PI / 180;
        SK.GetEntity(arm.tip)->PointForceTo(Vector::From(r * cos(a), r * sin(a), 0));
        SS.MarkGroupDirty(hg);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    };
    SS.GW.pending.point = arm.tip;
    bool crossed = false;
    for(double d = 5; d <= 160; d += 5) {
        dragTo(d);
        CHECK_TRUE(Solved());
        CHECK_TRUE(G()->poseS >= 0 && G()->poseS <= 2);
        if(G()->poseS > 1.05) crossed = true;
    }
    CHECK_TRUE(crossed);
    CHECK_EQ_EPS(G()->poseS, 2);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(120, 45, 10, 8)));

    for(double d = 115; d >= -40; d -= 5) {
        dragTo(d);
        CHECK_TRUE(Solved());
        CHECK_TRUE(G()->poseS >= 0 && G()->poseS <= 2);
    }
    CHECK_EQ_EPS(G()->poseS, 0);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(0, 45, 10, 8)));
    SS.GW.pending.point = {};
}

// Editing a dimension that is moving between the poses turns pose mode off,
// leaving the others where they are, so that the new pose can be taught.
TEST_CASE(edit_turns_pose_mode_off) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.5));

    SetValue(arm.lowerLength, 9);
    CHECK_FALSE(G()->PoseModeActive());
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, 9);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 65);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(65, -7.5, 10, 9)));
}

// Teaching a pose where the group is, in pose mode, moves nothing: the group
// is then at that pose.
TEST_CASE(teach_in_pose_mode) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.5));
    Vector tip = PointAt(arm.tip);

    SS.TeachPose(SS.GW.activeGroup, 0);
    CHECK_TRUE(G()->poseS == 0);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(arm.tip), tip));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], 65);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 1));
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(100, -60, 10, 12)));
}

// Stepping goes to the next of the steps between the poses.
TEST_CASE(step) {
    CHECK_LOAD("workplane.slvs");
    TaughtArm();
    SS.SetPoseMode(SS.GW.activeGroup, true);
    G()->poseSteps = 4;
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.3));
    SS.StepPose(SS.GW.activeGroup, 1);
    CHECK_EQ_EPS(G()->poseS, 0.5);
    SS.StepPose(SS.GW.activeGroup, -1);
    CHECK_EQ_EPS(G()->poseS, 0.25);
    SS.StepPose(SS.GW.activeGroup, -1);
    CHECK_EQ_EPS(G()->poseS, 0);
}

// Measuring a joint angle that moves between the poses another way, with U,
// measures its poses that way too, so nothing moves, then or later.
TEST_CASE(other_way_round_in_pose_mode) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.5));
    Vector tip = PointAt(arm.tip);

    RunCommand({ arm.elbowAngle }, Command::OTHER_ANGLE);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(arm.tip), tip));
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 1));
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(100, -60, 10, 12)));
}

// What drives the move is drawn bolder, in the colour of the paths, with no
// word for it in its label.
TEST_CASE(driving_label_has_no_word) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.5));
    CHECK_TRUE(Get(arm.shoulderAngle)->DrivesChosenMove());
    CHECK_TRUE(Get(arm.shoulderAngle)->Label().find("DRIVES") == std::string::npos);
}

// The path preview solves the group at each step between the poses, finds the
// selected points there, and leaves everything as it was.
TEST_CASE(path_preview) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.5));
    Vector tip = PointAt(arm.tip);

    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(SS.GW.activeGroup);
    CHECK_TRUE(SS.posePreview.group == SS.GW.activeGroup);
    CHECK_TRUE(SS.posePreview.paths.size() == 1);
    int steps = G()->PoseSteps();
    CHECK_TRUE((int)SS.posePreview.paths[0].size() == steps + 1);
    for(int k = 0; k <= steps; k++) {
        double s = (double)k / steps;
        CHECK_TRUE(SS.posePreview.flags[k] == SolveSpaceUI::POSE_SAMPLE_OK);
        CHECK_TRUE(Near(SS.posePreview.paths[0][k],
                        Reach(30 + s * 70, 45 - s * 105, 10, 8 + s * 4)));
    }
    // Everything is as it was.
    CHECK_EQ_EPS(G()->poseS, 0.5);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(arm.tip), tip));

    // Beyond the poses, the path goes on to S, and those steps are marked.
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 1.25));
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE((int)SS.posePreview.paths[0].size() == steps + 1 + steps / 4);
    CHECK_TRUE(SS.posePreview.flags.back() == SolveSpaceUI::POSE_SAMPLE_EXTRAPOLATED);
    CHECK_TRUE(SS.posePreview.flags[steps] == SolveSpaceUI::POSE_SAMPLE_OK);

    // And it's off again.
    SS.TogglePosePreview(SS.GW.activeGroup);
    CHECK_TRUE(SS.posePreview.group.v == 0);
}

// With nothing selected, the preview is of the whole group as it moves: the
// lines that move, at each step, but not those that don't.
TEST_CASE(path_preview_of_everything) {
    CHECK_LOAD("workplane.slvs");
    TaughtArm();
    SS.SetPoseMode(SS.GW.activeGroup, true);
    SS.GW.ClearSelection();
    SS.TogglePosePreview(SS.GW.activeGroup);
    CHECK_TRUE(SS.posePreview.group == SS.GW.activeGroup);
    CHECK_TRUE(SS.posePreview.paths.empty());
    int steps = G()->PoseSteps();
    CHECK_TRUE((int)SS.posePreview.frames.size() == steps + 1);
    // The two links move, each a single line; the base line doesn't.
    for(const auto &frame : SS.posePreview.frames) CHECK_TRUE(frame.size() == 2);
    SS.TogglePosePreview(SS.GW.activeGroup);
    CHECK_TRUE(SS.posePreview.frames.empty());
}

// A line that moves, from the elbow to the tip, is in the preview at each
// step; made construction, it isn't, as it's only there to construct the rest.
// It was, though the sweeps and the other motion sets left it out.
TEST_CASE(path_preview_without_construction) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    hRequest across = AddLine(PointAt(arm.elbow), PointAt(arm.tip));
    Constraint::ConstrainCoincident(across.entity(1), arm.elbow);
    Constraint::ConstrainCoincident(across.entity(2), arm.tip);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.SetPoseMode(hg, true);
    SS.GW.ClearSelection();
    SS.TogglePosePreview(hg);
    int steps = G()->PoseSteps();
    CHECK_TRUE((int)SS.posePreview.frames.size() == steps + 1);
    for(const auto &frame : SS.posePreview.frames) CHECK_TRUE(frame.size() == 3);
    CHECK_TRUE(std::find(SS.posePreview.curves.begin(), SS.posePreview.curves.end(),
                         across.entity(0)) != SS.posePreview.curves.end());

    SK.GetRequest(across)->construction = true;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.TogglePosePreview(hg);
    SS.TogglePosePreview(hg);
    CHECK_TRUE((int)SS.posePreview.frames.size() == steps + 1);
    for(const auto &frame : SS.posePreview.frames) CHECK_TRUE(frame.size() == 2);
    CHECK_TRUE(std::find(SS.posePreview.curves.begin(), SS.posePreview.curves.end(),
                         across.entity(0)) == SS.posePreview.curves.end());

    // And so a circle round the tip, which moves with it: made construction
    // as the menu does, with the preview shown, and shown again as it is
    // after the sketch is drawn, it's gone from it.
    hRequest ring = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(ring.entity(1))->PointForceTo(PointAt(arm.tip));
    SK.GetEntity(ring.entity(64))->DistanceForceTo(1);
    AddConstraint(Constraint::Type::DIAMETER, {}, {}, ring.entity(0), {}, 2);
    Constraint::ConstrainCoincident(ring.entity(1), arm.tip);
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    auto drawn = [&]() {
        for(int i = 0; i < 1000 && SS.poseWalk.dirty; i++) SS.UpdatePoseWalkAfterDrawing();
        return !SS.poseWalk.dirty;
    };
    CHECK_TRUE(drawn());
    CHECK_TRUE((int)SS.posePreview.frames.size() == steps + 1);
    for(const auto &frame : SS.posePreview.frames) CHECK_TRUE(frame.size() > 2);
    CHECK_TRUE(std::find(SS.posePreview.curves.begin(), SS.posePreview.curves.end(),
                         ring.entity(0)) != SS.posePreview.curves.end());
    StubUndoMenus();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(ring.entity(0));
    SS.GW.MenuRequest(Command::CONSTRUCTION);
    CHECK_TRUE(SK.GetRequest(ring)->construction);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    CHECK_TRUE(drawn());
    CHECK_TRUE((int)SS.posePreview.frames.size() == steps + 1);
    for(const auto &frame : SS.posePreview.frames) CHECK_TRUE(frame.size() == 2);
    CHECK_TRUE(std::find(SS.posePreview.curves.begin(), SS.posePreview.curves.end(),
                         ring.entity(0)) == SS.posePreview.curves.end());
}

// The previewed path, ticked at each step, and in pose mode a note of S.
TEST_CASE(render) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.5));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.GW.MakeSelected(arm.elbow);
    SS.TogglePosePreview(SS.GW.activeGroup);
    CHECK_RENDER("render.png");
}

// Poses are saved; a file without them doesn't mention them; and a version
// that doesn't know about them opens the sketch as it was when it was saved.
TEST_CASE(save_and_older_versions) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    Platform::Path path = helper->GetAssetPath(__FILE__, "poses.slvs", "out");
    std::string data;
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(ReadFile(path, &data));
    CHECK_TRUE(data.find("pose") == std::string::npos);

    SS.TeachPose(SS.GW.activeGroup, 0);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, -60);
    SetValue(arm.lowerLength, 12);
    SS.TeachPose(SS.GW.activeGroup, 1);
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.5));
    Vector tip = PointAt(arm.tip);

    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    CHECK_TRUE(G()->PoseModeActive());
    CHECK_EQ_EPS(G()->poseS, 0.5);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(arm.tip), tip));
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 1));
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(100, -60, 10, 12)));
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.5));

    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(ReadFile(path, &data));
    std::string old;
    size_t start = 0;
    while(start < data.size()) {
        size_t end = data.find('\n', start);
        if(end == std::string::npos) end = data.size() - 1;
        std::string line = data.substr(start, end + 1 - start);
        if(line.find(".pose") == std::string::npos) old += line;
        start = end + 1;
    }
    CHECK_TRUE(WriteFile(path, old));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_FALSE(G()->PoseModeActive());
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(arm.tip), tip));
}

// A list of poses: S goes from 0 at A to 1 at B and 2 at C, each move in
// proportion from one pose to the next, and beyond the last.
TEST_CASE(three_poses) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    SS.TeachPose(SS.GW.activeGroup, 0);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, -60);
    SetValue(arm.lowerLength, 12);
    SS.TeachPose(SS.GW.activeGroup, 1);
    SetValue(arm.shoulderAngle, 0);
    SetValue(arm.elbowAngle, 90);
    SetValue(arm.lowerLength, 10);
    SS.TeachPose(SS.GW.activeGroup, 2);
    CHECK_TRUE(G()->PoseCount() == 3);
    CHECK_EQ_EPS(G()->poseS, 2);
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(G()->solved.dof == 0);

    for(double s : { 0.5, 1.5, 2.0, 1.0, 0.0, 2.5, 0.25 }) {
        CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, s));
        CHECK_TRUE(Solved());
        double shoulder, elbow, lower;
        if(s <= 1) {
            shoulder = 30 + s * 70;
            elbow = 45 - s * 105;
            lower = 8 + s * 4;
        } else {
            shoulder = 100 - (s - 1) * 100;
            elbow = -60 + (s - 1) * 150;
            lower = 12 - (s - 1) * 2;
        }
        CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, shoulder);
        CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, elbow);
        CHECK_EQ_EPS(Get(arm.lowerLength)->valA, lower);
        CHECK_TRUE(Near(PointAt(arm.tip), Reach(shoulder, elbow, 10, lower)));
    }

    // In a single step, across a pose from one move into the next: solved
    // for the move that S goes to, not the one it came from.
    G()->poseSteps = 1;
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.95));
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 1.05));
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 100 - 0.05 * 100);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, -60 + 0.05 * 150);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(95, -52.5, 10, 11.9)));
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0.95));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 30 + 0.95 * 70);
}

// A joint angle keeps counting turns through a list of moves, out and back.
TEST_CASE(turns_through_several_moves) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(0, 20, 10, 8);
    SS.TeachPose(SS.GW.activeGroup, 0);
    SetValue(arm.shoulderAngle, 720);
    SS.TeachPose(SS.GW.activeGroup, 1);
    SetValue(arm.shoulderAngle, 0);
    SS.TeachPose(SS.GW.activeGroup, 2);
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0));
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 1));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 720);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0));
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 2));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 0);
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 1.25));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 540);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(540, 20, 10, 8)));
}

// Each move can be made by different dimensions. The move to B is by the
// joints, the default, and the tip curves; the move to C is by the tip's
// position, and the tip goes in a straight line while the joints measure.
TEST_CASE(move_by_tool_position) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, 40);
    SS.TeachPose(hg, 2);
    // A new pose is moved to by what drives, not by what only measures.
    CHECK_FALSE(Get(arm.shoulderAngle)->poseFree & (1 << 2));
    CHECK_TRUE(Get(arm.tipX)->poseFree & (1 << 2));
    CHECK_TRUE(SS.PoseDimensionsThatDiffer(hg) == 4);
    CHECK_TRUE(SS.PoseDrivers(hg, 1) == 2);

    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 1.05));
    DriveByTip(arm);
    CHECK_FALSE(Get(arm.shoulderAngle)->IsPoseDriver());
    CHECK_TRUE(Get(arm.shoulderAngle)->ActsAsReference());
    CHECK_TRUE(Get(arm.tipX)->IsPoseDriver());
    // The lengths of the links, the same in every pose, are held.
    CHECK_FALSE(Get(arm.upperLength)->IsPoseDriver());
    CHECK_FALSE(Get(arm.upperLength)->ActsAsReference());
    CHECK_TRUE(SS.PoseDrivers(hg, 2) == 2);

    Vector tipB = Reach(60, 60, 10, 8), tipC = Reach(100, 40, 10, 8);
    for(double s : { 1.25, 1.5, 1.75, 2.0, 1.0, 1.6 }) {
        CHECK_TRUE(SS.MovePoseTo(hg, s));
        CHECK_TRUE(Solved());
        CHECK_TRUE(G()->solved.dof == 0);
        CHECK_TRUE(Near(PointAt(arm.tip), tipB.Plus(tipC.Minus(tipB).ScaledBy(s - 1))));
    }
    // The move to B is still by the joints.
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(Get(arm.shoulderAngle)->IsPoseDriver());
    CHECK_FALSE(Get(arm.tipX)->IsPoseDriver());
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(45, 52.5, 10, 8)));

    // Walking along the moves: each is fully determined, and the arm leaves
    // B just as it arrives there.
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.group == hg);
    CHECK_TRUE(SS.poseWalk.segmentDof.size() == 2);
    CHECK_TRUE(SS.poseWalk.segmentDof[0] == 0);
    CHECK_TRUE(SS.poseWalk.segmentDof[1] == 0);
    CHECK_TRUE(SS.poseWalk.segmentSolved[0] && SS.poseWalk.segmentSolved[1]);
    CHECK_FALSE(SS.poseWalk.mismatch[1]);
    CHECK_EQ_EPS(G()->poseS, 0.5);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(45, 52.5, 10, 8)));
}

// Moved to C by the tip's position, the arm arrives there with its elbow the
// other way from how C was taught, which is how the move from C starts: at C
// it would jump from one to the other, which the walk finds.
TEST_CASE(arrives_differently) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 90);
    SetValue(arm.elbowAngle, -60);
    SS.TeachPose(hg, 2);
    SetValue(arm.elbowAngle, -30);
    SS.TeachPose(hg, 3);

    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 1.05));
    DriveByTip(arm);
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.mismatch.size() == 4);
    CHECK_FALSE(SS.poseWalk.mismatch[1]);
    CHECK_TRUE(SS.poseWalk.mismatch[2]);
    CHECK_FALSE(SS.poseWalk.mismatch[3]);
}

// The path of the tip: a curve to B, moved by the joints, then a straight line
// to C, moved by the tip's position.
TEST_CASE(render_moves) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, 40);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 1.05));
    DriveByTip(arm);
    CHECK_TRUE(SS.MovePoseTo(hg, 1.5));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    CHECK_TRUE((int)SS.posePreview.paths[0].size() == 2 * G()->PoseSteps() + 1);
    CHECK_RENDER("render_moves.png");
}

// In pose mode, everything but the dimensions driving the move can be hidden.
TEST_CASE(hide_non_driving) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, -60);
    SetValue(arm.lowerLength, 12);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));

    std::vector<hConstraint> shown;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && c.IsVisible()) shown.push_back(c.h);
    }
    CHECK_TRUE(shown.size() > 6);

    TextWindow::ScreenPoseHideOthers(0, hg.v);
    CHECK_TRUE(G()->poseHideOthers);
    std::vector<hConstraint> drivers = { arm.shoulderAngle, arm.elbowAngle, arm.lowerLength };
    for(hConstraint hc : shown) {
        bool driver = std::find(drivers.begin(), drivers.end(), hc) != drivers.end();
        CHECK_TRUE(Get(hc)->IsVisible() == driver);
    }
    CHECK_FALSE(Get(arm.upperLength)->IsVisible());
    CHECK_FALSE(Get(arm.tipX)->IsVisible());

    // Only in pose mode.
    SS.SetPoseMode(hg, false);
    for(hConstraint hc : shown) CHECK_TRUE(Get(hc)->IsVisible());
    SS.SetPoseMode(hg, true);
    TextWindow::ScreenPoseHideOthers(0, hg.v);
    for(hConstraint hc : shown) CHECK_TRUE(Get(hc)->IsVisible());

    // And everything but what has an alias, in any mode; with only what
    // drives as well, what's both.
    CHECK_TRUE(SS.SetConstraintAlias(arm.shoulderAngle, "JT1"));
    CHECK_TRUE(SS.SetConstraintAlias(arm.upperLength, "UPPER"));
    TextWindow::ScreenHideUnaliased(0, hg.v);
    CHECK_TRUE(G()->hideUnaliased);
    auto named = [&](hConstraint hc) { return hc == arm.shoulderAngle || hc == arm.upperLength; };
    for(hConstraint hc : shown) CHECK_TRUE(Get(hc)->IsVisible() == named(hc));
    TextWindow::ScreenPoseHideOthers(0, hg.v);
    for(hConstraint hc : shown) CHECK_TRUE(Get(hc)->IsVisible() == (hc == arm.shoulderAngle));
    SS.SetPoseMode(hg, false);
    for(hConstraint hc : shown) CHECK_TRUE(Get(hc)->IsVisible() == named(hc));
    TextWindow::ScreenHideUnaliased(0, hg.v);
    for(hConstraint hc : shown) CHECK_TRUE(Get(hc)->IsVisible());
}

// Poses can be inserted and deleted, the others keeping their values and
// what drives the moves to them.
TEST_CASE(insert_and_delete) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 100);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 0);
    SS.TeachPose(hg, 2);

    SS.DeletePose(hg, 1);
    CHECK_TRUE(G()->PoseCount() == 2);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], 30);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 0);
    CHECK_TRUE(Get(arm.tipX)->poseFree & (1 << 1));
    CHECK_FALSE(Get(arm.shoulderAngle)->poseFree & (1 << 1));

    SetValue(arm.shoulderAngle, 50);
    SS.InsertPose(hg, 0);
    CHECK_TRUE(G()->PoseCount() == 3);
    CHECK_EQ_EPS(G()->poseS, 1);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], 30);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 50);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[2], 0);
    CHECK_TRUE(Get(arm.tipX)->poseFree & (1 << 1));
    CHECK_TRUE(Get(arm.tipX)->poseFree & (1 << 2));

    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 1.5));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 25);
    SS.DeletePose(hg, 0);
    SS.DeletePose(hg, 0);
    CHECK_TRUE(G()->PoseCount() == 1);
    CHECK_FALSE(G()->PoseModeActive());
}

// Files with just two poses, from before a move could be made by some
// dimensions and not others, had them made by every driving dimension.
TEST_CASE(two_pose_files) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);

    Platform::Path path = helper->GetAssetPath(__FILE__, "twopose.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    std::string data, old;
    CHECK_TRUE(ReadFile(path, &data));
    size_t start = 0;
    while(start < data.size()) {
        size_t end = data.find('\n', start);
        if(end == std::string::npos) end = data.size() - 1;
        std::string line = data.substr(start, end + 1 - start);
        if(line.find("poseFree") == std::string::npos) old += line;
        start = end + 1;
    }
    CHECK_TRUE(WriteFile(path, old));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);

    CHECK_TRUE(Get(arm.tipX)->poseFree & (1 << 1));
    CHECK_FALSE(Get(arm.shoulderAngle)->poseFree & (1 << 1));
    CHECK_TRUE(Get(arm.shoulderAngle)->poseFree & 1);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 45);
}

// Drag the tip of the arm to a point, a little at a time, as by the mouse,
// until it's there or can get no nearer; then let go.
static void DragTipTo(const Arm &arm, Vector target) {
    SS.GW.pending.point = arm.tip;
    Vector from = PointAt(arm.tip);
    for(int i = 1; i <= 40; i++) {
        double t = min(1.0, i / 20.0);
        SK.GetEntity(arm.tip)->PointForceTo(from.Plus(target.Minus(from).ScaledBy(t)));
        SS.MarkGroupDirty(SS.GW.activeGroup);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    SS.GW.pending.point = {};
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static bool Close(double a, double b) {
    return fabs(a - b) < 1e-3;
}

static bool CloseTo(Vector a, Vector b) {
    return a.Minus(b).Magnitude() < 1e-3;
}

// Pose mode can be turned on before there are two poses to move between,
// which the poses then say, rather than refusing. Until there are, a drag
// turns the joints, which would otherwise hold the arm where it is, and they
// then hold it where the drag left it.
TEST_CASE(pose_mode_before_two_poses) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    int dof = G()->solved.dof;
    Vector tip = PointAt(arm.tip), target = Reach(50, 30, 10, 8);

    // Out of pose mode, the joints hold the arm.
    DragTipTo(arm, target);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(arm.tip), tip));

    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->poseMode);
    CHECK_FALSE(G()->PoseModeActive());
    CHECK_TRUE(G()->PoseShaping());
    CHECK_TRUE(Solved());
    DragTipTo(arm, target);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == dof);
    CHECK_FALSE(G()->poseEditDrag);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), target));
    CHECK_TRUE(Close(Get(arm.shoulderAngle)->valA, 50));
    CHECK_TRUE(Close(Get(arm.elbowAngle)->valA, 30));
    CHECK_FALSE(Get(arm.shoulderAngle)->ActsAsReference());
    // The lengths aren't what a pose is shaped by, so held it together.
    CHECK_EQ_EPS(Get(arm.upperLength)->valA, 10);
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, 8);

    // With one pose, still nothing to move between.
    SS.TeachPose(hg, 0);
    CHECK_TRUE(G()->PoseCount() == 1);
    CHECK_FALSE(G()->PoseModeActive());
    SS.TogglePosePlay(hg);
    CHECK_FALSE(SS.posePlay.playing);
}

// In pose mode, a pose is taught as a snapshot, and then what's done goes
// into the next, not yet taught, so that poses can be taught by dragging:
// drag it into shape, teach, drag it into the next, teach that, and so on.
// Each drag shapes the next pose, never the one just taught; and teaching
// again before anything's changed makes no copy.
TEST_CASE(teach_by_dragging) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);

    Vector a = Reach(50, 30, 10, 8), b = Reach(120, 60, 10, 8);
    DragTipTo(arm, a);
    SS.TeachPose(hg, 0);
    CHECK_TRUE(G()->PoseCount() == 1);
    CHECK_TRUE(G()->PoseEditing() < 0);
    CHECK_TRUE(G()->PoseNext());
    CHECK_TRUE(Close(Get(arm.shoulderAngle)->poseValue[0], 50));
    CHECK_TRUE(Close(Get(arm.elbowAngle)->poseValue[0], 30));
    // Taught again at once, nothing's changed, so there's no copy.
    SS.TeachPose(hg, 1);
    CHECK_TRUE(G()->PoseCount() == 1);

    DragTipTo(arm, b);
    CHECK_TRUE(Solved());
    CHECK_TRUE(CloseTo(PointAt(arm.tip), b));
    // The drag shaped the next pose, not A.
    CHECK_TRUE(Close(Get(arm.shoulderAngle)->poseValue[0], 50));
    CHECK_FALSE(G()->PosesMove());
    SS.TeachPose(hg, 1);
    CHECK_TRUE(G()->PoseCount() == 2);
    CHECK_TRUE(G()->PoseNext());
    CHECK_TRUE(Close(Get(arm.shoulderAngle)->poseValue[1], 120));
    CHECK_TRUE(Close(Get(arm.elbowAngle)->poseValue[1], 60));
    CHECK_TRUE(Close(Get(arm.shoulderAngle)->poseValue[0], 50));
    // While shaping the next, S doesn't move, and the dimensions are the
    // group's own.
    CHECK_EQ_EPS(G()->poseS, 1);
    CHECK_FALSE(Get(arm.shoulderAngle)->IsPosed());

    // Done, with nothing changed since B, teaches nothing more.
    SS.StopPoseEdit(hg);
    CHECK_TRUE(G()->PoseCount() == 2);
    CHECK_TRUE(G()->PosesMove());
    CHECK_TRUE(Solved());
    CHECK_TRUE(CloseTo(PointAt(arm.tip), b));
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(CloseTo(PointAt(arm.tip), a));
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(Close(Get(arm.shoulderAngle)->valA, 85));
    CHECK_TRUE(Close(Get(arm.elbowAngle)->valA, 45));
}

// Editing a pose goes to it along the moves, and holds the group there: a drag
// then changes that pose, turning the joints, and whatever else changes
// between the poses, instead of moving S. The structure holds.
TEST_CASE(edit_pose_by_dragging) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    CHECK_EQ_EPS(G()->poseS, 1);

    SS.EditPose(hg, 0);
    CHECK_TRUE(G()->PoseEditing() == 0);
    CHECK_EQ_EPS(G()->poseS, 0);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(30, 45, 10, 8)));

    Vector target = Reach(40, 60, 10, 8);
    DragTipTo(arm, target);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(G()->poseS, 0);
    CHECK_TRUE(G()->PoseEditing() == 0);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), target));
    // What the pose has recorded is where the group is.
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle, arm.lowerLength,
                           arm.upperLength }) {
        CHECK_EQ_EPS(Get(hc)->poseValue[0], Get(hc)->valA);
    }
    CHECK_EQ_EPS(Get(arm.upperLength)->poseValue[0], 10);
    CHECK_FALSE(Get(arm.upperLength)->DrivesChosenMove());

    // B is as it was, and A is where it was left.
    SS.StopPoseEdit(hg);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), target));
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(100, -60, 10, 12)));
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(CloseTo(PointAt(arm.tip), target));

    // Not editing, a drag moves along the move again.
    DragTipTo(arm, Reach(30 + 0.4 * 70, 45 - 0.4 * 105, 10, 8 + 0.4 * 4));
    CHECK_TRUE(G()->poseS > 0.05);
}

// Typing a value for a dimension with the group at a pose edits that pose,
// and the value is recorded in it; between poses, pose mode goes off.
TEST_CASE(edit_value_at_pose) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 1));

    SetValue(arm.lowerLength, 11);
    CHECK_TRUE(G()->poseMode);
    CHECK_TRUE(G()->PoseEditing() == 1);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.lowerLength)->poseValue[1], 11);
    CHECK_EQ_EPS(Get(arm.lowerLength)->poseValue[0], 8);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(100, -60, 10, 11)));
    // And a joint, turned the way that its value says.
    SetValue(arm.shoulderAngle, 460);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 460);

    SS.StopPoseEdit(hg);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, 9.5);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 245);
}

// Anything that moves S stops editing; so does turning pose mode off, or
// deleting the pose. Deleting one before it, the same pose is still edited.
TEST_CASE(what_stops_editing) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SetValue(arm.shoulderAngle, 0);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);

    SS.EditPose(hg, 1);
    CHECK_TRUE(G()->PoseEditing() == 1);
    SS.StepPose(hg, 1);
    CHECK_TRUE(G()->PoseEditing() < 0);
    CHECK_TRUE(G()->poseS > 1);

    SS.EditPose(hg, 1);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(G()->PoseEditing() < 0);

    SS.EditPose(hg, 1);
    SS.SetPoseMode(hg, false);
    CHECK_TRUE(G()->PoseEditing() < 0);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->PoseEditing() < 0);

    SS.EditPose(hg, 2);
    SS.DeletePose(hg, 0);
    CHECK_TRUE(G()->PoseEditing() == 1);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 0);
    SS.DeletePose(hg, 1);
    CHECK_TRUE(G()->PoseEditing() < 0);
}

// While a pose is edited, the moves are still walked, for the paths and what
// is found about them, as they now are; with the joints that only measure
// solved for, so that they're there for the moves that they drive.
TEST_CASE(walk_while_editing) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    // C is taught with the tip's position driving, and the joints measuring.
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, 40);
    Vector tipC = Reach(100, 40, 10, 8);
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle, arm.tipX, arm.tipY }) {
        TextWindow::ScreenToggleConstraintReference(0, hc.v);
    }
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(arm.tip), tipC));
    SS.TeachPose(hg, 2);
    CHECK_TRUE(Get(arm.shoulderAngle)->poseFree & (1 << 2));
    CHECK_FALSE(Get(arm.tipX)->poseFree & (1 << 2));
    CHECK_TRUE(Solved());
    // The tip's position drives the move to C, but is free in the move to B,
    // having been a reference when B was taught.
    CHECK_TRUE(Get(arm.tipX)->PoseStateIn(1) == FREE);

    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 2);
    CHECK_TRUE(G()->PoseEditing() == 2);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Get(arm.shoulderAngle)->JointAngleHasParam());
    CHECK_TRUE(Near(PointAt(arm.tip), tipC));
    Vector target = tipC.Plus(Vector::From(1, -1, 0));
    DragTipTo(arm, target);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), target));
    CHECK_TRUE(Close(fabs(Get(arm.tipX)->poseValue[2]), fabs(target.x)));
    CHECK_TRUE(Close(fabs(Get(arm.tipY)->poseValue[2]), fabs(target.y)));

    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    CHECK_TRUE(SS.poseWalk.group == hg);
    CHECK_TRUE(SS.poseWalk.segmentSolved[0] && SS.poseWalk.segmentSolved[1]);
    CHECK_TRUE(SS.poseWalk.segmentDof[1] == 0);
    int last = (int)SS.posePreview.paths[0].size() - 1;
    CHECK_TRUE(CloseTo(SS.posePreview.paths[0][last], target));
    // And left as it was, still being edited.
    CHECK_TRUE(G()->PoseEditing() == 2);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), target));
    CHECK_TRUE(Solved());
}

// Turning pose mode on with S beyond the poses, where a length would be
// negative, goes to the nearest pose, rather than refusing.
TEST_CASE(pose_mode_on_beyond_the_poses) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.lowerLength, 2);
    SS.TeachPose(hg, 1);
    G()->poseS = 1.4;

    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->PoseModeActive());
    CHECK_EQ_EPS(G()->poseS, 1);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, 2);
}

// While a pose is edited, which dimensions drive the move to it can be chosen,
// as with S in that move; for the first pose, the move from it. That changes
// the moves, but not the pose.
TEST_CASE(choose_drivers_while_editing) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, 40);
    SS.TeachPose(hg, 2);
    SS.EditPose(hg, 2);
    CHECK_TRUE(G()->PoseEditing() == 2);
    CHECK_TRUE(Get(arm.shoulderAngle)->PoseDriversTo() == 2);
    CHECK_TRUE(Get(arm.shoulderAngle)->DrivesChosenMove());
    CHECK_FALSE(Get(arm.tipX)->DrivesChosenMove());
    CHECK_FALSE(Get(arm.upperLength)->DrivesChosenMove());

    DriveByTip(arm);
    CHECK_TRUE(G()->PoseEditing() == 2);
    CHECK_FALSE(Get(arm.shoulderAngle)->DrivesChosenMove());
    CHECK_TRUE(Get(arm.tipX)->DrivesChosenMove());
    CHECK_TRUE(Get(arm.shoulderAngle)->poseFree & (1 << 2));
    CHECK_FALSE(Get(arm.shoulderAngle)->poseFree & (1 << 1));
    CHECK_TRUE(Solved());
    Vector tipB = Reach(60, 60, 10, 8), tipC = Reach(100, 40, 10, 8);
    CHECK_TRUE(Near(PointAt(arm.tip), tipC));
    // And the walk finds the move to C as it now is.
    CHECK_TRUE(SS.poseWalk.group == hg);
    CHECK_TRUE(SS.poseWalk.segmentSolved[1] && SS.poseWalk.segmentDof[1] == 0);

    // The first pose chooses for the move from it.
    SS.EditPose(hg, 0);
    CHECK_TRUE(Get(arm.shoulderAngle)->PoseDriversTo() == 1);
    CHECK_TRUE(Get(arm.shoulderAngle)->DrivesChosenMove());
    CHECK_FALSE(Get(arm.tipX)->DrivesChosenMove());

    SS.StopPoseEdit(hg);
    CHECK_TRUE(SS.MovePoseTo(hg, 1.5));
    CHECK_TRUE(Near(PointAt(arm.tip), tipB.Plus(tipC.Minus(tipB).ScaledBy(0.5))));
    CHECK_TRUE(Get(arm.tipX)->DrivesChosenMove());
    CHECK_TRUE(Get(arm.tipX)->IsPoseDriver());
}

// At a pose, the drives checkboxes choose the drivers of the move to it,
// forward from the pose before, and leave the move from it as it was; at the
// first pose, of the move from it. Being edited or not, the same.
TEST_CASE(drivers_of_the_move_to_a_pose) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, 40);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);

    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(Get(arm.shoulderAngle)->PoseDriversTo() == 1);
    CHECK_TRUE(SS.MovePoseTo(hg, 2));
    CHECK_TRUE(Get(arm.shoulderAngle)->PoseDriversTo() == 2);
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_TRUE(Get(arm.shoulderAngle)->PoseDriversTo() == 1);
    SS.EditPose(hg, 1);
    CHECK_TRUE(Get(arm.shoulderAngle)->PoseDriversTo() == 1);
    SS.StopPoseEdit(hg);
    CHECK_TRUE(Get(arm.shoulderAngle)->PoseDriversTo() == 1);

    // At B, the move from A to B is made by the tip's position instead.
    DriveByTip(arm);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(Get(arm.shoulderAngle)->poseFree & (1 << 1));
    CHECK_FALSE(Get(arm.tipX)->poseFree & (1 << 1));
    CHECK_FALSE(Get(arm.shoulderAngle)->poseFree & (1 << 2));
    CHECK_TRUE(Get(arm.tipX)->poseFree & (1 << 2));
    // Which leaves the reference flags as they were: the tip's still a
    // reference, though it drives, and the joints aren't, though free.
    CHECK_FALSE(Get(arm.shoulderAngle)->reference);
    CHECK_TRUE(Get(arm.tipX)->reference);
    CHECK_TRUE(Get(arm.shoulderAngle)->PoseStateIn(1) == FREE);
    CHECK_TRUE(Get(arm.shoulderAngle)->PoseStateIn(2) == DRIVES);
    CHECK_TRUE(Get(arm.tipX)->PoseStateIn(2) == FREE);
    CHECK_FALSE(Get(arm.tipX)->ActsAsReference());
    CHECK_TRUE(Get(arm.shoulderAngle)->ActsAsReference());
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(60, 60, 10, 8)));

    Vector tipA = Reach(30, 45, 10, 8), tipB = Reach(60, 60, 10, 8);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(Near(PointAt(arm.tip), tipA.Plus(tipB.Minus(tipA).ScaledBy(0.5))));
    CHECK_TRUE(SS.MovePoseTo(hg, 1.5));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 80);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(80, 50, 10, 8)));

    // A length that drives no move is held; made free in one, it's free in
    // that one only.
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_TRUE(Get(arm.upperLength)->PoseStateInChosenMove() == HELD);
    CHECK_FALSE(Get(arm.upperLength)->ActsAsReference());
    SetState(arm.upperLength, FREE);
    CHECK_TRUE(Get(arm.upperLength)->ActsAsReference());
    CHECK_TRUE(Get(arm.upperLength)->PoseStateIn(2) == HELD);
    CHECK_FALSE(Get(arm.upperLength)->reference);
    SetState(arm.upperLength, HELD);
    CHECK_FALSE(Get(arm.upperLength)->ActsAsReference());
    CHECK_TRUE(Solved());
}

// A drag from a pose between two moves goes on into whichever way it's
// dragged: the move to the pose, or the move from it.
TEST_CASE(drag_from_a_pose) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(0, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 120);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);

    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    DragTipTo(arm, Reach(90, 45, 10, 8));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->poseS > 1.25);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 60 * G()->poseS);

    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    DragTipTo(arm, Reach(30, 45, 10, 8));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->poseS < 0.75);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 60 * G()->poseS);
}

// A joint angle that only measures is solved for as any of the angles that
// differ by whole turns, and where the geometry is nearly singular the solver
// can take it many turns away in one solve; its turns are counted again after
// every solve, from where it was, or at a pose, from where it was taught.
TEST_CASE(measured_joint_keeps_its_turns) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    // The move to B by the tip's position, the joints measuring.
    DriveByTip(arm);
    CHECK_TRUE(Get(arm.shoulderAngle)->ActsAsReference());
    auto param = [&](hConstraint hc) { return SK.GetParam(Get(hc)->valP); };

    // As if a solve had taken it ten turns away: at a pose, back to where it
    // was taught, without the geometry moving.
    Vector tip = PointAt(arm.tip);
    param(arm.shoulderAngle)->val += 3600;
    param(arm.elbowAngle)->val -= 720;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 60);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, 60);
    CHECK_TRUE(Near(PointAt(arm.tip), tip));

    // Between poses, where the moves have it from the first pose, as it was
    // taught, however it got there: as two turns more, which put back.
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    param(arm.shoulderAngle)->val += 720;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    double at = Get(arm.shoulderAngle)->valA;
    CHECK_TRUE(at > 30 && at < 60);
    // And on through the moves, counting from there, and at the poses from
    // where they were taught.
    for(double s : { 0.0, 0.5, 1.0 }) {
        CHECK_TRUE(SS.MovePoseTo(hg, s));
        CHECK_TRUE(Solved());
        double shoulder = Get(arm.shoulderAngle)->valA;
        if(s == 0.0) CHECK_EQ_EPS(shoulder, 30);
        if(s == 1.0) CHECK_EQ_EPS(shoulder, 60);
        if(s == 0.5) CHECK_TRUE(shoulder > 30 && shoulder < 60);
    }
}

// Typing a joint angle that differs from what it is by whole turns only
// changes its count of turns, which moves nothing; so it's done at once, and
// a linkage that can't turn all the way round isn't turned through them. As
// for a crank and rocker, by the angle of its rocker, which only rocks.
TEST_CASE(joint_turns_typed_at_once) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Vector o = Vector::From(0, 0, 0), d = Vector::From(10, 0, 0),
           a = Vector::From(0, 3, 0), b = Vector::From(7.599, 5.499, 0);
    hRequest ground = AddLine(o, d), crank = AddLine(o, a),
             coupler = AddLine(a, b), rocker = AddLine(d, b);
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, ground.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(ground.entity(1), crank.entity(1));
    Constraint::ConstrainCoincident(crank.entity(2), coupler.entity(1));
    Constraint::ConstrainCoincident(coupler.entity(2), rocker.entity(2));
    Constraint::ConstrainCoincident(ground.entity(2), rocker.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, crank.entity(1), crank.entity(2), {}, {}, 3);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, coupler.entity(1), coupler.entity(2),
                  {}, {}, 8);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, rocker.entity(1), rocker.entity(2), {}, {}, 6);
    hConstraint joint = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                      ground.entity(0), rocker.entity(0), 0);
    Get(joint)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ joint }, Command::JOINT_ANGLE);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);

    double v = Get(joint)->valA;
    Vector at = PointAt(rocker.entity(2)), crankAt = PointAt(crank.entity(2));
    for(double turns : { 1.0, -2.0, 0.0 }) {
        SetValue(joint, v + 360 * turns);
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(Get(joint)->valA, v + 360 * turns);
        CHECK_TRUE(Near(PointAt(rocker.entity(2)), at));
        CHECK_TRUE(Near(PointAt(crank.entity(2)), crankAt));
    }
}

// What drives the move to a pose just taught can be chosen, editing it: the
// joint angles drive it to begin with, and the lengths of the links, which
// haven't changed, are held; what drives is what's highlighted.
TEST_CASE(choose_drivers_of_a_new_pose) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.TeachPose(hg, 0);
    Vector tipA = PointAt(arm.tip);
    SetValue(arm.shoulderAngle, 60);
    SS.TeachPose(hg, 1);
    SS.EditPose(hg, 1);
    CHECK_TRUE(G()->PoseEditing() == 1);
    CHECK_TRUE(Get(arm.shoulderAngle)->CanChoosePoseDriver());
    CHECK_TRUE(Get(arm.shoulderAngle)->DrivesChosenMove());
    CHECK_TRUE(Get(arm.tipX)->CanChoosePoseDriver());
    CHECK_FALSE(Get(arm.tipX)->DrivesChosenMove());
    CHECK_FALSE(Get(arm.upperLength)->DrivesChosenMove());
    CHECK_FALSE(Get(arm.upperLength)->ActsAsReference());

    // The move to B by the tip's position instead.
    DriveByTip(arm);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    for(hConstraint hc : { arm.tipX, arm.tipY }) {
        CHECK_TRUE(Get(hc)->DrivesChosenMove());
    }
    CHECK_FALSE(Get(arm.shoulderAngle)->DrivesChosenMove());
    TextWindow::ScreenPoseHideOthers(0, hg.v);
    std::vector<hConstraint> shown;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && c.HasLabel() && c.IsVisible()) shown.push_back(c.h);
    }
    CHECK_TRUE(shown.size() == 2);

    // Dragged into shape, B is reached along a straight line.
    Vector tipB = Reach(70, 20, 10, 8);
    DragTipTo(arm, tipB);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), tipB));
    SS.StopPoseEdit(hg);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(CloseTo(PointAt(arm.tip), tipA.Plus(tipB.Minus(tipA).ScaledBy(0.5))));

    // A held length made free is free; made to drive, it drives. And Shift+R
    // on one in the moves goes between held and free.
    CHECK_TRUE(Get(arm.lowerLength)->PoseStateInChosenMove() == HELD);
    SetState(arm.lowerLength, FREE);
    CHECK_TRUE(Get(arm.lowerLength)->ActsAsReference());
    CHECK_FALSE(Get(arm.lowerLength)->DrivesChosenMove());
    SetState(arm.lowerLength, DRIVES);
    CHECK_TRUE(Get(arm.lowerLength)->DrivesChosenMove());
    CHECK_FALSE(Get(arm.lowerLength)->ActsAsReference());
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.lowerLength);
    Constraint::MenuConstrain(Command::REFERENCE);
    CHECK_TRUE(Get(arm.lowerLength)->PoseStateInChosenMove() == FREE);
    SS.GW.MakeSelected(arm.lowerLength);
    Constraint::MenuConstrain(Command::REFERENCE);
    CHECK_TRUE(Get(arm.lowerLength)->PoseStateInChosenMove() == HELD);
    CHECK_FALSE(Get(arm.lowerLength)->reference);
}

// In pose mode, a new pose is moved to by what drives the move that the group
// is in when it's taught, which can be solved; not by what changed, or isn't a
// reference, which may be too many. Inserted, the same.
TEST_CASE(new_pose_driven_as_the_move_it_is_taught_in) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    // The move to B by the tip's position.
    DriveByTip(arm);
    CHECK_TRUE(Solved());

    SS.TeachPose(hg, 2);
    // Then shaping the next, the move to C's drivers chosen as for C.
    CHECK_TRUE(G()->PoseNext());
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(Get(arm.tipX)->DrivesChosenMove());
    CHECK_FALSE(Get(arm.shoulderAngle)->DrivesChosenMove());
    CHECK_TRUE(Get(arm.shoulderAngle)->poseFree & (1 << 2));
    CHECK_FALSE(Get(arm.tipX)->poseFree & (1 << 2));

    SS.StopPoseEdit(hg);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    SS.InsertPose(hg, 0);
    CHECK_TRUE(G()->PoseCount() == 4);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(Get(arm.shoulderAngle)->poseFree & (1 << 1));
    CHECK_FALSE(Get(arm.tipX)->poseFree & (1 << 1));
}

// A dimension added after the poses were taught is measured in each of them,
// and drives no move: the tip's position, a reference, is free, and can then
// be chosen to drive one; the length of a new link is held, as it was added.
TEST_CASE(dimension_added_after_teaching) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 1));

    AddTipCoordinates(&arm);
    hRequest link = AddLine(Vector::From(-20, -20, 0), Vector::From(-15, -20, 0));
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, link.entity(1),
                          Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    Constraint::Constrain(Constraint::Type::HORIZONTAL, Entity::NO_ENTITY, Entity::NO_ENTITY,
                          link.entity(0), Entity::NO_ENTITY);
    hConstraint length = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                       link.entity(1), link.entity(2), {}, {}, 5);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);

    Vector tipA = Reach(30, 45, 10, 8), tipB = Reach(60, 60, 10, 8);
    for(hConstraint hc : { arm.tipX, arm.tipY, length }) {
        CHECK_TRUE(Get(hc)->HasAllPoses());
    }
    CHECK_TRUE(Close(fabs(Get(arm.tipX)->poseValue[0]), fabs(tipA.x)));
    CHECK_TRUE(Close(fabs(Get(arm.tipX)->poseValue[1]), fabs(tipB.x)));
    CHECK_TRUE(Close(fabs(Get(arm.tipY)->poseValue[0]), fabs(tipA.y)));
    CHECK_TRUE(Get(arm.tipX)->CanChoosePoseDriver());
    CHECK_FALSE(Get(arm.tipX)->DrivesChosenMove());
    CHECK_FALSE(Get(length)->DrivesChosenMove());
    CHECK_FALSE(Get(length)->ActsAsReference());
    CHECK_EQ_EPS(G()->poseS, 1);
    CHECK_TRUE(Near(PointAt(arm.tip), tipB));

    // Chosen to drive the move to B instead of the joints.
    DriveByTip(arm);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(CloseTo(PointAt(arm.tip), tipA.Plus(tipB.Minus(tipA).ScaledBy(0.5))));
    CHECK_EQ_EPS(Get(length)->valA, 5);
}

// In a move, a dimension that doesn't drive it is held at its own value, or
// free, as chosen for the move: so a joint can be locked through a move, and
// be let go again. One held in every move has one value, in every pose.
TEST_CASE(held_or_free) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(Get(arm.shoulderAngle)->DrivesChosenMove());
    CHECK_FALSE(Get(arm.upperLength)->DrivesChosenMove());
    CHECK_FALSE(Get(arm.upperLength)->ActsAsReference());

    // Locked, the shoulder stays where it is, at B, through the move.
    SetState(arm.shoulderAngle, HELD);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_FALSE(Get(arm.shoulderAngle)->ActsAsReference());
    for(double s : { 0.5, 0.0, 0.25 }) {
        CHECK_TRUE(SS.MovePoseTo(hg, s));
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 60);
        CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, 45 + s * 15);
        CHECK_TRUE(Near(PointAt(arm.tip), Reach(60, 45 + s * 15, 10, 8)));
    }
    // Let go, it's free, and the arm has a degree of freedom.
    SetState(arm.shoulderAngle, FREE);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 1);
    CHECK_TRUE(Get(arm.shoulderAngle)->ActsAsReference());
    // And driving again, it's set by S, from its value in A to that in B.
    SetState(arm.shoulderAngle, DRIVES);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 45);
    CHECK_TRUE(G()->solved.dof == 0);

    // The length of a link, held in every move, changed, is changed in every
    // pose, and keeps its new value through the moves.
    SetValue(arm.upperLength, 11);
    for(int i = 0; i < 2; i++) CHECK_EQ_EPS(Get(arm.upperLength)->poseValue[i], 11);
    CHECK_TRUE(G()->poseMode);
    CHECK_TRUE(G()->PoseEditing() < 0);
    for(double s : { 0.0, 1.0 }) {
        CHECK_TRUE(SS.MovePoseTo(hg, s));
        CHECK_EQ_EPS(Get(arm.upperLength)->valA, 11);
    }
    // Which the wheel leaves alone, as a new value would be one everywhere; one
    // that drives a move isn't.
    CHECK_TRUE(Get(arm.upperLength)->HeldInEveryPose());
    CHECK_FALSE(Get(arm.shoulderAngle)->HeldInEveryPose());
}

// Files from before, in which a dimension with the same value in every pose,
// driving every move, was the structure, have it held instead, which makes the
// same moves; but not a joint angle, which drives.
TEST_CASE(structure_held_from_files_before) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    Platform::Path path = helper->GetAssetPath(__FILE__, "structure.slvs", "out");
    // Saved first when what didn't drive a move was free during it, then
    // when it was held, unless a reference.
    for(int version : { 0, 1 }) {
        for(hConstraint hc : { arm.upperLength, arm.shoulderAngle }) Get(hc)->poseFree = 1;
        Get(arm.lowerLength)->poseFree = 3;
        for(const Constraint &c : SK.constraint) SK.GetConstraint(c.h)->poseHeld = 0;
        G()->poseVersion = version;
        CHECK_TRUE(SS.SaveToFile(path));
        CHECK_TRUE(SS.LoadFromFile(path));
        SS.AfterNewFile();
        RemoveFile(path);

        CHECK_TRUE(G()->poseVersion == 2);
        CHECK_TRUE(Get(arm.upperLength)->PoseStateIn(1) == HELD);
        CHECK_TRUE(Get(arm.shoulderAngle)->PoseStateIn(1) == DRIVES);
        CHECK_TRUE(Get(arm.lowerLength)->PoseStateIn(1) == (version == 0 ? FREE : HELD));
    }
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.upperLength)->valA, 10);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, 52.5);
}

// The spinners step one dimension by the step for its kind, the others
// staying as they are: at a pose, editing the pose, and never in the middle
// of a move that it drives, nor below zero where it can't be.
TEST_CASE(spinners) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    auto nudge = [&](hConstraint hc, int direction) {
        TextWindow::ScreenNudgeConstraint(direction > 0 ? '+' : '-', hc.v);
    };
    SS.nudgeAngle = 1;
    SS.nudgeLength = 1;

    nudge(arm.shoulderAngle, 1);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 31);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, 45);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(31, 45, 10, 8)));
    nudge(arm.upperLength, -1);
    CHECK_EQ_EPS(Get(arm.upperLength)->valA, 9);
    // A reference only measures, so has none.
    CHECK_FALSE(Get(arm.tipX)->CanNudge());
    double tipX = Get(arm.tipX)->valA;
    nudge(arm.tipX, 1);
    CHECK_EQ_EPS(Get(arm.tipX)->valA, tipX);
    SS.nudgeAngle = 5;
    nudge(arm.shoulderAngle, -1);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 26);
    SS.nudgeAngle = 1;

    // With poses, at B: the move to it is edited, only there.
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    nudge(arm.shoulderAngle, 1);
    CHECK_TRUE(G()->poseMode);
    CHECK_TRUE(G()->PoseEditing() == 1);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 61);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], 26);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, 45);

    // In the middle of the move that it drives, none.
    SS.StopPoseEdit(hg);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_FALSE(Get(arm.shoulderAngle)->CanNudge());
    nudge(arm.shoulderAngle, 1);
    CHECK_TRUE(G()->poseMode);
    CHECK_TRUE(G()->PoseEditing() < 0);
    CHECK_EQ_EPS(G()->poseS, 0.5);

    // But one held in every move can be, anywhere, and is so in every pose.
    CHECK_TRUE(Get(arm.lowerLength)->PoseStateInChosenMove() == HELD);
    CHECK_TRUE(Get(arm.lowerLength)->CanNudge());
    nudge(arm.lowerLength, 1);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, 9);
    CHECK_EQ_EPS(Get(arm.lowerLength)->poseValue[0], 9);
    CHECK_EQ_EPS(Get(arm.lowerLength)->poseValue[1], 9);
    CHECK_EQ_EPS(G()->poseS, 0.5);

    // Nor stepped to zero, where it can't be.
    SS.nudgeLength = 20;
    nudge(arm.lowerLength, -1);
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, 9);
    CHECK_TRUE(Solved());
}

// Walk the moves again, which times them.
static void Retime() {
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

// A move takes as little time as the limits of those driving it allow, all
// starting and stopping together, speeding up evenly, going at the top speed,
// then slowing down evenly: here, for the shoulder, which goes furthest, at
// 10 degrees a second, and 20 a second squared, from 30 degrees to 60, speeding
// up for half a second, then 2.5 s at the top speed, then slowing down.
TEST_CASE(move_timed_by_limits) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    // With no limits, a second.
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_EQ_EPS(SS.poseTiming.moves[0].time, 1);
    CHECK_TRUE(SS.poseTiming.moves[0].why == SolveSpaceUI::MOVE_TIME_DEFAULT);

    // TaughtArm goes from 30 to 100 degrees at the shoulder; 70 degrees.
    Get(arm.shoulderAngle)->maxSpeed = 10;
    Get(arm.shoulderAngle)->maxAccel = 20;
    Retime();
    const auto &m = SS.poseTiming.moves[0];
    CHECK_EQ_EPS(m.accel, 0.5);
    CHECK_EQ_EPS(m.time, 7 + 0.5);
    CHECK_TRUE(m.why == SolveSpaceUI::MOVE_TIME_SPEED);
    CHECK_TRUE(m.limitedBy == arm.shoulderAngle);
    size_t shoulder = 0;
    for(size_t i = 0; i < SS.poseTiming.dims.size(); i++) {
        if(SS.poseTiming.dims[i] == arm.shoulderAngle) shoulder = i;
    }
    CHECK_EQ_EPS(SS.poseTiming.peakSpeed[shoulder], 10);
    CHECK_EQ_EPS(SS.poseTiming.peakAccel[shoulder], 20);
    CHECK_EQ_EPS(SS.PoseTimelineLength(hg), 7.5);

    // Too short to reach the top speed: speeding up to half way, then down.
    Get(arm.shoulderAngle)->maxSpeed = 1000;
    Retime();
    CHECK_EQ_EPS(SS.poseTiming.moves[0].accel, sqrt(70.0 / 20));
    CHECK_EQ_EPS(SS.poseTiming.moves[0].time, 2 * sqrt(70.0 / 20));
    CHECK_TRUE(SS.poseTiming.moves[0].why == SolveSpaceUI::MOVE_TIME_ACCEL);

    // Typed, as typed, however fast that makes it: 70 degrees in 2 s,
    // speeding up for half a second, is 70 / 1.5 degrees a second at the top.
    Get(arm.shoulderAngle)->maxSpeed = 10;
    G()->poseTime[1] = 2;
    G()->poseAccel[1] = 0.25;
    Retime();
    CHECK_EQ_EPS(SS.poseTiming.moves[0].time, 2);
    CHECK_EQ_EPS(SS.poseTiming.moves[0].accel, 0.5);
    CHECK_TRUE(SS.poseTiming.moves[0].why == SolveSpaceUI::MOVE_TIME_TYPED);
    CHECK_EQ_EPS(SS.poseTiming.peakSpeed[shoulder], 70 / 1.5);

    // And S in time: half way through, half way along; and back again.
    CHECK_EQ_EPS(SS.PoseSAtTime(hg, 1), 0.5);
    CHECK_EQ_EPS(SS.PoseSAtTime(hg, 0), 0);
    CHECK_EQ_EPS(SS.PoseSAtTime(hg, 2), 1);
    for(double s : { 0.05, 0.3, 0.5, 0.8, 0.97 }) {
        CHECK_EQ_EPS(SS.PoseSAtTime(hg, SS.PoseTimeAtS(hg, s)), s);
    }
    double sd, sdd;
    SS.PoseSAtTime(hg, 0.25, &sd, &sdd);
    CHECK_EQ_EPS(sdd, (1 / 1.5) / 0.5);
    SS.PoseSAtTime(hg, 1, &sd, &sdd);
    CHECK_EQ_EPS(sd, 1 / 1.5);
    CHECK_EQ_EPS(sdd, 0);
}

// In a move made by the tip's position, the joints are free, and turn as the
// tip's straight line takes them; with limits of their own, the move takes
// long enough to keep them to those.
TEST_CASE(free_joints_keep_to_their_limits) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, 40);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 2));
    DriveByTip(arm);
    CHECK_TRUE(Solved());
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) {
        Get(hc)->maxSpeed = 20;
        Get(hc)->maxAccel = 100;
    }
    Retime();
    const auto &m = SS.poseTiming.moves[1];
    CHECK_TRUE(m.time > 1);
    CHECK_TRUE(m.limitedBy == arm.shoulderAngle || m.limitedBy == arm.elbowAngle);
    // The one that set it is at its limit; neither over.
    double worst = 0;
    for(size_t i = 0; i < SS.poseTiming.dims.size(); i++) {
        Constraint *c = Get(SS.poseTiming.dims[i]);
        if(c->maxSpeed > 0) {
            CHECK_TRUE(SS.poseTiming.peakSpeed[i] <= c->maxSpeed * (1 + 1e-6));
            worst = std::max(worst, SS.poseTiming.peakSpeed[i] / c->maxSpeed);
        }
        if(c->maxAccel > 0) {
            CHECK_TRUE(SS.poseTiming.peakAccel[i] <= c->maxAccel * (1 + 1e-6));
            worst = std::max(worst, SS.poseTiming.peakAccel[i] / c->maxAccel);
        }
    }
    CHECK_EQ_EPS(worst, 1);
    // The move to B, by the joints, is timed by them, as they drive it.
    CHECK_TRUE(SS.poseTiming.moves[0].why != SolveSpaceUI::MOVE_TIME_DEFAULT);
}

// What the dimensions that drive any move do through all of them: the joints,
// which drive the move to B, and the tip's position, which drives the move to
// C, all the way through both; exported as a table and as plots.
TEST_CASE(trajectory_sampled_and_exported) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, 40);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 2));
    DriveByTip(arm);
    G()->poseTime[1] = 2;
    G()->poseTime[2] = 3;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));

    std::vector<hConstraint> dims = SS.PoseCapturedDimensions(hg);
    CHECK_TRUE(dims.size() == 4);
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle, arm.tipX, arm.tipY }) {
        CHECK_TRUE(std::find(dims.begin(), dims.end(), hc) != dims.end());
    }
    CHECK_TRUE(std::find(dims.begin(), dims.end(), arm.upperLength) == dims.end());

    SolveSpaceUI::PoseTrajectory tr = SS.SamplePoseTrajectory(hg, 50);
    CHECK_TRUE(tr.solved);
    CHECK_TRUE(tr.time.size() == 1 + 100 + 150);
    CHECK_EQ_EPS(tr.time.front(), 0);
    CHECK_EQ_EPS(tr.time.back(), 5);
    CHECK_EQ_EPS(tr.s.back(), 2);
    for(size_t i = 1; i < tr.time.size(); i++) CHECK_TRUE(tr.time[i] > tr.time[i - 1]);
    size_t shoulder = std::find(tr.dims.begin(), tr.dims.end(), arm.shoulderAngle) - tr.dims.begin(),
           tipX = std::find(tr.dims.begin(), tr.dims.end(), arm.tipX) - tr.dims.begin();
    // At each pose, as taught, whatever drives it; and the joints all the way,
    // as the tip takes them in the move to C.
    CHECK_EQ_EPS(tr.value[shoulder][0], 30);
    CHECK_EQ_EPS(tr.value[shoulder][100], 60);
    CHECK_EQ_EPS(tr.value[shoulder].back(), 100);
    CHECK_EQ_EPS(tr.value[tipX][100], Get(arm.tipX)->poseValue[1]);
    CHECK_EQ_EPS(tr.value[tipX].back(), Get(arm.tipX)->poseValue[2]);
    // Driving the move to C, the tip goes in proportion, along its line.
    for(size_t i : { 130, 175, 220 }) {
        double s = tr.s[i] - 1, from = Get(arm.tipX)->poseValue[1], to = Get(arm.tipX)->poseValue[2];
        CHECK_EQ_EPS(tr.value[tipX][i], from + s * (to - from));
    }
    // At rest at the poses; at the top speed in the middle of a move.
    CHECK_EQ_EPS(tr.speed[shoulder][0], 0);
    CHECK_EQ_EPS(tr.speed[shoulder][100], 0);
    CHECK_EQ_EPS(tr.speed[shoulder][50], 30 / 1.5);
    // The table, with a row for each sample, and the plots, three for each.
    Platform::Path csv = helper->GetAssetPath(__FILE__, "trajectory.csv", "out"),
                   svg = helper->GetAssetPath(__FILE__, "trajectory.svg", "out");
    CHECK_TRUE(SS.ExportPoseTrajectory(hg, csv, svg));
    std::string table, plots;
    CHECK_TRUE(ReadFile(csv, &table));
    CHECK_TRUE(ReadFile(svg, &plots));
    RemoveFile(csv);
    RemoveFile(svg);
    // Exported at a hundred samples a second; and the tip, which its x and y
    // place, as a point, how far it has gone, and how fast it goes itself.
    CHECK_TRUE(std::count(table.begin(), table.end(), '\n') == (long)(1 + 1 + 200 + 300));
    CHECK_TRUE(table.find(Get(arm.tipX)->DescriptionString() + " speed") != std::string::npos);
    CHECK_TRUE(SS.poseTiming.points.size() == 1);
    std::string tip = SS.PosePointName(SS.poseTiming.points[0], SS.poseTiming.pointDims[0]);
    CHECK_TRUE(table.find(tip + " travelled") != std::string::npos);
    CHECK_TRUE(table.find(tip + " speed") != std::string::npos);
    CHECK_TRUE(table.find(tip + " accel") != std::string::npos);
    size_t polylines = 0;
    for(size_t at = plots.find("<polyline"); at != std::string::npos;
        at = plots.find("<polyline", at + 1)) polylines++;
    CHECK_TRUE(polylines == 15);
    CHECK_TRUE(plots.find("</svg>") != std::string::npos);
}

// The moves' times and the limits are saved; and a pose inserted or deleted
// keeps the others' moves as they were timed.
TEST_CASE(timing_saved_and_kept) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    G()->poseTime[1] = 2.5;
    G()->poseAccel[1] = 0.2;
    Get(arm.shoulderAngle)->maxSpeed = 15;
    Get(arm.elbowAngle)->maxAccel = 40;
    Platform::Path path = helper->GetAssetPath(__FILE__, "timing.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_EQ_EPS(G()->poseTime[1], 2.5);
    CHECK_EQ_EPS(G()->poseAccel[1], 0.2);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->maxSpeed, 15);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->maxAccel, 40);

    SS.InsertPose(hg, 0);
    CHECK_EQ_EPS(G()->poseTime[1], 0);
    CHECK_EQ_EPS(G()->poseTime[2], 2.5);
    SS.DeletePose(hg, 1);
    CHECK_EQ_EPS(G()->poseTime[1], 2.5);
    CHECK_EQ_EPS(G()->poseAccel[1], 0.2);
}

// The arm taught pose A at 30 and 45 degrees, B at 60 and 60, and C at 100
// and 60, moved by its joints: the move to B taking 2 s, speeding up for a
// quarter of that, and the move to C 3 s, speeding up to half way.
static Arm TimedArm() {
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 100);
    SS.TeachPose(hg, 2);
    G()->poseTime[1] = 2;
    G()->poseTime[2] = 3;
    G()->poseAccel[2] = 0.5;
    SS.SetPoseMode(hg, true);
    Retime();
    return arm;
}

static size_t TimedIndex(hConstraint hc) {
    const auto &dims = SS.poseTiming.dims;
    return std::find(dims.begin(), dims.end(), hc) - dims.begin();
}

// The peaks of each dimension in each move, and the most in any: going D in
// time T, speeding up for ta, the top speed is D / (T - ta), and the
// acceleration D / (ta (T - ta)).
TEST_CASE(peaks_in_each_move) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    CHECK_TRUE(SS.PoseTimingReady(SS.GW.activeGroup));
    const auto &tm = SS.poseTiming;
    size_t shoulder = TimedIndex(arm.shoulderAngle), elbow = TimedIndex(arm.elbowAngle);
    CHECK_TRUE(shoulder < tm.dims.size() && elbow < tm.dims.size());
    // To B, 30 degrees and 15, in 2 s, speeding up for 0.5 s.
    CHECK_EQ_EPS(tm.moves[0].peakSpeed[shoulder], 30 / 1.5);
    CHECK_EQ_EPS(tm.moves[0].peakAccel[shoulder], 30 / (0.5 * 1.5));
    CHECK_EQ_EPS(tm.moves[0].peakSpeed[elbow], 15 / 1.5);
    CHECK_EQ_EPS(tm.moves[0].peakAccel[elbow], 15 / (0.5 * 1.5));
    // To C, 40 degrees at the shoulder in 3 s, speeding up for 1.5 s; the
    // elbow still.
    CHECK_EQ_EPS(tm.moves[1].peakSpeed[shoulder], 40 / 1.5);
    CHECK_EQ_EPS(tm.moves[1].peakAccel[shoulder], 40 / (1.5 * 1.5));
    CHECK_EQ_EPS(tm.moves[1].peakSpeed[elbow], 0);
    CHECK_EQ_EPS(tm.moves[1].peakAccel[elbow], 0);
    // The most in any, from whichever.
    CHECK_EQ_EPS(tm.peakSpeed[shoulder], 40 / 1.5);
    CHECK_EQ_EPS(tm.peakAccel[shoulder], 30 / (0.5 * 1.5));
}

// In a move with its time typed, the top speed or the acceleration wanted of
// one that drives it sets how long the move speeds up for, keeping the time;
// and what can't be had in that time isn't.
TEST_CASE(peak_sets_how_long_a_move_speeds_up) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    size_t shoulder = TimedIndex(arm.shoulderAngle), elbow = TimedIndex(arm.elbowAngle);
    double lo, hi;
    // To B, the shoulder goes 30 degrees in 2 s: at a top speed of 25 degrees
    // a second, speeding up for 2 - 30 / 25 s.
    CHECK_TRUE(SS.PosePeakCanBeSet(hg, 1, arm.shoulderAngle));
    double ta = SS.PoseRampForPeak(hg, 1, arm.shoulderAngle, /*accel=*/false, 25, &lo, &hi);
    CHECK_EQ_EPS(ta, 0.8);
    CHECK_EQ_EPS(lo, 15);
    CHECK_EQ_EPS(hi, 30);
    G()->poseAccel[1] = ta / G()->poseTime[1];
    Retime();
    CHECK_EQ_EPS(SS.poseTiming.moves[0].time, 2);
    CHECK_EQ_EPS(SS.poseTiming.moves[0].accel, 0.8);
    CHECK_EQ_EPS(SS.poseTiming.moves[0].peakSpeed[shoulder], 25);
    // And the elbow with it, in proportion.
    CHECK_EQ_EPS(SS.poseTiming.moves[0].peakSpeed[elbow], 12.5);

    // At an acceleration of 60 degrees a second squared.
    ta = SS.PoseRampForPeak(hg, 1, arm.shoulderAngle, /*accel=*/true, 60, &lo, &hi);
    CHECK_EQ_EPS(ta, 1 - sqrt(0.5));
    CHECK_EQ_EPS(lo, 30);
    G()->poseAccel[1] = ta / G()->poseTime[1];
    Retime();
    CHECK_EQ_EPS(SS.poseTiming.moves[0].time, 2);
    CHECK_EQ_EPS(SS.poseTiming.moves[0].peakAccel[shoulder], 60);

    // As fast as it can go at the top, or as gently as it can speed up: to
    // half way, then slowing down; and a little past those, as rounded, the
    // same.
    CHECK_EQ_EPS(SS.PoseRampForPeak(hg, 1, arm.shoulderAngle, false, 30, &lo, &hi), 1);
    CHECK_EQ_EPS(SS.PoseRampForPeak(hg, 1, arm.shoulderAngle, false, 30.01, &lo, &hi), 1);
    CHECK_EQ_EPS(SS.PoseRampForPeak(hg, 1, arm.shoulderAngle, true, 30, &lo, &hi), 1);
    CHECK_EQ_EPS(SS.PoseRampForPeak(hg, 1, arm.shoulderAngle, true, 29.99, &lo, &hi), 1);
    // Beyond those, or no faster than going steadily all the way, it can't.
    CHECK_TRUE(SS.PoseRampForPeak(hg, 1, arm.shoulderAngle, false, 31, &lo, &hi) < 0);
    CHECK_TRUE(SS.PoseRampForPeak(hg, 1, arm.shoulderAngle, false, 15, &lo, &hi) < 0);
    CHECK_EQ_EPS(lo, 15);
    CHECK_EQ_EPS(hi, 30);
    CHECK_TRUE(SS.PoseRampForPeak(hg, 1, arm.shoulderAngle, true, 20, &lo, &hi) < 0);
    CHECK_EQ_EPS(lo, 30);
    // However hard, speeding up in very little time, exactly.
    ta = SS.PoseRampForPeak(hg, 1, arm.shoulderAngle, true, 1e6, &lo, &hi);
    CHECK_TRUE(ta > 0 && ta < 1e-4);
    CHECK_TRUE(fabs(30 / (ta * (2 - ta)) / 1e6 - 1) < 1e-9);

    // Only for one that drives the move and changes in it, with the move's
    // time typed.
    CHECK_FALSE(SS.PosePeakCanBeSet(hg, 1, arm.upperLength));
    CHECK_FALSE(SS.PosePeakCanBeSet(hg, 2, arm.elbowAngle));
    CHECK_TRUE(SS.PoseRampForPeak(hg, 2, arm.elbowAngle, false, 10, &lo, &hi) < 0);
    CHECK_EQ_EPS(lo, 0);
    CHECK_TRUE(SS.PosePeakCanBeSet(hg, 2, arm.shoulderAngle));
    G()->poseTime[2] = 0;
    CHECK_FALSE(SS.PosePeakCanBeSet(hg, 2, arm.shoulderAngle));
}

namespace {
// The property browser and the motion window lay out their rows only with a
// canvas, which the headless build doesn't make; given one, they can be read,
// and clicked. Afterwards, what showing and clicking them changed is put back.
class WindowsShown {
public:
    WindowsShown() {
        SS.TW.canvas = std::make_shared<CairoPixmapRenderer>();
        SS.MW.canvas = std::make_shared<CairoPixmapRenderer>();
        // On its first tab, whatever a test before this left it on.
        SS.MW.tab = MotionWindow::TAB_TIMING;
    }
    ~WindowsShown() {
        SS.TW.canvas = nullptr;
        SS.MW.canvas = nullptr;
        SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
        SS.TW.edit.meaning = TextWindow::Edit::NOTHING;
        SS.MW.edit.meaning = TextWindow::Edit::NOTHING;
        SS.TW.scrollPos = 0;
        SS.MW.scrollPos = 0;
        SS.MW.tab = MotionWindow::TAB_TIMING;
        SS.GW.showMotionWindow = false;
        SS.posePlay.speed = 0;
    }
};
}

// A row of one, with anything but ASCII as '?'.
static std::string RowText(TextGridWindow *w, int r) {
    std::string s;
    for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
        uint32_t ch = w->text[r][c];
        s += (ch < 0x80) ? (char)ch : '?';
    }
    return s;
}

static int FindRow(TextGridWindow *w, const std::string &what, int from = 0) {
    for(int r = std::max(0, from); r < w->rows; r++) {
        if(RowText(w, r).find(what) != std::string::npos) return r;
    }
    return -1;
}

// Click there, as with the mouse, and show it again; or false, if it's not a
// link.
static bool ClickAt(TextGridWindow *w, int r, int c) {
    if(r < 0 || r >= w->rows || c < 0 || c >= TextGridWindow::MAX_COLS) return false;
    auto item = w->meta[r][c];
    if(item.link == TextGridWindow::NOT_A_LINK || !item.f) return false;
    w->hoveredRow = r;
    w->hoveredCol = c;
    item.f(item.link, item.data);
    if(w == &SS.TW) {
        SS.TW.Show();
    } else {
        SS.MW.Show();
    }
    return true;
}

static bool Click(TextGridWindow *w, int r, const std::string &what) {
    if(r < 0) return false;
    size_t c = RowText(w, r).find(what);
    return c != std::string::npos && ClickAt(w, r, (int)c);
}

// The property browser's play row: the speed to play at, changed there; and a
// link to the motion window, which shows it.
TEST_CASE(play_row_shows_the_motion) {
    CHECK_LOAD("workplane.slvs");
    TimedArm();
    WindowsShown shown;
    TextGridWindow *tw = &SS.TW;
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    SS.TW.Show();
    CHECK_TRUE(Click(tw, FindRow(tw, "speed 1x"), "[change]"));
    CHECK_TRUE(SS.TW.edit.meaning == TextWindow::Edit::POSE_PLAY_SPEED);
    SS.TW.EditControlDone("2");
    CHECK_EQ_EPS(SS.posePlay.speed, 2);
    SS.TW.Show();
    CHECK_FALSE(SS.GW.showMotionWindow);
    CHECK_TRUE(Click(tw, FindRow(tw, "speed 2x"), "[motion]"));
    CHECK_TRUE(SS.GW.showMotionWindow);
    CHECK_TRUE(FindRow(&SS.MW, "motion of") >= 0);
    CHECK_TRUE(FindRow(&SS.MW, "speed 2x") >= 0);
}

// The motion window's tables: the moves, with their times, typed or auto, and
// how long each speeds up for, set there; and the dimensions, with their
// limits, and their peaks in the move that S is in, set there if its time is
// typed; and what each of those is, said when hovered over.
TEST_CASE(motion_window_tables) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    WindowsShown shown;
    TextGridWindow *mw = &SS.MW;
    std::string shoulderName = Get(arm.shoulderAngle)->DescriptionString();
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    SS.MW.Show();
    // At B, the end of the move to B, which is chosen: 2 s of the 5 in all.
    CHECK_TRUE(FindRow(mw, "at 2.000 s of 5 s") >= 0);
    int moves = FindRow(mw, "speeds up");
    CHECK_TRUE(moves >= 0);
    int timeAt = (int)RowText(mw, moves).find("time"),
        rampAt = (int)RowText(mw, moves).find("speeds up");
    CHECK_TRUE(FindRow(mw, ">A to B", moves) == moves + 1);
    // On the move's row, whether it's blended with the next at B, where it
    // goes to: not yet; and the next move on the next row.
    int blendAt = (int)RowText(mw, moves).find("blend at next");
    CHECK_TRUE(blendAt > rampAt);
    CHECK_TRUE(RowText(mw, moves + 1).substr(blendAt, 4) == "stop");
    int toC = FindRow(mw, " B to C", moves);
    CHECK_TRUE(toC == moves + 2);
    // Clicked, the blend at B is edited, there.
    CHECK_TRUE(ClickAt(mw, moves + 1, blendAt));
    CHECK_TRUE(SS.MW.edit.meaning == TextWindow::Edit::POSE_BLEND);
    CHECK_TRUE(SS.MW.edit.i == 1);
    SS.MW.HideEditControl();
    // The last move, to C, which nothing follows, has none.
    CHECK_FALSE(ClickAt(mw, toC, blendAt));
    const MotionWindow::Tip *lastTip = SS.MW.TipAt(toC, blendAt);
    CHECK_TRUE(lastTip && lastTip->text.find("the last move") != std::string::npos);

    // The move to C made auto: with no limits, it takes a second, and how
    // long it speeds up for is worked out, and says so.
    CHECK_TRUE(ClickAt(mw, toC, timeAt));
    CHECK_TRUE(SS.MW.edit.meaning == TextWindow::Edit::POSE_TIME);
    CHECK_TRUE(SS.MW.edit.i == 2);
    SS.MW.EditControlDone("auto");
    CHECK_EQ_EPS(G()->poseTime[2], 0);
    Retime();
    SS.MW.Show();
    CHECK_TRUE(RowText(mw, toC).find("no limits, so a second") != std::string::npos);
    CHECK_FALSE(ClickAt(mw, toC, rampAt));
    const MotionWindow::Tip *tip = SS.MW.TipAt(toC, rampAt);
    CHECK_TRUE(tip && tip->text.find("worked out") != std::string::npos);
    // The move to B, typed, speeding up for 0.8 s of its 2, keeping them;
    // but not for more than half of it.
    CHECK_TRUE(ClickAt(mw, moves + 1, rampAt));
    CHECK_TRUE(SS.MW.edit.meaning == TextWindow::Edit::POSE_RAMP);
    SS.MW.EditControlDone("0.8");
    CHECK_EQ_EPS(G()->poseTime[1], 2);
    CHECK_EQ_EPS(G()->poseAccel[1], 0.4);
    CHECK_TRUE(ClickAt(mw, moves + 1, rampAt));
    SS.MW.EditControlDone("1.5");
    CHECK_EQ_EPS(G()->poseAccel[1], 0.4);
    Retime();
    SS.MW.Show();

    // The shoulder, which goes 30 degrees to B in 2 s, speeding up for 0.8:
    // at the top, 25 degrees a second. Set to 20, it speeds up for 0.5 s.
    int dims = FindRow(mw, "max speed");
    CHECK_TRUE(dims >= 0);
    CHECK_TRUE(FindRow(mw, "in A to B", dims - 1) == dims - 1);
    int limitAt = (int)RowText(mw, dims).find("max speed"),
        peakAt = (int)RowText(mw, dims).find("speed", limitAt + 10);
    int shoulder = FindRow(mw, shoulderName, dims);
    CHECK_TRUE(shoulder > dims);
    CHECK_TRUE(RowText(mw, shoulder).find(SS.DegreeToString(25)) != std::string::npos);
    CHECK_TRUE(ClickAt(mw, shoulder, peakAt));
    CHECK_TRUE(SS.MW.edit.meaning == TextWindow::Edit::DIM_PEAK_SPEED);
    CHECK_TRUE(SS.MW.edit.i == 1);
    SS.MW.EditControlDone("20");
    CHECK_EQ_EPS(G()->poseAccel[1], 0.25);
    // With a limit of 15 degrees a second, the move to B, typed, goes past it.
    CHECK_TRUE(ClickAt(mw, shoulder, limitAt));
    CHECK_TRUE(SS.MW.edit.meaning == TextWindow::Edit::DIM_MAX_SPEED);
    SS.MW.EditControlDone("15");
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->maxSpeed, 15);
    Retime();
    SS.MW.Show();
    shoulder = FindRow(mw, shoulderName, FindRow(mw, "max speed"));
    CHECK_TRUE(SS.MW.meta[shoulder][peakAt].fg == 'x');

    // Choosing the move to C, timed auto, which keeps to the limit; its peaks
    // can't be set, and say why.
    CHECK_TRUE(Click(mw, toC, "B to C"));
    CHECK_EQ_EPS(G()->poseS, 2);
    CHECK_TRUE(FindRow(mw, "in B to C") >= 0);
    CHECK_EQ_EPS(SS.poseTiming.moves[1].peakSpeed[TimedIndex(arm.shoulderAngle)], 15);
    shoulder = FindRow(mw, shoulderName, FindRow(mw, "max speed"));
    CHECK_FALSE(ClickAt(mw, shoulder, peakAt));
    tip = SS.MW.TipAt(shoulder, peakAt);
    CHECK_TRUE(tip && tip->text.find("type its time") != std::string::npos);
}

// The motion window's plots: a row for each dimension that drives any move,
// of its value, speed and acceleration in time, from the walk; S moved along
// them by clicking or dragging.
TEST_CASE(motion_window_plots) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    WindowsShown shown;
    SS.MW.Show();
    const MotionWindow &mw = SS.MW;
    // A row for each of the joints, which place no point between them.
    CHECK_TRUE(mw.plots.size() == SS.poseTiming.dims.size());
    CHECK_TRUE(SS.poseTiming.points.empty());
    CHECK_EQ_EPS(mw.totalTime, 5);
    size_t shoulder = 0;
    while(shoulder < mw.plots.size() && mw.plots[shoulder].dim != arm.shoulderAngle) shoulder++;
    CHECK_TRUE(shoulder < mw.plots.size());
    // Driving both moves, the shoulder goes in proportion to S along each, as
    // the profile takes S: exactly.
    CHECK_TRUE(mw.curveTime.size() > 100);
    const MotionWindow::PlotRow &p = mw.plots[shoulder];
    for(size_t j = 0; j < mw.curveTime.size(); j += 37) {
        double sd, sdd, s = SS.PoseSAtTime(hg, mw.curveTime[j], &sd, &sdd);
        int k = std::min(1, (int)floor(s));
        double from = Get(arm.shoulderAngle)->poseValue[k],
               d = Get(arm.shoulderAngle)->poseValue[k + 1] - from;
        CHECK_EQ_EPS(p.curve[MotionWindow::VALUE][j], from + d * (s - k));
        CHECK_EQ_EPS(p.curve[MotionWindow::SPEED][j], d * sd);
        CHECK_EQ_EPS(p.curve[MotionWindow::ACCEL][j], d * sdd);
    }

    // Three plots for each, across a window 1000 wide.
    std::vector<MotionWindow::PlotBox> boxes = SS.MW.PlotBoxes(1000);
    CHECK_TRUE(boxes.size() == 3 * mw.plots.size());
    const MotionWindow::PlotBox b = boxes[3 * shoulder + MotionWindow::SPEED];
    CHECK_TRUE(b.dim == shoulder && b.quantity == MotionWindow::SPEED);
    // Half way across one is half way through the time; clicking there moves
    // S to where it is then.
    int column;
    double t;
    CHECK_TRUE(SS.MW.PlotTimeAt(1000, (b.left + b.right) / 2, (b.top + b.bottom) / 2,
                                &column, &t));
    CHECK_TRUE(column == MotionWindow::SPEED);
    CHECK_EQ_EPS(t, 2.5);
    SS.MW.ScrubTo(t);
    CHECK_EQ_EPS(G()->poseS, SS.PoseSAtTime(hg, 2.5));
    SS.MW.Show();
    CHECK_EQ_EPS(SS.MW.nowTime, 2.5);
    // Dragged past the ends, as far as they go; and off them, no time.
    CHECK_EQ_EPS(SS.MW.PlotTimeAcross(1000, column, b.right + 100), 5);
    CHECK_EQ_EPS(SS.MW.PlotTimeAcross(1000, column, b.left - 100), 0);
    CHECK_FALSE(SS.MW.PlotTimeAt(1000, 1, 1, &column, &t));
}

// Found from the walk, without solving again, what's free in a move follows
// it closely, as solving at each time finds it: the joints of an arm moved by
// its tip; and what drives it, exactly.
TEST_CASE(curves_from_the_walk) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, 40);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 2));
    DriveByTip(arm);
    G()->poseTime[1] = 2;
    G()->poseTime[2] = 3;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));

    SolveSpaceUI::PoseTrajectory solved = SS.SamplePoseTrajectory(hg, 50);
    CHECK_TRUE(solved.solved);
    SolveSpaceUI::PoseTrajectory walked = SS.PoseCurves(hg, solved.time);
    CHECK_TRUE(walked.solved);
    CHECK_TRUE(walked.dims == solved.dims);
    size_t shoulder = std::find(solved.dims.begin(), solved.dims.end(), arm.shoulderAngle) -
                      solved.dims.begin(),
           tipX = std::find(solved.dims.begin(), solved.dims.end(), arm.tipX) -
                  solved.dims.begin();
    double worstValue = 0, worstSpeed = 0, topSpeed = 0;
    for(size_t i = 0; i < solved.time.size(); i++) {
        if(solved.move[i] != 1) continue;
        worstValue = std::max(worstValue,
                              fabs(walked.value[shoulder][i] - solved.value[shoulder][i]));
        worstSpeed = std::max(worstSpeed,
                              fabs(walked.speed[shoulder][i] - solved.speed[shoulder][i]));
        topSpeed = std::max(topSpeed, fabs(solved.speed[shoulder][i]));
        CHECK_EQ_EPS(walked.value[tipX][i], solved.value[tipX][i]);
        CHECK_EQ_EPS(walked.speed[tipX][i], solved.speed[tipX][i]);
    }
    CHECK_TRUE(topSpeed > 1);
    CHECK_TRUE(worstValue < 0.1);
    CHECK_TRUE(worstSpeed < 0.05 * topSpeed);
}

// A point that two or more of the dimensions driving any move place, as x
// and y place the tip of an arm, goes at a speed of its own, and speeds up:
// for distances square to each other, as these are, the root of the sum of
// the squares of theirs. It has a row of its own in the motion window, with
// limits of its own, if set, and plots of how far it has gone, and of those.
TEST_CASE(point_speed_from_its_dimensions) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, 40);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 2));
    DriveByTip(arm);
    G()->poseTime[1] = 2;
    G()->poseTime[2] = 3;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    const auto &tm = SS.poseTiming;
    CHECK_TRUE(tm.points.size() == 1);
    CHECK_TRUE(tm.points[0] == arm.tip);
    CHECK_TRUE(tm.pointDims[0].size() == 2);
    for(hConstraint hc : { arm.tipX, arm.tipY }) {
        CHECK_TRUE(std::find(tm.pointDims[0].begin(), tm.pointDims[0].end(), hc) !=
                   tm.pointDims[0].end());
    }

    // Through both moves, by the joints to B, where the tip is free, and by
    // the tip to C, in a straight line.
    std::vector<double> times;
    for(int i = 1; i < 100; i++) times.push_back(5.0 * i / 100);
    SolveSpaceUI::PoseTrajectory tr = SS.PoseCurves(hg, times);
    CHECK_TRUE(tr.points.size() == 1);
    size_t x = std::find(tr.dims.begin(), tr.dims.end(), arm.tipX) - tr.dims.begin(),
           y = std::find(tr.dims.begin(), tr.dims.end(), arm.tipY) - tr.dims.begin();
    double most = 0;
    for(size_t i = 0; i < times.size(); i++) {
        double speed = sqrt(tr.speed[x][i] * tr.speed[x][i] + tr.speed[y][i] * tr.speed[y][i]),
               accel = sqrt(tr.accel[x][i] * tr.accel[x][i] + tr.accel[y][i] * tr.accel[y][i]);
        CHECK_TRUE(fabs(tr.pointSpeed[0][i] - speed) < 1e-6 * std::max(1.0, speed));
        CHECK_TRUE(fabs(tr.pointAccel[0][i] - accel) < 1e-6 * std::max(1.0, accel));
        most = std::max(most, speed);
    }
    CHECK_TRUE(most > 1);
    // How far it's gone, from nothing, only ever more.
    for(size_t i = 1; i < times.size(); i++) {
        CHECK_TRUE(tr.pointTravel[0][i] >= tr.pointTravel[0][i - 1]);
    }
    CHECK_TRUE(tr.pointTravel[0][0] >= 0 && tr.pointTravel[0].back() > 1);
    // Its fastest in each move is at least either of theirs.
    for(size_t k = 0; k < tm.moves.size(); k++) {
        size_t tx = TimedIndex(arm.tipX), ty = TimedIndex(arm.tipY);
        CHECK_TRUE(tm.moves[k].pointPeakSpeed[0] >=
                   std::max(tm.moves[k].peakSpeed[tx], tm.moves[k].peakSpeed[ty]) * (1 - 1e-9));
    }

    // In the motion window, a row of its own in each table.
    WindowsShown shown;
    TextGridWindow *mw = &SS.MW;
    SS.MW.Show();
    std::string name = SS.PosePointName(tm.points[0], tm.pointDims[0]);
    int dims = FindRow(mw, "max speed"), row = FindRow(mw, name, dims);
    CHECK_TRUE(dims >= 0 && row > dims);
    int limitAt = (int)RowText(mw, dims).find("max speed");
    CHECK_TRUE(RowText(mw, row).substr(limitAt, 4) == "none");
    CHECK_TRUE(SS.MW.meta[row][limitAt].fg == 'l');
    const MotionWindow::Tip *tip = SS.MW.TipAt(row, limitAt);
    CHECK_TRUE(tip && tip->text.find("the fastest the point itself may go") != std::string::npos);
    CHECK_TRUE(ClickAt(mw, row, 3));
    CHECK_TRUE(SS.GW.IsSelected(arm.tip));
    SS.GW.ClearSelection();
    SS.MW.Show();
    const MotionWindow::PlotRow &p = SS.MW.plots.back();
    CHECK_TRUE(p.point == arm.tip);
    CHECK_TRUE(p.unit == MotionWindow::UNIT_DISTANCE);
    CHECK_TRUE(p.curve[MotionWindow::SPEED].size() == SS.MW.curveTime.size());
    for(double v : p.curve[MotionWindow::SPEED]) CHECK_TRUE(v >= 0);
    CHECK_TRUE(FindRow(mw, "travelled", FindRow(mw, name, row + 1)) >= 0);
    CHECK_TRUE(SS.MW.PlotBoxes(1000).size() == 3 * SS.MW.plots.size());
}

// Shaping a pose by dragging walks all of the moves again as it's done, so
// that what it does to all of them shows: as they are, without the drag
// pulling at them, and leaving the drag as it was; but no more often than
// leaves the drag as much time again. Dragging along the moves doesn't, as
// that doesn't change them.
TEST_CASE(walk_while_dragging) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    size_t shoulder = TimedIndex(arm.shoulderAngle);
    SS.EditPose(hg, 1);
    CHECK_TRUE(G()->PoseEditing() == 1);

    // Dragging the tip at B, as by the mouse, with time enough to walk.
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.GW.pending.point = arm.tip;
    Vector from = PointAt(arm.tip), target = Reach(70, 50, 10, 8);
    for(int i = 1; i <= 20; i++) {
        SK.GetEntity(arm.tip)->PointForceTo(from.Plus(target.Minus(from).ScaledBy(i / 20.0)));
        SS.MarkGroupDirty(hg);
        SS.poseWalk.nextWalk = 0;
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    CHECK_TRUE(Solved());
    CHECK_TRUE(CloseTo(PointAt(arm.tip), target));
    // Both moves timed as B now is: the shoulder from 30 degrees to B in 2 s,
    // speeding up for 0.5 s, and from B to 100 in 3 s, speeding up for 1.5.
    CHECK_FALSE(SS.poseWalk.dirty);
    double b = Get(arm.shoulderAngle)->poseValue[1];
    CHECK_TRUE(fabs(b - 70) < 0.05);
    CHECK_EQ_EPS(SS.poseTiming.moves[0].peakSpeed[shoulder], (b - 30) / 1.5);
    CHECK_EQ_EPS(SS.poseTiming.moves[1].peakSpeed[shoulder], (100 - b) / 1.5);
    // The walk put everything back as the drag had it.
    CHECK_TRUE(G()->poseEditDrag);
    SS.poseWalk.dirty = true;
    SS.poseWalk.posesChanged = true;
    SS.poseWalk.nextWalk = 0;
    SS.UpdatePoseWalk();
    CHECK_FALSE(SS.poseWalk.dirty);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), target));
    CHECK_TRUE(G()->poseEditDrag);
    // And found what walking without the drag does.
    std::vector<int> dof = SS.poseWalk.segmentDof;
    std::vector<double> value = SS.poseTiming.values[shoulder];
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    SS.GW.pending.point = {};
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.segmentDof == dof);
    CHECK_TRUE(SS.poseTiming.values[shoulder].size() == value.size());
    for(size_t k = 0; k < value.size(); k++) {
        CHECK_EQ_EPS(SS.poseTiming.values[shoulder][k], value[k]);
    }

    // Too soon after the last walk, not yet; with nothing but S changed, not
    // at all.
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.GW.pending.point = arm.tip;
    SS.poseWalk.dirty = true;
    SS.poseWalk.posesChanged = true;
    SS.poseWalk.nextWalk = GetMilliseconds() + 100000;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.dirty);
    SS.poseWalk.nextWalk = 0;
    SS.poseWalk.posesChanged = false;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.dirty);
    SS.poseWalk.posesChanged = true;
    SS.UpdatePoseWalk();
    CHECK_FALSE(SS.poseWalk.dirty);
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    SS.GW.pending.point = {};
}

// Dragging something that changes the moves, not only where the group is
// along them, walks them again as it's done too, though no pose changes: as
// dragging the base of an arm, which nothing holds, swings its whole path.
// Moving along the moves by dragging doesn't, as they stay as they were.
TEST_CASE(walk_while_dragging_what_changes_the_moves) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.MovePoseTo(hg, 1.5));
    Retime();
    CHECK_FALSE(SS.PoseWalkOutOfDate());

    // Dragging the tip, which only moves S along the moves.
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.GW.pending.point = arm.tip;
    Vector from = PointAt(arm.tip);
    for(int i = 1; i <= 5; i++) {
        SK.GetEntity(arm.tip)->PointForceTo(from.Plus(Vector::From(0.1 * i, 0.1 * i, 0)));
        SS.MarkGroupDirty(hg);
        SS.poseWalk.nextWalk = 0;
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        CHECK_FALSE(SS.PoseWalkOutOfDate());
        CHECK_TRUE(SS.poseWalk.dirty);
    }
    CHECK_TRUE(fabs(G()->poseS - 1.5) > 1e-4);
    // And somewhere the walk didn't find it.
    SK.GetEntity(arm.tip)->PointForceTo(PointAt(arm.tip).Plus(Vector::From(1, 0, 0)));
    CHECK_TRUE(SS.PoseWalkOutOfDate());
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    SS.GW.pending.point = {};

    // With the base let go, where the base line starts swings the arm about
    // the shoulder, and so its whole path; which dragging it walks again.
    hEntity start = arm.baseLine.request().entity(1);
    std::vector<hConstraint> dragged;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && c.type == Constraint::Type::WHERE_DRAGGED &&
           c.ptA.request() == arm.baseLine.request()) {
            dragged.push_back(c.h);
        }
    }
    CHECK_TRUE(dragged.size() == 2);
    for(hConstraint hc : dragged) SK.constraint.RemoveById(hc);
    Retime();
    CHECK_FALSE(SS.PoseWalkOutOfDate());
    size_t tip = std::find(SS.poseWalk.points.begin(), SS.poseWalk.points.end(), arm.tip) -
                 SS.poseWalk.points.begin();
    CHECK_TRUE(tip < SS.poseWalk.points.size());
    Vector tipAtA = SS.poseWalk.pointsAt[tip][0];
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.GW.pending.point = start;
    from = PointAt(start);
    for(int i = 1; i <= 5; i++) {
        SK.GetEntity(start)->PointForceTo(from.Plus(Vector::From(0, -0.5 * i, 0)));
        SS.MarkGroupDirty(hg);
        SS.poseWalk.nextWalk = 0;
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        CHECK_FALSE(SS.poseWalk.dirty);
        CHECK_FALSE(SS.PoseWalkOutOfDate());
    }
    CHECK_TRUE(SS.poseWalk.pointsAt[tip][0].Minus(tipAtA).Magnitude() > 0.1);
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    SS.GW.pending.point = {};
}

// The arm moved by its joints to B, its tip going along a path that bends, and
// by its tip to C, along a straight line; its tip placed by its x and y. Both
// moves timed auto.
static Arm ArmByJointsThenTip() {
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, 40);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 2);
    DriveByTip(arm);
    Retime();
    return arm;
}

// Limits on how fast a point itself goes, and speeds up, time the moves that
// aren't typed: along a straight line, as quick as a trapezoid can go within
// both; along a path that bends, scaled so that where it's nearest either, it
// meets it. A move with its time typed keeps it, going past them.
TEST_CASE(point_limits_time_the_moves) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmByJointsThenTip();
    const auto &tm = SS.poseTiming;
    CHECK_TRUE(tm.points.size() == 1 && tm.points[0] == arm.tip);
    double d = Reach(100, 40, 10, 8).Minus(Reach(60, 60, 10, 8)).Magnitude();

    // At most 5 mm a second: to C, in a straight line, speeding up for a
    // quarter of the time, at 5 mm/s at the top.
    Group::PointMotion *pm = G()->AddPointMotion(arm.tip);
    CHECK_TRUE(pm != NULL);
    pm->maxSpeed = 5;
    Retime();
    CHECK_EQ_EPS(tm.moves[1].time, d / (5 * 0.75));
    CHECK_TRUE(tm.moves[1].why == SolveSpaceUI::MOVE_TIME_SPEED);
    CHECK_TRUE(tm.moves[1].limitedByPoint == arm.tip);
    CHECK_TRUE(Close(tm.moves[1].pointPeakSpeed[0], 5));
    // To B, by the joints, at 5 mm/s where it's fastest.
    CHECK_TRUE(Close(tm.moves[0].pointPeakSpeed[0], 5));
    CHECK_TRUE(tm.moves[0].limitedByPoint == arm.tip);

    // And speeding up at most 20 mm/s^2: to C, for 5 / 20 s, then at 5 mm/s.
    G()->AddPointMotion(arm.tip)->maxAccel = 20;
    Retime();
    CHECK_EQ_EPS(tm.moves[1].accel, 0.25);
    CHECK_EQ_EPS(tm.moves[1].time, d / 5 + 0.25);
    // To B, within both, and meeting one.
    double v = tm.moves[0].pointPeakSpeed[0], a = tm.moves[0].pointPeakAccel[0];
    CHECK_TRUE(v <= 5 * (1 + 1e-6) && a <= 20 * (1 + 1e-6));
    CHECK_TRUE(Close(std::max(v / 5, sqrt(a / 20)), 1));

    // Typed, as typed: to C in a second, faster than it may.
    G()->poseTime[2] = 1;
    Retime();
    CHECK_EQ_EPS(tm.moves[1].time, 1);
    CHECK_TRUE(tm.moves[1].pointPeakSpeed[0] > 5);
}

// In a move with its time typed, the top speed or the acceleration wanted of
// a point sets how long the move speeds up for: along a straight line, as for
// a dimension driving it; along a path that bends, as found by trying.
TEST_CASE(point_peak_found_by_trying) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmByJointsThenTip();
    hGroup hg = SS.GW.activeGroup;
    G()->poseTime[1] = 3;
    G()->poseTime[2] = 2;
    Retime();
    const auto &tm = SS.poseTiming;
    double d = Reach(100, 40, 10, 8).Minus(Reach(60, 60, 10, 8)).Magnitude(), lo, hi;

    // To C, going d in 2 s: at a top speed of 0.8 d a second, speeding up for
    // 2 - 1 / 0.8 s; which could be from d / 2 to d.
    CHECK_TRUE(SS.PosePointPeakCanBeSet(hg, 2, arm.tip));
    double ta = SS.PoseRampForPointPeak(hg, 2, arm.tip, /*accel=*/false, 0.8 * d, &lo, &hi);
    CHECK_TRUE(fabs(ta - 0.75) < 1e-6);
    CHECK_TRUE(Close(lo, d / 2) && Close(hi, d));

    // To B, by the joints: half way between the least and the most it could go
    // at the top, and then that's its top speed.
    CHECK_TRUE(SS.PoseRampForPointPeak(hg, 1, arm.tip, false, 1e9, &lo, &hi) < 0);
    CHECK_TRUE(lo > 0 && hi > lo);
    double want = (lo + hi) / 2;
    ta = SS.PoseRampForPointPeak(hg, 1, arm.tip, false, want, &lo, &hi);
    CHECK_TRUE(ta > 0 && ta <= 1.5);
    G()->poseAccel[1] = ta / 3;
    Retime();
    CHECK_EQ_EPS(tm.moves[0].time, 3);
    CHECK_TRUE(fabs(tm.moves[0].pointPeakSpeed[0] - want) < 1e-6 * want);
    // And twice the gentlest acceleration it could have.
    CHECK_TRUE(SS.PoseRampForPointPeak(hg, 1, arm.tip, true, 0, &lo, &hi) < 0);
    CHECK_TRUE(lo > 0);
    want = 2 * lo;
    ta = SS.PoseRampForPointPeak(hg, 1, arm.tip, true, want, &lo, &hi);
    CHECK_TRUE(ta > 0);
    G()->poseAccel[1] = ta / 3;
    Retime();
    CHECK_TRUE(fabs(tm.moves[0].pointPeakAccel[0] - want) < 1e-3 * want);

    // From the motion window, clicking the tip's top speed in the move to C.
    WindowsShown shown;
    TextGridWindow *mw = &SS.MW;
    CHECK_TRUE(SS.MovePoseTo(hg, 2));
    SS.MW.Show();
    int dims = FindRow(mw, "max speed"),
        row = FindRow(mw, SS.PosePointName(arm.tip, tm.pointDims[0]), dims);
    CHECK_TRUE(row > dims);
    int peakAt = (int)RowText(mw, dims).find("speed", RowText(mw, dims).find("max accel"));
    CHECK_TRUE(ClickAt(mw, row, peakAt));
    CHECK_TRUE(SS.MW.edit.meaning == TextWindow::Edit::POINT_PEAK_SPEED);
    SS.MW.EditControlDone(ssprintf("%.12g", 0.8 * d));
    CHECK_TRUE(fabs(G()->poseAccel[2] * 2 - 0.75) < 1e-6);

    // Not in a move timed auto.
    G()->poseTime[1] = 0;
    Retime();
    CHECK_FALSE(SS.PosePointPeakCanBeSet(hg, 1, arm.tip));
}

// Any point of the group can be followed in the motion window, as the tip of
// an arm moved only by its joints: from the property browser, with it
// selected. Limited there, the moves keep to it, bending as its path does;
// that's saved; and stopping following it forgets that.
TEST_CASE(follow_any_point) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    G()->poseTime[1] = 0;
    G()->poseTime[2] = 0;
    Retime();
    CHECK_TRUE(SS.poseTiming.points.empty());
    WindowsShown shown;
    TextGridWindow *tw = &SS.TW, *mw = &SS.MW;
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TW.Show();
    CHECK_TRUE(Click(tw, FindRow(tw, "(follow its motion"), "(follow its motion"));
    CHECK_TRUE(SS.GW.showMotionWindow);
    SS.GW.ClearSelection();
    Retime();
    CHECK_TRUE(SS.poseTiming.points.size() == 1 && SS.poseTiming.points[0] == arm.tip);
    CHECK_TRUE(SS.poseTiming.pointDims[0].empty());

    // Limited to 5 mm a second, which both moves then meet.
    SS.MW.Show();
    std::string name = SS.PosePointName(arm.tip, {});
    int dims = FindRow(mw, "max speed"), row = FindRow(mw, name, dims);
    CHECK_TRUE(row > dims);
    int limitAt = (int)RowText(mw, dims).find("max speed");
    CHECK_TRUE(ClickAt(mw, row, limitAt));
    CHECK_TRUE(SS.MW.edit.meaning == TextWindow::Edit::POINT_MAX_SPEED);
    SS.MW.EditControlDone("5");
    Retime();
    CHECK_TRUE(Close(SS.poseTiming.moves[0].pointPeakSpeed[0], 5));
    CHECK_TRUE(Close(SS.poseTiming.moves[1].pointPeakSpeed[0], 5));

    // Saved, and back.
    Platform::Path path = helper->GetAssetPath(__FILE__, "follow.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    const Group::PointMotion *pm = G()->PointMotionOf(arm.tip);
    CHECK_TRUE(pm && pm->follow && Close(pm->maxSpeed, 5));

    // Stopped following, and with that, its limit.
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TW.Show();
    CHECK_TRUE(Click(tw, FindRow(tw, "(stop following"), "(stop following"));
    CHECK_TRUE(G()->PointMotionOf(arm.tip) == NULL);
    SS.GW.ClearSelection();
}


// In pose mode, moving between the poses, a drag goes along the path that
// what's dragged takes: S moves to where the path comes nearest the mouse,
// and the group is solved there, as by going to it.
TEST_CASE(drag_along_the_path) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    SS.GW.scale = 20;
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    Retime();

    // Grabbing the tip, its path, as walked.
    SS.GW.orig.mouseOnButtonDown = SS.GW.ProjectPoint(PointAt(arm.tip));
    CHECK_TRUE(SS.GW.StartDraggingAlongPath(arm.tip));
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_ALONG_PATH);
    const std::vector<Vector> &path = SS.GW.pending.path;
    int steps = G()->PoseSteps();
    CHECK_TRUE((int)path.size() == 2 * steps + 1);
    // The mouse where the tip is at S = 1.3: S goes there, and the tip.
    int k = (int)round(1.3 * steps);
    double s = SS.GW.SAlongPath(SS.GW.ProjectPoint(path[k]), G()->poseS);
    CHECK_EQ_EPS(s, (double)k / steps);
    CHECK_TRUE(SS.MovePoseTo(hg, s));
    CHECK_TRUE(CloseTo(PointAt(arm.tip), path[k]));
    // Past the last pose, no further than it.
    Point2d end = SS.GW.ProjectPoint(path.back()),
            before = SS.GW.ProjectPoint(path[path.size() - 2]);
    s = SS.GW.SAlongPath(end.Plus(end.Minus(before).ScaledBy(10)), G()->poseS);
    CHECK_EQ_EPS(s, 2);
    SS.GW.ClearPending(false);

    // Grabbing the second link a quarter of the way along it, from the elbow:
    // the path of that place on it.
    hEntity link = arm.tip.request().entity(0);
    Point2d a = SS.GW.ProjectPoint(PointAt(arm.elbow)), b = SS.GW.ProjectPoint(PointAt(arm.tip));
    SS.GW.orig.mouseOnButtonDown = a.Plus(b.Minus(a).ScaledBy(0.25));
    CHECK_TRUE(SS.GW.StartDraggingAlongPath(link));
    const auto &walk = SS.poseWalk;
    size_t ie = std::find(walk.points.begin(), walk.points.end(), arm.elbow) - walk.points.begin(),
           it = std::find(walk.points.begin(), walk.points.end(), arm.tip) - walk.points.begin();
    for(size_t j = 0; j < SS.GW.pending.path.size(); j += 7) {
        Vector at = walk.pointsAt[ie][j].Plus(
            walk.pointsAt[it][j].Minus(walk.pointsAt[ie][j]).ScaledBy(0.25));
        CHECK_TRUE(CloseTo(SS.GW.pending.path[j], at));
    }
    SS.GW.ClearPending(false);

    // Not what doesn't move with S, like the base; nor while editing a pose.
    CHECK_FALSE(SS.GW.StartDraggingAlongPath(arm.baseLine.request().entity(1)));
    SS.EditPose(hg, 1);
    CHECK_FALSE(SS.GW.StartDraggingAlongPath(arm.tip));
    SS.StopPoseEdit(hg);
}

// Along a path that doubles back on itself, the place nearest the mouse is
// found from where S is, not from wherever else the path comes as near.
TEST_CASE(drag_along_a_path_that_doubles_back) {
    CHECK_LOAD("workplane.slvs");
    TimedArm();
    SS.GW.scale = 20;
    int steps = G()->PoseSteps();
    std::vector<Vector> path;
    for(int k = 0; k <= 2 * steps; k++) {
        double x = (k <= steps) ? k : 2 * steps - k;
        path.push_back(Vector::From(x, 0, 0));
    }
    SS.GW.pending.path = path;
    Point2d mp = SS.GW.ProjectPoint(Vector::From(0.75 * steps, 0, 0));
    CHECK_EQ_EPS(SS.GW.SAlongPath(mp, 0.6), 0.75);
    CHECK_EQ_EPS(SS.GW.SAlongPath(mp, 1.4), 1.25);
    SS.GW.pending.path.clear();
}

// Blending the moves at a pose between two, as Lloyd and Hayward do: the move
// from B starts while the move to B is still slowing down, by a fraction of
// the shorter of the time the one slows down for and the other speeds up for;
// here, all of the half second the move to B slows down for, which takes that
// much off the time of the moves.
TEST_CASE(blend_overlaps_the_moves) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    CHECK_EQ_EPS(SS.PoseTimelineLength(hg), 5);
    CHECK_EQ_EPS(SS.poseTiming.blend[1], 0);

    G()->poseBlend[1] = 1;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_EQ_EPS(SS.poseTiming.blend[1], 0.5);
    CHECK_EQ_EPS(SS.PoseTimelineLength(hg), 4.5);
    CHECK_EQ_EPS(SS.poseTiming.start[1], 1.5);
    // Blended in the joints, which drive both moves.
    const auto &joints = SS.poseTiming.joints;
    CHECK_TRUE(std::find(joints.begin(), joints.end(), arm.shoulderAngle) != joints.end());
    CHECK_TRUE(std::find(joints.begin(), joints.end(), arm.elbowAngle) != joints.end());

    G()->poseBlend[1] = 0.5;
    Retime();
    CHECK_EQ_EPS(SS.poseTiming.blend[1], 0.25);
    CHECK_EQ_EPS(SS.PoseTimelineLength(hg), 4.75);

    // Kept with the file.
    Platform::Path path = helper->GetAssetPath(__FILE__, "blend.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    Platform::RemoveFile(path);
    CHECK_EQ_EPS(G()->poseBlend[1], 0.5);
}

// Through the blend, the joints go smoothly from the one move to the other:
// where it starts as the move to B, where it ends as the move from B, and the
// speed of each without a jump at either end, an S-curve. In between, they're
// not where the moves would have them, nor at B.
TEST_CASE(blend_is_smooth) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    size_t i = TimedIndex(arm.shoulderAngle), j = TimedIndex(arm.elbowAngle);
    const double e = 1e-6;
    // Not blended: the move to B just after it starts slowing down, at 1.5 s,
    // and the move from B as it stops speeding up, at 2 s + 0.5 s. Very near
    // the ends of the blend, where it adds next to nothing, if smoothly.
    const double near = 1e-8;
    SolveSpaceUI::PoseTrajectory alone = SS.PoseCurves(hg, { 1.5 + near, 2.5 - near });
    G()->poseBlend[1] = 1;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    // Blended, where the blend starts and ends, the joints speed up and slow
    // down as the one move does there, and as the other: the blend adds
    // nothing to how fast they do, which would jump if it did.
    SolveSpaceUI::PoseTrajectory edges = SS.PoseCurves(hg, { 1.5 + near, 2.0 - near });
    for(size_t d : { i, j }) {
        CHECK_TRUE(fabs(edges.accel[d][0] - alone.accel[d][0]) < 1e-4);
        CHECK_TRUE(fabs(edges.accel[d][1] - alone.accel[d][1]) < 1e-4);
    }
    for(double edge : { 1.5, 2.0 }) {
        SolveSpaceUI::PoseTrajectory tr = SS.PoseCurves(hg, { edge - e, edge + e });
        for(size_t d : { i, j }) {
            CHECK_TRUE(fabs(tr.value[d][0] - tr.value[d][1]) < 1e-4);
            CHECK_TRUE(fabs(tr.speed[d][0] - tr.speed[d][1]) < 1e-3);
        }
    }
    // At 1.75 s, half way: the move to B is at 0.25 s from stopping, and the
    // move from B 0.25 s from starting, each a quarter of the way through
    // its ramp, and they're blended half and half.
    SolveSpaceUI::PoseTrajectory tr = SS.PoseCurves(hg, { 1.75 });
    // Going 30 degrees in 2 s, speeding up for 0.5 s, at 1 / 0.75 of the move
    // a second squared; then 40 degrees in 3 s, speeding up for 1.5 s, at
    // 1 / 2.25.
    double toB = 30 + 30 * (1 - (1 / 0.75) * 0.25 * 0.25 / 2),
           fromB = 60 + 40 * ((1 / 2.25) * 0.25 * 0.25 / 2);
    CHECK_EQ_EPS(tr.value[i][0], (toB + fromB) / 2);
    CHECK_TRUE(fabs(tr.value[i][0] - 60) > 0.1);
}

// Played a frame at a time, as the timer goes off: each to where the moves
// have it at the time played to, through the blend too, just as moving there
// puts it; solved with the Jacobian as the equations are evaluated, which is
// put back as it was; and the sketch made only by the frame, with nothing
// left to make it again after, which drew it again as it was, every frame.
TEST_CASE(played_a_frame_at_a_time) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    G()->poseBlend[1] = 1;
    Retime();
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    SS.posePlay.speed = 1;
    SS.posePlay.loop = false;
    SS.TogglePosePlay(hg);
    CHECK_TRUE(SS.posePlay.playing && SS.posePlay.timer);
    std::vector<std::pair<double, Vector>> played;
    int frames = 0;
    while(SS.posePlay.playing && frames < 200) {
        // A tenth of a second on.
        SS.posePlay.lastMillis -= 100;
        SS.posePlay.timer->onTimeout();
        frames++;
        CHECK_FALSE(SS.sys.jacobianByAD);
        CHECK_FALSE(SS.scheduledGenerateAll);
        CHECK_TRUE(Solved());
        CHECK_TRUE(Near(PointAt(arm.tip), Reach(Get(arm.shoulderAngle)->valA,
                                                Get(arm.elbowAngle)->valA, 10, 8)));
        played.push_back({ SS.posePlay.time, PointAt(arm.tip) });
    }
    CHECK_TRUE(frames > 30 && frames < 200 && !SS.posePlay.playing);
    // From where it started, as it was played.
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    for(const auto &frame : played) {
        CHECK_TRUE(SS.MovePoseToTime(hg, frame.first));
        CHECK_TRUE(PointAt(arm.tip).Equals(frame.second, 1e-12));
    }
}

// Played to a time in the blend, the group is held there by the joints, at
// what the blend says; and moving S lets go of it.
TEST_CASE(blend_holds_by_the_joints) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    G()->poseBlend[1] = 1;
    Retime();
    CHECK_TRUE(SS.MovePoseToTime(hg, 1.8));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->poseBlendAt == 1);
    CHECK_EQ_EPS(SS.PoseTimeNow(hg), 1.8);
    SolveSpaceUI::PoseTrajectory tr = SS.PoseCurves(hg, { 1.8 });
    double shoulder = tr.value[TimedIndex(arm.shoulderAngle)][0],
           elbow = tr.value[TimedIndex(arm.elbowAngle)][0];
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, shoulder);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, elbow);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(shoulder, elbow, 10, 8)));
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(G()->poseBlendAt == 0);
}

// The arm of move_by_tool_position, with its tip followed, and the move to C
// made along a line by the tip's position: the move to B by the joints, 2 s,
// slowing down for half a second, and the move to C, 3 s, speeding up to half
// way; or the other way round, by the tip from C to B, then by the joints to
// A. Blended at B by all that the move by the joints slows down for, or speeds
// up for: the overlap is the same both ways.
struct BlendedArm {
    Arm         arm;
    double      total;
};
static BlendedArm ArmBlendedAtB(bool backward, double blend, bool typed = true) {
    BlendedArm b = {};
    StubUndoMenus();
    double first[2] = { 30, 45 }, last[2] = { 100, 40 };
    if(backward) std::swap(first, last);
    b.arm = MakeArm(first[0], first[1], 10, 8);
    AddTipCoordinates(&b.arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(b.arm.shoulderAngle, 60);
    SetValue(b.arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(b.arm.shoulderAngle, last[0]);
    SetValue(b.arm.elbowAngle, last[1]);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    // The move by the tip: from B to C, or from C to B.
    SS.MovePoseTo(hg, backward ? 0.5 : 1.5);
    DriveByTip(b.arm);
    int byJoints = backward ? 2 : 1, byTip = backward ? 1 : 2;
    if(typed) {
        G()->poseTime[byJoints] = 2;
        G()->poseTime[byTip] = 3;
        G()->poseAccel[byTip] = 0.5;
    } else {
        // Or as quick as the joints' limits allow, and the tip's: the move by
        // the tip then speeds up for less than it would by the joints.
        for(hConstraint hc : { b.arm.shoulderAngle, b.arm.elbowAngle }) {
            Get(hc)->maxSpeed = 40;
            Get(hc)->maxAccel = 30;
        }
        for(hConstraint hc : { b.arm.tipX, b.arm.tipY }) {
            Get(hc)->maxSpeed = 4;
            Get(hc)->maxAccel = 40;
        }
    }
    G()->poseBlend[1] = blend;
    SS.MovePoseTo(hg, 0);
    Retime();
    b.total = SS.PoseTimelineLength(hg);
    return b;
}

// A blend between a move by the joints and one along a line is timed as if
// both were made by the joints, so it's the same whichever way they go: the
// joints, and so the tip, go along the same path backward as forward, at each
// time from the end as at that time from the start.
TEST_CASE(blend_same_path_both_ways) {
    for(bool typed : { true, false }) {
        CHECK_LOAD("workplane.slvs");
        BlendedArm forward = ArmBlendedAtB(/*backward=*/false, 1, typed);
        hGroup hg = SS.GW.activeGroup;
        CHECK_TRUE(SS.PoseTimingReady(hg));
        double overlap = SS.poseTiming.blend[1], blendStart = SS.poseTiming.start[1];
        CHECK_TRUE(overlap > 0);
        if(typed) {
            CHECK_EQ_EPS(overlap, 0.5);
            CHECK_EQ_EPS(forward.total, 4.5);
        } else {
            // Timed as the move by the tip would be by the joints, which speed
            // up for longer than the tip lets it.
            CHECK_TRUE(overlap > SS.poseTiming.moves[1].accel * 2);
        }
        CHECK_TRUE(SS.poseTiming.joints.size() == 2);
        // All the way along, and into the blend, through it, and out: just
        // inside its ends, which, timed the other way, may round to just
        // outside, where the curve of the move is as the walk sampled it, a
        // little off the blend, which is solved.
        std::vector<double> times, inBlend;
        for(int k = 0; k <= 90; k++) times.push_back(forward.total * k / 90);
        for(double f : { 1e-6, 0.1, 0.25, 0.5, 0.75, 0.9, 1 - 1e-6 }) {
            inBlend.push_back(blendStart + f * overlap);
            times.push_back(inBlend.back());
        }
        SolveSpaceUI::PoseTrajectory there = SS.PoseCurves(hg, times);
        size_t si = TimedIndex(forward.arm.shoulderAngle),
               ei = TimedIndex(forward.arm.elbowAngle);
        std::vector<Vector> tipThere;
        for(double t : inBlend) {
            CHECK_TRUE(SS.MovePoseToTime(hg, t));
            CHECK_TRUE(Solved());
            tipThere.push_back(PointAt(forward.arm.tip));
        }
        // The tip cuts the corner at B.
        CHECK_TRUE(SS.poseTiming.blendMiss[1].size() == SS.poseTiming.points.size());
        double miss = 0;
        for(double m : SS.poseTiming.blendMiss[1]) miss = max(miss, m);
        CHECK_TRUE(miss > 0.01);

        CHECK_LOAD("workplane.slvs");
        BlendedArm backward = ArmBlendedAtB(/*backward=*/true, 1, typed);
        hg = SS.GW.activeGroup;
        CHECK_TRUE(SS.PoseTimingReady(hg));
        CHECK_EQ_EPS(SS.poseTiming.blend[1], overlap);
        CHECK_EQ_EPS(backward.total, forward.total);
        std::vector<double> fromEnd;
        for(double t : times) fromEnd.push_back(backward.total - t);
        SolveSpaceUI::PoseTrajectory back = SS.PoseCurves(hg, fromEnd);
        size_t sb = TimedIndex(backward.arm.shoulderAngle),
               eb = TimedIndex(backward.arm.elbowAngle);
        for(size_t k = 0; k < times.size(); k++) {
            CHECK_TRUE(fabs(back.value[sb][k] - there.value[si][k]) < 1e-6);
            CHECK_TRUE(fabs(back.value[eb][k] - there.value[ei][k]) < 1e-6);
        }
        for(size_t k = 0; k < inBlend.size(); k++) {
            CHECK_TRUE(SS.MovePoseToTime(hg, backward.total - inBlend[k]));
            CHECK_TRUE(Solved());
            CHECK_TRUE(PointAt(backward.arm.tip).Minus(tipThere[k]).Magnitude() < 1e-6);
        }
    }
}

// A demonstration of blending, kept as a file to open: the arm of
// move_by_tool_position, from A to B by its joints, from B to C along a line
// by its tip, and from C to D by its joints again, each along an S-curve,
// blended at B and at C by all of the shorter of their ramps, in pose mode at
// A, with the motion window's times typed. Opened, it's as it was made.
TEST_CASE(blend_demo) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, 40);
    SS.TeachPose(hg, 2);
    SetValue(arm.shoulderAngle, 150);
    SetValue(arm.elbowAngle, 20);
    SS.TeachPose(hg, 3);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 1.5);
    DriveByTip(arm);
    G()->poseTime[1] = 2;
    G()->poseTime[2] = 3;
    G()->poseTime[3] = 2;
    G()->poseBlend[1] = 1;
    G()->poseBlend[2] = 1;
    // Along S-curves, all of them.
    for(int to = 1; to <= 3; to++) G()->poseJerk[to] = 1;
    SS.MovePoseTo(hg, 0);
    Retime();
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(SS.PoseTimelineLength(hg), 6);
    CHECK_SAVE("blend_demo.slvs");

    CHECK_LOAD("blend_demo.slvs");
    hg = SS.GW.activeGroup;
    CHECK_TRUE(G()->PoseModeActive());
    CHECK_EQ_EPS(G()->poseBlend[1], 1);
    CHECK_EQ_EPS(SS.PoseTimelineLength(hg), 6);
    for(double t : { 1.75, 3.0, 4.75 }) {
        CHECK_TRUE(SS.MovePoseToTime(hg, t));
        CHECK_TRUE(Solved());
    }

    // The motion window's plots go along the moves in time, through the
    // blends once, not back over them.
    WindowsShown shown;
    SS.MW.Show();
    CHECK_TRUE(SS.MW.curveTime.size() > 100);
    for(size_t k = 1; k < SS.MW.curveTime.size(); k++) {
        CHECK_TRUE(SS.MW.curveTime[k] >= SS.MW.curveTime[k - 1]);
    }
    CHECK_TRUE(SS.MW.curveTime.back() <= 6 + 1e-6);
}

// The plots through a blend are as the motion is: the acceleration plotted of
// each dimension and point is as solving the sketch at many times through the
// blend, and finding it from those, gives, within a hundredth or two of the
// most there.
TEST_CASE(blend_plots_as_solved) {
    CHECK_LOAD("blend_demo.slvs");
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(SS.poseTiming.blendWindows[1].solved);
    std::vector<double> times;
    for(int k = 0; k <= 100; k++) times.push_back(1.505 + 0.49 * k / 100);
    SolveSpaceUI::PoseTrajectory plotted = SS.PoseCurves(hg, times),
                                 solved = SS.SamplePoseTrajectory(hg, 4000);
    size_t dims = plotted.dims.size(), points = plotted.points.size();
    std::vector<double> worst(dims + points, 0), most(dims + points, 0);
    for(size_t i = 0; i < times.size(); i++) {
        size_t at = 1;
        while(at + 2 < solved.time.size() && solved.time[at] < times[i]) at++;
        double h1 = solved.time[at] - solved.time[at - 1],
               h2 = solved.time[at + 1] - solved.time[at];
        for(size_t d = 0; d < dims; d++) {
            const std::vector<double> &y = solved.value[d];
            double a = ((y[at + 1] - y[at]) / h2 - (y[at] - y[at - 1]) / h1) / ((h1 + h2) / 2);
            worst[d] = max(worst[d], fabs(a - plotted.accel[d][i]));
            most[d] = max(most[d], fabs(a));
        }
        for(size_t d = 0; d < points; d++) {
            double a = solved.pointAccel[d][at];
            worst[dims + d] = max(worst[dims + d], fabs(a - plotted.pointAccel[d][i]));
            most[dims + d] = max(most[dims + d], fabs(a));
        }
    }
    for(size_t d = 0; d < worst.size(); d++) {
        CHECK_TRUE(worst[d] < 0.02 * max(1.0, most[d]));
    }
}

// All that's found of the blends, as numbers, in order, to compare.
static std::vector<double> BlendsFound() {
    const auto &tm = SS.poseTiming;
    std::vector<double> v;
    auto add = [&](double x) { v.push_back(x); };
    auto addPoint = [&](Vector p) { add(p.x); add(p.y); add(p.z); };
    for(const auto &bw : tm.blendWindows) {
        add(bw.solved); add(bw.t0); add(bw.h);
        add(bw.beforeFrom); add(bw.beforeTo); add(bw.afterFrom); add(bw.afterTo);
        for(const auto *rows : { &bw.before, &bw.after, &bw.value }) {
            add((double)rows->size());
            for(const auto &row : *rows) for(double x : row) add(x);
        }
        for(const auto &row : bw.where) for(Vector p : row) addPoint(p);
        for(const auto *row : { &bw.peakSpeed, &bw.peakAccel, &bw.pointPeakSpeed,
                                &bw.pointPeakAccel }) {
            add((double)row->size());
            for(double x : *row) add(x);
        }
    }
    for(const auto &miss : tm.blendMiss) for(double x : miss) add(x);
    for(const auto *row : { &tm.peakSpeed, &tm.peakAccel, &tm.pointPeakSpeed,
                            &tm.pointPeakAccel }) {
        for(double x : *row) add(x);
    }
    for(const auto &path : SS.posePreview.blendPaths) {
        add((double)path.size());
        for(Vector p : path) addPoint(p);
    }
    return v;
}

static bool SameBlends(const std::vector<double> &a, const std::vector<double> &b, double tol) {
    if(a.size() != b.size()) return false;
    for(size_t i = 0; i < a.size(); i++) {
        if(std::isnan(a[i]) && std::isnan(b[i])) continue;
        if(!(fabs(a[i] - b[i]) <= tol * (1 + fabs(a[i])))) return false;
    }
    return true;
}

// What's found of each blend is kept with all that it's found from, and used
// again only while that's the same: walked again with nothing changed, it's as
// it was, and no blend is solved through again, nor after the motion tools
// walk the moves otherwise; after a pose's value changes, it's as walking from
// nothing finds it; and while a pose is edited, the blend away from it is as
// it was, and the one next to it found again, as walking from nothing would.
TEST_CASE(blends_kept_while_unchanged) {
    CHECK_LOAD("blend_demo.slvs");
    StubUndoMenus();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(SS.poseTiming.points[0]);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    auto walk = [&](bool fromNothing) {
        if(fromNothing) SS.ForgetPoseWalkCache();
        SS.poseWalk.dirty = true;
        SS.UpdatePoseWalk();
    };
    walk(/*fromNothing=*/true);
    CHECK_TRUE(SS.poseTiming.blendWindows[1].solved);
    CHECK_TRUE(SS.poseTiming.blendWindows[2].solved);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 2);
    CHECK_TRUE(!SS.posePreview.blendPaths.empty());
    std::vector<double> found = BlendsFound();
    walk(/*fromNothing=*/false);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 0);
    CHECK_TRUE(SameBlends(BlendsFound(), found, 0));
    SolveSpaceUI::PoseWalkResult result;
    CHECK_TRUE(SS.WalkPoseWith(hg, {}, &result));
    walk(/*fromNothing=*/false);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 0);
    CHECK_TRUE(SameBlends(BlendsFound(), found, 0));

    // A value of the pose between the two blends.
    Constraint *driver = NULL;
    for(Constraint &c : SK.constraint) {
        if(c.group == hg && c.HasAllPoses() && c.TimedStateIn(3) == Constraint::POSE_DRIVES &&
           c.IsJointAngle()) {
            driver = &c;
        }
    }
    CHECK_TRUE(driver != NULL);
    hConstraint hd = driver->h;
    double was = driver->poseValue[2];
    driver->poseValue[2] = was + 5;
    walk(/*fromNothing=*/false);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 2);
    std::vector<double> changed = BlendsFound();
    CHECK_TRUE(!SameBlends(changed, found, 1e-9));
    walk(/*fromNothing=*/true);
    CHECK_TRUE(SameBlends(BlendsFound(), changed, 0));
    SK.GetConstraint(hd)->poseValue[2] = was;
    walk(/*fromNothing=*/false);
    CHECK_TRUE(SameBlends(BlendsFound(), found, 1e-9));

    // And while the last pose is edited, which only the move into it, and
    // so only the blend at the pose before, is found from.
    SS.EditPose(hg, 3);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->PoseEditing() == 3);
    walk(/*fromNothing=*/false);
    std::vector<double> editing = BlendsFound();
    SK.GetConstraint(hd)->poseValue[3] += 5;
    walk(/*fromNothing=*/false);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 1);
    std::vector<double> edited = BlendsFound();
    CHECK_TRUE(!SameBlends(edited, editing, 1e-9));
    walk(/*fromNothing=*/true);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 2);
    CHECK_TRUE(SameBlends(BlendsFound(), edited, 1e-9));
}

// Nor for a pose being edited, another edited instead, or done with, with
// nothing changed: the blends are found from the same, however the walk then
// goes, which done with, is walked again, all of it.
TEST_CASE(blends_kept_through_editing_a_pose) {
    CHECK_LOAD("blend_demo.slvs");
    StubUndoMenus();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    SS.ForgetPoseWalkCache();
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.blendsSolved == 2);
    std::vector<double> found = BlendsFound();
    // Each walked as it's done, as it's generated again.
    SS.EditPose(hg, 1);
    CHECK_TRUE(G()->PoseEditing() == 1 && !SS.poseWalk.dirty);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 0);
    SS.EditPose(hg, 2);
    CHECK_TRUE(G()->PoseEditing() == 2 && !SS.poseWalk.dirty);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 0);
    SS.StopPoseEdit(hg);
    CHECK_TRUE(G()->PoseEditing() < 0 && !SS.poseWalk.dirty);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 0);
    CHECK_TRUE(SameBlends(BlendsFound(), found, 1e-9));
}

// And so with a value that isn't a number among all that they're found from,
// as a plain angle that only measures was taught at a pose where its lines
// were parallel: walked again with nothing changed, no blend is solved through
// again, where each was, every time, a second or two of a big sketch. While
// the group's dragged, they're kept as they were if that's all as it was; but
// if not, put off, the moves shown without them, the walk left to be done
// again; and once the drag's done, found, as walking from nothing finds them.
TEST_CASE(blends_kept_with_a_value_not_a_number_and_put_off_while_dragged) {
    CHECK_LOAD("blend_demo.slvs");
    StubUndoMenus();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(SS.poseTiming.points[0]);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    std::vector<hEntity> lines;
    for(const Entity &e : SK.entity) {
        if(e.group == hg && e.type == Entity::Type::LINE_SEGMENT) lines.push_back(e.h);
    }
    CHECK_TRUE(lines.size() >= 2);
    hConstraint fan = AddConstraint(Constraint::Type::ANGLE, {}, {}, lines[0], lines[1], 0);
    int n = G()->PoseCount(), all = (1 << n) - 1;
    Constraint *c = SK.GetConstraint(fan);
    c->reference = true;
    c->poseTaught = c->poseFree = all;
    for(int i = 0; i < n; i++) c->poseValue[i] = 10 * i;
    c->poseValue[n - 1] = NAN;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    auto walk = [&](bool fromNothing) {
        if(fromNothing) SS.ForgetPoseWalkCache();
        SS.poseWalk.dirty = true;
        SS.poseWalk.posesChanged = true;
        SS.poseWalk.nextWalk = 0;
        SS.UpdatePoseWalk();
    };
    walk(/*fromNothing=*/true);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 2);
    std::vector<double> found = BlendsFound();
    walk(/*fromNothing=*/false);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 0);
    CHECK_TRUE(SameBlends(BlendsFound(), found, 0));

    // Dragged, nothing they're found from changed: as they were.
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    walk(/*fromNothing=*/false);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 0 && !SS.poseWalk.dirty);
    CHECK_TRUE(SS.poseTiming.blendWindows[1].solved && SS.poseTiming.blendWindows[2].solved);
    CHECK_TRUE(SameBlends(BlendsFound(), found, 0));
    // A value of the pose between the two blends changed: put off.
    Constraint *driver = NULL;
    for(Constraint &dc : SK.constraint) {
        if(dc.group == hg && dc.HasAllPoses() && dc.TimedStateIn(3) == Constraint::POSE_DRIVES &&
           dc.IsJointAngle()) {
            driver = &dc;
        }
    }
    CHECK_TRUE(driver != NULL);
    driver->poseValue[2] += 5;
    walk(/*fromNothing=*/false);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 0 && SS.poseWalk.dirty);
    CHECK_FALSE(SS.poseTiming.blendWindows[1].solved || SS.poseTiming.blendWindows[2].solved);
    CHECK_TRUE(SS.posePreview.blendPaths.empty());
    // The drag done: found.
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    walk(/*fromNothing=*/false);
    CHECK_TRUE(SS.poseWalk.blendsSolved == 2 && !SS.poseWalk.dirty);
    CHECK_TRUE(SS.poseTiming.blendWindows[1].solved && SS.poseTiming.blendWindows[2].solved);
    CHECK_TRUE(!SS.posePreview.blendPaths.empty());
    std::vector<double> after = BlendsFound();
    CHECK_TRUE(!SameBlends(after, found, 1e-9));
    walk(/*fromNothing=*/true);
    CHECK_TRUE(SameBlends(BlendsFound(), after, 0));
}

// A blend goes faster, and speeds up and slows down harder, than either move
// does alone: so it's held to the limits too, and shown over them, in red.
// The longer it overlaps, the gentler; more than all that either move speeds
// up or slows down for, up to half of either move.
TEST_CASE(blend_within_limits) {
    CHECK_LOAD("blend_demo.slvs");
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    hConstraint shoulder = SS.poseTiming.joints[0];
    size_t i = TimedIndex(shoulder);
    // The most in any move counts the blends.
    const auto &moves = SS.poseTiming.moves;
    double inBlend = SS.poseTiming.blendWindows[1].peakAccel[i], most = 0;
    for(const auto &m : moves) most = max(most, m.peakAccel[i]);
    for(int at : { 1, 2 }) most = max(most, SS.poseTiming.blendWindows[at].peakAccel[i]);
    CHECK_TRUE(inBlend > 0);
    CHECK_EQ_EPS(SS.poseTiming.peakAccel[i], most);

    // Over its limit, in the blend, which says so, in red.
    Get(shoulder)->maxAccel = 0.9 * inBlend;
    Retime();
    WindowsShown shown;
    TextGridWindow *mw = &SS.MW;
    SS.MW.Show();
    // On a row of its own, in the notes below everything that can be clicked,
    // and not between the moves; the move into it with the blend in red.
    int toB = FindRow(mw, "A to B");
    CHECK_TRUE(toB >= 0);
    CHECK_TRUE(RowText(mw, toB).find("over its") == std::string::npos);
    int toC = FindRow(mw, "B to C", toB);
    CHECK_TRUE(toC == toB + 1);
    int atB = FindRow(mw, "blending at B", toC);
    CHECK_TRUE(atB > toC);
    CHECK_TRUE(RowText(mw, atB).find("over its") != std::string::npos);

    // Longer, gentler: twice the shorter of the ramps.
    G()->poseBlend[1] = 2;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_EQ_EPS(SS.poseTiming.blend[1], 1);
    CHECK_TRUE(SS.poseTiming.blendWindows[1].solved);
    CHECK_TRUE(SS.poseTiming.blendWindows[1].peakAccel[i] < inBlend);
}

// The blend at a pose counts in both of the moves either side of it, which
// each go on through it, as it counts in any: listed so, for the move, as it
// is in any. It counted only in any, and the move showed its own alone.
TEST_CASE(blend_peaks_in_the_moves_either_side) {
    CHECK_LOAD("blend_demo.slvs");
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    const auto &tm = SS.poseTiming;
    hConstraint shoulder = tm.joints[0];
    size_t i = TimedIndex(shoulder);
    const auto &atB = tm.blendWindows[1], &atC = tm.blendWindows[2];
    CHECK_TRUE(atB.solved && atC.solved);
    CHECK_EQ_EPS(tm.moves[0].blendPeakAccel[i], atB.peakAccel[i]);
    CHECK_EQ_EPS(tm.moves[1].blendPeakAccel[i], max(atB.peakAccel[i], atC.peakAccel[i]));
    CHECK_EQ_EPS(tm.moves[2].blendPeakAccel[i], atC.peakAccel[i]);
    CHECK_EQ_EPS(tm.moves[0].blendPeakSpeed[i], atB.peakSpeed[i]);
    // More than the move's own, which a typed peak sets, and is kept apart.
    CHECK_TRUE(atB.peakAccel[i] > tm.moves[0].peakAccel[i] + 1);
    double most = 0;
    for(const auto &m : tm.moves) most = max(most, max(m.peakAccel[i], m.blendPeakAccel[i]));
    CHECK_EQ_EPS(tm.peakAccel[i], most);

    // Listed so in A to B, the move chosen, from the first pose.
    WindowsShown shown;
    SS.MW.Show();
    CHECK_TRUE(FindRow(&SS.MW, "in A to B") >= 0);
    int row = FindRow(&SS.MW, ssprintf("   c%03x-", shoulder.v));
    CHECK_TRUE(row >= 0);
    std::string text = RowText(&SS.MW, row);
    double inMove = max(tm.moves[0].peakAccel[i], tm.moves[0].blendPeakAccel[i]);
    CHECK_TRUE(text.find(ssprintf("%.1f", inMove)) != std::string::npos);
    CHECK_TRUE(text.find(ssprintf("%.1f", tm.moves[0].peakAccel[i])) == std::string::npos);
}

// Moves timed auto are slowed for what goes past a limit in the blend at
// either end, as for what would in the move: so nothing's past one, and what
// set each says it was the blend. Typed, they're as typed, and past it still.
// They weren't, and the move said it was set by its own limit beside the
// blend past it in red.
TEST_CASE(blend_slows_moves_timed_auto) {
    CHECK_LOAD("blend_demo.slvs");
    StubUndoMenus();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    const auto &tm = SS.poseTiming;
    int n = G()->PoseCount();
    std::vector<double> typed;
    for(int to = 1; to < n; to++) {
        typed.push_back(G()->poseTime[to]);
        G()->poseTime[to] = 0;
    }
    for(hConstraint hc : tm.joints) {
        Get(hc)->maxSpeed = 40;
        Get(hc)->maxAccel = 60;
    }
    std::vector<double> blends(G()->poseBlend, G()->poseBlend + n);
    for(int i = 0; i < n; i++) G()->poseBlend[i] = 0;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    std::vector<double> unblended;
    for(const auto &m : tm.moves) unblended.push_back(m.time);

    for(int i = 0; i < n; i++) G()->poseBlend[i] = blends[i];
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    // Nothing past a limit, in any move or blend.
    auto pastAny = [&]() {
        bool past = false;
        for(size_t i = 0; i < tm.dims.size(); i++) {
            const Constraint *c = Get(tm.dims[i]);
            if(c->maxSpeed > 0 && tm.peakSpeed[i] > c->maxSpeed * (1 + 1e-6)) past = true;
            if(c->maxAccel > 0 && tm.peakAccel[i] > c->maxAccel * (1 + 1e-6)) past = true;
        }
        return past;
    };
    CHECK_FALSE(pastAny());
    // Some slowed for a blend, more than for themselves.
    int slowed = 0;
    for(size_t k = 0; k < tm.moves.size(); k++) {
        const auto &m = tm.moves[k];
        if(m.why != SolveSpaceUI::MOVE_TIME_BLEND_SPEED &&
           m.why != SolveSpaceUI::MOVE_TIME_BLEND_ACCEL) continue;
        slowed++;
        CHECK_TRUE(m.blendAt == (int)k || m.blendAt == (int)k + 1);
        CHECK_TRUE(m.time > unblended[k] * (1 + 1e-6));
        CHECK_TRUE(m.limitedBy.v != 0);
    }
    CHECK_TRUE(slowed > 0);
    // Said so, as what set it.
    {
        WindowsShown shown;
        SS.MW.Show();
        CHECK_TRUE(FindRow(&SS.MW, ": accel limit of ") >= 0 ||
                   FindRow(&SS.MW, ": speed limit of ") >= 0);
    }

    // Walked again, all as it was, it's slowed at once, and no blend's
    // solved again.
    std::vector<double> times;
    for(const auto &m : tm.moves) times.push_back(m.time);
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.blendsSolved == 0);
    CHECK_TRUE(tm.moves.size() == times.size());
    for(size_t k = 0; k < times.size(); k++) CHECK_EQ_EPS(tm.moves[k].time, times[k]);
    CHECK_FALSE(pastAny());

    // Typed, each as it was, they're as typed, past it.
    for(int to = 1; to < n; to++) G()->poseTime[to] = typed[to - 1];
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    for(size_t k = 0; k < tm.moves.size(); k++) {
        CHECK_TRUE(tm.moves[k].why == SolveSpaceUI::MOVE_TIME_TYPED);
        CHECK_EQ_EPS(tm.moves[k].time, typed[k]);
    }
    CHECK_TRUE(pastAny());
}

// What has limits is checked all through a blend, as along the moves: where
// the blend cuts the corner past one, though the moves don't go past it, it's
// past its limits in the move to the pose blended at. Here how far the tip is
// from where it is half way through the blend, which the moves never come as
// near. Only the overlap rules were.
TEST_CASE(blend_past_a_limit_is_found) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 90);
    SS.TeachPose(hg, 1);
    SetValue(arm.elbowAngle, 120);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    G()->poseBlend[1] = 2;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    const auto &tm = SS.poseTiming;
    const auto &bw = tm.blendWindows[1];
    CHECK_TRUE(bw.solved);
    size_t is = TimedIndex(arm.shoulderAngle), ie = TimedIndex(arm.elbowAngle);
    CHECK_TRUE(is < bw.value.size() && ie < bw.value.size());
    size_t mid = bw.value[is].size() / 2;
    Vector q = Reach(bw.value[is][mid], bw.value[ie][mid], 10, 8);

    // A point fixed there, and how far the tip is from it, watched, so that
    // it's walked and solved for through the blend.
    hRequest at = AddLine(q, q.Plus(Vector::From(1, 0, 0)));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, at.entity(i), Entity::NO_ENTITY,
                              Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    hConstraint fromQ = AddConstraint(Constraint::Type::PT_PT_DISTANCE, arm.tip, at.entity(1),
                                     {}, {}, 1);
    Get(fromQ)->reference = true;
    Get(fromQ)->watched = 1;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(tm.blendWindows[1].solved);
    for(const auto &move : SS.poseWalk.pastLimits) CHECK_TRUE(move.empty());
    size_t i = TimedIndex(fromQ);
    CHECK_TRUE(i < tm.values.size() && i < tm.blendWindows[1].value.size());
    double walked = INFINITY, blended = INFINITY;
    for(double v : tm.values[i]) {
        if(std::isfinite(v)) walked = min(walked, v);
    }
    for(double v : tm.blendWindows[1].value[i]) {
        if(std::isfinite(v)) blended = min(blended, v);
    }
    CHECK_TRUE(blended < 1e-3);
    CHECK_TRUE(walked > 0.1);

    // At least half as far as the moves come: past it in the blend.
    Constraint *c = Get(fromQ);
    c->limits = Constraint::LIMIT_MIN;
    c->limitMin = walked / 2;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    const auto &into = SS.poseWalk.pastLimits[0];
    CHECK_TRUE(std::find(into.begin(), into.end(), fromQ) != into.end());
    CHECK_TRUE(SS.poseWalk.pastLimits[1].empty());

    // Not blended, it isn't past it.
    G()->poseBlend[1] = 0;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    for(const auto &move : SS.poseWalk.pastLimits) CHECK_TRUE(move.empty());
}

// What goes over its speed or acceleration limit in a move, or in the blend
// at either end of it, is said with what's wrong along the moves, as what goes
// past its position limits is, and counts as past a limit for the motion
// tools: from the very numbers the motion window shows, red there, so that
// just under them it isn't, and just over, it is. Only the motion window said
// so.
TEST_CASE(rate_limits_said_as_position_limits_are) {
    CHECK_LOAD("blend_demo.slvs");
    StubUndoMenus();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    const auto &tm = SS.poseTiming;
    hConstraint shoulder = tm.joints[0];
    size_t i = TimedIndex(shoulder);
    // The move it speeds up most in, blended or not, as the window has it.
    int most = 0;
    double peak = 0;
    for(size_t k = 0; k < tm.moves.size(); k++) {
        double v, a;
        SolveSpaceUI::PoseMovePeaks(tm.moves[k], i, /*point=*/false, &v, &a);
        if(a > peak) {
            peak = a;
            most = (int)k;
        }
    }
    CHECK_EQ_EPS(peak, tm.peakAccel[i]);
    auto said = [&](const std::string &what) {
        for(const std::string &w : SS.PoseWalkWarnings(hg)) {
            if(w.find(what) != std::string::npos) return true;
        }
        return false;
    };
    std::string over = G()->PoseMoveName(most) + ": over the acceleration limits of " +
                       Constraint::NameOf(shoulder);
    Get(shoulder)->maxAccel = peak * (1 + 1e-5);
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_FALSE(said("over the acceleration limits"));
    SolveSpaceUI::PoseWalkResult r;
    CHECK_TRUE(SS.WalkPoseWith(hg, {}, &r));
    CHECK_FALSE(r.PastAnyLimit());

    Get(shoulder)->maxAccel = peak * (1 - 1e-5);
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(said(over));
    // Each move said so as it's red in the window.
    for(size_t k = 0; k < tm.moves.size(); k++) {
        double v, a;
        SolveSpaceUI::PoseMovePeaks(tm.moves[k], i, /*point=*/false, &v, &a);
        CHECK_TRUE(said(G()->PoseMoveName((int)k) + ": over the acceleration") ==
                   SolveSpaceUI::PosePeakOver(a, Get(shoulder)->maxAccel));
    }
    // Past a limit, for the motion tools, as walked with nothing past its
    // position limits.
    CHECK_TRUE(SS.WalkPoseWith(hg, {}, &r));
    for(const auto &past : r.pastLimits) CHECK_TRUE(past.empty());
    CHECK_TRUE(r.PastAnyLimit());
    CHECK_TRUE(most < (int)r.overRates.size() && !r.overRates[most].empty());
    CHECK_TRUE(r.overRates[most][0].dim == shoulder && r.overRates[most][0].accel);

    // And a point's speed limit likewise.
    Get(shoulder)->maxAccel = 0;
    CHECK_TRUE(!tm.points.empty());
    hEntity tip = tm.points[0];
    std::string name = SS.PosePointName(tip, tm.pointDims[0]);
    G()->AddPointMotion(tip)->maxSpeed = tm.pointPeakSpeed[0] * (1 + 1e-5);
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_FALSE(said("over the speed limits of " + name));
    G()->AddPointMotion(tip)->maxSpeed = tm.pointPeakSpeed[0] * (1 - 1e-5);
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(said("over the speed limits of " + name));
    CHECK_FALSE(said("over the acceleration limits"));
}

// A blend whose peaks aren't counted, as it isn't solved, says so: in the
// motion window, beside the move into it, and with what's wrong along the
// moves; put off while dragging, as not yet, and gone once it is. Its peaks
// went missing, and nothing said so.
TEST_CASE(blend_unsolved_said_so) {
    CHECK_LOAD("blend_demo.slvs");
    StubUndoMenus();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    const auto &tm = SS.poseTiming;
    CHECK_TRUE(tm.blendWindows[1].solved && tm.blendWindows[2].solved);
    CHECK_TRUE(SS.PoseBlendUnsolved(1) == 0 && SS.PoseBlendUnsolved(2) == 0);
    auto said = [&](const std::string &what) {
        for(const std::string &w : SS.PoseWalkWarnings(hg)) {
            if(w.find(what) != std::string::npos) return true;
        }
        return false;
    };
    auto shown = [&](const std::string &what) {
        WindowsShown windows;
        SS.MW.Show();
        return FindRow(&SS.MW, what) >= 0;
    };
    CHECK_FALSE(said("isn't counted"));
    CHECK_FALSE(shown("isn't counted"));
    auto walk = [&]() {
        SS.poseWalk.dirty = true;
        SS.poseWalk.posesChanged = true;
        SS.poseWalk.nextWalk = 0;
        SS.UpdatePoseWalk();
    };

    // Put off while dragging, the value of a pose between them changed.
    Constraint *driver = NULL;
    for(Constraint &dc : SK.constraint) {
        if(dc.group == hg && dc.HasAllPoses() && dc.TimedStateIn(3) == Constraint::POSE_DRIVES &&
           dc.IsJointAngle()) {
            driver = &dc;
        }
    }
    CHECK_TRUE(driver != NULL);
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    driver->poseValue[2] += 5;
    walk();
    CHECK_TRUE(SS.PoseBlendUnsolved(1) == 2 && SS.PoseBlendUnsolved(2) == 2);
    std::string toB = G()->PoseMoveName(0) + ": blending at " + G()->PoseTitle(1);
    CHECK_TRUE(said(toB + ": not solved through yet, so how fast anything goes in it isn't "
                          "counted"));
    // Not in a row, which would move the moves' links as a drag goes on: the
    // blend's cell is grey, and the moves stay on the rows after each other.
    CHECK_FALSE(shown("not solved through yet"));
    {
        WindowsShown windows;
        SS.MW.Show();
        int a = FindRow(&SS.MW, G()->PoseMoveName(0));
        CHECK_TRUE(a >= 0);
        CHECK_TRUE(FindRow(&SS.MW, G()->PoseMoveName(1), a) == a + 1);
    }
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    walk();
    CHECK_TRUE(SS.PoseBlendUnsolved(1) == 0 && SS.PoseBlendUnsolved(2) == 0);
    CHECK_FALSE(said("isn't counted"));

    // Tried, and not solved, as where the sketch can't be solved through it.
    SS.poseTiming.blendWindows[1].solved = false;
    CHECK_TRUE(SS.PoseBlendUnsolved(1) == 1 && SS.PoseBlendUnsolved(2) == 0);
    CHECK_TRUE(said(toB + ": can't be solved through"));
    CHECK_FALSE(said(G()->PoseMoveName(1) + ": blending at"));
    CHECK_TRUE(shown("blending at " + G()->PoseTitle(1) + ": can't be solved through"));
}

// Stepping goes through a blend as playing does: at each step that S is at
// some time, at that time, held as played there, S and the time agreeing; and
// those that S is at no time, of the move that counts less there, at half way
// through the blend, where S goes on from the one move to the other. Back
// again, through the same. It went to the steps of the move, unblended, where
// playing never goes, and playing on from there jumped.
TEST_CASE(step_through_a_blend_as_played) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    G()->poseSteps = 10;
    G()->poseBlend[1] = 1;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_EQ_EPS(SS.poseTiming.start[1], 1.5);
    CHECK_EQ_EPS(SS.poseTiming.blend[1], 0.5);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    std::vector<double> forward = { SS.PoseTimeNow(hg) };
    int inBlend = 0;
    auto asPlayed = [&](double *now) {
        CHECK_TRUE(Solved());
        double t = *now = SS.PoseTimeNow(hg);
        SolveSpaceUI::PoseWhen w = SS.PoseWhenAt(hg, t);
        CHECK_EQ_EPS(w.s, G()->poseS);
        if(w.next >= 0) {
            inBlend++;
            CHECK_TRUE(G()->poseBlendAt == 1);
        }
        // Played on from there, it's just where it is.
        Vector tip = PointAt(arm.tip);
        CHECK_TRUE(SS.MovePoseToTime(hg, t));
        CHECK_TRUE(PointAt(arm.tip).Equals(tip, 1e-6));
    };
    while(G()->poseS < 1.5 - 1e-9) {
        SS.StepPose(hg, 1);
        double t;
        asPlayed(&t);
        CHECK_TRUE(t > forward.back());
        forward.push_back(t);
    }
    CHECK_TRUE(inBlend >= 2);
    // At B, which the blend goes past, half way through it.
    CHECK_TRUE(std::find_if(forward.begin(), forward.end(),
                            [](double t) { return fabs(t - 1.75) < 1e-9; }) != forward.end());
    std::vector<double> back;
    while(G()->poseS > 0.5 + 1e-9) {
        SS.StepPose(hg, -1);
        double t;
        asPlayed(&t);
        back.push_back(t);
    }
    std::vector<double> expected(forward.rbegin() + 1, forward.rend());
    CHECK_TRUE(back.size() == expected.size());
    for(size_t k = 0; k < back.size() && k < expected.size(); k++) {
        CHECK_EQ_EPS(back[k], expected[k]);
    }
}

// The time at S, as the motion window shows it, and S at that time, agree
// through a blend: going on in time as S does, and S at the time at S as it
// was; or, where S is at no time, of the move that counts less in the blend,
// the time half way through it, as a pose blended past is timed. Past half
// way, the time was of the move counting less, at which S was of the other.
TEST_CASE(time_and_s_agree_through_a_blend) {
    CHECK_LOAD("workplane.slvs");
    TimedArm();
    hGroup hg = SS.GW.activeGroup;
    G()->poseBlend[1] = 1;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    double mid = SS.poseTiming.start[1] + SS.poseTiming.blend[1] / 2, was = -1;
    int nowhere = 0;
    for(int k = 0; k <= 400; k++) {
        double s = 2.0 * k / 400, t = SS.PoseTimeAtS(hg, s);
        CHECK_TRUE(t >= was - 1e-12);
        was = t;
        double back = SS.PoseWhenAt(hg, t).s;
        if(fabs(back - s) > 1e-6) {
            nowhere++;
            CHECK_EQ_EPS(t, mid);
        }
    }
    CHECK_TRUE(nowhere > 0);
    CHECK_EQ_EPS(SS.PoseTimeAtS(hg, 1), mid);
    WindowsShown shown;
    SS.MW.Show();
    CHECK_TRUE(SS.MW.poseTimes.size() == 3);
    CHECK_EQ_EPS(SS.MW.poseTimes[1], mid);
}

// Speeds and accelerations exported through a blend, as a table or for a
// controller, are as the motion window has them, plotted, and its peaks found
// from: exactly, for the joints blended; not from the samples either side,
// each format at its own rate. And none past those peaks.
TEST_CASE(blend_exported_as_the_window_has_it) {
    CHECK_LOAD("blend_demo.slvs");
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    const auto &tm = SS.poseTiming;
    CHECK_TRUE(tm.blendWindows[1].solved && tm.blendWindows[2].solved);
    SolveSpaceUI::PoseTrajectory table = SS.SamplePoseTrajectory(hg, 100),
                                 ticks = SS.SamplePoseTrajectoryEvery(hg, 0.01, {});
    for(const SolveSpaceUI::PoseTrajectory *tr : { &table, &ticks }) {
        CHECK_TRUE(tr->solved);
        std::vector<double> times;
        std::vector<size_t> at;
        for(size_t i = 0; i < tr->time.size(); i++) {
            if(SS.PoseWhenAt(hg, tr->time[i]).next < 0) continue;
            times.push_back(tr->time[i]);
            at.push_back(i);
        }
        CHECK_TRUE(times.size() > 50);
        SolveSpaceUI::PoseTrajectory plotted = SS.PoseCurves(hg, times);
        CHECK_TRUE(plotted.dims == tr->dims && plotted.points.size() == tr->points.size());
        for(size_t j = 0; j < times.size(); j++) {
            int blend = SS.PoseWhenAt(hg, times[j]).next;
            const auto &bw = tm.blendWindows[blend];
            for(size_t d = 0; d < tr->dims.size(); d++) {
                CHECK_EQ_EPS(tr->speed[d][at[j]], plotted.speed[d][j]);
                CHECK_EQ_EPS(tr->accel[d][at[j]], plotted.accel[d][j]);
                CHECK_TRUE(fabs(tr->accel[d][at[j]]) <= bw.peakAccel[d] * (1 + 1e-3) + 1e-9);
            }
            for(size_t d = 0; d < tr->points.size(); d++) {
                CHECK_EQ_EPS(tr->pointSpeed[d][at[j]], plotted.pointSpeed[d][j]);
                CHECK_EQ_EPS(tr->pointAccel[d][at[j]], plotted.pointAccel[d][j]);
                CHECK_TRUE(tr->pointAccel[d][at[j]] <= bw.pointPeakAccel[d] * (1 + 1e-3) + 1e-9);
            }
        }
    }
    // As written for a controller, in radians.
    using Format = SolveSpaceUI::TrajectoryFormat;
    std::string ros = SS.PoseTrajectoryText(hg, Format::ROS_JSON, 0.01);
    hConstraint shoulder = tm.joints[0];
    std::vector<hConstraint> joints = SS.PoseExportedJoints(hg);
    CHECK_TRUE(!joints.empty() && joints[0] == shoulder);
    size_t d = std::find(ticks.dims.begin(), ticks.dims.end(), shoulder) - ticks.dims.begin();
    size_t i = (size_t)lround(tm.start[1] / 0.01) + 10;
    CHECK_TRUE(SS.PoseWhenAt(hg, ticks.time[i]).next == 1);
    CHECK_TRUE(ros.find("\"accelerations\": [" +
                        ssprintf("%.9g", ticks.accel[d][i] * PI / 180 + 0.0)) !=
               std::string::npos);
}

// Where the sketch can't be solved all the way along the moves, the table and
// its plots aren't written, as a controller's format isn't, and that's why:
// here a move by the tip along a line through where the arm, folded, can't
// reach, exported as the bridge can, with another group active, as last
// walked, which isn't walked again to see how it arrives. They were written,
// of what could be solved.
TEST_CASE(trajectory_not_exported_where_unsolved) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(0, 170, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 150);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0.5);
    DriveByTip(arm);
    SS.MovePoseTo(hg, 0);
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(SS.poseWalk.segmentSolved.size() == 1 && !SS.poseWalk.segmentSolved[0]);
    hGroup other = SK.groupOrder[0];
    CHECK_TRUE(other != hg);
    SS.GW.activeGroup = other;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    std::string why;
    CHECK_TRUE(SS.PoseMovesArriveAsDefined(hg, &why));
    CHECK_FALSE(SS.SamplePoseTrajectory(hg, 100).solved);
    Platform::Path csv = helper->GetAssetPath(__FILE__, "unsolved.csv", "out"),
                   svg = csv.WithExtension("svg");
    RemoveFile(csv);
    RemoveFile(svg);
    std::string whyNot;
    CHECK_FALSE(SS.ExportPoseTrajectory(hg, csv, svg, &whyNot));
    CHECK_TRUE(whyNot == "the moves can't be solved all the way");
    CHECK_FALSE(Platform::PathExists(csv) || Platform::PathExists(svg));
    using Format = SolveSpaceUI::TrajectoryFormat;
    CHECK_TRUE(SS.PoseTrajectoryText(hg, Format::ROS_JSON, 0.01, &why).empty());
    CHECK_TRUE(why == whyNot);
    SS.GW.activeGroup = hg;
}

// A move can speed up and slow down along an S-curve instead of a trapezoid:
// how hard it speeds up goes up and back down evenly, not at once, so that it
// never jumps. It takes the same time, speeds up for as long, and ends at the
// pose, at rest; but speeds up harder at most: twice as hard, spending all of
// the time it speeds up for changing how hard.
TEST_CASE(s_curve_moves) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    size_t i = TimedIndex(arm.shoulderAngle);
    // The move to B: 30 degrees in 2 s, speeding up for 0.5 s, at 40 degrees
    // a second squared as a trapezoid.
    CHECK_EQ_EPS(SS.poseTiming.moves[0].peakAccel[i], 40);
    // Both moves, so that the one from B starts as smoothly.
    G()->poseJerk[1] = 1;
    G()->poseJerk[2] = 1;
    Retime();
    const auto &m = SS.poseTiming.moves[0];
    CHECK_EQ_EPS(m.time, 2);
    CHECK_EQ_EPS(m.accel, 0.5);
    CHECK_EQ_EPS(m.peakAccel[i], 80);
    CHECK_EQ_EPS(m.peakSpeed[i], 30 / 1.5);
    // How hard it speeds up never jumps: where the trapezoid's would, at the
    // start, where it stops speeding up, where it starts slowing down, and
    // where it stops.
    const double e = 1e-7;
    for(double t : { 0.0, 0.5, 1.5, 2.0 }) {
        SolveSpaceUI::PoseTrajectory tr = SS.PoseCurves(hg, { max(0.0, t - e), t + e });
        if(t > 0) CHECK_TRUE(fabs(tr.accel[i][0] - tr.accel[i][1]) < 1e-3);
        CHECK_TRUE(fabs(tr.accel[i][1]) < 1e-3 || t == 0.5 || t == 1.5);
    }
    // At the top of how hard, half way through speeding up.
    SolveSpaceUI::PoseTrajectory mid = SS.PoseCurves(hg, { 0.25, 1.0, 2.0 });
    CHECK_EQ_EPS(mid.accel[i][0], 80);
    CHECK_EQ_EPS(mid.speed[i][1], 20);
    CHECK_EQ_EPS(mid.value[i][2], 60);
    // Half of the time changing how hard: half again as hard.
    G()->poseJerk[1] = 0.5;
    Retime();
    CHECK_EQ_EPS(SS.poseTiming.moves[0].peakAccel[i], 40 / (1 - 0.25));

    // Kept with the file.
    Platform::Path path = helper->GetAssetPath(__FILE__, "s_curve.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    Platform::RemoveFile(path);
    CHECK_EQ_EPS(G()->poseJerk[1], 0.5);
}

// Timed by its limits, an S-curve speeds up no harder than the limit allows:
// so for the same limit, it takes longer than the trapezoid. And with its time
// typed, how long it speeds up for can be found from how hard it's to speed
// up, as for the trapezoid.
TEST_CASE(s_curve_within_limits) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    Get(arm.shoulderAngle)->maxSpeed = 100;
    Get(arm.shoulderAngle)->maxAccel = 20;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    size_t i = TimedIndex(arm.shoulderAngle);
    double trapezoid = SS.poseTiming.moves[0].time;
    CHECK_EQ_EPS(SS.poseTiming.moves[0].peakAccel[i], 20);
    G()->poseJerk[1] = 1;
    Retime();
    CHECK_EQ_EPS(SS.poseTiming.moves[0].peakAccel[i], 20);
    CHECK_TRUE(SS.poseTiming.moves[0].time > trapezoid * 1.2);

    G()->poseTime[1] = 6;
    Retime();
    double lo, hi, ta = SS.PoseRampForPeak(hg, 1, arm.shoulderAngle, /*accel=*/true, 30, &lo, &hi);
    CHECK_TRUE(ta > 0);
    G()->poseAccel[1] = ta / 6;
    Retime();
    CHECK_EQ_EPS(SS.poseTiming.moves[0].peakAccel[i], 30);
}

// Speeds and accelerations in the motion window are short, to keep its tables
// narrow: to a tenth; below that, to a hundredth; and below that, in powers
// of ten.
TEST_CASE(motion_window_rates_short) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    WindowsShown shown;
    TextGridWindow *mw = &SS.MW;
    std::string name = Get(arm.shoulderAngle)->DescriptionString();
    for(auto c : std::vector<std::pair<double, std::string>>{
            { 12.345, " 12.3" }, { 0.034, " 0.03" }, { 0.0042, " 4.2e-3" },
            { 7.2e-37, " 0?/s" } }) {
        Get(arm.shoulderAngle)->maxSpeed = c.first;
        SS.MW.Show();
        int row = FindRow(mw, name);
        CHECK_TRUE(row >= 0);
        CHECK_TRUE(RowText(mw, row).find(c.second) != std::string::npos);
    }
}

// Draw everything, as the graphics window would.
static void DrawItAll() {
    Camera camera = {};
    camera.pixelRatio = 1;
    camera.width = 300;
    camera.height = 300;
    camera.projUp = SS.GW.projUp;
    camera.projRight = SS.GW.projRight;
    camera.scale = SS.GW.scale;
    CairoPixmapRenderer canvas;
    canvas.SetLighting(SS.GW.GetLighting());
    canvas.SetCamera(camera);
    canvas.Init();
    canvas.StartFrame();
    SS.GW.Draw(&canvas);
    canvas.FlushFrame();
    canvas.FinishFrame();
    canvas.Clear();
}

// Deleting what the moves are made of, in pose mode, held where two moves
// are blended, with the paths previewed, the motion window and the group's
// page shown: a dimension placing the tip, a joint angle, a link, all that
// drives the moves, the line that the tip's on, and everything; and each
// undone. Nothing found walking the moves before is used after, of what's
// gone, but walked for again.
TEST_CASE(delete_in_pose_mode) {
    for(int which = 0; which < 6; which++) {
        CHECK_LOAD("blend_demo.slvs");
        StubUndoMenus();
        hGroup hg = SS.GW.activeGroup;
        CHECK_TRUE(SS.PoseTimingReady(hg));
        WindowsShown shown;
        // Previewing the tip's path, held in the blend at B.
        hEntity tip = SS.poseTiming.points[0];
        SS.GW.ClearSelection();
        SS.GW.MakeSelected(tip);
        SS.TogglePosePreview(hg);
        CHECK_TRUE(SS.MovePoseToTime(hg, 1.75));
        SS.TW.GoToScreen(TextWindow::Screen::GROUP_INFO);
        SS.TW.shown.group = hg;
        SS.TW.Show();
        SS.MW.Show();
        DrawItAll();
        SS.UndoRemember();
        SS.GW.ClearSelection();
        const auto &tm = SS.poseTiming;
        if(which == 0) SS.GW.MakeSelected(tm.dims[2]);
        if(which == 1) SS.GW.MakeSelected(tm.joints[0]);
        if(which == 2) SS.GW.MakeSelected(hRequest{ 7 }.entity(0));
        if(which == 3) for(hConstraint hc : tm.dims) SS.GW.MakeSelected(hc);
        if(which == 4) SS.GW.MakeSelected(tip.request().entity(0));
        if(which == 5) for(const Request &r : SK.request) if(r.group == hg) SS.GW.MakeSelected(r.h.entity(0));
        // As Delete does, but for hiding the editor, which has no window here.
        SK.request.ClearTags();
        SK.constraint.ClearTags();
        for(GraphicsWindow::Selection *sel = SS.GW.selection.First(); sel; sel = SS.GW.selection.NextAfter(sel)) {
            if(sel->entity.v && sel->entity.isFromRequest()) SK.request.Tag(sel->entity.request(), 1);
            if(sel->constraint.v) SK.constraint.Tag(sel->constraint, 1);
        }
        SK.constraint.RemoveTagged();
        for(Request &r : SK.request) if(r.tag) SS.GW.FixConstraintsForRequestBeingDeleted(r.h);
        SK.request.RemoveTagged();
        SS.GW.ClearSuper();
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        SS.GW.EnsureValidActives();
        SS.TW.Show();
        SS.MW.Show();
        DrawItAll();
        for(double t : { 0.5, 1.75, 3.0 }) SS.MovePoseToTime(hg, t);
        SS.MW.Show();
        DrawItAll();
        SS.UndoUndo();
        SS.TW.Show();
        SS.MW.Show();
        DrawItAll();
    }
}

// A canvas as the path preview is cached in: one that only takes the lines,
// and has no camera to ask, as it's to be drawn however the sketch is viewed.
class CachedLines : public BatchCanvas {
public:
    int lines = 0;
    void DrawLine(const Vector &, const Vector &, hStroke) override { lines++; }
    void DrawEdges(const SEdgeList &, hStroke) override {}
    bool DrawBeziers(const SBezierList &, hStroke) override { return false; }
    void DrawOutlines(const SOutlineList &, hStroke, DrawOutlinesAs) override {}
    void DrawVectorText(const std::string &, double, const Vector &, const Vector &,
                        const Vector &, hStroke) override {}
    void DrawQuad(const Vector &, const Vector &, const Vector &, const Vector &,
                  hFill) override {}
    void DrawPoint(const Vector &, hStroke) override {}
    void DrawPolygon(const SPolygon &, hFill) override {}
    void DrawMesh(const SMesh &, hFill, hFill) override {}
    void DrawFaces(const SMesh &, const std::vector<uint32_t> &, hFill) override {}
    void DrawPixmap(std::shared_ptr<const Pixmap>, const Vector &, const Vector &,
                    const Vector &, const Point2d &, const Point2d &, hFill) override {}
    void InvalidatePixmap(std::shared_ptr<const Pixmap>) override {}
    void Finalize() override {}
    void Draw() override {}
};

// The path preview, with blends, cached as it is in the graphics window: all
// but the ticks along the paths, drawn without asking where it's seen from.
TEST_CASE(path_preview_cached) {
    CHECK_LOAD("blend_demo.slvs");
    StubUndoMenus();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(SS.poseTiming.points[0]);
    SS.TogglePosePreview(hg);
    CHECK_TRUE(!SS.posePreview.paths.empty() && !SS.posePreview.blendPaths.empty());
    CachedLines cached;
    SS.GW.DrawPosePreview(&cached, /*cached=*/true);
    CHECK_TRUE(cached.lines > 0);
}

// What the motion tools draw over the sketch: each overlay by name, drawn
// unless hidden, changed in place, and gone when removed or another file is
// opened.
TEST_CASE(overlays) {
    CHECK_LOAD("workplane.slvs");
    auto drawn = [] {
        CachedLines cached;
        SS.GW.DrawOverlays(&cached, /*cached=*/true);
        return cached.lines;
    };
    RgbaColor red = RgbaColor::FromFloat(1, 0, 0);
    Vector a = Vector::From(0, 0, 0), b = Vector::From(10, 0, 0), c = Vector::From(10, 10, 0);
    SS.GW.SetOverlay("sweep", { { { a, b, c }, red, 2 }, { { a, c }, red, 1 } }, { { b, red } });
    SS.GW.SetOverlay("other", { { { a, b }, red, 1 } });
    CHECK_TRUE(drawn() == 4);
    SS.GW.ShowOverlay("sweep", false);
    CHECK_TRUE(drawn() == 1);
    SS.GW.ShowOverlay("sweep", true);
    SS.GW.SetOverlay("sweep", { { { a, b }, red, 2 } });
    CHECK_TRUE(drawn() == 2);
    CHECK_TRUE(SS.GW.FindOverlay("sweep")->dirty && SS.GW.FindOverlay("sweep")->marks.empty());
    SS.GW.RemoveOverlay("other");
    CHECK_TRUE(SS.GW.FindOverlay("other") == NULL);
    CHECK_TRUE(drawn() == 1);
    CHECK_LOAD("workplane.slvs");
    CHECK_TRUE(SS.GW.overlays.empty());
}

// Drawing a circle in a pose group, with its paths previewed and its page
// shown, then cancelling it with Esc, which undoes it: the page is shown
// again before the sketch is generated from what the undo restored, while
// the circle's points are still there; the moves aren't walked for them.
TEST_CASE(cancel_drawing_in_pose_mode) {
    CHECK_LOAD("blend_demo.slvs");
    StubUndoMenus();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(SS.poseTiming.points[0]);
    SS.TogglePosePreview(hg);
    WindowsShown shown;
    hRequest hr = SS.GW.AddRequest(Request::Type::CIRCLE);
    SK.GetEntity(hr.entity(1))->PointForceTo(Vector::From(3, 2, 0));
    SK.GetEntity(hr.entity(64))->DistanceForceTo(1);
    SS.GW.AddToPending(hr);
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_NEW_RADIUS;
    SS.GW.pending.circle = hr.entity(0);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    // The walk now has the circle's center among the group's points.
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    SS.TW.Show();
    SS.GW.ClearSuper();
    SS.UndoUndo();
    CHECK_TRUE(SK.request.FindByIdNoOops(hr) == NULL);
    SS.TW.Show();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(!SS.posePreview.paths.empty());
}

// The dimensions with aliases first, alphanumerically, as JT2 before JT10,
// then the rest as they were made: in the motion window's tables and plots,
// and in what's exported.
TEST_CASE(aliased_dimensions_listed_first) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TimedArm();
    hGroup hg = SS.GW.activeGroup;
    const auto &dims = SS.poseTiming.dims;
    CHECK_TRUE(dims.size() == 2);
    CHECK_TRUE(dims[0] == arm.shoulderAngle && dims[1] == arm.elbowAngle);

    CHECK_TRUE(SS.SetConstraintAlias(arm.elbowAngle, "JT2"));
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(dims[0] == arm.elbowAngle && dims[1] == arm.shoulderAngle);
    CHECK_TRUE(SS.SetConstraintAlias(arm.shoulderAngle, "JT10"));
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(dims[0] == arm.elbowAngle && dims[1] == arm.shoulderAngle);
    CHECK_TRUE(SS.SetConstraintAlias(arm.shoulderAngle, "jt1"));
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(dims[0] == arm.shoulderAngle && dims[1] == arm.elbowAngle);

    WindowsShown shown;
    TextGridWindow *mw = &SS.MW;
    SS.MW.Show();
    int table = FindRow(mw, "max speed");
    CHECK_TRUE(table >= 0);
    CHECK_TRUE(FindRow(mw, "jt1", table) >= 0);
    CHECK_TRUE(FindRow(mw, "jt1", table) < FindRow(mw, "JT2", table));
    int plots = FindRow(mw, "plots");
    CHECK_TRUE(FindRow(mw, "jt1", plots) < FindRow(mw, "JT2", plots));

    Platform::Path csv = helper->GetAssetPath(__FILE__, "aliased.csv", "out"),
                   svg = helper->GetAssetPath(__FILE__, "aliased.svg", "out");
    CHECK_TRUE(SS.ExportPoseTrajectory(hg, csv, svg));
    std::string text;
    CHECK_TRUE(ReadFile(csv, &text));
    std::string header = text.substr(0, text.find('\n'));
    CHECK_TRUE(header.find("jt1") != std::string::npos);
    CHECK_TRUE(header.find("jt1") < header.find("JT2"));
    remove(csv.raw.c_str());
    remove(svg.raw.c_str());
}

// While a pose is edited, the moves are walked again only into and out of
// it, what was found of the rest kept: and that's as walking them all again
// finds, the path previewed, the steps marked, what's found of each move and
// pose, and the moves' timing.
TEST_CASE(editing_a_pose_walks_only_its_moves) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    double shoulder[5] = { 30, 60, 90, 120, 150 }, elbow[5] = { 45, 60, 40, 30, 20 };
    for(int i = 0; i < 5; i++) {
        SetValue(arm.shoulderAngle, shoulder[i]);
        SetValue(arm.elbowAngle, elbow[i]);
        SS.TeachPose(hg, i);
    }
    SS.SetPoseMode(hg, true);
    // The middle move by the tip, the rest by the joints.
    SS.MovePoseTo(hg, 2.5);
    DriveByTip(arm);
    for(int i = 1; i <= 4; i++) G()->poseTime[i] = 1 + 0.25 * i;
    G()->poseBlend[1] = 0.5;
    SS.MovePoseTo(hg, 0);
    Retime();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();

    // Editing C, which the moves from B and to D go to and from.
    SS.EditPose(hg, 2);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    int all = SS.poseWalk.samplesSolved;
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.GW.pending.point = arm.tip;
    Vector from = PointAt(arm.tip);
    for(int i = 1; i <= 3; i++) {
        SK.GetEntity(arm.tip)->PointForceTo(from.Plus(Vector::From(0.3 * i, -0.2 * i, 0)));
        SS.MarkGroupDirty(hg);
        SS.poseWalk.nextWalk = 0;
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    SS.GW.pending.point = {};
    // All four moves at first; then the two into and out of C, from B to D,
    // which the preview shows as what editing C changes.
    int steps = G()->PoseSteps();
    for(size_t j = 0; j < SS.posePreview.flags.size(); j++) {
        int k = (int)j + SS.posePreview.firstStep;
        CHECK_TRUE(SS.PoseSampleEdited(j) == (k >= steps && k <= 3 * steps));
    }
    CHECK_TRUE(all == 4 * steps + 1);
    CHECK_TRUE(SS.poseWalk.samplesSolved == 2 * steps + 1);

    auto paths = SS.posePreview.paths;
    auto flags = SS.posePreview.flags;
    auto dof = SS.poseWalk.segmentDof;
    auto solved = SS.poseWalk.segmentSolved;
    auto mismatch = SS.poseWalk.mismatch;
    std::vector<double> times;
    for(const auto &m : SS.poseTiming.moves) times.push_back(m.time);

    SS.ForgetPoseWalkCache();
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.samplesSolved == all);
    CHECK_TRUE(SS.posePreview.paths.size() == paths.size());
    for(size_t i = 0; i < paths.size(); i++) {
        CHECK_TRUE(SS.posePreview.paths[i].size() == paths[i].size());
        for(size_t j = 0; j < paths[i].size(); j++) {
            CHECK_TRUE(SS.posePreview.paths[i][j].Minus(paths[i][j]).Magnitude() < 1e-6);
        }
    }
    CHECK_TRUE(SS.posePreview.flags == flags);
    CHECK_TRUE(SS.poseWalk.segmentDof == dof);
    CHECK_TRUE(SS.poseWalk.segmentSolved == solved);
    CHECK_TRUE(SS.poseWalk.mismatch == mismatch);
    CHECK_TRUE(SS.poseTiming.moves.size() == times.size());
    for(size_t m = 0; m < times.size(); m++) {
        CHECK_TRUE(fabs(SS.poseTiming.moves[m].time - times[m]) < 1e-9);
    }

    // Anything else changed, as another pose, and it's all walked again.
    Get(arm.shoulderAngle)->poseValue[0] += 5;
    SS.MarkGroupDirty(hg);
    SS.poseWalk.dirty = true;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.poseWalk.samplesSolved == all);
}

// An arm taught seven poses, A to G, the shoulder and elbow each different
// in each; in pose mode, at A.
static Arm SevenPoses() {
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    for(int i = 0; i < 7; i++) {
        SetValue(arm.shoulderAngle, 30 + 15 * i);
        SetValue(arm.elbowAngle, 45 - 8 * i);
        SS.TeachPose(hg, i);
    }
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    Retime();
    return arm;
}

// A pose has a number of its own, which stays with it as poses are inserted
// and deleted before it.
TEST_CASE(poses_numbered) {
    CHECK_LOAD("workplane.slvs");
    SevenPoses();
    hGroup hg = SS.GW.activeGroup;
    for(int i = 0; i < 7; i++) CHECK_TRUE(G()->poseId[i] == i + 1);
    SS.InsertPose(hg, 1);
    CHECK_TRUE(G()->PoseCount() == 8);
    CHECK_TRUE(G()->poseId[2] == 8 && G()->poseId[3] == 3);
    SS.DeletePose(hg, 0);
    CHECK_TRUE(G()->poseId[0] == 2 && G()->poseId[1] == 8);
}

// A pose's alias, which names it in the moves and the motion window; the
// poses' table has a column for it, after their letters, so the rest stay in
// line.
TEST_CASE(pose_alias) {
    CHECK_LOAD("workplane.slvs");
    SevenPoses();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.SetPoseAlias(hg, 1, "HOME"));
    CHECK_EQ_STR(G()->PoseTitle(1), "HOME");
    CHECK_EQ_STR(G()->PoseMoveName(0), "A to HOME");
    CHECK_EQ_STR(G()->PoseMoveName(1), "HOME to C");
    CHECK_FALSE(SS.SetPoseAlias(hg, 2, "X"));
    CHECK_FALSE(SS.SetPoseAlias(hg, 2, "two words"));
    CHECK_TRUE(SS.FindPose(hg, "home") == 1);
    CHECK_TRUE(SS.FindPose(hg, "c") == 2);

    // Each alias names one pose: moved, if told to, or left.
    SS.movePoseAliasAnswer = [](int, int) { return false; };
    CHECK_FALSE(SS.SetPoseAlias(hg, 4, "home"));
    CHECK_EQ_STR(G()->PoseAliasOf(1), "HOME");
    SS.movePoseAliasAnswer = [](int, int) { return true; };
    CHECK_TRUE(SS.SetPoseAlias(hg, 4, "Home"));
    CHECK_EQ_STR(G()->PoseAliasOf(4), "Home");
    CHECK_TRUE(G()->PoseAliasOf(1).empty());
    SS.movePoseAliasAnswer = nullptr;
    CHECK_TRUE(SS.SetPoseAlias(hg, 2, "PICK"));

    WindowsShown shown;
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    SS.TW.Show();
    TextGridWindow *tw = &SS.TW;
    // Each pose's row: its letter after where S is marked, then its buttons.
    int teach = -1, found = 0;
    for(int r = 0; r < tw->rows; r++) {
        std::string row = RowText(tw, r);
        int at = (int)row.find("[teach]");
        if(at < 0 || row.size() < 4 || row[3] < 'A' || row[3] > 'G' || row[4] != ' ') continue;
        if(teach < 0) teach = at;
        CHECK_TRUE(at == teach);
        found++;
    }
    CHECK_TRUE(found == 7);
    CHECK_TRUE(FindRow(tw, "C PICK") >= 0);
    // And the motion window, its moves by name.
    SS.MW.Show();
    CHECK_TRUE(FindRow(&SS.MW, "B to PICK") >= 0);
    CHECK_TRUE(FindRow(&SS.MW, "Home to F") >= 0);
}

// Poses linked, the same position used again: B, then D and F linked to it;
// all have its values, and change as one; and a pose is labelled with what
// it's linked to.
TEST_CASE(linked_poses) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = SevenPoses();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.SetPoseAlias(hg, 1, "HOME"));
    CHECK_TRUE(SS.LinkPose(hg, 3, 1));
    CHECK_TRUE(SS.LinkPose(hg, 5, SS.FindPose(hg, "HOME")));
    CHECK_TRUE(G()->PoseLinked(5) == std::vector<int>({ 1, 3, 5 }));
    for(int i : { 3, 5 }) {
        CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[i], Get(arm.shoulderAngle)->poseValue[1]);
        CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[i], Get(arm.elbowAngle)->poseValue[1]);
    }
    CHECK_EQ_STR(G()->PoseLabel(1), "HOME");
    CHECK_EQ_STR(G()->PoseLabel(3), "HOME =B");
    CHECK_EQ_STR(G()->PoseTitle(5), "HOME");
    CHECK_EQ_STR(G()->PoseMoveName(4), "E to HOME");
    CHECK_TRUE(SS.MovePoseTo(hg, 3));
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, Get(arm.shoulderAngle)->poseValue[1]);

    // Edited at F, by its shoulder, B and D are too.
    SS.EditPose(hg, 5);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Get(arm.shoulderAngle)->ApplyEditedValue("52");
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    for(int i : { 1, 3, 5 }) CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[i], 52);
    SS.StopPoseEdit(hg);

    // Unlinked, D keeps its values, and B and F stay linked.
    SS.UnlinkPose(hg, 3);
    CHECK_FALSE(G()->PoseIsLinked(3));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[3], 52);
    CHECK_TRUE(G()->PoseLinked(1) == std::vector<int>({ 1, 5 }));
    CHECK_TRUE(G()->PoseLabel(3).empty());

    // B deleted, F is what was B, with its name; inserting a pose before it
    // leaves it linked, as by its number.
    SS.LinkPose(hg, 3, 1);
    SS.DeletePose(hg, 1);
    CHECK_EQ_STR(G()->PoseAliasOf(2), "HOME");
    CHECK_TRUE(G()->PoseRoot(4) == 2);
    CHECK_EQ_STR(G()->PoseLabel(4), "HOME =C");
    SS.InsertPose(hg, 0);
    CHECK_TRUE(G()->PoseLinked(3) == std::vector<int>({ 3, 5 }));
}

// Editing a pose that others are linked to walks again only the moves into
// and out of those, what was found of the rest kept; as walking them all
// finds.
TEST_CASE(editing_linked_poses_walks_their_moves) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = SevenPoses();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.LinkPose(hg, 5, 1));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    SS.EditPose(hg, 5);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    int all = SS.poseWalk.samplesSolved;
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.GW.pending.point = arm.tip;
    Vector from = PointAt(arm.tip);
    for(int i = 1; i <= 3; i++) {
        SK.GetEntity(arm.tip)->PointForceTo(from.Plus(Vector::From(0.25 * i, 0.15 * i, 0)));
        SS.MarkGroupDirty(hg);
        SS.poseWalk.nextWalk = 0;
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    SS.GW.pending.point = {};
    // The moves to and from B and F; not those from C to E.
    int steps = G()->PoseSteps();
    CHECK_TRUE(all == 6 * steps + 1);
    CHECK_TRUE(SS.poseWalk.samplesSolved < all);
    CHECK_TRUE(SS.poseWalk.samplesSolved >= 4 * steps);
    for(size_t j = 0; j < SS.posePreview.flags.size(); j++) {
        int k = (int)j + SS.posePreview.firstStep;
        bool between = (k > 2 * steps && k < 4 * steps);
        CHECK_TRUE(SS.PoseSampleEdited(j) == !between);
    }

    auto paths = SS.posePreview.paths;
    auto flags = SS.posePreview.flags;
    auto dof = SS.poseWalk.segmentDof;
    auto mismatch = SS.poseWalk.mismatch;
    std::vector<double> times;
    for(const auto &m : SS.poseTiming.moves) times.push_back(m.time);
    SS.ForgetPoseWalkCache();
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.samplesSolved == all);
    for(size_t i = 0; i < paths.size(); i++) {
        for(size_t j = 0; j < paths[i].size(); j++) {
            CHECK_TRUE(SS.posePreview.paths[i][j].Minus(paths[i][j]).Magnitude() < 1e-6);
        }
    }
    CHECK_TRUE(SS.posePreview.flags == flags);
    CHECK_TRUE(SS.poseWalk.segmentDof == dof);
    CHECK_TRUE(SS.poseWalk.mismatch == mismatch);
    for(size_t m = 0; m < times.size(); m++) {
        CHECK_TRUE(fabs(SS.poseTiming.moves[m].time - times[m]) < 1e-9);
    }
}

TEST_CASE(linked_poses_saved) {
    CHECK_LOAD("workplane.slvs");
    SevenPoses();
    hGroup hg = SS.GW.activeGroup;
    Platform::Path file = helper->GetAssetPath(__FILE__, "linked.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(file));
    std::string text;
    CHECK_TRUE(ReadFile(file, &text));
    CHECK_TRUE(text.find("Group.poseId") == std::string::npos);

    CHECK_TRUE(SS.SetPoseAlias(hg, 1, "HOME"));
    CHECK_TRUE(SS.LinkPose(hg, 5, 1));
    CHECK_TRUE(SS.SaveToFile(file));
    CHECK_TRUE(SS.LoadFromFile(file));
    SS.AfterNewFile();
    hg = SS.GW.activeGroup;
    CHECK_TRUE(G()->PoseLinked(5) == std::vector<int>({ 1, 5 }));
    CHECK_EQ_STR(G()->PoseLabel(5), "HOME =B");
    remove(file.raw.c_str());
}

// A pose's own page, from its letter in the list of poses.
TEST_CASE(pose_page) {
    CHECK_LOAD("workplane.slvs");
    SevenPoses();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.SetPoseAlias(hg, 1, "HOME"));
    CHECK_TRUE(SS.LinkPose(hg, 5, 1));
    WindowsShown shown;
    TextGridWindow *tw = &SS.TW;
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    SS.TW.Show();
    int r = FindRow(tw, "F HOME =B");
    CHECK_TRUE(r >= 0);
    CHECK_TRUE(ClickAt(tw, r, (int)RowText(tw, r).find("F HOME")));
    CHECK_TRUE(SS.TW.shown.screen == TextWindow::Screen::POSE_INFO);
    CHECK_TRUE(FindRow(tw, "POSE  F  HOME =B") >= 0);
    CHECK_TRUE(FindRow(tw, "the same as B, always [unlink]") >= 0);
    CHECK_TRUE(FindRow(tw, "move  E to HOME") >= 0);
    CHECK_TRUE(FindRow(tw, "dimensions at this pose") >= 0);
    int unlink = FindRow(tw, "[unlink]");
    CHECK_TRUE(ClickAt(tw, unlink, (int)RowText(tw, unlink).find("[unlink]")));
    CHECK_FALSE(G()->PoseIsLinked(5));
    CHECK_TRUE(FindRow(tw, "[link to another]") >= 0);
}

// How long editing a pose takes, in a sketch named by POSE_TIMING_FILE, its
// pose POSE_TIMING_POSE edited, with the paths previewed; when asked.
// Walked along each move only by Newton's method from the step before, with
// the equations as the move's first step wrote them: the same, but with far
// fewer solves in full.
static void CheckWalkedQuicklyAsInFull(Test::Helper *helper) {
    struct Walked {
        std::vector<std::vector<Vector>> paths, pointsAt, blendPaths;
        std::vector<std::vector<double>> blendJoints;
        std::vector<int> flags, dof, solved, mismatch, blends;
        int full;
    };
    auto walk = [&](bool quickly) {
        SS.poseWalk.quickly = quickly;
        SS.ForgetPoseWalkCache();
        SS.poseWalk.dirty = true;
        SS.UpdatePoseWalk();
        Walked w;
        w.paths = SS.posePreview.paths;
        w.pointsAt = SS.poseWalk.pointsAt;
        for(auto f : SS.posePreview.flags) w.flags.push_back((int)f);
        w.dof = SS.poseWalk.segmentDof;
        w.solved = SS.poseWalk.segmentSolved;
        w.mismatch = SS.poseWalk.mismatch;
        w.full = SS.poseWalk.solvedFully;
        // And through the blends, if any: the paths, and the joints along
        // each move and the dimensions through each blend.
        w.blendPaths = SS.posePreview.blendPaths;
        for(const auto &bw : SS.poseTiming.blendWindows) {
            w.blends.push_back(bw.solved);
            for(const auto *rows : { &bw.before, &bw.after, &bw.value }) {
                for(const std::vector<double> &row : *rows) w.blendJoints.push_back(row);
            }
        }
        return w;
    };
    Walked full = walk(false), quick = walk(true);
    SS.poseWalk.quickly = true;
    CHECK_TRUE(!full.paths.empty() && !full.pointsAt.empty());
    CHECK_TRUE(quick.flags == full.flags);
    CHECK_TRUE(quick.dof == full.dof);
    CHECK_TRUE(quick.solved == full.solved);
    CHECK_TRUE(quick.mismatch == full.mismatch);
    double worst = 0;
    auto compare = [&](const std::vector<std::vector<Vector>> &a,
                       const std::vector<std::vector<Vector>> &b) {
        CHECK_TRUE(a.size() == b.size());
        for(size_t i = 0; i < a.size(); i++) {
            CHECK_TRUE(a[i].size() == b[i].size());
            for(size_t j = 0; j < a[i].size(); j++) {
                if(std::isnan(a[i][j].x)) {
                    CHECK_TRUE(std::isnan(b[i][j].x));
                    continue;
                }
                worst = max(worst, a[i][j].Minus(b[i][j]).Magnitude());
            }
        }
    };
    compare(full.paths, quick.paths);
    compare(full.pointsAt, quick.pointsAt);
    compare(full.blendPaths, quick.blendPaths);
    CHECK_TRUE(worst < 1e3 * LENGTH_EPS);
    CHECK_TRUE(quick.blends == full.blends);
    CHECK_TRUE(quick.blendJoints.size() == full.blendJoints.size());
    double worstJoint = 0;
    for(size_t i = 0; i < full.blendJoints.size() && i < quick.blendJoints.size(); i++) {
        CHECK_TRUE(quick.blendJoints[i].size() == full.blendJoints[i].size());
        for(size_t j = 0; j < full.blendJoints[i].size(); j++) {
            double a = full.blendJoints[i][j], b = quick.blendJoints[i][j];
            if(std::isnan(a)) {
                CHECK_TRUE(std::isnan(b));
                continue;
            }
            worstJoint = max(worstJoint, fabs(a - b));
        }
    }
    CHECK_TRUE(worstJoint < 1e3 * LENGTH_EPS);
    CHECK_TRUE(quick.full * 3 < full.full);
}

// An arm through five poses, the middle move by its tip, its tip's path
// previewed.
static Arm WalkedArm() {
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    double shoulder[5] = { 30, 60, 90, 120, 150 }, elbow[5] = { 45, 60, 40, 30, 20 };
    for(int i = 0; i < 5; i++) {
        SetValue(arm.shoulderAngle, shoulder[i]);
        SetValue(arm.elbowAngle, elbow[i]);
        SS.TeachPose(hg, i);
    }
    SS.SetPoseMode(hg, true);
    // The middle move by the tip, the rest by the joints.
    SS.MovePoseTo(hg, 2.5);
    DriveByTip(arm);
    SS.MovePoseTo(hg, 0);
    Retime();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    return arm;
}

TEST_CASE(walked_quickly_as_in_full) {
    CHECK_LOAD("workplane.slvs");
    WalkedArm();
    CheckWalkedQuicklyAsInFull(helper);
}

// The moves walked as they would be with some dimensions otherwise, without
// changing the sketch or what's shown of its moves: as they are, with none;
// with a longer upper arm, everywhere, the elbow further out, the tip where
// it was, as that drives; and with the tip elsewhere at one pose, there.
TEST_CASE(walked_with_overrides) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    const std::vector<hEntity> points = SS.poseWalk.points;
    const std::vector<std::vector<Vector>> pointsAt = SS.poseWalk.pointsAt;
    const std::vector<std::vector<Vector>> paths = SS.posePreview.paths;
    const size_t frames = SS.posePreview.frames.size();
    const std::vector<std::vector<double>> values = SS.poseTiming.values;
    const std::vector<hConstraint> dims = SS.poseTiming.dims;
    std::vector<double> params;
    for(const Param &p : SK.param) params.push_back(p.val);
    const Constraint upperWas = *Get(arm.upperLength), tipXWas = *Get(arm.tipX);
    const double s = G()->poseS;
    Vector shoulder = PointAt(arm.shoulder);
    auto unchanged = [&] {
        CHECK_TRUE(SS.poseWalk.points == points && SS.poseWalk.pointsAt.size() == pointsAt.size());
        for(size_t i = 0; i < pointsAt.size(); i++) {
            for(size_t k = 0; k < pointsAt[i].size(); k++) {
                CHECK_TRUE(SS.poseWalk.pointsAt[i][k].Equals(pointsAt[i][k]));
            }
        }
        CHECK_TRUE(SS.posePreview.paths.size() == paths.size());
        for(size_t i = 0; i < paths.size(); i++) {
            for(size_t k = 0; k < paths[i].size(); k++) {
                CHECK_TRUE(SS.posePreview.paths[i][k].Equals(paths[i][k]));
            }
        }
        CHECK_TRUE(SS.posePreview.frames.size() == frames);
        CHECK_TRUE(SS.poseTiming.values == values && SS.poseTiming.dims == dims);
        size_t i = 0;
        for(const Param &p : SK.param) CHECK_TRUE(p.val == params[i++]);
        CHECK_TRUE(Get(arm.upperLength)->Equals(upperWas) && Get(arm.tipX)->Equals(tipXWas));
        CHECK_TRUE(G()->poseS == s);
    };

    SolveSpaceUI::PoseWalkResult same;
    CHECK_TRUE(SS.WalkPoseWith(hg, {}, &same));
    unchanged();
    CHECK_TRUE(same.solved && !same.PastAnyLimit() && same.points == points);
    CHECK_TRUE(same.dims == dims && same.values.size() == values.size());
    CHECK_TRUE(same.time > 0);
    for(size_t i = 0; i < pointsAt.size(); i++) {
        for(size_t k = 0; k < pointsAt[i].size(); k++) {
            CHECK_TRUE(same.pointsAt[i][k].Minus(pointsAt[i][k]).Magnitude() < 1e3 * LENGTH_EPS);
        }
    }

    SolveSpaceUI::PoseWalkResult longer;
    CHECK_TRUE(SS.WalkPoseWith(hg, { { arm.upperLength, -1, 11 } }, &longer));
    unchanged();
    CHECK_TRUE(longer.solved);
    const std::vector<Vector> *elbow = longer.PathOf(arm.elbow), *tip = longer.PathOf(arm.tip),
                              *tipWas = same.PathOf(arm.tip), *elbowWas = same.PathOf(arm.elbow);
    CHECK_TRUE(elbow && tip && tipWas && elbowWas);
    double moved = 0;
    for(size_t k = 0; k < elbow->size(); k++) {
        CHECK_EQ_EPS((*elbow)[k].Minus(shoulder).Magnitude(), 11);
        moved = max(moved, (*elbow)[k].Minus((*elbowWas)[k]).Magnitude());
    }
    CHECK_TRUE(moved > 0.5);
    // In the move the tip drives, the middle one, where it was.
    int steps = longer.steps;
    for(int k = 2 * steps + 1; k < 3 * steps; k++) {
        CHECK_TRUE((*tip)[k].Minus((*tipWas)[k]).Magnitude() < 1e-6);
    }

    SolveSpaceUI::PoseWalkResult elsewhere;
    CHECK_TRUE(SS.WalkPoseWith(hg, { { arm.tipX, 2, tipXWas.poseValue[2] + 1 } }, &elsewhere));
    unchanged();
    int at = 2 * elsewhere.steps;
    tip = elsewhere.PathOf(arm.tip);
    CHECK_TRUE(elsewhere.solved && tip);
    CHECK_EQ_EPS((*tip)[at].x, (*tipWas)[at].x + 1);
    CHECK_EQ_EPS((*tip)[0].x, (*tipWas)[0].x);

    // Not of the group, or no pose of it, it can't be.
    SolveSpaceUI::PoseWalkResult refused;
    CHECK_FALSE(SS.WalkPoseWith(hg, { { arm.tipX, 7, 0 } }, &refused));
    CHECK_FALSE(SS.WalkPoseWith(hg, { { hConstraint{ 0xfffff }, -1, 0 } }, &refused));
    unchanged();

    // And just as the moves are when it's so.
    Constraint *c = Get(arm.upperLength);
    c->valA = 11;
    for(int i = 0; i < Group::MAX_POSES; i++) c->poseValue[i] = 11;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(SS.poseWalk.points == longer.points);
    double worst = 0;
    for(size_t i = 0; i < longer.pointsAt.size(); i++) {
        for(size_t k = 0; k < longer.pointsAt[i].size(); k++) {
            worst = max(worst, SS.poseWalk.pointsAt[i][k].Minus(longer.pointsAt[i][k]).Magnitude());
        }
    }
    CHECK_TRUE(worst < 1e3 * LENGTH_EPS);
    CHECK_TRUE(SS.poseTiming.dims == longer.dims);
    CHECK_EQ_EPS(SS.poseTiming.start.back() + SS.poseTiming.moves.back().time, longer.time);
}

// The group's lines and curves are drawn at every step of the moves, which
// shows what they sweep; as many as the steps, as those change. And the
// preview drawn in its two parts, the moves being edited and the rest, is
// just all of it.
// A dimension watched through the moves, though it only measures: timed,
// plotted and listed in the motion window as what drives them is, without
// changing how long any takes; and saved.
TEST_CASE(watched_dimension) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    WindowsShown shown;
    // How far the tip reaches from the base's far end, which is fixed.
    hEntity base = arm.baseLine.request().entity(1);
    Vector from = PointAt(base);
    hConstraint reach = AddConstraint(Constraint::Type::PT_PT_DISTANCE, base, arm.tip, {}, {},
                                      1);
    Get(reach)->reference = true;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.PoseTimingReady(hg));
    std::vector<double> times;
    for(const auto &m : SS.poseTiming.moves) times.push_back(m.time);
    const auto &dims = SS.poseTiming.dims;
    CHECK_TRUE(std::find(dims.begin(), dims.end(), reach) == dims.end());

    Get(reach)->watched = 1;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.PoseTimingReady(hg));
    const auto &tm = SS.poseTiming;
    size_t i = std::find(tm.dims.begin(), tm.dims.end(), reach) - tm.dims.begin();
    CHECK_TRUE(i < tm.dims.size() && i < tm.values.size());
    // It only measures, in every move, and no move takes any longer.
    for(int to = 1; to < G()->PoseCount(); to++) {
        CHECK_TRUE(Get(reach)->TimedStateIn(to) == Constraint::POSE_FREE);
    }
    CHECK_TRUE(tm.moves.size() == times.size());
    for(size_t k = 0; k < times.size(); k++) CHECK_EQ_EPS(tm.moves[k].time, times[k]);
    // At each step, how far the tip is from the base, as walked.
    const auto &walk = SS.poseWalk;
    size_t tipAt = std::find(walk.points.begin(), walk.points.end(), arm.tip) - walk.points.begin();
    CHECK_TRUE(tipAt < walk.points.size());
    int steps = tm.steps;
    for(int k : { 0, steps / 2, steps, 2 * steps + 3 }) {
        double expect = walk.pointsAt[tipAt][k].Minus(from).Magnitude();
        CHECK_EQ_EPS(tm.values[i][k], expect);
    }
    // Plotted, and listed.
    double total = tm.start.back() + tm.moves.back().time;
    SolveSpaceUI::PoseTrajectory tr = SS.PoseCurves(hg, { 0.25 * total, 0.75 * total });
    CHECK_TRUE(tr.solved && tr.value.size() == tm.dims.size());
    CHECK_TRUE(std::isfinite(tr.value[i][0]) && std::isfinite(tr.speed[i][0]));
    CHECK_TRUE(fabs(tr.value[i][0] - tr.value[i][1]) > 1e-3);
    // By its handle, as its name is in whatever language another test left.
    SS.MW.Show();
    CHECK_TRUE(FindRow(&SS.MW, ssprintf("   c%03x-", reach.v)) >= 0);

    // Saved, and opened again, it's still watched.
    Platform::Path path = helper->GetAssetPath(__FILE__, "watched.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    CHECK_TRUE(Get(reach)->watched);
}

// The motion tools: the dimensions watched, each with the least and most it is
// in the moves; watched from what's selected, and not, there; and what's
// drawn over the sketch, hidden, shown and removed there.
TEST_CASE(toolbox_watched_and_overlays) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    hEntity base = arm.baseLine.request().entity(1);
    hConstraint reach = AddConstraint(Constraint::Type::PT_PT_DISTANCE, base, arm.tip, {}, {},
                                      1);
    Get(reach)->reference = true;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    WindowsShown shownWindows;
    MotionWindow *tb = &SS.MW;
    tb->tab = MotionWindow::TAB_CHECKS;
    tb->Show();
    CHECK_TRUE(FindRow(tb, "[timing] [design]") >= 0);
    CHECK_TRUE(FindRow(tb, "(none: select dimensions") >= 0);
    std::string handle = ssprintf("   c%03x-", reach.v);
    CHECK_TRUE(FindRow(tb, handle) < 0);

    // Watched from what's selected.
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(reach);
    CHECK_TRUE(Click(tb, FindRow(tb, "[watch selected]"), "[watch selected]"));
    CHECK_TRUE(Get(reach)->watched);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    tb->Show();
    int r = FindRow(tb, handle);
    CHECK_TRUE(r >= 0);
    // With the least it is in the moves, as walked.
    const auto &tm = SS.poseTiming;
    size_t i = std::find(tm.dims.begin(), tm.dims.end(), reach) - tm.dims.begin();
    CHECK_TRUE(i < tm.values.size());
    double least = *std::min_element(tm.values[i].begin(), tm.values[i].end());
    std::string shown = SS.MmToString(least, /*editable=*/true);
    CHECK_TRUE(RowText(tb, r).find(shown) != std::string::npos);
    CHECK_TRUE(Click(tb, r, "[unwatch]"));
    CHECK_FALSE(Get(reach)->watched);

    // A clearance, measured between the two selected, watched.
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(base);
    SS.GW.MakeSelected(arm.tip);
    CHECK_TRUE(Click(tb, FindRow(tb, "[measure clearance"), "[measure clearance"));
    hConstraint gap = {};
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::CLEARANCE) gap = c.h;
    }
    CHECK_TRUE(gap.v != 0 && Get(gap)->watched);

    // What's drawn over the sketch.
    RgbaColor red = RgbaColor::FromFloat(1, 0, 0);
    SS.GW.SetOverlay("sweep of things", { { { Vector::From(0, 0, 0), Vector::From(1, 1, 0) },
                                            red, 1 } });
    tb->Show();
    r = FindRow(tb, "sweep of things");
    CHECK_TRUE(r >= 0);
    CHECK_TRUE(ClickAt(tb, r, 3));
    CHECK_FALSE(SS.GW.FindOverlay("sweep of things")->shown);
    CHECK_TRUE(ClickAt(tb, r, 3));
    CHECK_TRUE(SS.GW.FindOverlay("sweep of things")->shown);
    CHECK_TRUE(Click(tb, r, "[remove]"));
    CHECK_TRUE(SS.GW.overlays.empty());
    CHECK_TRUE(FindRow(tb, "sweep of things") < 0);
}

// Design variables, marked from what's selected, but only those of the
// mechanism, not what moves it between poses; given a value there,
// everywhere; and swept, one walk at a time: the paths of the points followed
// for each value, as they'd be, drawn over the sketch, and listed, to apply.
TEST_CASE(design_variable_swept) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    WindowsShown shownWindows;
    MotionWindow *tb = &SS.MW;
    tb->tab = MotionWindow::TAB_DESIGN;
    CHECK_TRUE(Get(arm.upperLength)->CanBeDesignVariable());
    CHECK_FALSE(Get(arm.tipX)->CanBeDesignVariable());
    CHECK_FALSE(Get(arm.shoulderAngle)->CanBeDesignVariable());
    tb->Show();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.upperLength);
    SS.GW.MakeSelected(arm.tipX);
    CHECK_TRUE(Click(tb, FindRow(tb, "[mark selected]"), "[mark selected]"));
    CHECK_TRUE(Get(arm.upperLength)->designVar && !Get(arm.tipX)->designVar);
    std::string handle = ssprintf("   c%03x-", arm.upperLength.v);
    int r = FindRow(tb, handle);
    CHECK_TRUE(r >= 0);
    // Its range, a fifth either way, with no limits.
    CHECK_TRUE(RowText(tb, r).find(SS.MmToString(8, true) + " mm to " +
                                   SS.MmToString(12, true) + " mm") != std::string::npos);

    // Given a value, everywhere.
    CHECK_TRUE(Click(tb, r, "[change]"));
    CHECK_TRUE(tb->edit.meaning == TextWindow::Edit::DESIGN_VALUE);
    tb->EditControlDone("11");
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    CHECK_EQ_EPS(Get(arm.upperLength)->valA, 11);
    for(int i = 0; i < G()->PoseCount(); i++) CHECK_EQ_EPS(Get(arm.upperLength)->poseValue[i], 11);
    CHECK_EQ_EPS(PointAt(arm.elbow).Minus(PointAt(arm.shoulder)).Magnitude(), 11);
    SS.SetDesignValue(arm.upperLength, 10);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);

    // Swept, from 9 to 12, four values, following the tip, as previewed. At 9
    // the arm can't reach where the tip drives it, in the middle move.
    tb->Show();
    CHECK_TRUE(FindRow(tb, " sweep ") >= 0);
    CHECK_TRUE(SS.FollowedPoints(hg) == std::vector<hEntity>{ arm.tip });
    CHECK_TRUE(SS.StartDesignSweep(arm.upperLength, 9, 12, 4));
    int walks = 0;
    while(SS.StepDesignSweep()) walks++;
    CHECK_TRUE(walks == 3 && !SS.designSweep.running);
    const auto &runs = SS.designSweep.runs;
    CHECK_TRUE(runs.size() == 4);
    CHECK_TRUE(runs[0].walked && !runs[0].solved);
    for(size_t i = 0; i < runs.size(); i++) {
        double upper = 9 + (double)i;
        CHECK_EQ_EPS(runs[i].value, upper);
        CHECK_TRUE(runs[i].paths.size() == 1 && !runs[i].paths[0].empty());
        // At pose A, where the joints drive.
        CHECK_TRUE(Near(runs[i].paths[0][0], Reach(30, 45, upper, 8)));
        if(i == 0) continue;
        CHECK_TRUE(runs[i].solved && !runs[i].pastLimit && runs[i].time > 0);
    }
    // Drawn, each in its own colour; and the sketch as it was.
    const GraphicsWindow::Overlay *o = SS.GW.FindOverlay(SS.designSweep.overlay);
    CHECK_TRUE(o && o->lines.size() >= 4);
    CHECK_FALSE(o->lines.front().color.Equals(o->lines.back().color));
    tb->Show();
    CHECK_TRUE(FindRow(tb, "can't be solved") >= 0);
    CHECK_EQ_EPS(Get(arm.upperLength)->valA, 10);
    // And applied, from its row.
    tb->Show();
    r = FindRow(tb, SS.MmToString(11, true) + " mm");
    r = FindRow(tb, "[apply]", r);
    CHECK_TRUE(r >= 0 && RowText(tb, r).find(SS.MmToString(11, true)) != std::string::npos);
    CHECK_TRUE(Click(tb, r, "[apply]"));
    CHECK_EQ_EPS(Get(arm.upperLength)->valA, 11);

    // Saved, and opened again, still a design variable.
    Platform::Path path = helper->GetAssetPath(__FILE__, "design.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    CHECK_TRUE(Get(arm.upperLength)->designVar && !Get(arm.tipX)->designVar);
    CHECK_TRUE(SS.designSweep.runs.empty() && SS.GW.overlays.empty());
}

// An arm whose tip drives it out till it's nearly straight, where the joints
// turn far for a little of the tip's way: the moves are near singular there,
// at their end, but not at their start; shown, and listed in the motion tools;
// and with that turned off, not.
TEST_CASE(near_singular_flagged) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 90, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.elbowAngle, 1);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0.5);
    DriveByTip(arm);
    SS.MovePoseTo(hg, 0);
    Retime();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    const auto &walk = SS.poseWalk;
    int steps = G()->PoseSteps();
    CHECK_TRUE((int)walk.conditionAt.size() == steps + 1);
    CHECK_TRUE(walk.conditionAt[0] > 0 && walk.conditionAt[steps] > 0);
    CHECK_TRUE(walk.conditionAt[steps] < walk.conditionAt[0] / 10);
    CHECK_TRUE(SS.PoseNearSingularIn(0));
    CHECK_TRUE(walk.leastConditionAt[0] >= steps - 2);
    const auto &flags = SS.posePreview.flags;
    int k0 = SS.posePreview.firstStep;
    CHECK_TRUE(flags[0 - k0] == SolveSpaceUI::POSE_SAMPLE_OK);
    CHECK_TRUE(flags[steps - k0] == SolveSpaceUI::POSE_SAMPLE_NEAR_SINGULAR);
    {
        WindowsShown shownWindows;
        SS.MW.tab = MotionWindow::TAB_CHECKS;
        SS.MW.Show();
        int below = FindRow(&SS.MW, "near singular below");
        CHECK_TRUE(below >= 0);
        int r = FindRow(&SS.MW, G()->PoseMoveName(0), below);
        CHECK_TRUE(r >= 0 && RowText(&SS.MW, r).find("near singular") != std::string::npos);
        // And in the timing, under the move.
        SS.MW.tab = MotionWindow::TAB_TIMING;
        SS.MW.Show();
        CHECK_TRUE(FindRow(&SS.MW, "near singular") >= 0);
        // Turned off.
        SS.MW.tab = MotionWindow::TAB_CHECKS;
        SS.MW.Show();
        CHECK_TRUE(Click(&SS.MW, FindRow(&SS.MW, "near singular below"), "0.1"));
        CHECK_TRUE(SS.MW.edit.meaning == TextWindow::Edit::SINGULAR_BELOW);
        SS.MW.EditControlDone("never");
    }
    CHECK_FALSE(SS.PoseNearSingularIn(0));
    for(int f : SS.posePreview.flags) CHECK_TRUE(f != SolveSpaceUI::POSE_SAMPLE_NEAR_SINGULAR);
    SS.poseWalk.singularBelow = 0.1;
}

// The cam laws: each a shape of its own for all of the move, from rest to
// rest, starting and ending at S of 0 and 1, half way at half time; going as
// fast and speeding up as hard as its formula says; timed as quick as the
// limits allow, the one that its peaks meet, which then meets it; chosen in
// the motion window's shape column, by name, or a number for an S-curve; and
// saved.
TEST_CASE(cam_laws) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.PoseTimingReady(hg));
    // Typed, two seconds, to see each shape.
    G()->poseTime[1] = 2;
    struct Law { int law; double at4, cv, ca; };
    const double A = 8 * PI / (PI + 2);
    const Law laws[] = {
        { Group::LAW_CYCLOIDAL, 0.25 - 1 / (2 * PI), 2, 2 * PI },
        { Group::LAW_HARMONIC, (1 - cos(PI / 4)) / 2, PI / 2, PI * PI / 2 },
        { Group::LAW_MODIFIED_SINE, (2 + PI / 4 - 2.25 * sin(PI / 3 + PI / 3)) / (4 + PI),
          4 * PI / (4 + PI), 4 * PI * PI / (4 + PI) },
        { Group::LAW_MODIFIED_TRAPEZOID, NAN, 2, A },
        { Group::LAW_345, 10.0 / 64 - 15.0 / 256 + 6.0 / 1024, 1.875, 10 / sqrt(3.0) },
        { Group::LAW_4567, 35.0 / 256 - 84.0 / 1024 + 70.0 / 4096 - 20.0 / 16384, 2.1875, NAN },
    };
    for(const Law &l : laws) {
        G()->poseLaw[1] = l.law;
        Retime();
        CHECK_TRUE(SS.PoseTimingReady(hg));
        const auto &m = SS.poseTiming.moves[0];
        CHECK_TRUE(m.law == l.law);
        CHECK_EQ_EPS(m.time, 2);
        double sd, sdd;
        CHECK_EQ_EPS(SS.PoseSAtTime(hg, 0, &sd, &sdd), 0);
        CHECK_EQ_EPS(sd, 0);
        CHECK_EQ_EPS(SS.PoseSAtTime(hg, 2, &sd, &sdd), 1);
        CHECK_EQ_EPS(sd, 0);
        CHECK_EQ_EPS(SS.PoseSAtTime(hg, 1, &sd, &sdd), 0.5);
        // At its fastest half way, as fast as its peak.
        CHECK_TRUE(fabs(sd - l.cv / 2) < 1e-4);
        if(std::isfinite(l.at4)) CHECK_TRUE(fabs(SS.PoseSAtTime(hg, 0.5) - l.at4) < 1e-9);
        // How fast it goes is how fast S changes, and how hard, how fast that
        // does, through all of the move.
        double worst = 0, most = 0;
        for(int i = 1; i < 200; i++) {
            double t = 2.0 * i / 200, h = 1e-5, a, b, sdA, sdB;
            a = SS.PoseSAtTime(hg, t - h, &sdA);
            b = SS.PoseSAtTime(hg, t + h, &sdB);
            SS.PoseSAtTime(hg, t, &sd, &sdd);
            worst = max(worst, fabs((b - a) / (2 * h) - sd));
            worst = max(worst, fabs((sdB - sdA) / (2 * h) - sdd) / 10);
            most = max(most, fabs(sdd));
        }
        CHECK_TRUE(worst < 1e-4);
        if(std::isfinite(l.ca)) CHECK_TRUE(fabs(most - l.ca / 4) < 2e-3 * l.ca);
        // The shoulder's peaks, as the law's, over its 70 degrees.
        size_t i = std::find(SS.poseTiming.dims.begin(), SS.poseTiming.dims.end(),
                             arm.shoulderAngle) - SS.poseTiming.dims.begin();
        CHECK_TRUE(i < m.peakSpeed.size());
        CHECK_TRUE(fabs(m.peakSpeed[i] - 70 * l.cv / 2) < 1e-6 * 70 * l.cv);
    }

    // Auto, as quick as the limits allow: cycloidal at 10 degrees a second and
    // 20 a second squared goes twice as fast at most as on average, so 70
    // degrees takes 14 s, which meets the speed limit, not the acceleration's.
    G()->poseTime[1] = 0;
    G()->poseLaw[1] = Group::LAW_CYCLOIDAL;
    Get(arm.shoulderAngle)->maxSpeed = 10;
    Get(arm.shoulderAngle)->maxAccel = 20;
    Retime();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    {
        const auto &m = SS.poseTiming.moves[0];
        CHECK_EQ_EPS(m.time, 14);
        CHECK_TRUE(m.why == SolveSpaceUI::MOVE_TIME_SPEED && m.limitedBy == arm.shoulderAngle);
        size_t i = std::find(SS.poseTiming.dims.begin(), SS.poseTiming.dims.end(),
                             arm.shoulderAngle) - SS.poseTiming.dims.begin();
        CHECK_TRUE(fabs(m.peakSpeed[i] - 10) < 1e-6);
        CHECK_TRUE(m.peakAccel[i] <= 20);
    }
    // And 3-4-5 with only the acceleration limited, which then meets it.
    Get(arm.shoulderAngle)->maxSpeed = 0;
    G()->poseLaw[1] = Group::LAW_345;
    Retime();
    {
        const auto &m = SS.poseTiming.moves[0];
        CHECK_TRUE(fabs(m.time - sqrt(70 * (10 / sqrt(3.0)) / 20)) < 1e-6);
        CHECK_TRUE(m.why == SolveSpaceUI::MOVE_TIME_ACCEL);
        size_t i = std::find(SS.poseTiming.dims.begin(), SS.poseTiming.dims.end(),
                             arm.shoulderAngle) - SS.poseTiming.dims.begin();
        CHECK_TRUE(fabs(m.peakAccel[i] - 20) < 1e-3);
    }
    // No peak of a law can be set by how long it speeds up for, which it
    // hasn't, of its own.
    G()->poseTime[1] = 3;
    Retime();
    CHECK_FALSE(SS.PosePeakCanBeSet(hg, 1, arm.shoulderAngle));

    // In the motion window, by name.
    {
        WindowsShown shownWindows;
        SS.MW.Show();
        CHECK_TRUE(FindRow(&SS.MW, "shape") >= 0);
        int r = FindRow(&SS.MW, "3-4-5");
        CHECK_TRUE(r >= 0);
        CHECK_TRUE(Click(&SS.MW, r, "3-4-5"));
        CHECK_TRUE(SS.MW.edit.meaning == TextWindow::Edit::POSE_JERK);
        SS.MW.EditControlDone("modified sine");
        CHECK_TRUE(G()->poseLaw[1] == Group::LAW_MODIFIED_SINE);
        CHECK_TRUE(MotionWindow::EditJerk(hg, 1, "min snap"));
        CHECK_TRUE(G()->poseLaw[1] == Group::LAW_4567);
        CHECK_TRUE(MotionWindow::EditJerk(hg, 1, "Cycloidal"));
        CHECK_TRUE(G()->poseLaw[1] == Group::LAW_CYCLOIDAL);
        CHECK_TRUE(MotionWindow::EditJerk(hg, 1, "0.5"));
        CHECK_TRUE(G()->poseLaw[1] == Group::LAW_TRAPEZOID);
        CHECK_EQ_EPS(G()->poseJerk[1], 0.5);
        CHECK_TRUE(G()->PoseShapeName(1) == "S-curve 0.5");
        CHECK_TRUE(MotionWindow::EditJerk(hg, 1, "s-curve"));
        CHECK_EQ_EPS(G()->poseJerk[1], 1);
        CHECK_FALSE(MotionWindow::EditJerk(hg, 1, "wobbly"));
        CHECK_TRUE(MotionWindow::EditJerk(hg, 1, "harmonic"));
    }

    // Saved, and kept with its move as a pose is put before it.
    Platform::Path path = helper->GetAssetPath(__FILE__, "laws.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    CHECK_TRUE(G()->poseLaw[1] == Group::LAW_HARMONIC);
    StubUndoMenus();
    SS.InsertPose(SS.GW.activeGroup, 0);
    CHECK_TRUE(G()->poseLaw[2] == Group::LAW_HARMONIC && G()->poseLaw[0] == 0);
}

// The paths of the points followed made into geometry: in a sketch of its
// own after the group, which is then active, each move's path a chain of
// splines through every step of the walk, joined end to end; undone at once.
TEST_CASE(paths_into_splines) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.FollowedPoints(hg) == std::vector<hEntity>{ arm.tip });
    size_t at = std::find(SS.poseWalk.points.begin(), SS.poseWalk.points.end(), arm.tip) -
                SS.poseWalk.points.begin();
    CHECK_TRUE(at < SS.poseWalk.pointsAt.size());
    const std::vector<Vector> tip = SS.poseWalk.pointsAt[at];
    int groups = SK.groupOrder.n, steps = G()->PoseSteps(), moves = G()->PoseCount() - 1;
    CHECK_TRUE(SS.MakePathsIntoSplines(hg));
    CHECK_TRUE(SK.groupOrder.n == groups + 1);
    Group *paths = SK.GetGroup(SS.GW.activeGroup);
    CHECK_TRUE(paths->h != hg && paths->type == Group::Type::DRAWING_3D);
    CHECK_TRUE(paths->name == "paths" && paths->IsSolvedOkay());
    std::vector<Entity *> splines;
    for(Entity &e : SK.entity) {
        if(e.group == paths->h && e.type == Entity::Type::CUBIC) splines.push_back(&e);
    }
    int chunks = (steps + 8) / 9;
    CHECK_TRUE((int)splines.size() == moves * chunks);
    // Through every step, in order, each spline from where the last ended.
    std::vector<Vector> through;
    for(Entity *e : splines) {
        int count = 4 + e->extraPoints;
        CHECK_TRUE(count <= MAX_POINTS_IN_ENTITY);
        for(int i = 0; i < count; i++) {
            if(i == 1 || i == count - 2) continue;
            Vector p = SK.GetEntity(e->point[i])->PointGetNum();
            if(i == 0 && !through.empty()) {
                CHECK_TRUE(p.Minus(through.back()).Magnitude() < 1e-6);
                continue;
            }
            through.push_back(p);
        }
    }
    CHECK_TRUE(through.size() == tip.size());
    for(size_t k = 0; k < tip.size(); k++) CHECK_TRUE(through[k].Minus(tip[k]).Magnitude() < 1e-6);
    int joined = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.group == paths->h && c.type == Constraint::Type::POINTS_COINCIDENT) joined++;
    }
    CHECK_TRUE(joined == (int)splines.size() - 1);

    SS.UndoUndo();
    CHECK_TRUE(SK.groupOrder.n == groups && SS.GW.activeGroup == hg);
}

// The moves exported for a controller to play, every hundredth of a second:
// the joints, the arm's two joint angles, though the tip drives one move, as
// a ROS trajectory in radians, a C table in degrees, and a URScript; and the
// path of the tip, followed, as G-code, in the workplane.
TEST_CASE(trajectory_formats) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    using Format = SolveSpaceUI::TrajectoryFormat;
    CHECK_TRUE(SS.PoseExportedJoints(hg) ==
               (std::vector<hConstraint>{ arm.shoulderAngle, arm.elbowAngle }));
    double total = SS.PoseTimelineLength(hg);
    int samples = (int)floor(total / 0.01 + 1e-9) + 1;
    if(total - (samples - 1) * 0.01 > 1e-9 * total) samples++;
    auto count = [](const std::string &s, const std::string &what) {
        int n = 0;
        for(size_t at = s.find(what); at != std::string::npos; at = s.find(what, at + 1)) n++;
        return n;
    };
    SolveSpaceUI::PoseTrajectory every = SS.SamplePoseTrajectoryEvery(hg, 0.01, {});
    CHECK_TRUE(every.solved && (int)every.time.size() == samples);
    CHECK_EQ_EPS(every.time[1] - every.time[0], 0.01);
    CHECK_EQ_EPS(every.time.back(), total);

    std::string why;
    std::string ros = SS.PoseTrajectoryText(hg, Format::ROS_JSON, 0.01, &why);
    CHECK_TRUE(!ros.empty());
    std::string names = "\"joint_names\": [\"" + Get(arm.shoulderAngle)->DescriptionString() +
                        "\", \"" + Get(arm.elbowAngle)->DescriptionString() + "\"]";
    CHECK_TRUE(ros.find(names) != std::string::npos);
    CHECK_TRUE(count(ros, "\"positions\"") == samples);
    CHECK_TRUE(ros.find("{\"positions\": [" + ssprintf("%.9g, %.9g", 30 * PI / 180, 45 * PI / 180) +
                        "]") != std::string::npos);
    CHECK_TRUE(ros.find("\"time_from_start\": {\"sec\": 0, \"nanosec\": 10000000}") !=
               std::string::npos);

    std::string header = SS.PoseTrajectoryText(hg, Format::ARDUINO, 0.01);
    CHECK_TRUE(header.find(ssprintf("#define TRAJECTORY_SAMPLES %d", samples)) != std::string::npos);
    CHECK_TRUE(header.find("#define TRAJECTORY_JOINTS 2") != std::string::npos);
    CHECK_TRUE(header.find("{ 30.000000f, 45.000000f },") != std::string::npos);
    CHECK_TRUE(count(header, "    { ") == samples);

    std::string ur = SS.PoseTrajectoryText(hg, Format::URSCRIPT, 0.01);
    CHECK_TRUE(ur.find("movej([0.523599, 0.785398, 0.000000, 0.000000, 0.000000, 0.000000]") !=
               std::string::npos);
    CHECK_TRUE(count(ur, "servoj(") == samples - 1);
    CHECK_TRUE(ur.find("solvespace_moves()\n", ur.size() - 25) != std::string::npos);

    std::string gcode = SS.PoseTrajectoryText(hg, Format::GCODE, 0.01);
    Vector a = Reach(30, 45, 10, 8);
    CHECK_TRUE(gcode.find("; In the group's workplane.") != std::string::npos);
    CHECK_TRUE(gcode.find(ssprintf("G0 X%.4f Y%.4f Z0.0000", a.x, a.y)) != std::string::npos);
    CHECK_TRUE(count(gcode, "G1 X") == samples - 1);
    CHECK_TRUE(gcode.compare(gcode.size() - 3, 3, "M2\n") == 0);

    // Not timed, nothing.
    SS.SetPoseMode(hg, false);
    CHECK_TRUE(SS.PoseTrajectoryText(hg, Format::ROS_JSON, 0.01, &why).empty());
    CHECK_TRUE(why.find("timed") != std::string::npos);
}

// The motion window's tabs: each shown by its link, or from the Motion menu,
// which also opens the window there; before there are moves, each says how
// to begin. The design tab's sweep row, before there's anything to sweep,
// says how; and the guide, from any.
TEST_CASE(motion_window_tabs) {
    CHECK_LOAD("workplane.slvs");
    WindowsShown shownWindows;
    MotionWindow *mw = &SS.MW;
    for(int t : { MotionWindow::TAB_TIMING, MotionWindow::TAB_DESIGN, MotionWindow::TAB_CHECKS,
                  MotionWindow::TAB_OUTPUT }) {
        mw->tab = t;
        mw->Show();
        CHECK_TRUE(FindRow(mw, "to begin, in the group of the mechanism") >= 0);
        CHECK_TRUE(FindRow(mw, "Motion > Teach New Pose") >= 0);
    }
    WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    mw->tab = MotionWindow::TAB_TIMING;
    mw->Show();
    CHECK_TRUE(FindRow(mw, " moves") >= 0 && FindRow(mw, " plots") >= 0);
    int r = FindRow(mw, "[design]");
    CHECK_TRUE(Click(mw, r, "[design]"));
    CHECK_TRUE(mw->tab == MotionWindow::TAB_DESIGN);
    CHECK_TRUE(FindRow(mw, "mark a design variable above") >= 0);
    CHECK_TRUE(FindRow(mw, " plots") < 0);
    CHECK_TRUE(Click(mw, FindRow(mw, "[checks]"), "[checks]"));
    CHECK_TRUE(FindRow(mw, "near singular below") >= 0 && FindRow(mw, " watched") >= 0);
    CHECK_TRUE(FindRow(mw, "clearance between sweeps") >= 0);
    CHECK_TRUE(Click(mw, FindRow(mw, "[output]"), "[output]"));
    CHECK_TRUE(FindRow(mw, "[ROS trajectory]") >= 0 && FindRow(mw, "[paths as splines") >= 0);
    // From the Motion menu.
    MotionWindow::MenuMotion(Command::MOTION_TIMING);
    CHECK_TRUE(mw->tab == MotionWindow::TAB_TIMING && SS.GW.showMotionWindow);
    MotionWindow::MenuMotion(Command::MOTION_CHECKS);
    CHECK_TRUE(mw->tab == MotionWindow::TAB_CHECKS);

    // The guide, beside the program, or for a build, in the source.
    CHECK_TRUE(FindRow(mw, "[guide]") >= 0);
    Platform::Path guide = SS.MotionToolsGuide();
    CHECK_TRUE(!guide.IsEmpty() && Platform::FileExists(guide));

    // Watched and made design variables from the menu, from what's selected.
    Arm arm = {};
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && c.type == Constraint::Type::PT_PT_DISTANCE && !arm.upperLength.v) {
            arm.upperLength = c.h;
        }
    }
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.upperLength);
    MotionWindow::MenuMotion(Command::MOTION_DESIGN_VAR);
    CHECK_TRUE(Get(arm.upperLength)->designVar);
    SS.GW.MakeSelected(arm.upperLength);
    MotionWindow::MenuMotion(Command::MOTION_WATCH);
    CHECK_TRUE(Get(arm.upperLength)->watched);

    // A sweep's results, cleared.
    CHECK_TRUE(SS.StartDesignSweep(arm.upperLength, 10, 11, 2));
    while(SS.StepDesignSweep()) {}
    mw->tab = MotionWindow::TAB_DESIGN;
    mw->Show();
    r = FindRow(mw, " sweep ");
    CHECK_TRUE(Click(mw, r, "[clear]"));
    CHECK_TRUE(SS.designSweep.runs.empty() && SS.GW.overlays.empty());
    CHECK_TRUE(RowText(mw, FindRow(mw, " sweep ")).find("[clear]") == std::string::npos);
    // And the moves stepped and played from the menu.
    double s0 = G()->poseS;
    MotionWindow::MenuMotion(Command::MOTION_STEP_FORWARD);
    CHECK_TRUE(G()->poseS > s0);
}

// The arm taught as TaughtArm, in pose mode at B; and then a second motion
// set, made new, with poses of its own: A at -30, 60 and B at 10, 20, the
// lower link as it was left, 12, in pose mode at A.
static void ArmWithTwoMotionSets(Test::Helper *helper, Arm *made) {
    Arm arm = TaughtArm();
    *made = arm;
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    Vector tip = PointAt(arm.tip);
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/false));
    // Still where it was, with nothing taught, in pose mode to teach it.
    CHECK_TRUE(G()->MotionSetCount() == 2 && G()->activeMotionSet == 1);
    CHECK_TRUE(G()->PoseCount() == 0 && G()->poseMode && Solved());
    CHECK_TRUE(Near(PointAt(arm.tip), tip));
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg) CHECK_TRUE(c.poseTaught == 0);
    }
    // Taught by values, out of pose mode, where teaching doesn't then edit.
    SS.SetPoseMode(hg, false);
    SetValue(arm.shoulderAngle, -30);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 10);
    SetValue(arm.elbowAngle, 20);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->PoseModeActive());
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(-30, 60, 10, 12)));
}

// A joint angle's direction flipped, with two motion sets: the arm where it was
// at each pose of each, and along the moves; the values negated, in both sets;
// and its limits the other way round. And flipped back, all as it was.
TEST_CASE(joint_direction_flipped_in_every_motion_set) {
    CHECK_LOAD("workplane.slvs");
    Arm arm;
    ArmWithTwoMotionSets(helper, &arm);
    hGroup hg = SS.GW.activeGroup;
    Constraint *e = Get(arm.elbowAngle);
    e->limits = Constraint::LIMIT_MIN | Constraint::LIMIT_MAX;
    e->limitMin = 0;
    e->limitMax = 90;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    // Where the tip is at every pose, and half way, of each set; and the
    // elbow's values there.
    bool solvedAll = true;
    auto everywhere = [&](std::vector<double> *values) -> std::vector<Vector> {
        std::vector<Vector> at;
        for(int set : { 0, 1, 1 }) {
            solvedAll = SS.SwitchMotionSet(hg, set) && solvedAll;
            for(double s : { 0.0, 0.5, 1.0 }) {
                solvedAll = SS.MovePoseTo(hg, s) && Solved() && solvedAll;
                at.push_back(PointAt(arm.tip));
                if(values) values->push_back(Get(arm.elbowAngle)->valA);
            }
        }
        return at;
    };
    std::vector<double> before, after;
    std::vector<Vector> was = everywhere(&before);
    int way = Get(arm.elbowAngle)->jointAngle;

    CHECK_TRUE(SS.FlipJointDirection(arm.elbowAngle));
    CHECK_TRUE(Get(arm.elbowAngle)->jointAngle == -way);
    CHECK_TRUE(Get(arm.elbowAngle)->limits == (Constraint::LIMIT_MIN | Constraint::LIMIT_MAX));
    CHECK_EQ_EPS(Get(arm.elbowAngle)->limitMin, -90);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->limitMax, 0);
    std::vector<Vector> is = everywhere(&after);
    CHECK_TRUE(is.size() == was.size());
    for(size_t i = 0; i < was.size(); i++) {
        CHECK_TRUE(Near(is[i], was[i]));
        CHECK_EQ_EPS(after[i], -before[i]);
    }

    CHECK_TRUE(SS.FlipJointDirection(arm.elbowAngle));
    CHECK_TRUE(Get(arm.elbowAngle)->jointAngle == way);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->limitMin, 0);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->limitMax, 90);
    is = everywhere(NULL);
    for(size_t i = 0; i < was.size(); i++) CHECK_TRUE(Near(is[i], was[i]));
    CHECK_TRUE(solvedAll);
}

// For analysis, everything of every motion set at once: a folder of each,
// with an image at each pose, the dimensions with aliases tabled by pose, the
// paths as an image and a drawing, the trajectory and the warnings; and a page
// of it all. And the group left as it was, its own set, where it was in it.
TEST_CASE(analysis_of_every_motion_set) {
    CHECK_LOAD("workplane.slvs");
    Arm arm;
    ArmWithTwoMotionSets(helper, &arm);
    hGroup hg = SS.GW.activeGroup;
    for(int set : { 0, 1 }) {
        CHECK_TRUE(SS.SwitchMotionSet(hg, set));
        Get(arm.shoulderAngle)->alias = "JT1";
        Get(arm.elbowAngle)->alias = "JT2";
    }
    CHECK_TRUE(SS.MovePoseTo(hg, 0.25));
    Vector tip = PointAt(arm.tip);
    // The tip's path previewed, as it's left.
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    CHECK_FALSE(SS.posePreview.paths.empty());

    Platform::Path page = helper->GetAssetPath(__FILE__, "analysis.html", "out");
    CHECK_TRUE(SS.ExportAnalysis(hg, page));
    CHECK_TRUE(G()->activeMotionSet == 1);
    CHECK_EQ_EPS(G()->poseS, 0.25);
    CHECK_TRUE(Near(PointAt(arm.tip), tip));
    CHECK_TRUE(SS.posePreview.group == hg);
    CHECK_TRUE(SS.GW.caption.empty());
    CHECK_FALSE(SS.progress.shown);

    std::string html;
    CHECK_TRUE(ReadFile(page, &html));
    CHECK_TRUE(html.find(">main</h2>") != std::string::npos);
    CHECK_TRUE(html.find(">set 2</h2>") != std::string::npos);
    CHECK_TRUE(html.find("2%20set%202/pose%20B.png") != std::string::npos);
    // Each video loaded only as it's played, its first frame shown till then.
    CHECK_TRUE(html.find("<video controls loop preload=\"none\" poster=\"2%20set%202/"
                         "moves.png\" src=\"2%20set%202/moves.mp4\">") != std::string::npos);
    const char *files[] = { "pose A.png", "pose B.png", "dimensions.csv", "paths.png",
                            "paths.svg", "trajectory.csv", "trajectory.svg", "warnings.txt",
                            "moves.mp4", "moves.png" };
    for(const char *dir : { "1 main", "2 set 2" }) {
        Platform::Path at = page.Parent().Join(dir);
        for(const char *file : files) CHECK_TRUE(FileExists(at.Join(file)));
        // An image of the sketch, as it's viewed.
        std::string png;
        CHECK_TRUE(ReadFile(at.Join("pose A.png"), &png));
        CHECK_TRUE(png.size() > 1000 && png.substr(1, 3) == "PNG");
        std::string svg;
        CHECK_TRUE(ReadFile(at.Join("paths.svg"), &svg));
        CHECK_TRUE(svg.find("<svg") != std::string::npos);
        // With the paths in it, in their own style.
        CHECK_TRUE(svg.find("class='sb'") != std::string::npos);
        // And the video of the moves, an MP4.
        std::string mp4;
        CHECK_TRUE(ReadFile(at.Join("moves.mp4"), &mp4));
        CHECK_TRUE(mp4.size() > 1000 && mp4.substr(4, 4) == "ftyp");
    }
    // The dimensions with aliases, at each pose of the set: as taught.
    std::string csv;
    CHECK_TRUE(ReadFile(page.Parent().Join("2 set 2").Join("dimensions.csv"), &csv));
    CHECK_TRUE(csv.find("dimension,unit,A,B\n") == 0);
    CHECK_TRUE(csv.find("JT1,deg,-30,10\n") != std::string::npos);
    CHECK_TRUE(csv.find("JT2,deg,60,20\n") != std::string::npos);
    std::string warnings;
    CHECK_TRUE(ReadFile(page.Parent().Join("2 set 2").Join("warnings.txt"), &warnings));
    CHECK_TRUE(warnings == "nothing wrong along the moves\n");

    for(const char *dir : { "1 main", "2 set 2" }) {
        Platform::Path at = page.Parent().Join(dir);
        for(const char *file : files) RemoveFile(at.Join(file));
        Platform::RemoveEmptyDirectory(at);
    }
    RemoveFile(page);
}

// A motion set left out of the analysis, as a throwaway: none of it exported,
// and named on the page as left out; kept so as the set's switched away from
// and back to, and saved. Each set's drive set named on the page; and with
// every set left out, nothing exported.
TEST_CASE(analysis_leaves_out_unticked_sets) {
    CHECK_LOAD("workplane.slvs");
    Arm arm;
    ArmWithTwoMotionSets(helper, &arm);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.shoulderAngle, arm.elbowAngle }));
    SK.GetGroup(hg)->driveSets[0].name = "joints";
    // Ticked, as a set is, till it's unticked.
    CHECK_FALSE(G()->motionSets[0].leftOut || G()->motionSets[1].leftOut);
    MotionWindow::ScreenAnalysisSet(0, 0);
    CHECK_TRUE(G()->motionSets[0].leftOut);
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    CHECK_TRUE(G()->motionSets[0].leftOut);
    CHECK_FALSE(G()->motionSets[1].leftOut);
    Platform::Path saved = helper->GetAssetPath(__FILE__, "leftout.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(saved));
    CHECK_TRUE(SS.LoadFromFile(saved));
    SS.AfterNewFile();
    RemoveFile(saved);
    hg = SS.GW.activeGroup;
    CHECK_TRUE(G()->motionSets[0].leftOut);
    CHECK_FALSE(G()->motionSets[1].leftOut);

    Platform::Path page = helper->GetAssetPath(__FILE__, "leftout.html", "out");
    CHECK_TRUE(SS.ExportAnalysis(hg, page));
    CHECK_FALSE(FileExists(page.Parent().Join("1 main").Join("dimensions.csv")));
    CHECK_TRUE(FileExists(page.Parent().Join("2 set 2").Join("dimensions.csv")));
    std::string html;
    CHECK_TRUE(ReadFile(page, &html));
    CHECK_TRUE(html.find(">main</h2>") == std::string::npos);
    CHECK_TRUE(html.find(">set 2</h2>") != std::string::npos);
    CHECK_TRUE(html.find("Left out: main.") != std::string::npos);
    CHECK_TRUE(html.find("<p>Driven by joints.</p>") != std::string::npos);
    const char *files[] = { "pose A.png", "pose B.png", "dimensions.csv", "paths.png",
                            "paths.svg", "trajectory.csv", "trajectory.svg", "warnings.txt",
                            "moves.mp4" };
    Platform::Path at = page.Parent().Join("2 set 2");
    for(const char *file : files) RemoveFile(at.Join(file));
    Platform::RemoveEmptyDirectory(at);
    RemoveFile(page);

    MotionWindow::ScreenAnalysisSet(0, 1);
    CHECK_TRUE(G()->motionSets[1].leftOut);
    CHECK_FALSE(SS.ExportAnalysis(hg, page));
    CHECK_FALSE(FileExists(page));
}

// Mirrored across a line: where a point would be.
static Vector MirroredOver(Vector p, Vector a, Vector b) {
    Vector d = b.Minus(a).WithMagnitude(1), r = p.Minus(a);
    return a.Plus(d.ScaledBy(2 * r.Dot(d))).Minus(r);
}

// A fixed line, of the active group, dragged where it is.
static hRequest FixedLine(Vector a, Vector b) {
    hRequest hr = AddLine(a, b);
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, hr.entity(i), Entity::NO_ENTITY,
                              Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return hr;
}

// Of each pose, where the points are.
static std::vector<std::vector<Vector>> AtEachPose(const std::vector<hEntity> &points) {
    std::vector<std::vector<Vector>> at;
    hGroup hg = SS.GW.activeGroup;
    for(int i = 0; i < G()->PoseCount(); i++) {
        if(!SS.MovePoseTo(hg, i)) return {};
        at.push_back({});
        for(hEntity he : points) at.back().push_back(PointAt(he));
    }
    return at;
}

// The poses of the arm mirrored across a line through its origin, the base
// line: at every pose, each joint turned the other way, the lengths as they
// were, the elbow and tip where mirrored they'd be, and the base as it was.
// Mirrored again, as it was; and that undone, mirrored.
TEST_CASE(motion_set_mirrored_across_line_through_origin) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->PoseModeActive());
    std::vector<std::vector<Vector>> was = AtEachPose({ arm.elbow, arm.tip });
    CHECK_TRUE(was.size() == 2);
    Vector a = PointAt(SK.GetEntity(arm.baseLine)->point[0]),
           b = PointAt(SK.GetEntity(arm.baseLine)->point[1]);

    std::string report;
    CHECK_TRUE(SS.MirrorMotionSet(hg, arm.baseLine, &report));
    CHECK_TRUE(report.find("Mirrored 2 dimensions") == 0);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], -30);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], -100);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[0], -45);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[1], 60);
    CHECK_EQ_EPS(Get(arm.upperLength)->poseValue[1], 10);
    CHECK_EQ_EPS(Get(arm.lowerLength)->poseValue[1], 12);
    std::vector<std::vector<Vector>> is = AtEachPose({ arm.elbow, arm.tip });
    CHECK_TRUE(is.size() == 2);
    for(int i = 0; i < 2; i++) {
        for(int k = 0; k < 2; k++) CHECK_TRUE(Near(is[i][k], MirroredOver(was[i][k], a, b)));
    }
    CHECK_TRUE(Near(PointAt(SK.GetEntity(arm.baseLine)->point[0]), a));

    // Mirrored back.
    CHECK_TRUE(SS.MirrorMotionSet(hg, arm.baseLine, &report));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 100);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[1], -60);
    is = AtEachPose({ arm.elbow, arm.tip });
    for(int i = 0; i < 2; i++) {
        for(int k = 0; k < 2; k++) CHECK_TRUE(Near(is[i][k], was[i][k]));
    }
    // And that undone.
    SS.UndoUndo();
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], -100);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[0], -45);

    // As the menu does it, of the line selected.
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.baseLine);
    MotionWindow::MenuMotion(Command::MOTION_MIRROR);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 100);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[0], 45);
}

// With the arm lying along the line at one pose, its elbow and tip on it
// there: those mirrored too, onto themselves, not hinges that cut the arm
// from what's mirrored at the other poses.
TEST_CASE(motion_set_mirrored_with_arm_along_line_at_a_pose) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SetValue(arm.shoulderAngle, 0);
    SetValue(arm.elbowAngle, 0);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->PoseCount() == 3);
    std::vector<std::vector<Vector>> was = AtEachPose({ arm.elbow, arm.tip });
    CHECK_TRUE(was.size() == 3);
    CHECK_EQ_EPS(was[2][1].y, 0);
    Vector a = PointAt(SK.GetEntity(arm.baseLine)->point[0]),
           b = PointAt(SK.GetEntity(arm.baseLine)->point[1]);

    std::string report;
    CHECK_TRUE(SS.MirrorMotionSet(hg, arm.baseLine, &report));
    CHECK_TRUE(report.find("Mirrored 2 dimensions") == 0);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], -100);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[0], -45);
    std::vector<std::vector<Vector>> is = AtEachPose({ arm.elbow, arm.tip });
    CHECK_TRUE(is.size() == 3);
    for(int i = 0; i < 3; i++) {
        for(int k = 0; k < 2; k++) CHECK_TRUE(Near(is[i][k], MirroredOver(was[i][k], a, b)));
    }
}

// With a station by the arm, placed by dimensions held through the moves at
// their own values, as a support is: it mirrored too, those held at their
// values mirrored; and the arm as it always is.
TEST_CASE(motion_set_mirrored_with_station_held_through_moves) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    hRequest station = AddLine(Vector::From(0, 0, 0), Vector::From(4, -5, 0));
    hEntity at = station.entity(2);
    Constraint::ConstrainCoincident(station.entity(1), arm.shoulder);
    hConstraint off = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, at, {}, arm.baseLine, {}, 5);
    hConstraint from = AddConstraint(Constraint::Type::PT_PT_DISTANCE, at, arm.shoulder, {}, {},
                                     sqrt(41));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Solved());
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, -60);
    SS.TeachPose(hg, 1);
    int all = (1 << G()->PoseCount()) - 1;
    for(hConstraint hc : { off, from }) {
        Get(hc)->poseFree = all;
        Get(hc)->poseHeld = all;
    }
    SS.SetPoseMode(hg, true);
    std::vector<std::vector<Vector>> was = AtEachPose({ arm.elbow, arm.tip, at });
    CHECK_TRUE(was.size() == 2);
    Vector a = PointAt(SK.GetEntity(arm.baseLine)->point[0]),
           b = PointAt(SK.GetEntity(arm.baseLine)->point[1]);

    std::string report;
    CHECK_TRUE(SS.MirrorMotionSet(hg, arm.baseLine, &report));
    CHECK_TRUE(report.find("Mirrored 3 dimensions") == 0);
    std::vector<std::vector<Vector>> is = AtEachPose({ arm.elbow, arm.tip, at });
    CHECK_TRUE(is.size() == 2);
    for(int i = 0; i < 2; i++) {
        for(int k = 0; k < 3; k++) CHECK_TRUE(Near(is[i][k], MirroredOver(was[i][k], a, b)));
    }
    CHECK_EQ_EPS(Get(from)->valA, sqrt(41));
}

// Across a line through the origin at 45 degrees: the shoulder at 90 less
// what it was, the elbow the other way, the tip with its x and y swapped. And
// across one that misses the origin, which the arm, fixed there, can't be:
// refused, with nothing changed.
TEST_CASE(motion_set_mirrored_across_slanted_line) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    std::vector<std::vector<Vector>> was = AtEachPose({ arm.tip });
    hRequest slant = FixedLine(Vector::From(0, 0, 0), Vector::From(5, 5, 0));
    std::string report;
    CHECK_TRUE(SS.MirrorMotionSet(hg, slant.entity(0), &report));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], 60);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], -10);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[0], -45);
    std::vector<std::vector<Vector>> is = AtEachPose({ arm.tip });
    for(int i = 0; i < 2; i++) {
        CHECK_TRUE(Near(is[i][0], Vector::From(was[i][0].y, was[i][0].x, 0)));
    }

    hRequest off = FixedLine(Vector::From(5, -5, 0), Vector::From(5, 5, 0));
    double shoulder = Get(arm.shoulderAngle)->poseValue[1];
    CHECK_FALSE(SS.MirrorMotionSet(hg, off.entity(0), &report));
    CHECK_TRUE(report.find("Nothing was changed.") != std::string::npos);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], shoulder);
    CHECK_TRUE(Solved());
}

// Where a point is at a pose as it was taught there, in its workplane.
static Vector TaughtAt(int pose, hEntity point) {
    Entity *e = SK.GetEntity(point);
    Vector at = Vector::From(NAN, NAN, 0);
    for(const auto &p : G()->poseConfig[G()->PoseRoot(pose)]) {
        if(p.first == e->param[0].v) at.x = p.second;
        if(p.first == e->param[1].v) at.y = p.second;
    }
    return at;
}

// Across a line from the arm's origin to its tip, joined to both, so that it
// moves with them: the other branch, at every pose, the elbow mirrored across
// the line it is at there, the tip just where it was. And with the moves
// driven by where the tip is, rather than by the joints, the same, the elbow
// still the other way, as it's taught at each pose.
TEST_CASE(motion_set_mirrored_to_other_branch) {
    for(bool byTip : { false, true }) {
        CHECK_LOAD("workplane.slvs");
        StubUndoMenus();
        Arm arm = MakeArm(30, 45, 10, 8);
        hGroup hg = SS.GW.activeGroup;
        if(byTip) AddTipCoordinates(&arm);
        hRequest reach = AddLine(PointAt(arm.shoulder), PointAt(arm.tip));
        Constraint::ConstrainCoincident(reach.entity(1), arm.shoulder);
        Constraint::ConstrainCoincident(reach.entity(2), arm.tip);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        SS.TeachPose(hg, 0);
        SetValue(arm.shoulderAngle, 100);
        SetValue(arm.elbowAngle, -60);
        SS.TeachPose(hg, 1);
        SS.SetPoseMode(hg, true);
        if(byTip) DriveByTip(arm);
        CHECK_TRUE(G()->PoseModeActive());
        std::vector<std::vector<Vector>> was(2);
        for(int i = 0; i < 2; i++) {
            for(hEntity he : { arm.shoulder, arm.elbow, arm.tip }) was[i].push_back(TaughtAt(i, he));
        }
        std::string report;
        CHECK_TRUE(SS.MirrorMotionSet(hg, reach.entity(0), &report));
        CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[0], -45);
        CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[1], 60);
        for(int i = 0; i < 2; i++) {
            CHECK_TRUE(Near(TaughtAt(i, arm.tip), was[i][2]));
            CHECK_TRUE(Near(TaughtAt(i, arm.elbow), MirroredOver(was[i][1], was[i][0], was[i][2])));
        }
        CHECK_TRUE(Solved());
    }
}

// The arm's base on a track along x, a rail, how far along it a dimension
// from the rail's end: mirrored across a line square to the track, the base
// goes to its mirrored place along it, and the shoulder turns as the mirror
// has it; the rail, fixed, stays. Across one at a slant to the track, which
// the base can't follow: refused.
TEST_CASE(motion_set_mirrored_along_track) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hRequest rail = FixedLine(Vector::From(-30, 0, 0), Vector::From(30, 0, 0));
    Vector elbow = Reach(30, 0, 10, 0), tip = Reach(30, 45, 10, 8);
    hRequest link1 = AddLine(Vector::From(0, 0, 0), elbow), link2 = AddLine(elbow, tip);
    Constraint::ConstrainCoincident(link1.entity(2), link2.entity(1));
    Constraint::Constrain(Constraint::Type::PT_ON_LINE, link1.entity(1), Entity::NO_ENTITY,
                          rail.entity(0));
    hConstraint track = AddConstraint(Constraint::Type::PT_PT_DISTANCE, rail.entity(1),
                                      link1.entity(1), {}, {}, 30);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link1.entity(1), link1.entity(2), {}, {},
                  10);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link2.entity(1), link2.entity(2), {}, {},
                  8);
    hConstraint shoulder = AddConstraint(Constraint::Type::ANGLE, {}, {}, rail.entity(0),
                                         link1.entity(0), 0),
                bend = AddConstraint(Constraint::Type::ANGLE, {}, {}, link1.entity(0),
                                     link2.entity(0), 0);
    Get(shoulder)->ModifyToSatisfy();
    Get(bend)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ shoulder }, Command::JOINT_ANGLE);
    RunCommand({ bend }, Command::JOINT_ANGLE);
    CHECK_TRUE(Solved());
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(track, 34);
    SetValue(shoulder, 100);
    SetValue(bend, -60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->PoseModeActive());
    std::vector<hEntity> points = { link1.entity(1), link1.entity(2), link2.entity(2) };
    std::vector<std::vector<Vector>> was = AtEachPose(points);
    CHECK_TRUE(was.size() == 2);
    Vector end = PointAt(rail.entity(1));

    Vector a = Vector::From(20, -5, 0), b = Vector::From(20, 5, 0);
    hRequest across = FixedLine(a, b);
    std::string report;
    CHECK_TRUE(SS.MirrorMotionSet(hg, across.entity(0), &report));
    CHECK_EQ_EPS(Get(track)->poseValue[0], 70);
    CHECK_EQ_EPS(Get(track)->poseValue[1], 66);
    CHECK_EQ_EPS(Get(shoulder)->poseValue[0], 150);
    CHECK_EQ_EPS(Get(shoulder)->poseValue[1], 80);
    CHECK_EQ_EPS(Get(bend)->poseValue[1], 60);
    std::vector<std::vector<Vector>> is = AtEachPose(points);
    CHECK_TRUE(is.size() == 2);
    for(int i = 0; i < 2; i++) {
        for(int k = 0; k < 3; k++) CHECK_TRUE(Near(is[i][k], MirroredOver(was[i][k], a, b)));
    }
    CHECK_TRUE(Near(PointAt(rail.entity(1)), end));

    hRequest slant = FixedLine(Vector::From(20, -5, 0), Vector::From(23, 5, 0));
    CHECK_FALSE(SS.MirrorMotionSet(hg, slant.entity(0), &report));
    CHECK_TRUE(report.find("Nothing was changed.") != std::string::npos);
    CHECK_EQ_EPS(Get(track)->poseValue[1], 66);
}

// A rigid end of the arm that isn't symmetric, an L on the tip, turned at a
// wrist: mirrored, the poses are, and it points the mirrored way, but it isn't
// mirrored itself; its corners go round the same way as they did.
TEST_CASE(motion_set_mirrored_keeps_bodies) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    Vector tip = PointAt(arm.tip);
    Vector p = tip.Plus(Vector::From(3, 0, 0)), q = tip.Plus(Vector::From(1, 1, 0));
    hRequest tp = AddLine(tip, p), pq = AddLine(p, q);
    Constraint::ConstrainCoincident(tp.entity(1), arm.tip);
    Constraint::ConstrainCoincident(tp.entity(2), pq.entity(1));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.MakeRigid({ tp.entity(0), pq.entity(0) }));
    hConstraint wrist = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                      arm.tip.request().entity(0), tp.entity(0), 0);
    Get(wrist)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ wrist }, Command::JOINT_ANGLE);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, -60);
    SetValue(wrist, 20);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->PoseModeActive());
    auto turning = [](const std::vector<Vector> &c) {
        return (c[1].x - c[0].x) * (c[2].y - c[0].y) - (c[1].y - c[0].y) * (c[2].x - c[0].x);
    };
    std::vector<std::vector<Vector>> was = AtEachPose({ arm.tip, pq.entity(1), pq.entity(2) });
    CHECK_TRUE(was.size() == 2);
    Vector a = PointAt(SK.GetEntity(arm.baseLine)->point[0]),
           b = PointAt(SK.GetEntity(arm.baseLine)->point[1]);
    std::string report;
    CHECK_TRUE(SS.MirrorMotionSet(hg, arm.baseLine, &report));
    std::vector<std::vector<Vector>> is = AtEachPose({ arm.tip, pq.entity(1), pq.entity(2) });
    CHECK_TRUE(is.size() == 2);
    for(int i = 0; i < 2; i++) {
        // The tip where mirrored; the body the same shape, and the same way
        // round, not mirrored; and pointing, from the tip along its first
        // edge, the mirrored way.
        CHECK_TRUE(Near(is[i][0], MirroredOver(was[i][0], a, b)));
        CHECK_EQ_EPS(is[i][1].Minus(is[i][0]).Magnitude(), 3);
        CHECK_TRUE(turning(is[i]) * turning(was[i]) > 0);
        Vector heading = was[i][1].Minus(was[i][0]),
               mirrored = MirroredOver(heading, Vector::From(0, 0, 0), b.Minus(a));
        CHECK_TRUE(Near(is[i][1].Minus(is[i][0]), mirrored));
    }
    CHECK_TRUE(Solved());
}

// The arm taught at A and B, with where its tip is measured, and pose B
// edited.
static Arm ArmEditedAtB() {
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    AddTipCoordinates(&arm);
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, -60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 1);
    SS.nudgeLength = 1;
    SS.nudgeAngle = 1;
    return arm;
}

static std::string Typed(double v) {
    return ssprintf("%.12g", v);
}

// Where the tip is, which only measures, typed at a pose: the joints turned
// for it, the least they can be, and taught so; the lengths as they were.
// With where it is across that locked, both met, the joints just so. Past
// where the arm reaches, as near as it can, stretched out, and said so; and
// that undone.
TEST_CASE(free_dimension_typed_at_pose_moves_drivers) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmEditedAtB();
    CHECK_TRUE(G()->PoseShaping());
    CHECK_TRUE(Get(arm.tipX)->ActsAsReference());
    CHECK_TRUE(Get(arm.tipX)->JogsDrivers());
    CHECK_TRUE(Get(arm.tipX)->CanNudge());
    CHECK_FALSE(Get(arm.shoulderAngle)->JogsDrivers());
    double x0 = Get(arm.tipX)->valA;

    CHECK_TRUE(Get(arm.tipX)->ApplyEditedValue(Typed(x0 + 1)));
    SS.GenerateAll();
    CHECK_FALSE(SS.jogStalled);
    CHECK_EQ_EPS(Get(arm.tipX)->valA, x0 + 1);
    CHECK_EQ_EPS(Get(arm.upperLength)->valA, 10);
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, 8);
    double shoulder = Get(arm.shoulderAngle)->valA;
    CHECK_TRUE(fabs(shoulder - 100) > 0.1);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], shoulder);
    CHECK_EQ_EPS(Get(arm.tipX)->poseValue[1], x0 + 1);
    CHECK_TRUE(Solved());

    // With the tip's other coordinate locked.
    double y1 = Get(arm.tipY)->valA;
    Get(arm.tipY)->poseLocked = 1;
    CHECK_TRUE(Get(arm.tipX)->ApplyEditedValue(Typed(x0 + 2)));
    SS.GenerateAll();
    CHECK_EQ_EPS(Get(arm.tipX)->valA, x0 + 2);
    CHECK_EQ_EPS(Get(arm.tipY)->valA, y1);
    Get(arm.tipY)->poseLocked = 0;

    // Out of reach.
    double before = Get(arm.tipX)->valA;
    CHECK_TRUE(Get(arm.tipX)->ApplyEditedValue("40"));
    SS.GenerateAll();
    CHECK_TRUE(SS.jogStalled);
    CHECK_TRUE(Get(arm.tipX)->valA > 17.99 && Get(arm.tipX)->valA < 18 + 1e-6);
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, 8);
    CHECK_TRUE(Solved());
    SS.UndoUndo();
    CHECK_EQ_EPS(Get(arm.tipX)->valA, before);
}

// Its spinners step it, held down or by the wheel, each step on from the
// last undone with it, as one. One held, that the joints needn't change for,
// a length, just holds its new value, as before.
TEST_CASE(free_dimension_stepped_at_pose) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmEditedAtB();
    double x0 = Get(arm.tipX)->valA;
    CHECK_TRUE(Get(arm.tipX)->Nudge(1));
    SS.GenerateAll();
    CHECK_TRUE(Get(arm.tipX)->Nudge(1));
    SS.GenerateAll();
    CHECK_TRUE(Get(arm.tipX)->Nudge(-0.5));
    SS.GenerateAll();
    CHECK_EQ_EPS(Get(arm.tipX)->valA, x0 + 1.5);
    SS.UndoUndo();
    CHECK_EQ_EPS(Get(arm.tipX)->valA, x0);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 100);

    CHECK_TRUE(Get(arm.lowerLength)->JogsDrivers());
    CHECK_TRUE(Get(arm.lowerLength)->ApplyEditedValue("9"));
    SS.GenerateAll();
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, 9);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 100);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, -60);
    CHECK_TRUE(Solved());
}

// The tip pinned at B: a length held there, made longer, keeps the tip where
// it's pinned, the joints turned for it; where the tip is across, which only
// measures, can't then be changed, and isn't, which is said; and a joint
// typed, which moves the tip, leaves the pin off, as it shows.
TEST_CASE(pins_kept_at_edited_pose) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmEditedAtB();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.TogglePosePin(arm.tip));
    CHECK_TRUE(G()->posePins.size() == 1);
    Vector tip = PointAt(arm.tip);
    CHECK_TRUE(SS.PinHeldNow(G(), G()->posePins[0]));

    CHECK_TRUE(Get(arm.lowerLength)->ApplyEditedValue("9"));
    SS.GenerateAll();
    CHECK_EQ_EPS(Get(arm.lowerLength)->valA, 9);
    CHECK_TRUE(Near(PointAt(arm.tip), tip));
    CHECK_TRUE(SS.PinHeldNow(G(), G()->posePins[0]));
    CHECK_TRUE(fabs(Get(arm.shoulderAngle)->valA - 100) > 0.1);
    CHECK_TRUE(Solved());

    double x = Get(arm.tipX)->valA;
    CHECK_TRUE(Get(arm.tipX)->ApplyEditedValue(Typed(x + 1)));
    SS.GenerateAll();
    CHECK_TRUE(SS.jogStalled);
    CHECK_EQ_EPS(Get(arm.tipX)->valA, x);
    CHECK_TRUE(SS.PinHeldNow(G(), G()->posePins[0]));

    CHECK_TRUE(Get(arm.shoulderAngle)->ApplyEditedValue("120"));
    SS.GenerateAll();
    std::string how;
    CHECK_FALSE(SS.PinHeldNow(G(), G()->posePins[0], &how));
    CHECK_TRUE(how.find(" off") != std::string::npos);
    CHECK_TRUE(hg.v == SS.GW.activeGroup.v);
}

// The arm taught at A, B and C; B and C ticked, with the group at A. What's
// typed into a dimension is changed at each of those, and not at A: where the
// tip is, by so much more, at each from where it was there; a joint, to the
// value typed; a joint stepped, at each on from its own, undone as one. And
// what can't be at one, refused, with nothing changed. The group left at A.
TEST_CASE(dimension_changed_at_ticked_poses) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    AddTipCoordinates(&arm);
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, -60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 30);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    SS.nudgeAngle = 1;
    G()->TickPose(1, true);
    G()->TickPose(2, true);
    CHECK_TRUE(G()->TickedPoses() == std::vector<int>({ 1, 2 }));
    CHECK_TRUE(SS.AppliesAtTickedPoses(Get(arm.tipX)));
    CHECK_TRUE(Get(arm.tipX)->CanNudge());
    double x[3], shoulderA = Get(arm.shoulderAngle)->poseValue[0];
    for(int i = 0; i < 3; i++) x[i] = Get(arm.tipX)->poseValue[i];

    CHECK_TRUE(Get(arm.tipX)->ApplyEditedValue("+=1"));
    CHECK_EQ_EPS(Get(arm.tipX)->poseValue[0], x[0]);
    CHECK_EQ_EPS(Get(arm.tipX)->poseValue[1], x[1] + 1);
    CHECK_EQ_EPS(Get(arm.tipX)->poseValue[2], x[2] + 1);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], shoulderA);
    CHECK_TRUE(fabs(G()->poseS) < 1e-9);
    CHECK_TRUE(G()->PoseEditing() < 0);
    CHECK_TRUE(Solved());

    CHECK_TRUE(Get(arm.shoulderAngle)->ApplyEditedValue("50"));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], shoulderA);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 50);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[2], 50);

    double elbow[3];
    for(int i = 0; i < 3; i++) elbow[i] = Get(arm.elbowAngle)->poseValue[i];
    CHECK_TRUE(Get(arm.elbowAngle)->Nudge(1));
    CHECK_TRUE(Get(arm.elbowAngle)->Nudge(1));
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[0], elbow[0]);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[1], elbow[1] + 2);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[2], elbow[2] + 2);
    SS.UndoUndo();
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[1], elbow[1]);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[2], elbow[2]);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 50);

    // A length can't be made zero, at any.
    CHECK_FALSE(Get(arm.lowerLength)->ApplyEditedValue("-=8"));
    CHECK_EQ_EPS(Get(arm.lowerLength)->poseValue[1], 8);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[2], 50);
    CHECK_TRUE(Solved());

    // And unticked, only where the group is.
    TextWindow::ScreenPoseUntickAll(0, hg.v);
    CHECK_FALSE(SS.AppliesAtTickedPoses(Get(arm.tipX)));
}

// The arm taught at A, B and C, with the elbow bent one way at A and the
// other at B and C; the group at A.
static Arm ArmAtThreePoses() {
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    AddTipCoordinates(&arm);
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, -60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, -30);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    SS.nudgeLength = 1;
    SS.nudgeAngle = 1;
    return arm;
}

// Pose A copied to B and C, ticked: every value, so that they're A, joints
// and all; undone as one. Or just where the tip is: at C, the tip where it is
// at A, but the elbow still bent C's way, the least change; and A, and B,
// unticked, as they were. Refused, with nothing changed, from between poses.
TEST_CASE(pose_copied_to_ticked_poses) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmAtThreePoses();
    hGroup hg = SS.GW.activeGroup;
    Vector tipA = PointAt(arm.tip);
    double shoulder[3], elbow[3];
    for(int i = 0; i < 3; i++) {
        shoulder[i] = Get(arm.shoulderAngle)->poseValue[i];
        elbow[i] = Get(arm.elbowAngle)->poseValue[i];
    }
    G()->TickPose(1, true);
    G()->TickPose(2, true);
    CHECK_TRUE(SS.CopyPoseToTicked(hg, true, {}, {}));
    for(int i = 1; i < 3; i++) {
        CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[i], shoulder[0]);
        CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[i], elbow[0]);
        CHECK_EQ_EPS(Get(arm.tipX)->poseValue[i], Get(arm.tipX)->poseValue[0]);
    }
    CHECK_TRUE(fabs(G()->poseS) < 1e-9 && G()->PoseEditing() < 0);
    CHECK_TRUE(Solved());
    SS.UndoUndo();
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], shoulder[1]);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[2], elbow[2]);

    G()->TickPose(1, false);
    CHECK_TRUE(SS.CopyPoseToTicked(hg, false, arm.tip, {}));
    CHECK_EQ_EPS(Get(arm.tipX)->poseValue[2], Get(arm.tipX)->poseValue[0]);
    CHECK_EQ_EPS(Get(arm.tipY)->poseValue[2], Get(arm.tipY)->poseValue[0]);
    CHECK_TRUE(Get(arm.elbowAngle)->poseValue[2] < 0);
    CHECK_TRUE(fabs(Get(arm.elbowAngle)->poseValue[2] + elbow[0]) < 1e-6);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], shoulder[1]);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[0], elbow[0]);
    CHECK_TRUE(Near(PointAt(arm.tip), tipA));
    CHECK_TRUE(Solved());

    // The lower link, where it starts and the way it points, which for this
    // arm is all of it: the joints as at A.
    hEntity lower = hRequest{ arm.tip.request() }.entity(0);
    CHECK_TRUE(SS.CopyPoseToTicked(hg, false, {}, lower));
    CHECK_TRUE(fabs(Get(arm.shoulderAngle)->poseValue[2] - shoulder[0]) < 1e-5);
    CHECK_TRUE(fabs(Get(arm.elbowAngle)->poseValue[2] - elbow[0]) < 1e-5);
    CHECK_TRUE(Solved());

    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_FALSE(SS.CopyPoseToTicked(hg, true, {}, {}));
    CHECK_EQ_EPS(Get(arm.tipX)->poseValue[2], Get(arm.tipX)->poseValue[0]);
}

// Where the tip is copied from A to C, with where it is at C locked against
// drags, which a copy keeps, as a jog does: the tip held at C, as near to A's
// as it comes; what's locked, moved by no more than can be seen, as a pin
// is judged, not said as not kept. What's locked that a copy can't keep is
// said as a jog says it, by the same.
TEST_CASE(pose_copied_says_what_locked_it_couldnt_keep) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmAtThreePoses();
    hGroup hg = SS.GW.activeGroup;
    double x = Get(arm.tipX)->poseValue[2], y = Get(arm.tipY)->poseValue[2];
    CHECK_TRUE(fabs(x - Get(arm.tipX)->poseValue[0]) > 1);
    CHECK_TRUE(SS.LockAgainstShaping({ arm.tipX, arm.tipY }, true));
    G()->TickPose(2, true);
    CHECK_TRUE(SS.CopyPoseToTicked(hg, false, arm.tip, {}));
    CHECK_TRUE(Solved());
    CHECK_TRUE(fabs(Get(arm.tipX)->poseValue[2] - x) < 1e-3);
    CHECK_TRUE(fabs(Get(arm.tipY)->poseValue[2] - y) < 1e-3);
    const std::string &said = SS.poseCopySaid;
    CHECK_TRUE(said.find("as near as it could be") != std::string::npos);
    size_t at = said.find(": C ");
    CHECK_TRUE(at != std::string::npos);
    CHECK_TRUE(said.find(" off", at) != std::string::npos);
    CHECK_TRUE(said.find("not kept", at) == std::string::npos);
}

// Every value of A copied to B and C, ticked, with a joint and where the tip
// is locked against drags, and the tip pinned at C: copying every value is
// asked for, so they're overwritten, as A's; but that's said, what was locked
// at each, and the pin at C, with what each is now. It was overwritten, and
// nothing said. With nothing locked or pinned, nothing's said.
TEST_CASE(pose_copied_in_all_says_what_locked_it_overwrote) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmAtThreePoses();
    hGroup hg = SS.GW.activeGroup;
    double shoulderA = Get(arm.shoulderAngle)->poseValue[0];
    CHECK_TRUE(SS.MovePoseTo(hg, 2));
    CHECK_TRUE(SS.TogglePosePin(arm.tip));
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(SS.LockAgainstShaping({ arm.shoulderAngle, arm.tipX }, true));
    G()->TickPose(1, true);
    G()->TickPose(2, true);
    CHECK_TRUE(SS.CopyPoseToTicked(hg, true, {}, {}));
    CHECK_TRUE(Solved());
    for(int i = 1; i < 3; i++) {
        CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[i], shoulderA);
        CHECK_EQ_EPS(Get(arm.tipX)->poseValue[i], Get(arm.tipX)->poseValue[0]);
    }
    const std::string &said = SS.poseCopySaid;
    CHECK_TRUE(said.find("overwriting what was locked or pinned") != std::string::npos);
    std::string shoulder = Get(arm.shoulderAngle)->DescriptionString() + " at " +
                           SS.DegreeToString(shoulderA),
                tipX = Get(arm.tipX)->DescriptionString() + " at ";
    size_t atB = said.find("at B, "), atC = said.find("; at C, ");
    CHECK_TRUE(atB != std::string::npos && atC != std::string::npos && atB < atC);
    CHECK_TRUE(said.find(shoulder, atB) < atC && said.find(tipX, atB) < atC);
    CHECK_TRUE(said.find(shoulder, atC) != std::string::npos);
    CHECK_TRUE(said.find(SS.PosePinName(G()->posePins[0]) + " ", atC) != std::string::npos);
    CHECK_TRUE(said.find(SS.PosePinName(G()->posePins[0])) > atC);
    SS.UndoUndo();

    CHECK_TRUE(SS.LockAgainstShaping({ arm.shoulderAngle, arm.tipX }, false));
    G()->poseTicked.clear();
    CHECK_TRUE(SS.MovePoseTo(hg, 2));
    CHECK_TRUE(SS.TogglePosePin(arm.tip));
    CHECK_TRUE(G()->posePins.empty());
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    G()->TickPose(1, true);
    G()->TickPose(2, true);
    CHECK_TRUE(SS.CopyPoseToTicked(hg, true, {}, {}));
    CHECK_TRUE(SS.poseCopySaid.empty());
}

// Pinned with B and C ticked: at each, where the tip is there; again, at
// neither. And held on a line, the lower link's, as it is at B: on it, and
// where the tip is typed across, it goes along the line, not off it; saved
// and read back so.
TEST_CASE(pins_at_ticked_poses_and_on_a_line) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmAtThreePoses();
    hGroup hg = SS.GW.activeGroup;
    G()->TickPose(1, true);
    G()->TickPose(2, true);
    CHECK_TRUE(SS.TogglePosePin(arm.tip));
    CHECK_TRUE(G()->posePins.size() == 2);
    std::vector<std::vector<Vector>> at = AtEachPose({ arm.tip });
    for(const Group::PosePin &pin : G()->posePins) {
        int i = G()->PoseIndexOfId(pin.poseId);
        CHECK_TRUE(i == 1 || i == 2);
        CHECK_TRUE(Near(pin.at, at[i][0]));
    }
    CHECK_TRUE(SS.TogglePosePin(arm.tip));
    CHECK_TRUE(G()->posePins.empty());

    G()->poseTicked.clear();
    SS.EditPose(hg, 1);
    hEntity lower = hRequest{ arm.tip.request() }.entity(0);
    Vector dir = PointAt(arm.tip).Minus(PointAt(arm.elbow)).WithMagnitude(1);
    CHECK_TRUE(SS.TogglePosePin(arm.tip, lower));
    CHECK_TRUE(G()->posePins.size() == 1 && G()->posePins[0].onLine);
    CHECK_TRUE(SS.PinHeldNow(G(), G()->posePins[0]));
    CHECK_TRUE(SS.PosePinName(G()->posePins[0]).find(" on line") != std::string::npos);

    double x = Get(arm.tipX)->valA, y = Get(arm.tipY)->valA;
    CHECK_TRUE(Get(arm.tipX)->ApplyEditedValue(Typed(x + 1)));
    SS.GenerateAll();
    CHECK_FALSE(SS.jogStalled);
    CHECK_EQ_EPS(Get(arm.tipX)->valA, x + 1);
    Vector off = PointAt(arm.tip).Minus(G()->posePins[0].at);
    CHECK_TRUE(fabs(off.Cross(dir).z) < 1e-6);
    CHECK_TRUE(fabs(Get(arm.tipY)->valA - y) > 0.1);
    CHECK_TRUE(SS.PinHeldNow(G(), G()->posePins[0]));

    // A joint typed, the other follows to keep it, as a drag would.
    CHECK_TRUE(Get(arm.shoulderAngle)->ApplyEditedValue("105"));
    SS.GenerateAll();
    CHECK_FALSE(SS.jogStalled);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 105);
    CHECK_TRUE(SS.PinHeldNow(G(), G()->posePins[0]));
    SS.UndoUndo();

    // And with the other locked, off it, said how far.
    CHECK_TRUE(SS.LockAgainstShaping({ arm.elbowAngle }, true));
    CHECK_TRUE(Get(arm.shoulderAngle)->ApplyEditedValue("120"));
    SS.GenerateAll();
    std::string how;
    CHECK_FALSE(SS.PinHeldNow(G(), G()->posePins[0], &how));
    CHECK_TRUE(how.find("off its line") != std::string::npos);
    SS.UndoUndo();
    CHECK_TRUE(SS.LockAgainstShaping({ arm.elbowAngle }, false));

    Group::PosePin was = G()->posePins[0];
    Platform::Path path = helper->GetAssetPath(__FILE__, "pins_on_line.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    CHECK_TRUE(G()->posePins.size() == 1);
    CHECK_TRUE(G()->posePins[0].onLine && G()->posePins[0].line == was.line);
    CHECK_TRUE(Near(G()->posePins[0].at, was.at) && Near(G()->posePins[0].dir, was.dir));
}

// The video of the moves: a frame every 1/60 s, from the first pose to the
// last, both included, as the moves are timed; each of the view, as rendered,
// with the arm where it is then; and the group left where it was.
TEST_CASE(analysis_video_frames) {
    CHECK_LOAD("workplane.slvs");
    Arm arm;
    ArmWithTwoMotionSets(helper, &arm);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.MovePoseTo(hg, 0.25));
    Vector tip = PointAt(arm.tip);
    double total = SS.PoseTimelineLength(hg);
    CHECK_TRUE(total > 0);
    std::vector<std::shared_ptr<Pixmap>> frames;
    SS.analysisVideoFrames = &frames;
    std::vector<double> told;
    std::string why = SS.ExportMovesVideo(hg, Platform::Path::From("unused.mp4"), "main",
                                          "joints", [&](double done) { told.push_back(done); });
    SS.analysisVideoFrames = NULL;
    CHECK_TRUE(why.empty());
    CHECK_TRUE((int)frames.size() == (int)ceil(total * 60 - 1e-9) + 1);
    CHECK_TRUE(!told.empty() && told.back() == 1);
    Camera camera = SS.GW.GetCamera();
    for(const auto &f : frames) {
        CHECK_TRUE(f->width == (size_t)camera.width && f->height == (size_t)camera.height);
    }
    // The arm moving, so the first frame and the last aren't the same.
    CHECK_FALSE(frames.front()->Equals(*frames.back()));
    CHECK_TRUE(SS.GW.caption.empty());
    CHECK_TRUE(SS.MovePoseTo(hg, 0.25));
    CHECK_TRUE(Near(PointAt(arm.tip), tip));
}

// Motion sets: one group, the same mechanism, with several motions, each of
// its own poses, made the group's own in turn, from where the group is, and
// back; each change undone as one.
TEST_CASE(motion_sets_switched) {
    CHECK_LOAD("workplane.slvs");
    Arm arm;
    ArmWithTwoMotionSets(helper, &arm);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(G()->MotionSetName(0) == "main" && G()->MotionSetName(1) == "set 2");

    // The first, as it was left, at B.
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    CHECK_TRUE(G()->activeMotionSet == 0 && G()->PoseCount() == 2 && G()->PoseModeActive());
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(G()->poseS, 1);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(100, -60, 10, 12)));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], 30);
    CHECK_EQ_EPS(Get(arm.lowerLength)->poseValue[0], 8);
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(30, 45, 10, 8)));
    // And its moves walked as its own.
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.group == hg && SS.poseWalk.segmentDof.size() == 1);

    // The second, at A, as it was left, its joints turned there from these.
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(G()->poseS, 0);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(-30, 60, 10, 12)));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 10);
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(10, 20, 10, 12)));

    // Undone, the first again, as it was.
    SS.UndoUndo();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->activeMotionSet == 0);
    CHECK_EQ_EPS(G()->poseS, 0);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 100);
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(30, 45, 10, 8)));

    // The next, from the Motion menu, round to the first again.
    MotionWindow::MenuMotion(Command::MOTION_SET_NEXT);
    CHECK_TRUE(G()->activeMotionSet == 1);
    MotionWindow::MenuMotion(Command::MOTION_SET_NEXT);
    CHECK_TRUE(G()->activeMotionSet == 0);

    // A design variable is the mechanism's: the same in every set.
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.upperLength);
    MotionWindow::MenuMotion(Command::MOTION_DESIGN_VAR);
    CHECK_TRUE(Get(arm.upperLength)->designVar);
    CHECK_TRUE(SS.SetDesignValue(arm.upperLength, 11));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    for(int i = 0; i < 2; i++) CHECK_EQ_EPS(Get(arm.upperLength)->poseValue[i], 11);
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(-30, 60, 11, 12)));

    // What a set kept of a dimension that's gone is forgotten with it, not
    // taken for one made after with its handle.
    hConstraint extra = AddConstraint(Constraint::Type::PT_PT_DISTANCE, arm.shoulder, arm.tip,
                                      {}, {}, 0);
    Get(extra)->reference = true;
    Get(extra)->ModifyToSatisfy();
    Get(extra)->poseTaught = 3;
    Get(extra)->poseFree = 7;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    auto kept = [&]() {
        for(const auto &d : G()->motionSets[1].dimensions) {
            if(d.constraint == extra.v) return true;
        }
        return false;
    };
    CHECK_TRUE(kept());
    SK.constraint.RemoveById(extra);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_FALSE(kept());
}

// A copy of the group's own, to change; renamed; and deleted, the group's own
// then the one after it, or before, but never the last.
TEST_CASE(motion_sets_copied_and_deleted) {
    CHECK_LOAD("workplane.slvs");
    Arm arm;
    ArmWithTwoMotionSets(helper, &arm);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    CHECK_TRUE(G()->MotionSetCount() == 3 && G()->activeMotionSet == 2);
    CHECK_TRUE(G()->MotionSetName(2) == "set 2 copy");
    CHECK_TRUE(G()->PoseCount() == 2 && G()->PoseModeActive() && Solved());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[0], -30);
    // Changed, without changing what it's a copy of.
    SS.SetPoseMode(hg, false);
    SetValue(arm.shoulderAngle, 10);
    SetValue(arm.elbowAngle, 25);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[1], 25);
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[1], 20);

    CHECK_TRUE(SS.RenameMotionSet(hg, 2, "  place "));
    CHECK_TRUE(G()->MotionSetName(2) == "place");
    CHECK_TRUE(SS.RenameMotionSet(hg, 0, "pick"));
    // Not to a name another has.
    CHECK_FALSE(SS.RenameMotionSet(hg, 1, "pick"));
    CHECK_TRUE(G()->MotionSetName(1) == "set 2");
    // A new one is named as none is.
    CHECK_TRUE(SS.RenameMotionSet(hg, 1, "set 4"));
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/false));
    CHECK_TRUE(G()->MotionSetName(3) == "set 4 2");
    CHECK_TRUE(SS.DeleteMotionSet(hg, 3));

    // Another deleted, the group's own still its own.
    CHECK_TRUE(G()->activeMotionSet == 2);
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    CHECK_TRUE(SS.DeleteMotionSet(hg, 0));
    CHECK_TRUE(G()->MotionSetCount() == 2 && G()->activeMotionSet == 0);
    CHECK_TRUE(G()->MotionSetName(0) == "set 4" && G()->MotionSetName(1) == "place");
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[1], 20);
    // The group's own deleted, the next made its own.
    CHECK_TRUE(SS.DeleteMotionSet(hg, 0));
    CHECK_TRUE(G()->MotionSetCount() == 1 && G()->MotionSetName(0) == "place");
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[1], 25);
    CHECK_TRUE(Solved());
    // But not the last.
    CHECK_FALSE(SS.DeleteMotionSet(hg, 0));
    CHECK_TRUE(G()->MotionSetCount() == 1);
}

// Saved with the file and loaded again: each set as it was, the group's own
// its own again; and every line well within what's read of one.
TEST_CASE(motion_sets_saved) {
    CHECK_LOAD("workplane.slvs");
    Arm arm;
    ArmWithTwoMotionSets(helper, &arm);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.RenameMotionSet(hg, 1, "reach under"));
    MotionWindow::EditMoveTime(hg, 1, "2.5");
    SS.SetPoseAlias(hg, 0, "HOME");
    Vector tip = PointAt(arm.tip);
    Platform::Path path = helper->GetAssetPath(__FILE__, "motion_sets.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    std::string data;
    CHECK_TRUE(ReadFile(path, &data));
    CHECK_TRUE(data.find("MotionSet.name=reach under") != std::string::npos);
    size_t longest = 0, start = 0;
    while(start < data.size()) {
        size_t end = data.find('\n', start);
        if(end == std::string::npos) end = data.size();
        longest = max(longest, end - start);
        start = end + 1;
    }
    CHECK_TRUE(longest < 1000);

    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_TRUE(G()->MotionSetCount() == 2 && G()->activeMotionSet == 1);
    CHECK_TRUE(G()->MotionSetName(0) == "main" && G()->MotionSetName(1) == "reach under");
    CHECK_TRUE(G()->PoseModeActive() && Solved());
    CHECK_TRUE(Near(PointAt(arm.tip), tip));
    CHECK_EQ_EPS(G()->poseTime[1], 2.5);
    CHECK_TRUE(G()->PoseAliasOf(0) == "HOME");
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    CHECK_TRUE(G()->PoseCount() == 2 && G()->poseTime[1] == 0 && G()->PoseAliasOf(0).empty());
    CHECK_EQ_EPS(Get(arm.lowerLength)->poseValue[0], 8);
    CHECK_EQ_EPS(Get(arm.lowerLength)->poseValue[1], 12);
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(Near(PointAt(arm.tip), Reach(30, 45, 10, 8)));
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    CHECK_EQ_EPS(G()->poseTime[1], 2.5);
}

// The others drawn over the sketch, each walked as it is, from the sketch as
// it is: the paths of the points followed, and the group faintly at every
// step; with the sketch, and what's shown of the group's own moves, as they
// were.
TEST_CASE(other_motion_sets_shown) {
    CHECK_LOAD("workplane.slvs");
    Arm arm;
    ArmWithTwoMotionSets(helper, &arm);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    std::vector<double> params;
    for(const Param &p : SK.param) params.push_back(p.val);
    auto preview = SS.posePreview.paths;
    double s = G()->poseS;

    MotionWindow::MenuMotion(Command::MOTION_SET_OTHERS);
    CHECK_TRUE(G()->pathsShown == Group::PATHS_EVERY_SET);
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.ghosts.size() == 1);
    const SolveSpaceUI::GroupPath *o = Ghost(hg, 1);
    CHECK_TRUE(o != NULL && o->walked && o->failedAt < 0);
    // The tip's path, from A to B of that set; and the arm at every step,
    // faint, each link a line of its own.
    const SolveSpaceUI::GroupPathLine *path = NULL;
    int faint = 0;
    for(const auto &line : o->lines) {
        if(line.step < 0) {
            path = &line;
        } else {
            faint++;
        }
    }
    CHECK_TRUE(path != NULL);
    int steps = G()->PoseSteps();
    CHECK_TRUE((int)path->points.size() == steps + 1);
    CHECK_TRUE(Near(path->points.front(), Reach(-30, 60, 10, 12)));
    CHECK_TRUE(Near(path->points.back(), Reach(10, 20, 10, 12)));
    CHECK_TRUE(faint >= 2 * (steps + 1));
    // In a shade of the group's colour, not the colour itself, which is the
    // set it's in.
    CHECK_TRUE(G()->pathColor > 0);
    CHECK_FALSE(SS.GroupPathShade(G(), 1).Equals(SolveSpaceUI::GroupPathColor(G()->pathColor)));
    CHECK_TRUE(SS.GroupPathShade(G(), 0).Equals(SolveSpaceUI::GroupPathColor(G()->pathColor)));
    // As everything was.
    size_t i = 0;
    for(const Param &p : SK.param) CHECK_TRUE(p.val == params[i++]);
    CHECK_TRUE(G()->activeMotionSet == 0 && G()->poseS == s && G()->PoseModeActive());
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 100);
    CHECK_TRUE(SS.posePreview.paths.size() == preview.size());
    for(size_t k = 0; k < preview.size(); k++) {
        CHECK_TRUE(SS.posePreview.paths[k].size() == preview[k].size());
        for(size_t j = 0; j < preview[k].size(); j++) {
            Vector a = SS.posePreview.paths[k][j], b = preview[k][j];
            auto same = [](double x, double y) { return x == y || (std::isnan(x) && std::isnan(y)); };
            CHECK_TRUE(same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z));
        }
    }
    // Made the group's own, the other drawn instead.
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(Ghost(hg, 1) == NULL);
    o = Ghost(hg, 0);
    CHECK_TRUE(o != NULL);
    bool fromA = false;
    for(const auto &line : o->lines) {
        if(line.step < 0) fromA = fromA || Near(line.points.front(), Reach(30, 45, 10, 8));
    }
    CHECK_TRUE(fromA);
    // And only the set it's in again.
    MotionWindow::MenuMotion(Command::MOTION_SET_OTHERS);
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(G()->pathsShown == Group::PATHS_OWN_SET && SS.groupPaths.ghosts.empty());

    // With the group's own a new one, with no poses, so with none of what
    // only moves are solved with, S and the joints' own: the others walked
    // all the same, with those for as long as it takes, and gone after.
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/false));
    CHECK_FALSE(G()->PoseModeActive());
    CHECK_TRUE(SK.param.FindByIdNoOops(G()->PoseSParam()) == NULL);
    int paramCount = SK.param.n;
    MotionWindow::MenuMotion(Command::MOTION_SET_OTHERS);
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.ghosts.size() == 2);
    o = Ghost(hg, 0);
    CHECK_TRUE(o != NULL);
    fromA = false;
    for(const auto &line : o->lines) {
        if(line.step < 0) fromA = fromA || Near(line.points.front(), Reach(30, 45, 10, 8));
    }
    CHECK_TRUE(fromA);
    CHECK_TRUE(SK.param.n == paramCount && SK.param.FindByIdNoOops(G()->PoseSParam()) == NULL);
    // And so for the sweep of every set, out of pose mode too.
    SS.SetPoseMode(hg, false);
    std::vector<SolveSpaceUI::SweptPiece> pieces;
    int sweptSteps;
    bool moved;
    CHECK_TRUE(SS.SweepOfEverySet(hg, &pieces, &sweptSteps, &moved));
    CHECK_TRUE(moved && SK.param.n == paramCount);
}

// A design variable swept in every motion set: each value walked in each, its
// paths those of all of them, and works only if all of them do; and the
// sweep of every set of the group against another's, the gap where it's
// least, and in which set.
TEST_CASE(motion_sets_swept) {
    CHECK_LOAD("workplane.slvs");
    Arm arm;
    ArmWithTwoMotionSets(helper, &arm);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.upperLength);
    MotionWindow::MenuMotion(Command::MOTION_DESIGN_VAR);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    Retime();

    // The group's own alone, then every set.
    auto sweep = [&]() {
        CHECK_TRUE(SS.StartDesignSweep(arm.upperLength, 9, 11, 3));
        while(SS.StepDesignSweep()) {}
    };
    sweep();
    CHECK_TRUE(SS.designSweep.runs.size() == 3 && SS.designSweep.runs[0].paths.size() == 1);
    double ownTime = SS.designSweep.runs[2].time;
    SS.designSweep.everySet = true;
    sweep();
    const auto &runs = SS.designSweep.runs;
    CHECK_TRUE(runs.size() == 3);
    for(const auto &run : runs) CHECK_TRUE(run.walked && run.solved && run.paths.size() == 2);
    CHECK_TRUE(runs[2].time > ownTime);
    // Each set's path at that value: the tip from its A to its B.
    const std::vector<Vector> &ofMain = runs[2].paths[0], &ofOther = runs[2].paths[1];
    CHECK_TRUE(!ofMain.empty() && !ofOther.empty());
    auto has = [](const std::vector<Vector> &path, Vector v) {
        for(const Vector &p : path) {
            if(Near(p, v)) return true;
        }
        return false;
    };
    CHECK_TRUE(has(ofMain, Reach(30, 45, 11, 8)) && has(ofMain, Reach(100, -60, 11, 12)));
    CHECK_TRUE(has(ofOther, Reach(-30, 60, 11, 12)) && has(ofOther, Reach(10, 20, 11, 12)));
    CHECK_EQ_EPS(Get(arm.upperLength)->valA, 10);
    CHECK_TRUE(G()->activeMotionSet == 0);
    // And in the design tab, the checkbox for it.
    {
        WindowsShown shownWindows;
        SS.MW.tab = MotionWindow::TAB_DESIGN;
        SS.MW.Show();
        int r = FindRow(&SS.MW, "in every motion set");
        CHECK_TRUE(r >= 0 && SS.designSweep.everySet);
    }
    SS.ClearDesignSweep();
    SS.designSweep.everySet = false;

    // Another group, a link swinging near where only the other set reaches,
    // below the base.
    Group ng = {};
    ng.visible = true;
    ng.color = RGBi(100, 100, 100);
    ng.scale = 1;
    ng.type = Group::Type::DRAWING_3D;
    ng.name = "other";
    ng.order = G()->order + 1;
    ng.activeWorkplane = G()->activeWorkplane;
    SK.group.AddAndAssignId(&ng);
    hGroup b = ng.h;
    SS.GW.activeGroup = b;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SK.GetGroup(b)->Activate();
    hRequest wall = AddLine(Vector::From(0, -12, 0), Vector::From(20, -12, 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, wall.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    SS.GW.activeGroup = hg;
    SK.GetGroup(hg)->Activate();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    CHECK_TRUE(SS.FindSweepGap(b));
    double own = SS.sweepGap.least;
    SS.sweepGap.everySet = true;
    CHECK_TRUE(SS.FindSweepGap(b));
    double every = SS.sweepGap.least;
    // Nearer in the set that reaches under, and found in it.
    CHECK_TRUE(every < own - 1);
    CHECK_TRUE(SS.sweepGap.atSet == 1 && SS.sweepGap.toSet == -1);
    {
        WindowsShown shownWindows;
        SS.MW.tab = MotionWindow::TAB_CHECKS;
        SS.MW.Show();
        CHECK_TRUE(FindRow(&SS.MW, "every motion set of each") >= 0);
        CHECK_TRUE(FindRow(&SS.MW, "in set set 2") >= 0);
    }
    // Which outlasts the sketch, as the window's choice: not left for the
    // tests after.
    SS.ClearSweepGap();
    SS.sweepGap.everySet = false;
    CHECK_TRUE(G()->activeMotionSet == 0 && Solved());
}

// A carriage on a rail along x, at height y, fixed, its position how far its
// foot is from a fixed point at the origin: as a distance between the two,
// which can't be zero, nor go past to the other side.
struct Carriage {
    hEntity foot, origin;
    hRequest rail;
    hConstraint position;
};
static Carriage MakeCarriage(double x, double y) {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Carriage k = {};
    k.rail = AddLine(Vector::From(-20, y, 0), Vector::From(20, y, 0));
    hRequest post = AddLine(Vector::From(0, 0, 0), Vector::From(0, -5, 0));
    for(hRequest hr : { k.rail, post }) {
        for(int i : { 1, 2 }) {
            Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, hr.entity(i),
                                  Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
        }
    }
    hRequest carriage = AddLine(Vector::From(x, y, 0), Vector::From(x, y + 3, 0));
    k.foot = carriage.entity(1);
    k.origin = post.entity(1);
    AddConstraint(Constraint::Type::PT_ON_LINE, k.foot, {}, k.rail.entity(0), {}, 0);
    AddConstraint(Constraint::Type::VERTICAL, {}, {}, carriage.entity(0), {}, 0);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, carriage.entity(1), carriage.entity(2), {},
                  {}, 3);
    k.position = AddConstraint(Constraint::Type::PT_PT_DISTANCE, k.foot, k.origin, {}, {},
                               sqrt(x * x + y * y));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return k;
}

// Made a signed distance along the rail, the carriage can go to zero and on
// past it, typed with its sign; at every pose of every motion set, as it was,
// and on the side that it was, so that what it shows now doesn't change.
TEST_CASE(distance_made_signed_along_its_rail) {
    CHECK_LOAD("workplane.slvs");
    Carriage k = MakeCarriage(10, 0);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(Solved() && G()->solved.dof == 0);
    SS.TeachPose(hg, 0);
    SetValue(k.position, 4);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_EQ_EPS(PointAt(k.foot).x, 4);
    // How far apart: not to zero, which is refused, as it was.
    Get(k.position)->ApplyEditedValue("0");
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.StopPoseEdit(hg);
    CHECK_EQ_EPS(Get(k.position)->poseValue[1], 4);
    CHECK_TRUE(SS.HowToMakeSigned(k.position).find("Make Signed Along Its Line") !=
               std::string::npos);
    // Another motion set, to 6 instead.
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    SS.SetPoseMode(hg, false);
    SetValue(k.position, 6);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    CHECK_TRUE(SS.MovePoseTo(hg, 0));

    CHECK_TRUE(SS.RailOfDistance(k.position) == k.rail.entity(0));
    CHECK_TRUE(SS.MakeDistanceSigned(k.position));
    Constraint *c = Get(k.position);
    CHECK_TRUE(c->type == Constraint::Type::PROJ_PT_DISTANCE && c->signedValue &&
               c->entityA == k.rail.entity(0) && c->ShowsSign());
    CHECK_EQ_EPS(c->valA, 10);
    CHECK_EQ_EPS(c->poseValue[0], 10);
    CHECK_EQ_EPS(c->poseValue[1], 4);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(PointAt(k.foot).x, 10);
    for(const auto &d : G()->motionSets[1].dimensions) {
        if(d.constraint != k.position.v) continue;
        CHECK_EQ_EPS(d.poseValue[0], 10);
        CHECK_EQ_EPS(d.poseValue[1], 6);
    }

    // To zero, at B, and on past it, as typed.
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_EQ_EPS(PointAt(k.foot).x, 4);
    Get(k.position)->ApplyEditedValue("0");
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.StopPoseEdit(hg);
    CHECK_EQ_EPS(Get(k.position)->poseValue[1], 0);
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(PointAt(k.foot).x, 0);
    Get(k.position)->ApplyEditedValue("-3");
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.StopPoseEdit(hg);
    CHECK_EQ_EPS(Get(k.position)->poseValue[1], -3);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_EQ_EPS(PointAt(k.foot).x, -3);
    CHECK_TRUE(Get(k.position)->Label().find("-3") != std::string::npos);
    CHECK_EQ_EPS(std::stod(Get(k.position)->EditValueString()), -3);
    // The other set as it was made.
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_EQ_EPS(PointAt(k.foot).x, 6);

    // Saved so, and loaded.
    Platform::Path path = helper->GetAssetPath(__FILE__, "signed.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    c = Get(k.position);
    CHECK_TRUE(c->type == Constraint::Type::PROJ_PT_DISTANCE && c->ShowsSign());

    // Not made signed again; and shown as how much, as usual, if asked, from
    // its page, and with its sign again.
    StubUndoMenus();
    CHECK_FALSE(SS.MakeDistanceSigned(k.position));
    TextWindow::ScreenConstraintSigned('s', k.position.v);
    CHECK_FALSE(Get(k.position)->ShowsSign());
    CHECK_TRUE(Get(k.position)->Label().find("-") == std::string::npos);
    TextWindow::ScreenConstraintSigned('s', k.position.v);
    CHECK_TRUE(Get(k.position)->ShowsSign());
}

// With the rail off the point it's measured from: along the rail, from
// where that point is across it, at each pose as walked there.
TEST_CASE(distance_made_signed_off_its_rail) {
    CHECK_LOAD("workplane.slvs");
    Carriage k = MakeCarriage(10, 2);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(k.position, sqrt(16.0 + 4));
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(SS.MakeDistanceSigned(k.position));
    Constraint *c = Get(k.position);
    CHECK_EQ_EPS(c->poseValue[0], 10);
    CHECK_EQ_EPS(c->poseValue[1], 4);
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_EQ_EPS(PointAt(k.foot).x, 4);
    CHECK_EQ_EPS(PointAt(k.foot).y, 2);
    // And undone, as it was.
    SS.UndoUndo();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Get(k.position)->type == Constraint::Type::PT_PT_DISTANCE);
}

// In the property browser, above the poses: the sets, each to make the
// group's own, and new ones; and with just the one, a line to make others.
TEST_CASE(motion_sets_listed) {
    CHECK_LOAD("workplane.slvs");
    WindowsShown shownWindows;
    TaughtArm();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    TextWindow *tw = &SS.TW;
    tw->GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    tw->Show();
    int r = FindRow(tw, " motion set ");
    CHECK_TRUE(r >= 0 && RowText(tw, r).find("main") != std::string::npos);
    CHECK_TRUE(Click(tw, r, "[copy]"));
    CHECK_TRUE(G()->MotionSetCount() == 2 && G()->activeMotionSet == 1);
    tw->Show();
    r = FindRow(tw, " motion sets ");
    CHECK_TRUE(r >= 0 && RowText(tw, r).find("[copy]") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 1).find("main") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 2).find(">main copy") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 2).find("2 poses") != std::string::npos);
    // The other, made the group's own by its name.
    CHECK_TRUE(Click(tw, r + 1, "main"));
    CHECK_TRUE(G()->activeMotionSet == 0);
    tw->Show();
    r = FindRow(tw, " motion sets ");
    CHECK_TRUE(RowText(tw, r + 1).find(">main") != std::string::npos);
    // The others' paths drawn too, from their radio button.
    r = FindRow(tw, "every set but tests");
    CHECK_TRUE(r >= 0 && ClickAt(tw, r, (int)RowText(tw, r).find("every set but tests") - 2));
    CHECK_TRUE(G()->pathsShown == Group::PATHS_EVERY_SET);
    Act::SetGroupPaths(hg, Group::PATHS_NONE);
    // And in the motion window, which set it is.
    SS.MW.Show();
    CHECK_TRUE(RowText(&SS.MW, FindRow(&SS.MW, " motion of")).find("set main") !=
               std::string::npos);
}

// A link turning about a pivot, from a fixed stub, with a joint angle.
static hConstraint SwingingLink(Vector pivot, double degrees, double length) {
    hRequest base = AddLine(pivot.Minus(Vector::From(6, 0, 0)), pivot);
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    double a = degrees * PI / 180;
    hRequest link = AddLine(pivot, pivot.Plus(Vector::From(length * cos(a), length * sin(a), 0)));
    Constraint::ConstrainCoincident(base.entity(2), link.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link.entity(1), link.entity(2), {}, {},
                  length);
    hConstraint angle = AddConstraint(Constraint::Type::ANGLE, {}, {}, base.entity(0),
                                      link.entity(0), 0);
    Get(angle)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ angle }, Command::JOINT_ANGLE);
    return angle;
}

// The least gap between the space one group's moves sweep through and
// another's, each a link swinging about its own pivot, each group in pose mode
// with moves of its own: as found by trying every short line of the one
// against every one of the other; and the gap at a place on the line between
// the nearest two, which is that, along it.
TEST_CASE(sweeps_clearance) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hGroup a = SS.GW.activeGroup;
    hConstraint turnA = SwingingLink(Vector::From(0, 0, 0), 0, 10);
    SS.TeachPose(a, 0);
    SetValue(turnA, Get(turnA)->valA + 90);
    SS.TeachPose(a, 1);
    SS.SetPoseMode(a, true);
    SS.MovePoseTo(a, 0);
    Retime();

    // The other, after it, in the same workplane.
    Group ng = {};
    ng.visible = true;
    ng.color = RGBi(100, 100, 100);
    ng.scale = 1;
    ng.type = Group::Type::DRAWING_3D;
    ng.name = "other-arm";
    ng.order = SK.GetGroup(a)->order + 1;
    ng.activeWorkplane = SK.GetGroup(a)->activeWorkplane;
    SK.group.AddAndAssignId(&ng);
    hGroup b = ng.h;
    SS.GW.activeGroup = b;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SK.GetGroup(b)->Activate();
    hConstraint turnB = SwingingLink(Vector::From(30, 0, 0), 90, 6);
    SS.TeachPose(b, 0);
    SetValue(turnB, Get(turnB)->valA + 90);
    SS.TeachPose(b, 1);
    SS.SetPoseMode(b, true);
    SS.MovePoseTo(b, 0);
    Retime();
    CHECK_TRUE(SK.GetGroup(b)->PoseModeActive() && Solved());

    SS.GW.activeGroup = a;
    SK.GetGroup(a)->Activate();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    std::vector<double> params;
    for(const Param &p : SK.param) params.push_back(p.val);
    CHECK_TRUE(SS.FindSweepGap(b));
    const auto &gap = SS.sweepGap;
    CHECK_TRUE(gap.found && gap.myMoved && gap.theirMoved && !gap.stale);
    // Each link at each step of its two moves' worth, and its stub once.
    int steps = SK.GetGroup(a)->PoseSteps();
    CHECK_TRUE((int)gap.mine.size() == steps + 2 && (int)gap.theirs.size() == steps + 2);
    // As by trying every pair.
    double least = VERY_POSITIVE;
    for(const auto &p : gap.mine) {
        for(const auto &q : gap.theirs) {
            Vector d = q.a.Minus(p.a);
            // Two lines' least distance, from points along each, finely.
            for(int i = 0; i <= 50; i++) {
                Vector x = p.a.Plus(p.b.Minus(p.a).ScaledBy(i / 50.0));
                for(int j = 0; j <= 50; j++) {
                    Vector y = q.a.Plus(q.b.Minus(q.a).ScaledBy(j / 50.0));
                    least = min(least, x.Minus(y).Magnitude());
                }
            }
            (void)d;
        }
    }
    CHECK_TRUE(gap.least <= least + 1e-9 && gap.least > least - 0.05);
    CHECK_EQ_EPS(gap.at.Minus(gap.to).Magnitude(), gap.least);
    // The sketch as it was.
    size_t i = 0;
    for(const Param &p : SK.param) CHECK_TRUE(p.val == params[i++]);
    CHECK_TRUE(SS.GW.activeGroup == a);

    // Through the middle of the nearest two, the gap there is the least.
    Vector from, to;
    double length;
    Vector mid = gap.at.Plus(gap.to).ScaledBy(0.5);
    CHECK_TRUE(SS.SweepGapThrough(mid, &from, &to, &length));
    CHECK_TRUE(fabs(length - gap.least) < 1e-6);
    CHECK_TRUE(from.Minus(gap.at).Magnitude() < 1e-4 && to.Minus(gap.to).Magnitude() < 1e-4);
    // Elsewhere, longer, and through it.
    Vector off = mid.Plus(Vector::From(0, 3, 0));
    CHECK_TRUE(SS.SweepGapThrough(off, &from, &to, &length));
    CHECK_TRUE(length >= gap.least - 1e-9);
    Vector along = to.Minus(from);
    CHECK_TRUE(along.Cross(off.Minus(from)).Magnitude() < 1e-6 * along.Magnitude());
    // At the mouse, there.
    SS.sweepGap.underMouse = true;
    SS.UpdateSweepGapAtMouse(SS.GW.ProjectPoint(mid));
    CHECK_TRUE(SS.sweepGap.hovering && fabs(SS.sweepGap.chord - gap.least) < 1e-4);

    // And in the motion tools, with the other group; changed after, out of date.
    {
        WindowsShown shownWindows;
        SS.MW.tab = MotionWindow::TAB_CHECKS;
        SS.MW.Show();
        CHECK_TRUE(FindRow(&SS.MW, "clearance between sweeps") >= 0);
        int r = FindRow(&SS.MW, "least gap");
        CHECK_TRUE(r >= 0 &&
                   RowText(&SS.MW, r).find(SS.MmToString(gap.least, true)) != std::string::npos);
        SetValue(turnA, Get(turnA)->valA + 1);
        SS.MarkGroupDirty(a);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        SS.MW.Show();
        CHECK_TRUE(FindRow(&SS.MW, "find it again") >= 0);
        // And cleared.
        r = FindRow(&SS.MW, "[find]");
        CHECK_TRUE(Click(&SS.MW, r, "[clear]"));
        CHECK_TRUE(!SS.sweepGap.found && SS.GW.FindOverlay("clearance between sweeps") == NULL);
        CHECK_TRUE(FindRow(&SS.MW, "(click find") >= 0);
    }
}

// A clearance watched through the moves: what it measures at each step, as
// walked; and where it's less than the least it may be, the moves are shown
// going past it.
TEST_CASE(watched_clearance) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    hEntity base = arm.baseLine.request().entity(1);
    Vector from = PointAt(base);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(base);
    SS.GW.MakeSelected(arm.tip);
    Constraint::MenuConstrain(Command::CLEARANCE);
    SS.GW.ClearSelection();
    hConstraint gap = {};
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::CLEARANCE) gap = c.h;
    }
    CHECK_TRUE(gap.v != 0 && Get(gap)->group == hg);
    Get(gap)->watched = 1;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.PoseTimingReady(hg));
    const auto &tm = SS.poseTiming;
    size_t i = std::find(tm.dims.begin(), tm.dims.end(), gap) - tm.dims.begin();
    CHECK_TRUE(i < tm.dims.size() && i < tm.values.size());
    const auto &walk = SS.poseWalk;
    size_t tipAt = std::find(walk.points.begin(), walk.points.end(), arm.tip) - walk.points.begin();
    CHECK_TRUE(tipAt < walk.points.size());
    double least = VERY_POSITIVE, most = VERY_NEGATIVE;
    for(size_t k = 0; k < tm.values[i].size() && k < walk.pointsAt[tipAt].size(); k++) {
        double expect = walk.pointsAt[tipAt][k].Minus(from).Magnitude();
        CHECK_EQ_EPS(tm.values[i][k], expect);
        least = min(least, expect);
        most = max(most, expect);
    }
    CHECK_TRUE(most - least > 1e-3);
    for(const auto &past : walk.pastLimits) CHECK_TRUE(past.empty());

    // At least half way between, somewhere it's less, and shown.
    CHECK_TRUE(SS.SetConstraintLimit(gap, Constraint::LIMIT_MIN,
                                     ssprintf("%.6f", (least + most) / 2)));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    bool shown = false;
    for(const auto &past : walk.pastLimits) {
        shown = shown || std::find(past.begin(), past.end(), gap) != past.end();
    }
    CHECK_TRUE(shown);
}

TEST_CASE(ghost_frames_at_every_step) {
    CHECK_LOAD("workplane.slvs");
    WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    auto check = [&](int *stepsFound) {
        const auto &pv = SS.posePreview;
        size_t lines = 0;
        int steps = 0, drawn = 0;
        for(size_t j = 0; j < pv.frames.size() && j < pv.flags.size(); j++) {
            if(pv.flags[j] == SolveSpaceUI::POSE_SAMPLE_FAILED) continue;
            steps++;
            if(!pv.frames[j].empty()) drawn++;
            lines += pv.frames[j].size();
        }
        for(const auto &path : pv.paths) lines += path.size() - 1;
        for(const auto &path : pv.blendPaths) lines += path.size() - 1;
        CachedLines all, still, edited;
        SS.GW.DrawPosePreview(&all, /*cached=*/true);
        SS.GW.DrawPosePreview(&still, /*cached=*/true, GraphicsWindow::PreviewPart::STILL);
        SS.GW.DrawPosePreview(&edited, /*cached=*/true, GraphicsWindow::PreviewPart::EDITED);
        CHECK_TRUE(steps > 0 && drawn == steps);
        CHECK_TRUE((size_t)all.lines == lines);
        CHECK_TRUE(all.lines == still.lines + edited.lines);
        *stepsFound = steps;
    };
    int before = 0, after = 0, editing = 0;
    check(&before);
    SK.GetGroup(hg)->poseSteps = 2 * SK.GetGroup(hg)->PoseSteps();
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    check(&after);
    CHECK_TRUE(after > before + before / 2);
    // And editing a pose.
    SS.EditPose(hg, 2);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    check(&editing);
}

// Walked with the Jacobian found from the equations as they're evaluated,
// just as with it written out; the paths, and what's found of each move.
static void CheckWalkedByADAsBySymbols(Test::Helper *helper) {
    struct Walked {
        std::vector<std::vector<Vector>> paths, pointsAt;
        std::vector<int> flags, dof, solved, mismatch;
    };
    auto walk = [&](bool byAD) {
        SS.poseWalk.byAD = byAD;
        SS.ForgetPoseWalkCache();
        SS.poseWalk.dirty = true;
        SS.UpdatePoseWalk();
        Walked w;
        w.paths = SS.posePreview.paths;
        w.pointsAt = SS.poseWalk.pointsAt;
        for(auto f : SS.posePreview.flags) w.flags.push_back((int)f);
        w.dof = SS.poseWalk.segmentDof;
        w.solved = SS.poseWalk.segmentSolved;
        w.mismatch = SS.poseWalk.mismatch;
        return w;
    };
    Walked symbols = walk(false), ad = walk(true);
    SS.poseWalk.byAD = true;
    CHECK_TRUE(!symbols.pointsAt.empty());
    CHECK_TRUE(ad.flags == symbols.flags);
    CHECK_TRUE(ad.dof == symbols.dof);
    CHECK_TRUE(ad.solved == symbols.solved);
    CHECK_TRUE(ad.mismatch == symbols.mismatch);
    double worst = 0;
    for(int pass = 0; pass < 2; pass++) {
        const auto &a = pass ? symbols.paths : symbols.pointsAt;
        const auto &b = pass ? ad.paths : ad.pointsAt;
        CHECK_TRUE(a.size() == b.size());
        for(size_t i = 0; i < a.size(); i++) {
            CHECK_TRUE(a[i].size() == b[i].size());
            for(size_t j = 0; j < a[i].size(); j++) {
                if(std::isnan(a[i][j].x)) {
                    CHECK_TRUE(std::isnan(b[i][j].x));
                    continue;
                }
                worst = max(worst, a[i][j].Minus(b[i][j]).Magnitude());
            }
        }
    }
    CHECK_TRUE(worst < 1e3 * LENGTH_EPS);
}

TEST_CASE(walked_by_ad_as_by_symbols) {
    CHECK_LOAD("workplane.slvs");
    WalkedArm();
    CheckWalkedByADAsBySymbols(helper);
}

TEST_CASE(walked_by_ad_as_by_symbols_blended) {
    CHECK_LOAD("blend_demo.slvs");
    StubUndoMenus();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(SS.poseTiming.points[0]);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    CheckWalkedByADAsBySymbols(helper);
}

// The lines and curves drawn at each step, made again only at the steps that
// are walked again, are just as all made again.
TEST_CASE(ghost_frames_made_again_as_all) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    SS.EditPose(hg, 2);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.GW.pending.point = arm.tip;
    Vector from = PointAt(arm.tip);
    for(int i = 1; i <= 3; i++) {
        SK.GetEntity(arm.tip)->PointForceTo(from.Plus(Vector::From(0.3 * i, -0.2 * i, 0)));
        SS.MarkGroupDirty(hg);
        SS.poseWalk.nextWalk = 0;
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    SS.GW.pending.point = {};
    auto shown = SS.posePreview.frames;
    CHECK_TRUE(!shown.empty());
    SS.ForgetPoseWalkCache();
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    const auto &all = SS.posePreview.frames;
    CHECK_TRUE(all.size() == shown.size());
    double worst = 0;
    for(size_t j = 0; j < all.size(); j++) {
        CHECK_TRUE(all[j].size() == shown[j].size());
        for(size_t k = 0; k < all[j].size(); k++) {
            worst = max(worst, all[j][k].first.Minus(shown[j][k].first).Magnitude());
            worst = max(worst, all[j][k].second.Minus(shown[j][k].second).Magnitude());
        }
    }
    CHECK_TRUE(worst < 1e3 * LENGTH_EPS);
}

// What a walk found, to compare.
struct WalkFound {
    std::vector<std::vector<Vector>> paths, pointsAt, blendPaths;
    std::vector<int> flags, dof, solved, mismatch;
};
static WalkFound FoundByWalk() {
    WalkFound w;
    w.paths = SS.posePreview.paths;
    w.pointsAt = SS.poseWalk.pointsAt;
    w.blendPaths = SS.posePreview.blendPaths;
    w.flags = SS.posePreview.flags;
    w.dof = SS.poseWalk.segmentDof;
    w.solved = SS.poseWalk.segmentSolved;
    w.mismatch = SS.poseWalk.mismatch;
    return w;
}
// How far apart the two found each point, at most; or infinitely, if they
// didn't find the same.
static double WalksDiffer(const WalkFound &a, const WalkFound &b) {
    if(a.flags != b.flags || a.dof != b.dof || a.solved != b.solved ||
       a.mismatch != b.mismatch) {
        return INFINITY;
    }
    double worst = 0;
    auto compare = [&](const std::vector<std::vector<Vector>> &x,
                       const std::vector<std::vector<Vector>> &y) {
        if(x.size() != y.size()) {
            worst = INFINITY;
            return;
        }
        for(size_t i = 0; i < x.size(); i++) {
            if(x[i].size() != y[i].size()) {
                worst = INFINITY;
                return;
            }
            for(size_t j = 0; j < x[i].size(); j++) {
                if(std::isnan(x[i][j].x) || std::isnan(y[i][j].x)) {
                    if(std::isnan(x[i][j].x) != std::isnan(y[i][j].x)) worst = INFINITY;
                    continue;
                }
                worst = max(worst, x[i][j].Minus(y[i][j]).Magnitude());
            }
        }
    };
    compare(a.paths, b.paths);
    compare(a.pointsAt, b.pointsAt);
    compare(a.blendPaths, b.blendPaths);
    return worst;
}

// Given only so long at once, a walk is put off part way, and gone on with,
// till it's done; showing what the last one found till then. And finds the
// same as all at once.
TEST_CASE(walked_in_slices) {
    CHECK_LOAD("workplane.slvs");
    WalkedArm();
    SS.ForgetPoseWalkCache();
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    WalkFound all = FoundByWalk();
    CHECK_TRUE(!all.paths.empty());

    SS.ForgetPoseWalkCache();
    SS.poseWalk.sliceSteps = 7;
    SS.poseWalk.dirty = true;
    int slices = 0;
    do {
        SS.UpdatePoseWalk(/*budget=*/1000000);
        slices++;
        if(SS.poseWalk.inProgress) {
            CHECK_TRUE(SS.poseWalk.dirty && SS.poseWalk.deferred);
            CHECK_TRUE(WalksDiffer(FoundByWalk(), all) == 0);
        }
    } while(SS.poseWalk.inProgress && slices < 100);
    SS.poseWalk.sliceSteps = 0;
    CHECK_TRUE(!SS.poseWalk.inProgress && !SS.poseWalk.dirty && !SS.poseWalk.deferred);
    CHECK_TRUE(slices > 3);
    CHECK_TRUE(WalksDiffer(FoundByWalk(), all) < 1e3 * LENGTH_EPS);
}

// And so with a value that isn't a number, as a plain angle that only
// measures was taught at a pose where its lines were parallel, before that
// was measured as it should be: each slice goes on from the last, as nothing
// else has changed, and the walk is done. It started again at every slice,
// never done, the group walked over and over while nothing was touched.
TEST_CASE(walked_in_slices_with_a_value_not_a_number) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    hRequest across = AddLine(PointAt(arm.elbow), PointAt(arm.tip));
    Constraint::ConstrainCoincident(across.entity(1), arm.elbow);
    Constraint::ConstrainCoincident(across.entity(2), arm.tip);
    hConstraint fan = AddConstraint(Constraint::Type::ANGLE, {}, {}, arm.baseLine,
                                    across.entity(0), 0);
    Constraint *c = SK.GetConstraint(fan);
    c->reference = true;
    int n = G()->PoseCount(), all = (1 << n) - 1;
    c->poseTaught = c->poseFree = all;
    for(int i = 0; i < n; i++) c->poseValue[i] = 10 * i;
    c->poseValue[n - 1] = NAN;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(!Get(fan)->CanBePosed() && std::isnan(Get(fan)->poseValue[n - 1]));

    SS.ForgetPoseWalkCache();
    SS.poseWalk.sliceSteps = 7;
    SS.poseWalk.dirty = true;
    int slices = 0;
    do {
        SS.UpdatePoseWalk(/*budget=*/1000000);
        slices++;
    } while(SS.poseWalk.inProgress && slices < 200);
    SS.poseWalk.sliceSteps = 0;
    CHECK_TRUE(!SS.poseWalk.inProgress && !SS.poseWalk.dirty);
    CHECK_TRUE(slices > 3 && slices < 200);
    // Otherwise as == has them: 0 is -0, as it may be found again, so that the
    // walk isn't started again for that.
    CHECK_TRUE(SameValues({ 0.0, NAN }, { -0.0, NAN }) && !SameValues({ 1.0 }, { NAN }));
}

// Shaping a pose by dragging, with the paths previewed, the steps walked again
// are only every fourth of each move, and those at the poses, at the ends,
// and either side of S, which a drag is told from: so that the paths follow
// the drag four times as often, the rest left out, not drawn. Those found as
// they were are shown as they were, at every step. Let go, every step is
// walked again, those found while dragging too, and every one is shown, just
// as walked without the drag. Only if asked for: dragged, every step is
// walked, as when let go.
TEST_CASE(dragged_at_every_fourth_step_then_all) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    SS.EditPose(hg, 2);
    CHECK_TRUE(G()->PoseEditing() == 2);
    CHECK_TRUE(SS.poseWalk.dragStride == 1);
    SS.poseWalk.dragStride = 4;
    const int steps = G()->PoseSteps(), kmin = SS.posePreview.firstStep,
              count = (int)SS.posePreview.flags.size(), nearS = 2 * steps;
    CHECK_TRUE(steps >= 8 && count > 4 * steps);
    std::vector<uint64_t> before = SS.posePreview.frameSolve;
    auto everyFourth = [&](int j) {
        int k = j + kmin;
        return j == 0 || j == count - 1 || (k >= nearS - 1 && k <= nearS + 2) ||
               ((k % steps) + steps) % steps % 4 == 0;
    };

    // Dragged, with time enough for each walk at once.
    SS.poseWalk.sliceMs = 1000000;
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.GW.pending.point = arm.tip;
    SK.GetEntity(arm.tip)->PointForceTo(PointAt(arm.tip).Plus(Vector::From(0.5, -0.5, 0)));
    SS.MarkGroupDirty(hg);
    SS.poseWalk.nextWalk = 0;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Solved());
    CHECK_FALSE(SS.poseWalk.inProgress);
    // And to be walked again, all of it, once the drag's done.
    CHECK_TRUE(SS.poseWalk.dirty);
    int skipped = 0, walked = 0;
    for(int j = 0; j < count; j++) {
        bool skip = SS.posePreview.flags[j] == SolveSpaceUI::POSE_SAMPLE_SKIPPED,
             asBefore = !skip && SS.posePreview.frameSolve[j] == before[j];
        if(SS.PoseSampleEdited(j)) CHECK_FALSE(asBefore);
        if(asBefore) continue;
        CHECK_TRUE(skip == !everyFourth(j));
        CHECK_TRUE(SS.posePreview.frames[j].empty() == skip);
        if(skip) {
            skipped++;
        } else {
            walked++;
        }
    }
    CHECK_TRUE(walked > 0 && skipped > 2 * walked);
    // Held there, nothing changed, not walked again till it's let go: timed
    // as walked, the moves aren't out of date, as if they were.
    std::vector<uint64_t> held = SS.posePreview.frameSolve;
    SS.poseWalk.nextWalk = 0;
    SS.UpdatePoseWalk(1000000);
    CHECK_TRUE(SS.poseWalk.dirty);
    CHECK_TRUE(SS.posePreview.frameSolve == held);

    // Walked at every step, with nothing changed, those found while only some
    // were are found again, from the step before, not taken as they were.
    std::vector<uint64_t> dragged = SS.posePreview.frameSolve;
    std::vector<int> draggedFlags = SS.posePreview.flags;
    SS.poseWalk.dragStride = 1;
    SS.poseWalk.dirty = SS.poseWalk.posesChanged = true;
    SS.poseWalk.nextWalk = 0;
    SS.UpdatePoseWalk(1000000);
    SS.poseWalk.dragStride = 4;
    CHECK_FALSE(SS.poseWalk.inProgress);
    for(int j = 0; j < count; j++) {
        CHECK_TRUE(SS.posePreview.flags[j] != SolveSpaceUI::POSE_SAMPLE_SKIPPED);
        if(draggedFlags[j] != SolveSpaceUI::POSE_SAMPLE_SKIPPED && dragged[j] != before[j]) {
            CHECK_TRUE(SS.posePreview.frameSolve[j] != dragged[j]);
        }
    }

    // Let go: every step walked, and shown.
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    SS.GW.pending.point = {};
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_FALSE(SS.poseWalk.inProgress || SS.poseWalk.dirty);
    for(int j = 0; j < count; j++) {
        CHECK_TRUE(SS.posePreview.flags[j] != SolveSpaceUI::POSE_SAMPLE_SKIPPED);
        CHECK_FALSE(SS.posePreview.frames[j].empty());
    }
    // Just as walked afresh.
    std::vector<Vector> path = SS.posePreview.paths[0];
    std::vector<int> flags = SS.posePreview.flags;
    SS.ForgetPoseWalkCache();
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.posePreview.flags == flags);
    for(int j = 0; j < count; j++) {
        CHECK_TRUE(SS.posePreview.paths[0][j].Minus(path[j]).Magnitude() < 1e-9);
    }
    SS.poseWalk.sliceMs = 0;
    SS.poseWalk.dragStride = 1;
}

// Switching motion sets while a walk is put off part way, again and again, in
// any order with the slices and the others shown: once it's all done, what's
// shown is just what walking the set all at once shows, ghost frames too.
TEST_CASE(motion_sets_switched_while_walked_in_slices) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    SS.SetPoseMode(hg, false);
    SetValue(arm.shoulderAngle, 70);
    SetValue(arm.elbowAngle, 10);
    SS.TeachPose(hg, 1);
    SS.DeletePose(hg, 4);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->PoseCount() == 4 && G()->PoseModeActive());
    struct Shown {
        WalkFound walk;
        std::vector<std::vector<std::pair<Vector, Vector>>> frames;
        int firstStep;
    };
    auto shown = [&]() {
        return Shown{ FoundByWalk(), SS.posePreview.frames, SS.posePreview.firstStep };
    };
    auto framesDiffer = [](const Shown &a, const Shown &b) -> double {
        if(a.frames.size() != b.frames.size() || a.firstStep != b.firstStep) return INFINITY;
        double worst = 0;
        for(size_t j = 0; j < a.frames.size(); j++) {
            if(a.frames[j].size() != b.frames[j].size()) return INFINITY;
            for(size_t k = 0; k < a.frames[j].size(); k++) {
                worst = max(worst, a.frames[j][k].first.Minus(b.frames[j][k].first).Magnitude());
                worst = max(worst, a.frames[j][k].second.Minus(b.frames[j][k].second).Magnitude());
            }
        }
        return worst;
    };
    // Each, walked all at once, from the start.
    std::vector<Shown> all(2);
    for(int i : { 0, 1 }) {
        CHECK_TRUE(SS.SwitchMotionSet(hg, i));
        CHECK_TRUE(SS.MovePoseTo(hg, 0));
        SS.ForgetPoseWalkCache();
        SS.poseWalk.dirty = true;
        SS.UpdatePoseWalk();
        all[i] = shown();
        CHECK_TRUE(!all[i].walk.paths.empty() && !all[i].frames.empty());
    }
    CHECK_TRUE(all[0].walk.paths[0].size() != all[1].walk.paths[0].size());

    // Sliced as with a window, the walks that solving starts too.
    SS.poseWalk.sliceSteps = 3;
    SS.poseWalk.sliceMs = 1000000;
    // What's shown at any time, of one walk or another, all of a piece.
    auto ofAPiece = [&]() {
        const auto &p = SS.posePreview;
        size_t count = p.flags.size();
        if(p.frames.size() != count || p.frameSolve.size() != count) return false;
        for(const auto &path : p.paths) {
            if(path.size() != count) return false;
        }
        Shown now = shown();
        for(int i : { 0, 1 }) {
            if(WalksDiffer(now.walk, all[i].walk) < 1e3 * LENGTH_EPS &&
               framesDiffer(now, all[i]) < 1e3 * LENGTH_EPS) {
                return true;
            }
        }
        return false;
    };
    // And drawn as a frame draws it: made again only when marked to be, so
    // that what's drawn is what's there.
    Shown drawn = shown();
    SS.GW.previewDirty = SS.GW.previewEditedDirty = false;
    auto draw = [&]() {
        if(SS.GW.previewDirty) drawn = shown();
        SS.GW.previewDirty = SS.GW.previewEditedDirty = false;
        return WalksDiffer(drawn.walk, shown().walk) < 1e3 * LENGTH_EPS &&
               framesDiffer(drawn, shown()) < 1e3 * LENGTH_EPS;
    };
    uint32_t seed = 12345;
    auto next = [&](int n) {
        seed = seed * 1103515245u + 12345u;
        return (int)((seed >> 16) % (uint32_t)n);
    };
    for(int round = 0; round < 6; round++) {
        for(int i = 0; i < 40; i++) {
            switch(next(6)) {
                case 0:
                case 1: SS.SwitchMotionSet(hg, 1 - G()->activeMotionSet); break;
                case 2:
                    Act::ShowOtherMotionSets(hg, G()->pathsShown != Group::PATHS_EVERY_SET);
                    SS.RefreshGroupPaths(/*all=*/true);
                    break;
                default: SS.UpdatePoseWalk(/*budget=*/1000000); break;
            }
            CHECK_TRUE(ofAPiece());
            CHECK_TRUE(draw());
        }
        // Then left to finish, at S as a switch leaves it.
        for(int i = 0; i < 400 && (SS.poseWalk.dirty || SS.poseWalk.inProgress); i++) {
            SS.UpdatePoseWalk(/*budget=*/1000000);
        }
        CHECK_TRUE(!SS.poseWalk.dirty && !SS.poseWalk.inProgress && !SS.poseWalk.deferred);
        CHECK_TRUE(SS.MovePoseTo(hg, 0));
        for(int i = 0; i < 400 && (SS.poseWalk.dirty || SS.poseWalk.inProgress); i++) {
            SS.UpdatePoseWalk(/*budget=*/1000000);
        }
        int set = G()->activeMotionSet;
        Shown now = shown();
        CHECK_TRUE(SS.poseWalk.group == hg && SS.posePreview.group == hg);
        CHECK_TRUE(WalksDiffer(now.walk, all[set].walk) < 1e3 * LENGTH_EPS);
        CHECK_TRUE(framesDiffer(now, all[set]) < 1e3 * LENGTH_EPS);
    }
    SS.poseWalk.sliceSteps = 0;
    SS.poseWalk.sliceMs = 0;
}

// A canvas kept as a frame keeps it: just the lines drawn into it, with their
// colours.
class RecordedBatch final : public BatchCanvas {
public:
    std::vector<std::array<double, 7>> lines;

    void DrawLine(const Vector &a, const Vector &b, hStroke hcs) override {
        RgbaColor c = strokes.FindById(hcs)->color;
        lines.push_back({ a.x, a.y, a.z, b.x, b.y, b.z,
                          (double)((c.red << 24) | (c.green << 16) | (c.blue << 8) | c.alpha) });
    }
    void DrawEdges(const SEdgeList &el, hStroke hcs) override {
        for(const SEdge &e : el.l) DrawLine(e.a, e.b, hcs);
    }
    bool DrawBeziers(const SBezierList &, hStroke) override { return false; }
    void DrawOutlines(const SOutlineList &, hStroke, DrawOutlinesAs) override {}
    void DrawVectorText(const std::string &, double, const Vector &, const Vector &,
                        const Vector &, hStroke) override {}
    void DrawQuad(const Vector &, const Vector &, const Vector &, const Vector &,
                  hFill) override {}
    void DrawPoint(const Vector &, hStroke) override {}
    void DrawPolygon(const SPolygon &, hFill) override {}
    void DrawMesh(const SMesh &, hFill, hFill) override {}
    void DrawFaces(const SMesh &, const std::vector<uint32_t> &, hFill) override {}
    void DrawPixmap(std::shared_ptr<const Pixmap>, const Vector &, const Vector &,
                    const Vector &, const Point2d &, const Point2d &, hFill) override {}
    void InvalidatePixmap(std::shared_ptr<const Pixmap>) override {}
    void Finalize() override {}
    void Draw() override {}
    void Clear() override {
        BatchCanvas::Clear();
        lines.clear();
    }
};

// What the window shows of the preview, kept in its two canvases as a frame
// draws them, again only as marked to be: switching sets, editing poses and
// showing the other sets, in any order with the walk's slices, it's always
// just what drawing the preview as it is now shows.
TEST_CASE(motion_sets_switched_as_drawn) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    SS.SetPoseMode(hg, false);
    SetValue(arm.shoulderAngle, 70);
    SetValue(arm.elbowAngle, 10);
    SS.TeachPose(hg, 1);
    SS.DeletePose(hg, 4);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->PoseCount() == 4 && G()->PoseModeActive());
    SS.poseWalk.sliceSteps = 3;
    SS.poseWalk.sliceMs = 1000000;

    RecordedBatch still, edited;
    SS.GW.previewDirty = true;
    auto paint = [&]() { SS.GW.RedrawPosePreview(&still, &edited); };
    auto drawnAsItIs = [&]() {
        RecordedBatch all;
        SS.GW.DrawPosePreview(&all, /*cached=*/true);
        std::vector<std::array<double, 7>> shown = still.lines;
        shown.insert(shown.end(), edited.lines.begin(), edited.lines.end());
        std::sort(shown.begin(), shown.end());
        std::sort(all.lines.begin(), all.lines.end());
        return shown == all.lines;
    };
    paint();
    CHECK_TRUE(drawnAsItIs());

    uint32_t seed = 4242;
    auto next = [&](int n) {
        seed = seed * 1103515245u + 12345u;
        return (int)((seed >> 16) % (uint32_t)n);
    };
    int wrong = 0, firstWrong = -1;
    std::string what;
    for(int i = 0; i < 300; i++) {
        int action = next(9);
        switch(action) {
            case 0:
            case 1: SS.SwitchMotionSet(hg, 1 - G()->activeMotionSet); break;
            case 2:
                Act::ShowOtherMotionSets(hg, G()->pathsShown != Group::PATHS_EVERY_SET);
                SS.RefreshGroupPaths(/*all=*/true);
                break;
            case 3: SS.EditPose(hg, next(G()->PoseCount())); break;
            case 4: SS.StopPoseEdit(hg); break;
            case 5:
                if(G()->PoseEditing() >= 0) SetValue(arm.elbowAngle, 20 + next(40));
                break;
            default: SS.UpdatePoseWalk(/*budget=*/1000000); break;
        }
        paint();
        if(!drawnAsItIs()) {
            if(firstWrong < 0) {
                firstWrong = i;
                what = ssprintf("action %d, set %d, editing %d, in progress %d", action,
                                G()->activeMotionSet, G()->PoseEditing(),
                                (int)SS.poseWalk.inProgress);
            }
            wrong++;
        }
    }
    if(wrong) {
        fprintf(stderr, "first drawn wrong at %d (%s); %d in all\n", firstWrong, what.c_str(),
                wrong);
    }
    CHECK_TRUE(wrong == 0);
    SS.poseWalk.sliceSteps = 0;
    SS.poseWalk.sliceMs = 0;
}

// A set that leaves a dimension free, held where it is, is walked from where
// it left the group, whichever set was the group's before: the same then,
// and once saved and loaded again; and shown with the others, the same too.
TEST_CASE(motion_set_walked_from_where_it_was_left) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    // In the copy, the shoulder free and held in every move: so where it is
    // is only where the group was as the set was made its own.
    Constraint *c = Get(arm.shoulderAngle);
    int all = (1 << G()->PoseCount()) - 1;
    c->poseFree = all;
    c->poseHeld = all;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    auto settle = [&]() {
        for(int i = 0; i < 1000 && (SS.poseWalk.dirty || SS.poseWalk.inProgress); i++) {
            SS.UpdatePoseWalk();
        }
    };
    // Each step done, or not, without stopping, to be checked after.
    bool allDone = true;
    auto switchTo = [&](int set) {
        allDone = SS.SwitchMotionSet(hg, set) && allDone;
        settle();
    };
    auto fromMainAt = [&](double s) -> WalkFound {
        switchTo(0);
        allDone = SS.MovePoseTo(hg, s) && allDone;
        settle();
        switchTo(1);
        return FoundByWalk();
    };
    settle();
    // From the main set at its last pose, the shoulder at 150 degrees, or at
    // its first, at 30.
    WalkFound first = fromMainAt(4);
    CHECK_TRUE(!first.paths.empty() && !first.pointsAt.empty());
    WalkFound second = fromMainAt(0);
    CHECK_TRUE(WalksDiffer(first, second) < 1e3 * LENGTH_EPS);

    // Shown with the others, from the main set at either end.
    auto shownWithOthers = [&](double s) -> std::vector<std::vector<Vector>> {
        switchTo(0);
        allDone = SS.MovePoseTo(hg, s) && allDone;
        settle();
        SolveSpaceUI::PoseWalkResult r;
        allDone = SS.WalkMotionSet(hg, 1, {}, &r) && allDone;
        return r.pointsAt;
    };
    auto pointsDiffer = [](const std::vector<std::vector<Vector>> &a,
                           const std::vector<std::vector<Vector>> &b) -> double {
        if(a.size() != b.size()) return INFINITY;
        double worst = 0;
        for(size_t i = 0; i < a.size(); i++) {
            if(a[i].size() != b[i].size()) return INFINITY;
            for(size_t k = 0; k < a[i].size(); k++) {
                worst = max(worst, a[i][k].Minus(b[i][k]).Magnitude());
            }
        }
        return worst;
    };
    auto atLast = shownWithOthers(4), atFirst = shownWithOthers(0);
    CHECK_TRUE(pointsDiffer(atLast, atFirst) < 1e3 * LENGTH_EPS);
    CHECK_TRUE(pointsDiffer(atLast, first.pointsAt) < 1e3 * LENGTH_EPS);

    // Saved with the main set at its last pose, loaded, and moved to its
    // first before switching: as it was.
    switchTo(0);
    CHECK_TRUE(SS.MovePoseTo(hg, 4));
    settle();
    Platform::Path path = helper->GetAssetPath(__FILE__, "sets_left.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    hg = SS.GW.activeGroup;
    CHECK_TRUE(G()->activeMotionSet == 0 && G()->MotionSetCount() == 2);
    CHECK_TRUE(!G()->motionSets[1].params.empty());
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    settle();
    switchTo(1);
    CHECK_TRUE(WalksDiffer(FoundByWalk(), first) < 1e3 * LENGTH_EPS);
    CHECK_TRUE(allDone);
}

// Where everything is at each pose is kept as it's taught: put back, it's that
// pose; kept through inserting, deleting and linking poses, through motion
// sets, and in the file; and for poses from before it was, found by walking.
TEST_CASE(pose_configs_kept) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    double shoulder[5] = { 30, 60, 90, 120, 150 }, elbow[5] = { 45, 60, 40, 30, 20 };
    // Each pose's, put back, has the tip where that pose has it.
    auto tipAtConfig = [&](int i) -> Vector {
        Group::PutConfig(G()->poseConfig[i]);
        return PointAt(arm.tip);
    };
    auto allAsTaught = [&]() {
        bool ok = true;
        for(int i = 0; i < 5; i++) {
            ok = ok && !G()->poseConfig[i].empty() &&
                 Near(tipAtConfig(i), Reach(shoulder[i], elbow[i], 10, 8));
        }
        SS.MarkGroupDirty(hg);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        return ok;
    };
    CHECK_TRUE(allAsTaught());

    // A pose inserted after B, and deleted again.
    Group::Config c = G()->poseConfig[2];
    SS.InsertPose(hg, 1);
    CHECK_TRUE(G()->PoseCount() == 6);
    CHECK_TRUE(G()->poseConfig[3] == c);
    CHECK_TRUE(!G()->poseConfig[2].empty());
    SS.StopPoseEdit(hg);
    SS.DeletePose(hg, 2);
    CHECK_TRUE(G()->PoseCount() == 5);
    CHECK_TRUE(G()->poseConfig[2] == c);
    CHECK_TRUE(allAsTaught());

    // Linked, a pose is where the one it's linked to is; unlinked again, it
    // keeps that until it's changed.
    CHECK_TRUE(SS.LinkPose(hg, 4, 0));
    SS.UnlinkPose(hg, 4);
    CHECK_TRUE(G()->poseConfig[4] == G()->poseConfig[0]);
    shoulder[4] = shoulder[0];
    elbow[4] = elbow[0];

    // In the file, as they are.
    Group::Config saved[Group::MAX_POSES];
    for(int i = 0; i < Group::MAX_POSES; i++) saved[i] = G()->poseConfig[i];
    Platform::Path path = helper->GetAssetPath(__FILE__, "configs.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    CHECK_FALSE(SS.fileLoadError);
    CHECK_TRUE(SS.fileLoadUnknown == 0);
    hg = SS.GW.activeGroup;
    auto same = [](const Group::Config &a, const Group::Config &b) {
        if(a.size() != b.size()) return false;
        for(size_t i = 0; i < a.size(); i++) {
            if(a[i].first != b[i].first || fabs(a[i].second - b[i].second) > 1e-12) return false;
        }
        return true;
    };
    for(int i = 0; i < Group::MAX_POSES; i++) CHECK_TRUE(same(G()->poseConfig[i], saved[i]));

    // A motion set's own, kept through switching, and in the file too.
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    SS.SetPoseMode(hg, false);
    SetValue(arm.shoulderAngle, 70);
    SetValue(arm.elbowAngle, 10);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    Group::Config second = G()->poseConfig[1];
    CHECK_TRUE(!same(second, saved[1]));
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    CHECK_TRUE(same(G()->poseConfig[1], saved[1]));
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    CHECK_FALSE(SS.fileLoadError);
    hg = SS.GW.activeGroup;
    CHECK_TRUE(same(G()->poseConfig[1], saved[1]));
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    CHECK_TRUE(same(G()->poseConfig[1], second));
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));

    // As from before they were kept: found by walking the moves.
    for(int i = 0; i < Group::MAX_POSES; i++) G()->poseConfig[i].clear();
    SS.ForgetPoseWalkCache();
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(allAsTaught());
}

// The moves start from the first pose as it was taught: a move by the tip's
// position could have the elbow bent either way, and, put the other way, the
// group goes back to the way it was taught, and so do the paths.
TEST_CASE(walk_from_first_pose_as_taught) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    DriveByTip(arm);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.elbow);
    SS.TogglePosePreview(hg);
    auto walk = [&]() {
        SS.ForgetPoseWalkCache();
        SS.poseWalk.dirty = true;
        SS.UpdatePoseWalk();
        return FoundByWalk();
    };
    WalkFound taught = walk();
    Vector elbow = PointAt(arm.elbow);
    CHECK_TRUE(Get(arm.elbowAngle)->valA > 40);

    // The elbow put the other way, the tip where it is, as a solve could
    // have left it.
    Vector shoulder = PointAt(arm.shoulder), tip = PointAt(arm.tip);
    Vector u = tip.Minus(shoulder).WithMagnitude(1);
    Vector e = elbow.Minus(shoulder);
    Vector other = shoulder.Plus(u.ScaledBy(2 * e.Dot(u))).Minus(e);
    SK.GetEntity(arm.elbow)->PointForceTo(other);
    SK.GetEntity(arm.tip.request().entity(1))->PointForceTo(other);
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Solved());

    // Walked, the same as it was taught; and the group put back that way.
    CHECK_TRUE(WalksDiffer(walk(), taught) < 1e3 * LENGTH_EPS);
    CHECK_TRUE(Near(PointAt(arm.elbow), elbow));
    CHECK_TRUE(Get(arm.elbowAngle)->valA > 40);
    CHECK_TRUE(Near(PointAt(arm.tip), tip));
}

// A pose is edited from as it was taught there, however the group got to
// where it is: going there along a move by the tip's position, with the elbow
// put the other way, it would arrive with the elbow that way, and editing it
// would record that, as if it had been shaped so.
TEST_CASE(pose_edited_as_taught) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    Vector tipAtB = PointAt(arm.tip);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    DriveByTip(arm);
    SS.ForgetPoseWalkCache();
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();

    // The elbow put the other way, and nothing walked since.
    Vector shoulder = PointAt(arm.shoulder), tip = PointAt(arm.tip);
    Vector u = tip.Minus(shoulder).WithMagnitude(1);
    Vector e = PointAt(arm.elbow).Minus(shoulder);
    Vector other = shoulder.Plus(u.ScaledBy(2 * e.Dot(u))).Minus(e);
    SK.GetEntity(arm.elbow)->PointForceTo(other);
    SK.GetEntity(arm.tip.request().entity(1))->PointForceTo(other);
    SS.poseWalk.hold = true;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.poseWalk.hold = false;
    CHECK_TRUE(Solved());
    CHECK_TRUE(Get(arm.elbowAngle)->valA < 0);

    SS.EditPose(hg, 1);
    CHECK_TRUE(G()->PoseEditing() == 1);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(arm.elbowAngle)->valA, 60);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->valA, 60);
    CHECK_TRUE(Near(PointAt(arm.tip), tipAtB));
    // And so what's recorded in it is as it was.
    CHECK_EQ_EPS(Get(arm.elbowAngle)->poseValue[1], 60);
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->poseValue[1], 60);
    SS.StopPoseEdit(hg);
}

// What defines each pose, by default the joint angles and what drives the
// move to it, is checked as the moves arrive there: what's chosen to define a
// pose that it doesn't arrive at as taught is named, as where the moves
// arrive off, and they aren't exported till it's put right. Chosen, it's kept
// through inserting poses, undo, motion sets, and in the file.
TEST_CASE(poses_defined_and_checked) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    // By default: the joints, every pose; the tip's position, the pose that
    // it drives the move to, D, and no other; the lengths, held, none.
    for(int i = 0; i < 5; i++) {
        CHECK_TRUE(Get(arm.shoulderAngle)->DefinesPose(i));
        CHECK_TRUE(Get(arm.elbowAngle)->DefinesPose(i));
        CHECK_TRUE(Get(arm.tipX)->DefinesPose(i) == (i == 3));
        CHECK_FALSE(Get(arm.lowerLength)->DefinesPose(i));
    }
    CHECK_TRUE(SS.PoseDefiners(hg, 3) == 4);
    CHECK_TRUE(SS.PoseDefiners(hg, 1) == 2);
    auto walk = [&]() {
        SS.ForgetPoseWalkCache();
        SS.poseWalk.dirty = true;
        SS.UpdatePoseWalk();
    };
    walk();
    std::string why;
    CHECK_TRUE(SS.PoseMovesArriveAsDefined(hg, &why));
    for(const auto &off : SS.poseWalk.offDefined) CHECK_TRUE(off.empty());

    // The lower link taught 9 long at B, but held at its own 8 through the
    // moves: chosen to define B, by its box, from the move to B, it arrives
    // off there; but nowhere else, which it doesn't define.
    Get(arm.lowerLength)->poseValue[1] = 9;
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    TextWindow::ScreenPoseDefines(0, arm.lowerLength.v);
    CHECK_TRUE(Get(arm.lowerLength)->DefinesPose(1));
    CHECK_FALSE(Get(arm.lowerLength)->DefinesPose(2));
    walk();
    CHECK_TRUE(SS.poseWalk.offDefined.size() == 5);
    CHECK_TRUE(SS.poseWalk.offDefined[1].size() == 1);
    const auto &off = SS.poseWalk.offDefined[1][0];
    CHECK_TRUE(off.h == arm.lowerLength);
    CHECK_EQ_EPS(off.arrived, 8);
    CHECK_EQ_EPS(off.defined, 9);
    int k = G()->PoseSteps() - SS.posePreview.firstStep;
    CHECK_TRUE(SS.posePreview.flags[k] == SolveSpaceUI::POSE_SAMPLE_MISMATCH);
    CHECK_FALSE(SS.PoseMovesArriveAsDefined(hg, &why));
    CHECK_TRUE(why.find("at B") != std::string::npos);
    Platform::Path out = helper->GetAssetPath(__FILE__, "defined.gcode", "out");
    CHECK_FALSE(SS.ExportPoseTrajectoryAs(hg, SolveSpaceUI::TrajectoryFormat::GCODE, 0.1, out));

    // Kept: through a pose inserted before it, and undone again.
    SS.InsertPose(hg, 0);
    CHECK_TRUE(Get(arm.lowerLength)->DefinesPose(2));
    CHECK_FALSE(Get(arm.lowerLength)->DefinesPose(1));
    SS.UndoUndo();
    CHECK_TRUE(G()->PoseCount() == 5);
    CHECK_TRUE(Get(arm.lowerLength)->DefinesPose(1));
    // In the file.
    Platform::Path path = helper->GetAssetPath(__FILE__, "defined.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    CHECK_FALSE(SS.fileLoadError);
    hg = SS.GW.activeGroup;
    CHECK_TRUE(Get(arm.lowerLength)->DefinesPose(1));
    CHECK_TRUE(Get(arm.shoulderAngle)->DefinesPose(1));
    // By a motion set: another as a copy, which it's chosen not to define.
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    SS.SetPoseDefines(arm.lowerLength, 1, false);
    CHECK_FALSE(Get(arm.lowerLength)->DefinesPose(1));
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    CHECK_TRUE(Get(arm.lowerLength)->DefinesPose(1));
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    CHECK_FALSE(Get(arm.lowerLength)->DefinesPose(1));
    // And as by default again, the default: not chosen at all.
    SS.SetPoseDefines(arm.lowerLength, 1, true);
    SS.SetPoseDefines(arm.lowerLength, 1, false);
    CHECK_TRUE(Get(arm.lowerLength)->poseDefinesOn == 0);
    CHECK_TRUE(Get(arm.lowerLength)->poseDefinesOff == 0);
}

// What defines each pose, with the mechanism and what's held, is solved by
// itself, from where the pose was taught: enough, with nothing left free; or
// not, with the joints not defining it; or what can't all be, with the tip's
// position taught elsewhere than the joints put it.
TEST_CASE(pose_definitions_solved) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    auto walk = [&]() {
        SS.ForgetPoseWalkCache();
        SS.poseWalk.dirty = true;
        SS.UpdatePoseWalk();
    };
    walk();
    CHECK_TRUE((int)SS.poseWalk.definedFree.size() == 5);
    for(int i = 0; i < 5; i++) {
        CHECK_TRUE(SS.poseWalk.definedAgree[i]);
        CHECK_TRUE(SS.poseWalk.definedFree[i] == 0);
    }
    // B defined by neither joint: both of its degrees of freedom left.
    SS.SetPoseDefines(arm.shoulderAngle, 1, false);
    SS.SetPoseDefines(arm.elbowAngle, 1, false);
    walk();
    CHECK_TRUE(SS.poseWalk.definedAgree[1]);
    CHECK_TRUE(SS.poseWalk.definedFree[1] == 2);
    CHECK_TRUE(SS.poseWalk.definedFree[2] == 0);
    // Defined again by the joints, and by the tip's x, taught 3 further on
    // than the joints put it: can't all be.
    SS.SetPoseDefines(arm.shoulderAngle, 1, true);
    SS.SetPoseDefines(arm.elbowAngle, 1, true);
    Get(arm.tipX)->poseValue[1] += 3;
    SS.SetPoseDefines(arm.tipX, 1, true);
    walk();
    CHECK_FALSE(SS.poseWalk.definedAgree[1]);
    CHECK_TRUE(SS.poseWalk.definedAgree[2]);
    // And put right, defined by the joints and the tip together, which agree.
    Get(arm.tipX)->poseValue[1] -= 3;
    SS.MarkGroupDirty(hg);
    walk();
    CHECK_TRUE(SS.poseWalk.definedAgree[1]);
    CHECK_TRUE(SS.poseWalk.definedFree[1] == 0);
}

// A reference dimension held through a move is held at its value in the pose
// that the move starts from: it has no value of its own, only what it last
// measured, which would be wherever the group was when the moves were walked.
TEST_CASE(reference_held_at_its_pose_value) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    // From A to B, the shoulder turning, the elbow free, and the tip held
    // where it is across: at its x at A.
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    SetState(arm.elbowAngle, FREE);
    SetState(arm.tipX, HELD);
    CHECK_TRUE(Get(arm.tipX)->reference);
    double atA = Get(arm.tipX)->poseValue[0];
    CHECK_TRUE(fabs(atA - Get(arm.tipX)->poseValue[1]) > 1);
    int steps = G()->PoseSteps();
    auto heldFrom = [&](double s) -> double {
        SS.MovePoseTo(hg, s);
        SS.ForgetPoseWalkCache();
        SS.poseWalk.dirty = true;
        SS.UpdatePoseWalk();
        // How far the tip's x is from that, at most, all along the move; but
        // at B, where the preview has it leaving by the next move.
        const auto &p = SS.posePreview;
        double worst = 0;
        for(int k = 0; k < steps; k++) {
            int j = k - p.firstStep;
            if(j < 0 || j >= (int)p.paths[0].size()) return INFINITY;
            worst = max(worst, fabs(p.paths[0][j].x - atA));
        }
        return worst;
    };
    // Walked from the first pose, and from the last, where the tip measures
    // something else.
    CHECK_TRUE(heldFrom(0) < 1e-6);
    CHECK_TRUE(heldFrom(4) < 1e-6);
    // And where the group is in that move, the same, as it says.
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(PointAt(arm.tip).x, atA);
    CHECK_EQ_EPS(Get(arm.tipX)->valA, atA);
}

// Dragging, a walk put off part way goes on with what it found, whatever has
// changed since; and once the drag is done, is walked again, as it all is.
TEST_CASE(walked_in_slices_while_dragging) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    WalkFound all = FoundByWalk();
    SS.poseWalk.sliceSteps = 7;
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.GW.pending.point = arm.tip;
    // A pose changed, then changed back as the walk goes on.
    Constraint *elbow = SK.GetConstraint(arm.elbowAngle);
    elbow->poseValue[0] += 5;
    SS.poseWalk.posesChanged = true;
    SS.poseWalk.dirty = true;
    SS.poseWalk.nextWalk = 0;
    SS.UpdatePoseWalk(/*budget=*/1000000);
    CHECK_TRUE(SS.poseWalk.inProgress);
    // Shown as far as it's found, dragging, though it's not done.
    CHECK_TRUE(WalksDiffer(FoundByWalk(), all) > 1e3 * LENGTH_EPS);
    SK.GetConstraint(arm.elbowAngle)->poseValue[0] -= 5;
    int slices = 1;
    while(SS.poseWalk.inProgress && slices < 100) {
        SS.UpdatePoseWalk(/*budget=*/1000000);
        slices++;
    }
    CHECK_TRUE(slices > 3 && !SS.poseWalk.inProgress);
    // Done, but found partly from how it was before: to be found again.
    CHECK_TRUE(SS.poseWalk.dirty);
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    SS.GW.pending.point = {};
    SS.UpdatePoseWalk();
    SS.poseWalk.sliceSteps = 0;
    CHECK_TRUE(!SS.poseWalk.dirty);
    CHECK_TRUE(WalksDiffer(FoundByWalk(), all) < 1e3 * LENGTH_EPS);
}

TEST_CASE(walked_quickly_as_in_full_blended) {
    CHECK_LOAD("blend_demo.slvs");
    StubUndoMenus();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.PoseTimingReady(hg));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(SS.poseTiming.points[0]);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    CheckWalkedQuicklyAsInFull(helper);
}

TEST_CASE(pose_edit_timing) {
    const char *file = getenv("POSE_TIMING_FILE");
    if(!file) return;
    int pose = getenv("POSE_TIMING_POSE") ? atoi(getenv("POSE_TIMING_POSE")) : 7;
    StubUndoMenus();
    CHECK_TRUE(SS.LoadFromFile(Platform::Path::From(file)));
    SS.AfterNewFile();
    auto now = []() { return std::chrono::steady_clock::now(); };
    auto ms = [](std::chrono::steady_clock::time_point since) {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - since).count();
    };
    hGroup hg = {};
    for(Group &g : SK.group) if(g.poseMode) hg = g.h;
    CHECK_TRUE(hg.v != 0);
    SS.GW.activeGroup = hg;
    Group *g = SK.GetGroup(hg);
    // And with POSE_TIMING_BLEND, the moves blended at each pose between two,
    // by as much.
    if(const char *blend = getenv("POSE_TIMING_BLEND")) {
        for(int i = 1; i + 1 < g->PoseCount(); i++) g->poseBlend[i] = atof(blend);
    }
    fprintf(stderr, "%d poses, %d steps a move\n", g->PoseCount(), g->PoseSteps());
    SS.GW.ClearSelection();
    if(SS.posePreview.group != hg) SS.TogglePosePreview(hg);

    for(bool quickly : { false, true }) {
        SS.poseWalk.quickly = quickly;
        SS.ForgetPoseWalkCache();
        auto t = now();
        SS.poseWalk.dirty = true;
        SS.UpdatePoseWalk();
        fprintf(stderr, "a whole walk%s: %.0f ms, %d solved in full\n",
                quickly ? "" : ", all in full", ms(t), SS.poseWalk.solvedFully);
    }
    {
        // And in slices, as with a window.
        SS.ForgetPoseWalkCache();
        SS.poseWalk.dirty = true;
        int slices = 0;
        double longest = 0, total = 0;
        do {
            auto t = now();
            SS.UpdatePoseWalk(/*budget=*/12);
            double took = ms(t);
            longest = max(longest, took);
            total += took;
            slices++;
        } while(SS.poseWalk.inProgress && slices < 1000);
        fprintf(stderr, "a whole walk in %d slices: %.0f ms in all, the longest %.1f ms\n",
                slices, total, longest);
    }
    auto t = now();

    SS.EditPose(hg, pose);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    // A point that the pose's drivers move, to drag.
    hEntity point = {};
    for(Entity &e : SK.entity) {
        if(e.group != hg || !e.IsPoint() || !e.h.isFromRequest()) continue;
        bool locked = false;
        for(Constraint &c : SK.constraint) {
            if(c.type == Constraint::Type::WHERE_DRAGGED && c.ptA == e.h) locked = true;
        }
        if(!locked) point = e.h;
    }
    CHECK_TRUE(point.v != 0);
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.GW.pending.point = point;
    Vector from = PointAt(point);
    for(int i = 1; i <= 4; i++) {
        SK.GetEntity(point)->PointForceTo(from.Plus(Vector::From(0.5 * i, 0.3 * i, 0)));
        SS.MarkGroupDirty(hg);
        SS.poseWalk.nextWalk = 0;
        t = now();
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        fprintf(stderr, "drag frame %d: %.0f ms, %d samples, %d solved in full\n", i, ms(t),
                SS.poseWalk.samplesSolved, SS.poseWalk.solvedFully);
    }
    {
        // The same frame, again and again, to time it steadily: the least and
        // the middle of the times it took, in all and to walk.
        std::vector<double> all, walks;
        for(int i = 0; i < 30; i++) {
            SK.GetEntity(point)->PointForceTo(from.Plus(Vector::From(1.6 + 0.02 * (i % 2), 1.0, 0)));
            SS.MarkGroupDirty(hg);
            SS.poseWalk.nextWalk = 0;
            auto t = now();
            SS.GenerateAll(SolveSpaceUI::Generate::ALL);
            all.push_back(ms(t));
            walks.push_back((double)SS.poseWalk.took);
        }
        std::sort(all.begin(), all.end());
        std::sort(walks.begin(), walks.end());
        fprintf(stderr, "the same frame again and again: least %.2f ms, middle %.2f ms; the walk: least %.0f, middle %.0f ms\n",
                all[0], all[all.size() / 2], walks[0], walks[walks.size() / 2]);
    }
    // And as with a window: walked in slices, a mouse move every 10 ms, and
    // what was put off gone on with after each frame; how often the paths
    // shown change.
    SS.poseWalk.sliceMs = 12;
    std::vector<std::vector<Vector>> shown = SS.poseWalk.pointsAt;
    int updates = 0, frames = 40;
    double longest = 0, total = 0;
    for(int i = 1; i <= frames; i++) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        SK.GetEntity(point)->PointForceTo(from.Plus(Vector::From(2 + 0.05 * i, 1.2 + 0.03 * i, 0)));
        SS.MarkGroupDirty(hg);
        t = now();
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        if(SS.poseWalk.dirty) SS.UpdatePoseWalk(SS.PoseWalkSlice());
        double took = ms(t);
        longest = max(longest, took);
        total += took;
        auto differs = [](const std::vector<std::vector<Vector>> &x,
                          const std::vector<std::vector<Vector>> &y) {
            if(x.size() != y.size()) return true;
            for(size_t a = 0; a < x.size(); a++) {
                if(x[a].size() != y[a].size()) return true;
                for(size_t b = 0; b < x[a].size(); b++) {
                    if(!x[a][b].Equals(y[a][b], 0)) return true;
                }
            }
            return false;
        };
        if(differs(SS.poseWalk.pointsAt, shown)) {
            updates++;
            shown = SS.poseWalk.pointsAt;
        }
    }
    SS.poseWalk.sliceMs = 0;
    {
        // And drawing what's previewed, once.
        CachedLines cached;
        auto t = now();
        SS.GW.DrawPosePreview(&cached, /*cached=*/true);
        fprintf(stderr, "the preview: %d lines, %d points' paths, drawn in %.1f ms\n",
                cached.lines, (int)SS.posePreview.paths.size(), ms(t));
    }
    fprintf(stderr, "dragging in slices: %d frames, the paths changed %d times, "
            "frames %.1f ms on average, the longest %.1f ms\n",
            frames, updates, total / frames, longest);
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    SS.GW.pending.point = {};
}

//-----------------------------------------------------------------------------
// Pressure tests, of whether what's proposed for the bigger tools can be made
// as proposed: run only with PRESSURE_TESTS set, and saying what they find.
//-----------------------------------------------------------------------------

// Nelder and Mead's simplex, the least of f from x0, each coordinate first
// stepped by step; at most so many evaluations.
template<class F>
static std::vector<double> NelderMead(F f, std::vector<double> x0, std::vector<double> step,
                                      int most, int *evals, double *least) {
    size_t n = x0.size();
    std::vector<std::vector<double>> x(n + 1, x0);
    std::vector<double> fx(n + 1);
    for(size_t i = 0; i < n; i++) x[i + 1][i] += step[i];
    *evals = 0;
    for(size_t i = 0; i <= n; i++) {
        fx[i] = f(x[i]);
        (*evals)++;
    }
    auto order = [&]() {
        std::vector<size_t> idx(n + 1);
        for(size_t i = 0; i <= n; i++) idx[i] = i;
        std::sort(idx.begin(), idx.end(), [&](size_t a, size_t b) { return fx[a] < fx[b]; });
        std::vector<std::vector<double>> xs;
        std::vector<double> fs;
        for(size_t i : idx) {
            xs.push_back(x[i]);
            fs.push_back(fx[i]);
        }
        x = xs;
        fx = fs;
    };
    while(*evals < most) {
        order();
        if(fabs(fx[n] - fx[0]) < 1e-14 * (1 + fabs(fx[0]))) break;
        std::vector<double> c(n, 0);
        for(size_t i = 0; i < n; i++) {
            for(size_t d = 0; d < n; d++) c[d] += x[i][d] / n;
        }
        auto along = [&](double t) {
            std::vector<double> p(n);
            for(size_t d = 0; d < n; d++) p[d] = c[d] + t * (x[n][d] - c[d]);
            return p;
        };
        std::vector<double> r = along(-1);
        double fr = f(r);
        (*evals)++;
        if(fr < fx[0]) {
            std::vector<double> e = along(-2);
            double fe = f(e);
            (*evals)++;
            if(fe < fr) { x[n] = e; fx[n] = fe; } else { x[n] = r; fx[n] = fr; }
        } else if(fr < fx[n - 1]) {
            x[n] = r;
            fx[n] = fr;
        } else {
            std::vector<double> k = along(fr < fx[n] ? -0.5 : 0.5);
            double fk = f(k);
            (*evals)++;
            if(fk < min(fr, fx[n])) {
                x[n] = k;
                fx[n] = fk;
            } else {
                for(size_t i = 1; i <= n; i++) {
                    for(size_t d = 0; d < n; d++) x[i][d] = x[0][d] + 0.5 * (x[i][d] - x[0][d]);
                    fx[i] = f(x[i]);
                    (*evals)++;
                }
            }
        }
    }
    order();
    *least = fx[0];
    return x[0];
}

// The least distance from p to a polyline.
static double ToPolyline(Vector p, const std::vector<Vector> &line) {
    double best = VERY_POSITIVE;
    for(size_t i = 0; i + 1 < line.size(); i++) {
        Vector a = line[i], b = line[i + 1], ab = b.Minus(a);
        double t = ab.MagSquared() > 0 ? max(0.0, min(1.0, p.Minus(a).Dot(ab) / ab.MagSquared()))
                                       : 0;
        best = min(best, p.Minus(a.Plus(ab.ScaledBy(t))).Magnitude());
    }
    return best;
}

// B2 and B6: an arm's two lengths, design variables, found by the simplex from
// the path its tip should take: walked as the design would be at each try;
// first matching the path step by step, then only its shape, as from a
// traced curve, with no steps of its own.
TEST_CASE(pressure_optimizer) {
    if(!getenv("PRESSURE_TESTS")) return;
    CHECK_LOAD("workplane.slvs");
    // All of its moves by the joints: by the tip, a move would go where its
    // poses taught it, wherever the joints' moves arrive, and so arrive
    // differently, for any other lengths.
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    {
        double shoulder[5] = { 30, 60, 90, 120, 150 }, elbow[5] = { 45, 60, 40, 30, 20 };
        for(int i = 0; i < 5; i++) {
            SetValue(arm.shoulderAngle, shoulder[i]);
            SetValue(arm.elbowAngle, elbow[i]);
            SS.TeachPose(hg, i);
        }
        SS.SetPoseMode(hg, true);
        SS.MovePoseTo(hg, 0);
        Retime();
    }
    Get(arm.upperLength)->designVar = 1;
    Get(arm.lowerLength)->designVar = 1;
    auto now = []() { return std::chrono::steady_clock::now(); };
    auto ms = [](std::chrono::steady_clock::time_point since) {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - since).count();
    };
    auto walkWith = [&](double upper, double lower, SolveSpaceUI::PoseWalkResult *r) {
        return SS.WalkPoseWith(hg, { { arm.upperLength, -1, upper },
                                     { arm.lowerLength, -1, lower } }, r);
    };
    SolveSpaceUI::PoseWalkResult target;
    CHECK_TRUE(walkWith(11, 7, &target) && target.solved);
    const std::vector<Vector> goal = *target.PathOf(arm.tip);
    // The traced curve: the same, but evenly along it, three times as finely.
    std::vector<Vector> traced;
    for(size_t k = 0; k + 1 < goal.size(); k++) {
        for(int j = 0; j < 3; j++) {
            traced.push_back(goal[k].Plus(goal[k + 1].Minus(goal[k]).ScaledBy(j / 3.0)));
        }
    }
    traced.push_back(goal.back());

    int walks = 0, failed = 0;
    double walkMs = 0;
    auto path = [&](const std::vector<double> &x, std::vector<Vector> *p) {
        SolveSpaceUI::PoseWalkResult r;
        auto t = now();
        bool ok = walkWith(x[0], x[1], &r) && r.solved;
        walkMs += ms(t);
        walks++;
        if(!ok || r.mismatch != std::vector<int>(r.mismatch.size(), 0)) {
            failed++;
            return false;
        }
        *p = *r.PathOf(arm.tip);
        return true;
    };
    auto byStep = [&](const std::vector<double> &x) {
        std::vector<Vector> p;
        if(!path(x, &p)) return 1e6;
        double sum = 0;
        for(size_t k = 0; k < p.size(); k++) sum += p[k].Minus(goal[k]).MagSquared();
        return sum / p.size();
    };
    auto byShape = [&](const std::vector<double> &x) {
        std::vector<Vector> p;
        if(!path(x, &p)) return 1e6;
        double a = 0, b = 0;
        for(const Vector &v : p) a += pow(ToPolyline(v, traced), 2);
        for(const Vector &v : traced) b += pow(ToPolyline(v, p), 2);
        return a / p.size() + b / traced.size();
    };
    for(int which = 0; which < 2; which++) {
        walks = failed = 0;
        walkMs = 0;
        int evals;
        double least;
        auto t = now();
        std::vector<double> x = (which == 0)
            ? NelderMead(byStep, { 10, 8 }, { 1, 1 }, 300, &evals, &least)
            : NelderMead(byShape, { 10, 8 }, { 1, 1 }, 300, &evals, &least);
        fprintf(stderr, "%s: upper %.6f lower %.6f (want 11, 7), rms error %.3g mm, "
                "%d walks (%d failed), %.2f ms a walk, %.0f ms in all\n",
                which == 0 ? "path, step by step" : "shape, as traced", x[0], x[1],
                sqrt(least), walks, failed, walkMs / walks, ms(t));
        CHECK_TRUE(fabs(x[0] - 11) < 1e-3 && fabs(x[1] - 7) < 1e-3);
    }
    // And far off, where some tries can't be solved.
    {
        walks = failed = 0;
        int evals;
        double least;
        std::vector<double> x = NelderMead(byStep, { 6, 4 }, { 3, 3 }, 400, &evals, &least);
        fprintf(stderr, "from far off: upper %.6f lower %.6f, rms %.3g mm, %d walks (%d failed)\n",
                x[0], x[1], sqrt(least), walks, failed);
    }
}

// What a walk with a design variable otherwise costs, in a sketch of some
// size: the file of POSE_TIMING_FILE, the dimensions of its group that could
// be design variables.
TEST_CASE(pressure_optimizer_cost) {
    if(!getenv("PRESSURE_TESTS")) return;
    const char *file = getenv("POSE_TIMING_FILE");
    if(!file) return;
    StubUndoMenus();
    CHECK_TRUE(SS.LoadFromFile(Platform::Path::From(file)));
    SS.AfterNewFile();
    hGroup hg = {};
    for(Group &g : SK.group) if(g.poseMode) hg = g.h;
    CHECK_TRUE(hg.v != 0);
    SS.GW.activeGroup = hg;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    std::vector<hConstraint> vars;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && c.CanBeDesignVariable() && c.ValueIsDistance()) vars.push_back(c.h);
    }
    fprintf(stderr, "%d dimensions could be design variables\n", (int)vars.size());
    auto now = []() { return std::chrono::steady_clock::now(); };
    auto ms = [](std::chrono::steady_clock::time_point since) {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - since).count();
    };
    int walks = 0, solved = 0;
    double total = 0, longest = 0;
    for(size_t i = 0; i < vars.size() && i < 8; i++) {
        double v = Get(vars[i])->valA;
        for(double f : { 0.99, 1.01 }) {
            SolveSpaceUI::PoseWalkResult r;
            auto t = now();
            bool ok = SS.WalkPoseWith(hg, { { vars[i], -1, v * f } }, &r);
            double took = ms(t);
            total += took;
            longest = max(longest, took);
            walks++;
            if(ok && r.solved) solved++;
        }
    }
    if(walks > 0) {
        fprintf(stderr, "%d walks with a design variable 1%% either way: %d solved, %.1f ms "
                "each on average, the longest %.1f ms\n", walks, solved, total / walks, longest);
    }
}

// What finding the gap between the sweeps of a sketch of some size costs, the
// file of POSE_TIMING_FILE, against each other group with lines or curves;
// and the gap at the mouse, at places across the view.
TEST_CASE(pressure_sweeps_clearance_cost) {
    if(!getenv("PRESSURE_TESTS")) return;
    const char *file = getenv("POSE_TIMING_FILE");
    if(!file) return;
    StubUndoMenus();
    CHECK_TRUE(SS.LoadFromFile(Platform::Path::From(file)));
    SS.AfterNewFile();
    hGroup hg = {};
    for(Group &g : SK.group) if(g.poseMode) hg = g.h;
    CHECK_TRUE(hg.v != 0);
    SS.GW.activeGroup = hg;
    SK.GetGroup(hg)->Activate();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    auto now = []() { return std::chrono::steady_clock::now(); };
    auto ms = [](std::chrono::steady_clock::time_point since) {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - since).count();
    };
    for(hGroup other : SK.groupOrder) {
        if(other == hg || other == Group::HGROUP_REFERENCES) continue;
        auto t = now();
        if(!SS.FindSweepGap(other)) continue;
        double found = ms(t);
        const auto &gap = SS.sweepGap;
        // Across the box of both.
        Vector lo = Vector::From(VERY_POSITIVE, VERY_POSITIVE, VERY_POSITIVE), hi = lo.ScaledBy(-1);
        for(const auto *list : { &gap.mine, &gap.theirs }) {
            for(const auto &p : *list) {
                lo = Vector::From(min(lo.x, p.a.x), min(lo.y, p.a.y), min(lo.z, p.a.z));
                hi = Vector::From(max(hi.x, p.a.x), max(hi.y, p.a.y), max(hi.z, p.a.z));
            }
        }
        int tries = 0, through = 0;
        double longest = 0;
        t = now();
        for(int i = 0; i < 10; i++) {
            for(int j = 0; j < 10; j++) {
                Vector p = Vector::From(lo.x + (hi.x - lo.x) * (i + 0.5) / 10,
                                        lo.y + (hi.y - lo.y) * (j + 0.5) / 10,
                                        lo.z + (hi.z - lo.z) / 2);
                auto t1 = now();
                Vector from, to;
                double length;
                if(SS.SweepGapThrough(p, &from, &to, &length)) through++;
                longest = max(longest, ms(t1));
                tries++;
            }
        }
        fprintf(stderr, "against %s: %d and %d short lines, %s; least gap %.3f mm, found in %.0f ms; "
                "the gap at the mouse %.2f ms on average, the longest %.2f ms, %d of %d places\n",
                SK.GetGroup(other)->DescriptionString().c_str(), (int)gap.mine.size(),
                (int)gap.theirs.size(), gap.theirMoved ? "both walked" : "the other as it is",
                gap.least, found, ms(t) / tries, longest, through, tries);
    }
}

// A3: the time-optimal timing of a move, along the path that the walk found,
// by the phase plane: at each step, how fast S may go and speed up so that no
// dimension with limits goes past them, x = S' squared and u = S'' linear in
// each; the greatest x that can still stop in time found back from the end,
// then from the start as fast as that allows. For each of the arm's moves,
// its joints limited, against the trapezoid that's timed now.
struct PhaseLimit {
    double a, b, c; // a u + b x <= c
};
// The most of x, with some u, under these and 0 <= x.
static bool MostX(const std::vector<PhaseLimit> &lim, double *xBest, double *uBest) {
    std::vector<PhaseLimit> all = lim;
    all.push_back({ 0, -1, 0 });
    bool found = false;
    double best = -1, bu = 0;
    auto feasible = [&](double u, double x) {
        for(const PhaseLimit &l : all) {
            if(l.a * u + l.b * x > l.c + 1e-12 * (1 + fabs(l.c))) return false;
        }
        return true;
    };
    for(size_t i = 0; i < all.size(); i++) {
        for(size_t j = i + 1; j < all.size(); j++) {
            double det = all[i].a * all[j].b - all[j].a * all[i].b;
            if(fabs(det) < 1e-15) continue;
            double u = (all[i].c * all[j].b - all[j].c * all[i].b) / det,
                   x = (all[i].a * all[j].c - all[j].a * all[i].c) / det;
            if(!feasible(u, x)) continue;
            if(x > best) {
                best = x;
                bu = u;
                found = true;
            }
        }
    }
    *xBest = best;
    *uBest = bu;
    return found;
}

TEST_CASE(pressure_time_optimal) {
    if(!getenv("PRESSURE_TESTS")) return;
    CHECK_LOAD("workplane.slvs");
    Arm arm = WalkedArm();
    hGroup hg = SS.GW.activeGroup;
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) {
        Get(hc)->maxSpeed = 30;
        Get(hc)->maxAccel = 60;
    }
    for(int steps : { 20, 80 }) {
        G()->poseSteps = steps;
        Retime();
        CHECK_TRUE(SS.PoseTimingReady(hg));
        const auto &tm = SS.poseTiming;
        for(int m = 0; m < (int)tm.moves.size(); m++) {
            // Of each dimension with limits, how fast its value changes with
            // S along the move, and how fast that does.
            std::vector<double> V, A;
            std::vector<std::vector<double>> d1, d2;
            for(size_t i = 0; i < tm.dims.size(); i++) {
                Constraint *c = Get(tm.dims[i]);
                if(c->maxSpeed <= 0 && c->maxAccel <= 0) continue;
                const std::vector<double> &y = tm.values[i];
                std::vector<double> a(steps + 1), b(steps + 1);
                double h = 1.0 / steps;
                for(int j = 0; j <= steps; j++) {
                    int k = m * steps + j, lo = max(m * steps, k - 1),
                        hi = min((m + 1) * steps, k + 1);
                    a[j] = (y[hi] - y[lo]) / ((hi - lo) * h);
                    b[j] = (lo < k && k < hi) ? (y[hi] - 2 * y[k] + y[lo]) / (h * h)
                         : (j == 0) ? (y[k + 2] - 2 * y[k + 1] + y[k]) / (h * h)
                                    : (y[k] - 2 * y[k - 1] + y[k - 2]) / (h * h);
                }
                d1.push_back(a);
                d2.push_back(b);
                V.push_back(c->maxSpeed > 0 ? c->maxSpeed : INFINITY);
                A.push_back(c->maxAccel > 0 ? c->maxAccel : INFINITY);
            }
            int N = steps;
            double ds = 1.0 / N;
            // With u the same from step j to the next: the limits at j, and
            // at the next, where x is x + 2 ds u.
            auto limitsAt = [&](int j) {
                std::vector<PhaseLimit> l;
                for(int at : { j, j + 1 }) {
                    if(at > N) continue;
                    double grow = (at == j) ? 0 : 2 * ds;
                    for(size_t i = 0; i < V.size(); i++) {
                        double a = d1[i][at], b = d2[i][at];
                        if(at == j && std::isfinite(V[i]) && fabs(a) > 1e-12) {
                            l.push_back({ 0, a * a, V[i] * V[i] });
                        }
                        if(std::isfinite(A[i])) {
                            l.push_back({ a + grow * b, b, A[i] });
                            l.push_back({ -a - grow * b, -b, A[i] });
                        }
                    }
                }
                return l;
            };
            // Back from the end, at rest: the most x at each step that can
            // still get to the next within what's possible there.
            std::vector<double> most(N + 1, 0);
            bool ok = true;
            for(int j = N - 1; j >= 0; j--) {
                std::vector<PhaseLimit> l = limitsAt(j);
                l.push_back({ 2 * ds, 1, most[j + 1] });
                l.push_back({ -2 * ds, -1, 0 });
                double x, u;
                if(!MostX(l, &x, &u)) {
                    ok = false;
                    break;
                }
                most[j] = x;
            }
            // Then from the start, at rest, as fast as can be.
            std::vector<double> xs(N + 1, 0);
            double T = 0;
            for(int j = 0; j < N && ok; j++) {
                std::vector<PhaseLimit> l = limitsAt(j);
                // With x as it is, the most u: of a u <= c - b x.
                double umax = INFINITY;
                for(const PhaseLimit &p : l) {
                    if(p.a > 0) umax = min(umax, (p.c - p.b * xs[j]) / p.a);
                }
                double next = xs[j] + 2 * ds * umax;
                xs[j + 1] = max(0.0, min(most[j + 1], next));
                T += 2 * ds / (sqrt(xs[j]) + sqrt(xs[j + 1]));
            }
            // And whether it keeps to them, at each step.
            double worst = 0;
            for(int j = 0; j <= N && ok; j++) {
                double u = (j < N) ? (xs[j + 1] - xs[j]) / (2 * ds)
                                   : (xs[j] - xs[j - 1]) / (2 * ds);
                for(size_t i = 0; i < V.size(); i++) {
                    if(std::isfinite(V[i])) {
                        worst = max(worst, fabs(d1[i][j]) * sqrt(xs[j]) / V[i]);
                    }
                    if(std::isfinite(A[i])) {
                        worst = max(worst, fabs(d1[i][j] * u + d2[i][j] * xs[j]) / A[i]);
                    }
                }
            }
            fprintf(stderr, "%d steps, move %d (%s): timed now %.4f s, time-optimal %.4f s "
                    "(%.0f%%), at most %.3f of a limit%s\n", steps, m,
                    G()->PoseMoveName(m).c_str(), tm.moves[m].time, T,
                    100 * T / tm.moves[m].time, worst, ok ? "" : ", NOT SOLVED");
        }
    }
}

// Where the time of a frame of playing the moves goes, on a file given as
// POSE_PLAY_FILE: solving, regenerating, the box, and drawing, then again
// after frames, as the curves entities are drawn with are kept or not.
TEST_CASE(pose_play_timing) {
    const char *file = getenv("POSE_PLAY_FILE");
    if(!file) return;
    StubUndoMenus();
    auto now = []() { return std::chrono::steady_clock::now(); };
    auto ms = [](std::chrono::steady_clock::time_point since) {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - since).count();
    };
    {
        auto t = now();
        CHECK_TRUE(SS.LoadFromFile(Platform::Path::From(file)));
        fprintf(stderr, "load: %.1f ms\n", ms(t));
        t = now();
        SS.AfterNewFile();
        fprintf(stderr, "after loading: %.1f ms\n", ms(t));
    }
    hGroup hg = {}, linked = {};
    for(Group &g : SK.group) {
        if(g.poseMode) hg = g.h;
        if(g.type == Group::Type::LINKED) linked = g.h;
    }
    SS.GW.activeGroup = hg;
    fprintf(stderr, "%d entities, %d params, %d constraints\n", SK.entity.n, SK.param.n, SK.constraint.n);
    double total = SS.PoseTimelineLength(hg);
    for(int i = 0; i < 6; i++) {
        auto t = now();
        CHECK_TRUE(SS.MovePoseToTime(hg, total * (0.3 + 0.01 * i)));
        fprintf(stderr, "frame %d: %.1f ms\n", i, ms(t));
    }
    {
        auto t = now();
        SS.MarkGroupDirty(hg);
        SS.GenerateAll(SolveSpaceUI::Generate::DIRTY, false, /*genForBBox=*/true);
        fprintf(stderr, "GenerateAll DIRTY, the bbox pass alone: %.1f ms\n", ms(t));
        t = now();
        BBox box = SK.CalculateEntityBBox(true);
        (void)box;
        fprintf(stderr, "entity bbox: %.1f ms\n", ms(t));
        t = now();
        SS.MarkGroupDirty(hg);
        SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
        fprintf(stderr, "GenerateAll DIRTY, both passes: %.1f ms\n", ms(t));
        t = now();
        SS.GenerateAll(SolveSpaceUI::Generate::REGEN);
        fprintf(stderr, "GenerateAll REGEN (no solving): %.1f ms\n", ms(t));
    }
    {
        EntityList el = {};
        ParamList pl = {};
        auto t = now();
        SK.GetGroup(linked)->Generate(&el, &pl);
        fprintf(stderr, "the drawing's group generating %d entities: %.1f ms\n", el.n, ms(t));
        el.Clear();
        pl.Clear();
        t = now();
        SS.UpdateOverlapRules();
        fprintf(stderr, "overlap rules: %.1f ms\n", ms(t));
        t = now();
        SS.UpdatePoseWalkAfterDrawing();
        fprintf(stderr, "pose walk after: %.1f ms\n", ms(t));
    }
    {
        Camera camera = {};
        camera.pixelRatio = 1;
        camera.gridFit = true;
        camera.width = 1200;
        camera.height = 800;
        camera.projUp = SS.GW.projUp;
        camera.projRight = SS.GW.projRight;
        camera.scale = SS.GW.scale;
        camera.offset = SS.GW.offset;
        CairoPixmapRenderer canvas;
        canvas.SetLighting(SS.GW.GetLighting());
        canvas.SetCamera(camera);
        canvas.Init();
        for(int k = 0; k < 4; k++) {
            if(k >= 2) CHECK_TRUE(SS.MovePoseToTime(hg, total * (0.5 + 0.01 * k)));
            canvas.StartFrame();
            auto t = now();
            SS.GW.DrawPersistent(&canvas);
            double p = ms(t);
            t = now();
            SS.GW.DrawEntities(&canvas, false);
            double np = ms(t);
            canvas.FinishFrame();
            fprintf(stderr, "draw persistent %.1f ms, non-persistent %.1f ms (cairo, zoomed as saved)\n", p, np);
        }
        canvas.Clear();
    }
    {
        // Hovering, the mouse over the middle of the view; and undo.
        for(int k = 0; k < 3; k++) {
            auto t = now();
            SS.GW.HitTestMakeSelection(Point2d::From(10.0 * k, 5.0 * k));
            fprintf(stderr, "hover hit test: %.1f ms\n", ms(t));
        }
        auto t = now();
        SS.UndoRemember();
        fprintf(stderr, "remember for undo: %.1f ms\n", ms(t));
        t = now();
        SS.UndoUndo();
        fprintf(stderr, "undo: %.1f ms\n", ms(t));
    }
    {
        // Walking the moves: from nothing, then again with nothing changed,
        // and after a pose's value is, each the least of several; with the
        // paths of the group's points previewed. Then again with the moves
        // blended at each pose between two.
        SS.GW.activeGroup = hg;
        if(SS.posePreview.group != hg) {
            SS.GW.ClearSelection();
            SS.TogglePosePreview(hg);
        }
        Constraint *driver = NULL;
        for(Constraint &c : SK.constraint) {
            if(c.group == hg && c.HasAllPoses() && !c.reference && driver == NULL) driver = &c;
        }
        for(bool blended : { false, true }) {
            Group *g = SK.GetGroup(hg);
            if(blended) {
                for(int i = 1; i + 1 < g->PoseCount(); i++) g->poseBlend[i] = 1;
            }
            double cold = 1e9, again = 1e9, edited = 1e9;
            int solved = 0, samples = 0;
            for(int k = 0; k < 5; k++) {
                SS.ForgetPoseWalkCache();
                SS.poseWalk.dirty = true;
                auto t = now();
                SS.UpdatePoseWalk();
                cold = min(cold, ms(t));
                solved = SS.poseWalk.solvedFully;
                samples = SS.poseWalk.samplesSolved;
                SS.poseWalk.dirty = true;
                t = now();
                SS.UpdatePoseWalk();
                again = min(again, ms(t));
                if(driver) {
                    double was = driver->poseValue[1];
                    driver->poseValue[1] = was + 0.01 * (k + 1);
                    SS.poseWalk.dirty = true;
                    t = now();
                    SS.UpdatePoseWalk();
                    edited = min(edited, ms(t));
                    driver->poseValue[1] = was;
                    SS.poseWalk.dirty = true;
                    SS.UpdatePoseWalk();
                }
            }
            int blends = 0;
            for(const auto &bw : SS.poseTiming.blendWindows) blends += bw.solved;
            fprintf(stderr, "%d poses, %d steps a move, %d blends solved for\n",
                    g->PoseCount(), g->PoseSteps(), blends);
            fprintf(stderr, "a whole walk from nothing: %.1f ms (%d samples, %d solved in full)\n",
                    cold, samples, solved);
            fprintf(stderr, "walked again, nothing changed: %.1f ms\n", again);
            fprintf(stderr, "walked again, a pose's value changed: %.1f ms\n", edited);
        }
    }
    {
        // Saving, and autosaving, beside the tests.
        Platform::Path saved = helper->GetAssetPath(__FILE__, "timing.slvs", "out");
        auto t = now();
        CHECK_TRUE(SS.SaveToFile(saved));
        fprintf(stderr, "save: %.1f ms\n", ms(t));
        SS.Refresh();
        t = now();
        CHECK_TRUE(SS.SaveToFile(saved.WithExtension(SolveSpaceUI::BACKUP_EXT), /*autosave=*/true));
        fprintf(stderr, "autosave: %.1f ms\n", ms(t));
        RemoveFile(saved);
        RemoveFile(saved.WithExtension(SolveSpaceUI::BACKUP_EXT));
    }
}


//-----------------------------------------------------------------------------
// PROTOTYPE pressure tests for A1 (follow a sketch curve) and A2 (smooth paths
// through poses). Only with PRESSURE_TESTS set; they print what they measure.
//-----------------------------------------------------------------------------
static bool Pressure() { return getenv("PRESSURE_TESTS") != NULL; }

static void LockPoint(hEntity he) {
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, he,
                          Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
}

// A spline through these, its handles a third of the way to the next, held.
static hEntity AddHeldSpline(const std::vector<Vector> &through) {
    hRequest hr = SS.GW.AddRequest(Request::Type::CUBIC, /*rememberForUndo=*/false);
    SK.GetRequest(hr)->extraPoints = (int)through.size() - 2;
    Retime();
    std::vector<Vector> pts;
    pts.push_back(through.front());
    pts.push_back(through[0].Plus(through[1].Minus(through[0]).ScaledBy(1.0 / 3)));
    for(size_t i = 1; i + 1 < through.size(); i++) pts.push_back(through[i]);
    size_t n = through.size();
    pts.push_back(through[n - 1].Minus(through[n - 1].Minus(through[n - 2]).ScaledBy(1.0 / 3)));
    pts.push_back(through.back());
    for(size_t i = 0; i < pts.size(); i++) SK.GetEntity(hr.entity(1 + (int)i))->PointForceTo(pts[i]);
    for(size_t i = 0; i < pts.size(); i++) LockPoint(hr.entity(1 + (int)i));
    Retime();
    return hr.entity(0);
}

// The walk, from scratch: the time of one, in ms, as the average of many.
static double TimeWalk(int *full, int *samples) {
    const int N = 20;
    int64_t t0 = GetMilliseconds();
    for(int i = 0; i < N; i++) {
        SS.ForgetPoseWalkCache();
        SS.poseWalk.dirty = true;
        SS.UpdatePoseWalk();
    }
    double each = (double)(GetMilliseconds() - t0) / N;
    *full = SS.poseWalk.solvedFully;
    *samples = SS.poseWalk.samplesSolved;
    return each;
}

static std::vector<Vector> TipPath(hEntity tip) {
    const auto &w = SS.poseWalk;
    size_t i = std::find(w.points.begin(), w.points.end(), tip) - w.points.begin();
    return (i < w.pointsAt.size()) ? w.pointsAt[i] : std::vector<Vector>();
}

// How far along it each step goes: the most against the least.
static double SpeedRatio(const std::vector<Vector> &p, int from, int to) {
    double lo = 1e9, hi = 0;
    for(int k = from; k < to; k++) {
        double d = p[k + 1].Minus(p[k]).Magnitude();
        lo = std::min(lo, d);
        hi = std::max(hi, d);
    }
    return hi / lo;
}

TEST_CASE(pressure_a1_follow_curve) {
    if(!Pressure()) return;
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Vector tip0 = Reach(30, 45, 10, 8);
    std::vector<Vector> through = { tip0, Vector::From(12, 10.5, 0), Vector::From(15, 3, 0),
                                    Vector::From(15.5, 1, 0) };
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    hEntity cubic = AddHeldSpline(through);
    Entity *ce = SK.GetEntity(cubic);
    fprintf(stderr, "A1: spline segments, by length:");
    for(int s = 0; s < ce->CubicSegments(); s++) {
        double L = 0;
        Vector before = ce->CubicAtNum(s);
        for(int i = 1; i <= 200; i++) {
            Vector p = ce->CubicAtNum(s + i / 200.0);
            L += p.Minus(before).Magnitude();
            before = p;
        }
        fprintf(stderr, " %.2f", L);
    }
    fprintf(stderr, "\n");
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) Get(hc)->reference = true;
    hConstraint on = AddConstraint(Constraint::Type::PT_ON_CUBIC, arm.tip, {}, cubic, {}, 0);
    Get(on)->followsCurve = 1;
    Retime();
    CHECK_TRUE(Solved());
    double t0 = Get(on)->MeasuredValue();
    fprintf(stderr, "A1: t at A %.6f, tip off the curve %.2g\n", t0,
            ce->CubicAtNum(t0).Minus(PointAt(arm.tip)).Magnitude());
    SS.TeachPose(hg, 0);
    SS.TeachPose(hg, 1);
    const double t1 = 2.95;
    Get(on)->poseValue[1] = t1;
    Get(on)->poseFree &= ~(1 << 1);
    Get(on)->poseHeld &= ~(1 << 1);
    // The joints only measure, and the lengths are held.
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) {
        CHECK_TRUE(Get(hc)->PoseStateIn(1) == Constraint::POSE_FREE);
    }
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    Retime();
    CHECK_TRUE(Solved());
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    int steps = G()->PoseSteps();
    auto check = [&](const char *how) {
        int full, samples;
        double ms = TimeWalk(&full, &samples);
        const auto &w = SS.poseWalk;
        CHECK_TRUE(w.group == hg && w.segmentSolved.size() == 1);
        std::vector<Vector> p = TipPath(arm.tip);
        CHECK_TRUE((int)p.size() == steps + 1);
        double worstOff = 0;
        std::string ts;
        for(int k = 0; k <= steps; k++) {
            double t = ce->CubicNearestT(p[k]);
            worstOff = std::max(worstOff, ce->CubicAtNum(t).Minus(p[k]).Magnitude());
            if(k % 2 == 0) ts += ssprintf(" %.3f", t);
        }
        size_t i = std::find(SS.poseTiming.dims.begin(), SS.poseTiming.dims.end(), on) -
                   SS.poseTiming.dims.begin();
        double tEnd = (i < SS.poseTiming.values.size()) ? SS.poseTiming.values[i][steps] : NAN;
        fprintf(stderr, "A1 %s: solved %d, dof %d, tip off curve at most %.2g, t at B %.6f, "
                "step lengths most/least %.2f, walk %.2f ms (%d steps, %d solved in full)\n",
                how, w.segmentSolved[0], w.segmentDof[0], worstOff, tEnd,
                SpeedRatio(p, 0, steps), ms, samples, full);
        fprintf(stderr, "A1 %s: t along the walk:%s\n", how, ts.c_str());
    };
    check("t linear in S");
    Constraint::curveByLength = true;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    check("by length");
    Constraint::curveByLength = false;

    // By length, as a polynomial in S over the move, which would be the same
    // equation for every S along it: how near each degree comes.
    {
        const int M = 400;
        std::vector<double> tl(M + 1), Lt(M + 1);
        double total = 0;
        Vector before = ce->CubicAtNum(t0);
        std::vector<double> fineT, fineL;
        for(int i = 0; i <= 20000; i++) {
            double t = t0 + (t1 - t0) * i / 20000;
            Vector p = ce->CubicAtNum(t);
            total += p.Minus(before).Magnitude();
            before = p;
            fineT.push_back(t);
            fineL.push_back(total);
        }
        for(int i = 0; i <= M; i++) {
            double L = total * i / M;
            size_t j = std::lower_bound(fineL.begin(), fineL.end(), L) - fineL.begin();
            j = std::min(j, fineL.size() - 1);
            tl[i] = fineT[j];
        }
        for(int degree : { 3, 5, 7, 9 }) {
            Eigen::MatrixXd A(M + 1, degree + 1);
            Eigen::VectorXd b(M + 1);
            for(int i = 0; i <= M; i++) {
                double s = (double)i / M;
                for(int d = 0; d <= degree; d++) A(i, d) = pow(s, d);
                b[i] = tl[i];
            }
            Eigen::VectorXd c = A.colPivHouseholderQr().solve(b);
            double worstT = 0, worstP = 0;
            for(int i = 0; i <= M; i++) {
                double s = (double)i / M, t = 0;
                for(int d = 0; d <= degree; d++) t += c[d] * pow(s, d);
                worstT = std::max(worstT, fabs(t - tl[i]));
                worstP = std::max(worstP, ce->CubicAtNum(t).Minus(ce->CubicAtNum(tl[i])).Magnitude());
            }
            fprintf(stderr, "A1 by length as a polynomial in S of degree %d: t off by %.2g, "
                    "the tip by %.2g mm, of %.2f mm along\n", degree, worstT, worstP, total);
        }
    }
    // And shown, as any dimension that drives a move is.
    {
        WindowsShown shownWindows;
        SS.MW.Show();
        SS.TW.Show();
        int r = FindRow(&SS.MW, ssprintf("c%03x-", on.v));
        fprintf(stderr, "A1 motion window row: %s\n",
                (r >= 0) ? RowText(&SS.MW, r).c_str() : "(none)");
    }

    // The baseline: joints driving, from about the same place, no curve.
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm plain = MakeArm(30, 45, 10, 8);
    hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(plain.shoulderAngle, 5);
    SetValue(plain.elbowAngle, 40);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    Retime();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(plain.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    int full, samples;
    double ms = TimeWalk(&full, &samples);
    fprintf(stderr, "A1 baseline, joints driving: walk %.2f ms (%d steps, %d solved in full)\n",
            ms, samples, full);
}

// Through five poses by the joints: the corner at each pose between two
// moves, as the angle between the steps either side, straight from pose to
// pose and smoothly; against the most between steps elsewhere.
TEST_CASE(pressure_a2_smooth_through_poses) {
    if(!Pressure()) return;
    for(int smooth = 0; smooth <= 1; smooth++) {
        Constraint::smoothThroughPoses = (smooth != 0);
        CHECK_LOAD("workplane.slvs");
        StubUndoMenus();
        Arm arm = MakeArm(30, 45, 10, 8);
        hGroup hg = SS.GW.activeGroup;
        double shoulder[5] = { 30, 60, 90, 120, 150 }, elbow[5] = { 45, 60, 40, 30, 20 };
        for(int i = 0; i < 5; i++) {
            SetValue(arm.shoulderAngle, shoulder[i]);
            SetValue(arm.elbowAngle, elbow[i]);
            SS.TeachPose(hg, i);
        }
        for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) {
            Get(hc)->maxSpeed = 30;
            Get(hc)->maxAccel = 60;
        }
        SS.SetPoseMode(hg, true);
        SS.MovePoseTo(hg, 0);
        Retime();
        SS.GW.ClearSelection();
        SS.GW.MakeSelected(arm.tip);
        SS.TogglePosePreview(hg);
        SS.GW.ClearSelection();
        int full, samples;
        double ms = TimeWalk(&full, &samples);
        int steps = G()->PoseSteps();
        std::vector<Vector> p = TipPath(arm.tip);
        CHECK_TRUE((int)p.size() == 4 * steps + 1);
        auto turn = [&](int k) {
            Vector a = p[k].Minus(p[k - 1]), b = p[k + 1].Minus(p[k]);
            double c = a.Dot(b) / (a.Magnitude() * b.Magnitude());
            return acos(std::max(-1.0, std::min(1.0, c))) * 180 / PI;
        };
        std::string corners;
        for(int j = 1; j <= 3; j++) corners += ssprintf(" %.2f", turn(j * steps));
        double elsewhere = 0;
        for(int k = 1; k < 4 * steps; k++) {
            if(k % steps != 0) elsewhere = std::max(elsewhere, turn(k));
        }
        bool solved = true;
        for(int ok : SS.poseWalk.segmentSolved) solved = solved && ok;
        // Through the poses themselves.
        double atPoses = 0;
        for(int j = 0; j < 5; j++) {
            atPoses = std::max(atPoses, p[j * steps].Minus(Reach(shoulder[j], elbow[j], 10, 8))
                                            .Magnitude());
        }
        // How fast the shoulder goes along S at most in each move, against
        // how far it goes, which is what the timing takes it to be.
        const auto &tm = SS.poseTiming;
        size_t si = std::find(tm.dims.begin(), tm.dims.end(), arm.shoulderAngle) - tm.dims.begin();
        std::string ratios, times, peaks;
        double total = 0;
        for(int m = 0; m < 4; m++) {
            double most = 0, d = fabs(shoulder[m + 1] - shoulder[m]);
            for(int k = m * steps; k < (m + 1) * steps; k++) {
                most = std::max(most, fabs(tm.values[si][k + 1] - tm.values[si][k]) * steps);
            }
            ratios += ssprintf(" %.2f", most / d);
            times += ssprintf(" %.3g", tm.moves[m].time);
            peaks += ssprintf(" %.3g", tm.moves[m].peakSpeed[si]);
            total += tm.moves[m].time;
        }
        // At the pose between the first two moves, S stops, as each move is
        // timed from rest to rest.
        double sd;
        SS.PoseSAtTime(hg, tm.start[1], &sd);
        fprintf(stderr, "A2 %s: solved %d, off the poses %.2g, corners at B C D (deg):%s, "
                "most elsewhere %.2f; walk %.2f ms (%d steps, %d solved in full)\n",
                smooth ? "smooth" : "straight", solved, atPoses, corners.c_str(), elsewhere,
                ms, samples, full);
        fprintf(stderr, "A2 %s: shoulder most dS-rate / its change, each move:%s; move "
                "times:%s (%.3g s in all); shoulder peak speed as timed:%s; S speed at B %.3g\n",
                smooth ? "smooth" : "straight", ratios.c_str(), times.c_str(), total,
                peaks.c_str(), sd);

        // One profile for the whole span, A to E, stopping only there: as a
        // trapezoid speeding up for a quarter of it, scaled till the joints'
        // limits are met, from how fast each changes along S, by the walk.
        // And the elbow, which turns back at B: how far past its poses each
        // move takes it, as it overshoots.
        {
            size_t ei = std::find(tm.dims.begin(), tm.dims.end(), arm.elbowAngle) - tm.dims.begin();
            std::string over, rates;
            for(int m = 0; m < 4; m++) {
                double lo = std::min(elbow[m], elbow[m + 1]), hi = std::max(elbow[m], elbow[m + 1]);
                double past = 0, most = 0, d = fabs(elbow[m + 1] - elbow[m]);
                for(int k = m * steps; k <= (m + 1) * steps; k++) {
                    double v = tm.values[ei][k];
                    past = std::max(past, std::max(lo - v, v - hi));
                    if(k < (m + 1) * steps) {
                        most = std::max(most, fabs(tm.values[ei][k + 1] - v) * steps);
                    }
                }
                over += ssprintf(" %.2f", past);
                rates += ssprintf(" %.2f", most / d);
            }
            fprintf(stderr, "A2 %s: elbow past its poses (deg), each move:%s; most dS-rate / its "
                    "change:%s\n", smooth ? "smooth" : "straight", over.c_str(), rates.c_str());
        }
        if(smooth) {
            int N = 4 * steps;
            double h = 1.0 / steps;
            // The ramp as the move timing would choose it, from the limits
            // as on S: as fast as the fastest changing joint allows.
            double most1 = 0;
            for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) {
                size_t di = std::find(tm.dims.begin(), tm.dims.end(), hc) - tm.dims.begin();
                for(int k = 1; k < N; k++) {
                    most1 = std::max(most1, fabs(tm.values[di][k + 1] - tm.values[di][k - 1]) /
                                                (2 * h));
                }
            }
            double Vs = 30 / most1, As = 60 / most1;
            double taFrac = std::min(0.5, (Vs / As) / (4 / Vs + Vs / As));
            fprintf(stderr, "A2 span: S at most %.3g/s, speeding up at %.3g/s^2, so speeding up "
                    "for %.2f of it\n", Vs, As, taFrac);
            double scaleV = 0, scaleA = 0;
            auto sOf = [&](double tau, double *v, double *a) {
                double ta = taFrac, vmax = 4 / (1 - ta), acc = vmax / ta;
                if(tau < ta) { *v = acc * tau; *a = acc; return acc * tau * tau / 2; }
                if(tau <= 1 - ta) { *v = vmax; *a = 0; return vmax * ta / 2 + vmax * (tau - ta); }
                double u = 1 - tau;
                *v = acc * u; *a = -acc;
                return 4 - acc * u * u / 2;
            };
            for(int i = 0; i <= 400; i++) {
                double tau = i / 400.0, v, a;
                double s = sOf(tau, &v, &a);
                int k = std::max(1, std::min(N - 1, (int)floor(s / h + 0.5)));
                for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) {
                    size_t di = std::find(tm.dims.begin(), tm.dims.end(), hc) - tm.dims.begin();
                    const std::vector<double> &y = tm.values[di];
                    double d1 = (y[k + 1] - y[k - 1]) / (2 * h),
                           d2 = (y[k + 1] - 2 * y[k] + y[k - 1]) / (h * h);
                    scaleV = std::max(scaleV, fabs(d1 * v) / 30);
                    scaleA = std::max(scaleA, sqrt(fabs(d2 * v * v + d1 * a) / 60));
                }
            }
            double T = std::max(scaleV, scaleA);
            fprintf(stderr, "A2 one span A to E, no stops: %.3g s (by speed %.3g, by "
                    "acceleration %.3g), against %.3g s stopping at each pose\n",
                    T, scaleV, scaleA, total);
        }
        // As quick as the limits allow along the path, slowing where it must
        // but stopping only where told to: by the phase plane, x = (dS/dt)^2
        // at each step, forward as hard as can be, then back.
        {
            int N = 4 * steps;
            double h = 1.0 / steps;
            std::vector<std::vector<double>> d1, d2;
            for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) {
                size_t di = std::find(tm.dims.begin(), tm.dims.end(), hc) - tm.dims.begin();
                const std::vector<double> &y = tm.values[di];
                std::vector<double> a(N + 1), b(N + 1);
                for(int k = 0; k <= N; k++) {
                    // Within a move, from its own steps, as it stops at its
                    // ends when straight.
                    int lo = std::max(0, k - 1), hi = std::min(N, k + 1);
                    a[k] = (y[hi] - y[lo]) / ((hi - lo) * h);
                    b[k] = (lo < k && k < hi) ? (y[hi] - 2 * y[k] + y[lo]) / (h * h) : 0;
                }
                d1.push_back(a);
                d2.push_back(b);
            }
            auto uRange = [&](int k, double x, double *umin, double *umax) {
                *umin = -1e18;
                *umax = 1e18;
                for(size_t i = 0; i < d1.size(); i++) {
                    double a = d1[i][k], b = d2[i][k];
                    if(fabs(a) < 1e-12) {
                        if(fabs(b * x) > 60) { *umin = 1; *umax = -1; }
                        continue;
                    }
                    double u1 = (60 - b * x) / a, u2 = (-60 - b * x) / a;
                    *umax = std::min(*umax, std::max(u1, u2));
                    *umin = std::max(*umin, std::min(u1, u2));
                }
            };
            auto maxX = [&](int k) {
                double lim = 1e18;
                for(size_t i = 0; i < d1.size(); i++) {
                    if(fabs(d1[i][k]) > 1e-12) lim = std::min(lim, pow(30 / d1[i][k], 2));
                }
                double lo = 0, hi = std::min(lim, 1e6);
                for(int it = 0; it < 60; it++) {
                    double mid = (lo + hi) / 2, umin, umax;
                    uRange(k, mid, &umin, &umax);
                    if(umin <= umax) lo = mid; else hi = mid;
                }
                return lo;
            };
            for(int stops = 0; stops <= 1; stops++) {
                std::vector<double> x(N + 1);
                for(int k = 0; k <= N; k++) x[k] = maxX(k);
                x[0] = x[N] = 0;
                if(stops) for(int j = 1; j < 4; j++) x[j * steps] = 0;
                for(int k = 0; k < N; k++) {
                    double umin, umax;
                    uRange(k, x[k], &umin, &umax);
                    x[k + 1] = std::min(x[k + 1], x[k] + 2 * h * std::max(0.0, umax));
                }
                for(int k = N; k > 0; k--) {
                    double umin, umax;
                    uRange(k, x[k], &umin, &umax);
                    x[k - 1] = std::min(x[k - 1], x[k] - 2 * h * std::min(0.0, umin));
                }
                double T = 0;
                for(int k = 0; k < N; k++) {
                    double v = sqrt(std::max(0.0, x[k])) + sqrt(std::max(0.0, x[k + 1]));
                    if(v > 0) T += 2 * h / v;
                }
                std::string atPoses;
                for(int j = 1; j < 4; j++) atPoses += ssprintf(" %.2f", sqrt(x[j * steps]));
                fprintf(stderr, "A2 %s, quickest along the path %s: %.3g s; dS/dt at B C D:%s\n",
                        smooth ? "smooth" : "straight",
                        stops ? "stopping at each pose" : "stopping only at A and E", T,
                        atPoses.c_str());
            }
        }
    }
    Constraint::smoothThroughPoses = false;
}

// Of a group, its requests, or its constraints, but not what obstacles keep by
// themselves, in the order they were made.
static std::vector<hRequest> RequestsOf(hGroup hg) {
    std::vector<hRequest> of;
    for(const Request &r : SK.request) {
        if(r.group == hg) of.push_back(r.h);
    }
    return of;
}
static std::vector<hConstraint> ConstraintsOf(hGroup hg) {
    std::vector<hConstraint> of;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && !c.IsObstacleRule()) of.push_back(c.h);
    }
    return of;
}

// The arm duplicated, poses and all: a group just after it, of the same lines
// and dimensions, each its own, the aliases with the suffix; where the arm is,
// at each pose, as the arm is. Undone as one, and done again. Changed, it
// moves alone. Saved and loaded, as it was. The next suffix, _3; and _2 again
// refused, its aliases already taken.
TEST_CASE(group_duplicated_with_its_poses) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmAtThreePoses();
    hGroup hg = SS.GW.activeGroup;
    Get(arm.shoulderAngle)->alias = "JT1";
    Get(arm.elbowAngle)->alias = "JT2";
    std::vector<std::vector<Vector>> was = AtEachPose({ arm.elbow, arm.tip });
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_TRUE(SS.TogglePosePin(arm.tip));
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    CHECK_TRUE(G()->motionSets.size() == 2);
    int groups = SK.group.n;
    std::vector<hRequest> requests = RequestsOf(hg);
    std::vector<hConstraint> constraints = ConstraintsOf(hg);
    CHECK_TRUE(SS.DuplicateSuffix(hg) == "_2");

    hGroup dup = SS.DuplicateGroup(hg, "_2");
    CHECK_TRUE(dup.v != 0 && SS.GW.activeGroup == dup);
    CHECK_TRUE(SK.group.n == groups + 1);
    CHECK_TRUE(SK.GetGroup(dup)->order == SK.GetGroup(hg)->order + 1);
    CHECK_TRUE(SK.GetGroup(dup)->name == SK.GetGroup(hg)->name + "_2");
    CHECK_TRUE(SK.GetGroup(dup)->type == SK.GetGroup(hg)->type);
    std::vector<hRequest> dupRequests = RequestsOf(dup);
    std::vector<hConstraint> dupConstraints = ConstraintsOf(dup);
    CHECK_TRUE(dupRequests.size() == requests.size());
    CHECK_TRUE(dupConstraints.size() == constraints.size());
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->PoseCount() == 3 && G()->poseMode && G()->PoseHere() == 1);

    auto copyOf = [&](hEntity he) {
        for(size_t i = 0; i < requests.size(); i++) {
            if(requests[i] == he.request()) return dupRequests[i].entity(he.v & 0xffff);
        }
        return Entity::NO_ENTITY;
    };
    auto copyOfC = [&](hConstraint hc) {
        for(size_t i = 0; i < constraints.size(); i++) {
            if(constraints[i] == hc) return dupConstraints[i];
        }
        return hConstraint{};
    };
    hEntity elbow = copyOf(arm.elbow), tip = copyOf(arm.tip);
    hConstraint upper = copyOfC(arm.upperLength), shoulder = copyOfC(arm.shoulderAngle);
    CHECK_TRUE(Get(shoulder)->alias == "JT1_2" && Get(copyOfC(arm.elbowAngle))->alias == "JT2_2");
    CHECK_TRUE(Get(arm.shoulderAngle)->alias == "JT1");
    CHECK_TRUE(Get(shoulder)->workplane == G()->h.entity(0));
    CHECK_TRUE(Get(arm.shoulderAngle)->workplane == SK.GetGroup(hg)->h.entity(0));
    for(int i = 0; i < 3; i++) {
        CHECK_EQ_EPS(Get(shoulder)->poseValue[i], Get(arm.shoulderAngle)->poseValue[i]);
    }
    CHECK_TRUE(G()->posePins.size() == 1 && G()->posePins[0].entity == tip);
    CHECK_TRUE(G()->motionSets.size() == 2);
    for(const Group::MotionSet &ms : G()->motionSets) {
        CHECK_TRUE(!ms.dimensions.empty());
        for(const Group::MotionSetDimension &d : ms.dimensions) {
            CHECK_TRUE(Get(hConstraint{ d.constraint })->group == dup);
        }
        for(const auto &p : ms.params) CHECK_TRUE(p.first != arm.tip.request().param(0).v);
    }
    for(const auto &kept : G()->poseConfig[0]) {
        CHECK_TRUE(SK.GetParam(hParam{ kept.first }) != NULL);
        CHECK_TRUE(hParam{ kept.first }.request() != arm.tip.request());
    }
    std::vector<std::vector<Vector>> at = AtEachPose({ elbow, tip });
    CHECK_TRUE(at.size() == 3);
    for(int i = 0; i < 3; i++) {
        CHECK_TRUE(Near(at[i][0], was[i][0]) && Near(at[i][1], was[i][1]));
    }

    SS.UndoUndo();
    CHECK_TRUE(SK.group.n == groups && !SK.group.FindByIdNoOops(dup));
    CHECK_TRUE(ConstraintsOf(hg).size() == constraints.size());
    SS.UndoRedo();
    CHECK_TRUE(SK.group.FindByIdNoOops(dup) && ConstraintsOf(dup).size() == constraints.size());

    SS.GW.activeGroup = dup;
    CHECK_TRUE(SS.MovePoseTo(dup, 0));
    SetValue(upper, 12);
    CHECK_TRUE(Solved());
    CHECK_TRUE(!Near(PointAt(elbow), was[0][0]));
    CHECK_TRUE(Near(PointAt(arm.elbow), was[1][0]));

    Platform::Path path = helper->GetAssetPath(__FILE__, "duplicated.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_TRUE(SK.group.FindByIdNoOops(dup) && SK.GetGroup(dup)->PoseCount() == 3);
    CHECK_TRUE(Get(shoulder)->alias == "JT1_2" && Get(shoulder)->group == dup);
    CHECK_EQ_EPS(Get(upper)->valA, 12);

    CHECK_TRUE(SS.DuplicateSuffix(hg) == "_3");
    CHECK_TRUE(SS.DuplicateGroup(hg, "_2").v == 0);
    CHECK_TRUE(SK.group.n == groups + 1);
}

// With DUPLICATE_TIMING_FILE, each group of the file duplicated, and undone:
// how long it takes, and whether the copy solves as the group does, with as
// many entities, poses and sets.
TEST_CASE(duplicate_timing) {
    const char *file = getenv("DUPLICATE_TIMING_FILE");
    if(!file) return;
    StubUndoMenus();
    CHECK_TRUE(SS.LoadFromFile(Platform::Path::From(file)));
    SS.AfterNewFile();
    std::vector<hGroup> groups;
    for(hGroup hg : SK.groupOrder) {
        if(hg != Group::HGROUP_REFERENCES) groups.push_back(hg);
    }
    for(hGroup hg : groups) {
        auto entitiesOf = [](hGroup of) {
            int n = 0;
            for(const Entity &e : SK.entity) n += (e.group == of);
            return n;
        };
        Group *g = SK.GetGroup(hg);
        std::string name = g->name;
        bool okay = g->IsSolvedOkay();
        int dof = g->solved.dof, poses = g->PoseCount(), sets = (int)g->motionSets.size();
        int entities = entitiesOf(hg);
        SS.GW.activeGroup = hg;
        auto t = std::chrono::steady_clock::now();
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        double regen = std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now() - t).count();
        t = std::chrono::steady_clock::now();
        hGroup dup = SS.DuplicateGroup(hg, SS.DuplicateSuffix(hg));
        double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t).count();
        CHECK_TRUE(dup.v != 0);
        if(!dup.v) continue;
        Group *d = SK.GetGroup(dup);
        bool same = d->IsSolvedOkay() == okay && d->solved.dof == dof &&
                    d->PoseCount() == poses && (int)d->motionSets.size() == sets &&
                    entitiesOf(dup) == entities;
        fprintf(stderr, "%-32s %6d entities %2d poses %2d sets: %8.0f ms, regenerated alone"
                " %.0f ms  %s (%s, dof %d -> %s, %d)\n",
                name.c_str(), entities, poses, sets, ms, regen, same ? "same" : "DIFFERENT",
                okay ? "okay" : "not okay", dof, d->IsSolvedOkay() ? "okay" : "not okay",
                d->solved.dof);
        CHECK_TRUE(same);
        SS.UndoUndo();
    }
}

// From the group's page: its dup, which asks for the suffix, _2 at first,
// where it is; typed, with spaces about it, the copy made with that suffix.
TEST_CASE(group_duplicated_from_its_page) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmAtThreePoses();
    hGroup hg = SS.GW.activeGroup;
    Get(arm.shoulderAngle)->alias = "JT1";
    SS.GW.ClearSelection();
    SS.TW.GoToScreen(TextWindow::Screen::GROUP_INFO);
    SS.TW.shown.group = hg;
    SS.TW.Show();
    TextWindow::ScreenDuplicateGroup(0, hg.v);
    CHECK_TRUE(SS.TW.editControl.shown && SS.TW.edit.meaning == TextWindow::Edit::GROUP_DUPLICATE);
    CHECK_TRUE(SS.TW.edit.group == hg);
    int groups = SK.group.n;
    SS.TW.EditControlDone("  _v2 ");
    CHECK_TRUE(SK.group.n == groups + 1 && SS.GW.activeGroup != hg);
    CHECK_TRUE(G()->name == SK.GetGroup(hg)->name + "_v2" && G()->PoseCount() == 3);
    bool aliased = false;
    for(const Constraint &c : SK.constraint) aliased = aliased || (c.group == G()->h && c.alias == "JT1_v2");
    CHECK_TRUE(aliased);
    CHECK_TRUE(SS.TW.shown.screen == TextWindow::Screen::GROUP_INFO && SS.TW.shown.group == G()->h);
}
