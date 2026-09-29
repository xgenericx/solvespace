#include "solvespace.h"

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

static bool Solved() {
    return G()->IsSolvedOkay();
}

// A planar arm, fully constrained: a fixed base line along x to the shoulder
// at the origin, then two links, each with a length, and at each joint a
// joint angle, measured from straight on.
struct Arm {
    hEntity shoulder, elbow, tip, baseLine;
    hConstraint shoulderAngle, elbowAngle, upperLength, lowerLength;
    hConstraint tipX, tipY;
};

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
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle, arm.tipX, arm.tipY }) {
        SS.TogglePoseDriver(hc);
    }
    CHECK_FALSE(Get(arm.shoulderAngle)->IsPoseDriver());
    CHECK_TRUE(Get(arm.shoulderAngle)->ActsAsReference());
    CHECK_TRUE(Get(arm.tipX)->IsPoseDriver());
    CHECK_TRUE(Get(arm.upperLength)->IsPoseStructure());
    CHECK_TRUE(Get(arm.upperLength)->IsPoseDriver());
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
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle, arm.tipX, arm.tipY }) {
        SS.TogglePoseDriver(hc);
    }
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
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle, arm.tipX, arm.tipY }) {
        SS.TogglePoseDriver(hc);
    }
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
