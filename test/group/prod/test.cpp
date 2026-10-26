#include "solvespace.h"

#include "harness.h"

// Prods: overlap rules that, dragged, reshape the poses by their soft values,
// to keep the rule all along the moves; and which values are soft, or hard,
// at each pose.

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

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

static void Fix(hEntity point) {
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, point,
                          Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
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

// A planar arm: a fixed base line along x to the shoulder at the origin, then
// two links, each with a length, and at each joint a joint angle; and where
// its tip is, in x and y, as reference dimensions, which only measure.
struct Arm {
    hEntity shoulder, elbow, tip, baseLine;
    hConstraint shoulderAngle, elbowAngle, upperLength, lowerLength;
    hConstraint tipX, tipY;
};

static Arm MakeArm(double shoulderDegrees, double elbowDegrees, double upper, double lower) {
    StubUndoMenus();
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
    for(int i : { 1, 2 }) Fix(base.entity(i));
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

    hRequest across = AddLine(Vector::From(0, -5, 0), Vector::From(0, 5, 0));
    for(int i : { 1, 2 }) Fix(across.entity(i));
    arm.tipY = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, arm.tip, {},
                             arm.baseLine, {}, 0);
    arm.tipX = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, arm.tip, {},
                             across.entity(0), {}, 0);
    for(hConstraint hc : { arm.tipX, arm.tipY }) {
        Get(hc)->reference = true;
        Get(hc)->ModifyToSatisfy();
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return arm;
}

// The arm taught at three poses, A, B and C, by its joints, in pose mode.
static Arm ThreePoses() {
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 30);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 90);
    SetValue(arm.elbowAngle, 10);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    return arm;
}

// Soft and hard, at each pose, of everything that can be either.
static std::string SoftAt(const Arm &arm) {
    std::string s;
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle, arm.upperLength,
                           arm.lowerLength, arm.tipX, arm.tipY }) {
        for(int i = 0; i < G()->PoseCount(); i++) s += Get(hc)->SoftAtPose(i) ? 's' : 'h';
        s += " ";
    }
    return s;
}

// By default, what drives a move, or is held through one, to or from a pose,
// is hard there; what only measures, soft. Chosen otherwise at a pose, just
// there; and chosen as the default, as if never chosen at all.
TEST_CASE(soft_and_hard_by_default_and_as_chosen) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    CHECK_EQ_STR(SoftAt(arm), "hhh hhh hhh hhh sss sss ");

    // The shoulder soft at B; the tip's x hard at C.
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.tipX, 2, false);
    CHECK_EQ_STR(SoftAt(arm), "hsh hhh hhh hhh ssh sss ");
    CHECK_TRUE(Get(arm.shoulderAngle)->poseSoftOn == 2 && Get(arm.shoulderAngle)->poseSoftOff == 0);
    CHECK_TRUE(Get(arm.tipX)->poseSoftOn == 0 && Get(arm.tipX)->poseSoftOff == 4);
    // Undone, the last of them.
    SS.UndoUndo();
    CHECK_EQ_STR(SoftAt(arm), "hsh hhh hhh hhh sss sss ");
    // Chosen back as the default, nothing's chosen.
    SS.SetPoseSoft(arm.shoulderAngle, 1, false);
    CHECK_TRUE(Get(arm.shoulderAngle)->poseSoftOn == 0 && Get(arm.shoulderAngle)->poseSoftOff == 0);

    // The tip's x made to drive the move to B: hard at A and B, as it drives
    // to and from them, but soft still at C.
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    Get(arm.tipX)->poseFree &= ~(1 << 1);
    CHECK_EQ_STR(SoftAt(arm), "hsh hhh hhh hhh hhs sss ");
    Get(arm.tipX)->poseFree |= (1 << 1);

    // A design variable is never either, nor an overlap rule.
    Get(arm.upperLength)->designVar = 1;
    CHECK_TRUE(!Get(arm.upperLength)->CanBeSoftAtPose(0));
    Get(arm.upperLength)->designVar = 0;
    CHECK_TRUE(!Get(arm.shoulderAngle)->CanBeSoftAtPose(3));
    (void)hg;
}

// A pose put in, or deleted, takes with it what's chosen at it, as every
// pose's values; one linked to another is soft or hard as the other is.
TEST_CASE(soft_and_hard_through_poses_put_in_and_linked) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.tipY, 2, false);
    SS.InsertPose(hg, 0);
    CHECK_TRUE(G()->PoseCount() == 4);
    CHECK_EQ_STR(SoftAt(arm), "hhsh hhhh hhhh hhhh ssss sssh ");
    SS.DeletePose(hg, 1);
    CHECK_EQ_STR(SoftAt(arm), "hsh hhh hhh hhh sss ssh ");

    // C linked to A, which it's then the same as: chosen at C, it's chosen at
    // A, the first of them, and shown at both.
    CHECK_TRUE(SS.LinkPose(hg, 2, 0));
    CHECK_TRUE(G()->PoseRoot(2) == 0);
    CHECK_TRUE(Get(arm.tipY)->SoftAtPose(2));
    SS.SetPoseSoft(arm.elbowAngle, 2, true);
    CHECK_TRUE(Get(arm.elbowAngle)->SoftAtPose(0) && Get(arm.elbowAngle)->SoftAtPose(2));
    CHECK_TRUE(Get(arm.elbowAngle)->poseSoftOn == 1);
}

// Saved and loaded again, what's chosen, and which rules are prods; and each
// motion set has its own, as it has its own poses.
TEST_CASE(soft_and_hard_saved_and_of_each_motion_set) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    // A post that the tip's kept apart from, a prod.
    hRequest post = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(post.entity(1))->PointForceTo(Vector::From(-6, 12, 0));
    SK.GetEntity(post.entity(32))->NormalForceTo(Quaternion::From(Vector::From(1, 0, 0),
                                                                   Vector::From(0, 1, 0)));
    SK.GetEntity(post.entity(64))->DistanceForceTo(1);
    AddConstraint(Constraint::Type::DIAMETER, {}, {}, post.entity(0), {}, 2);
    Fix(post.entity(1));
    hConstraint prod = AddConstraint(Constraint::Type::OVERLAP_APART, {}, {}, arm.tip,
                                     post.entity(0), 0.5);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.SetReshapesPoses(prod, true);
    CHECK_TRUE(Get(prod)->reshapesPoses == 1);
    SS.SetReshapesPoses(arm.shoulderAngle, true);
    CHECK_TRUE(Get(arm.shoulderAngle)->reshapesPoses == 0);

    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.tipX, 2, false);
    std::string chosen = SoftAt(arm);
    // A second set, a copy of the first, then its own chosen otherwise.
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    CHECK_EQ_STR(SoftAt(arm), chosen);
    SS.SetPoseSoft(arm.shoulderAngle, 1, false);
    SS.SetPoseSoft(arm.elbowAngle, 0, true);
    std::string second = SoftAt(arm);
    CHECK_TRUE(second != chosen);
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    CHECK_EQ_STR(SoftAt(arm), chosen);

    Platform::Path path = helper->GetAssetPath(__FILE__, "prods.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_EQ_STR(SoftAt(arm), chosen);
    CHECK_TRUE(Get(prod)->reshapesPoses == 1);
    CHECK_TRUE(SS.SwitchMotionSet(SS.GW.activeGroup, 1));
    CHECK_EQ_STR(SoftAt(arm), second);
}
