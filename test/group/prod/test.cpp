#include <chrono>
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

namespace {
// A planar arm: a fixed base line along x to the shoulder at the origin, then
// two links, each with a length, and at each joint a joint angle; and where
// its tip is, in x and y, as reference dimensions, which only measure.
struct Arm {
    hEntity shoulder, elbow, tip, baseLine;
    hConstraint shoulderAngle, elbowAngle, upperLength, lowerLength;
    hConstraint tipX, tipY;
};
}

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

// By default, at the first and last poses, which are locked, everything's
// hard; at the others, the joints are soft, and what only measures, but the
// links' lengths, held the same at every pose, hard. Chosen otherwise at a
// pose, just there, even where it's locked by default; and chosen as the
// default, as if never chosen at all.
TEST_CASE(soft_and_hard_by_default_and_as_chosen) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    CHECK_EQ_STR(SoftAt(arm), "hsh hsh hhh hhh hsh hsh ");

    // The shoulder hard at B; the tip's x soft at C. Something there ticked
    // soft, what else only measures there, the tip's y, follows, as by
    // default; but C's joints, unticked, stay as it's locked.
    SS.SetPoseSoft(arm.shoulderAngle, 1, false);
    SS.SetPoseSoft(arm.tipX, 2, true);
    CHECK_EQ_STR(SoftAt(arm), "hhh hsh hhh hhh hss hss ");
    CHECK_TRUE(Get(arm.shoulderAngle)->poseSoftOn == 0 && Get(arm.shoulderAngle)->poseSoftOff == 2);
    CHECK_TRUE(Get(arm.tipX)->poseSoftOn == 4 && Get(arm.tipX)->poseSoftOff == 0);
    // Undone, the last of them.
    SS.UndoUndo();
    CHECK_EQ_STR(SoftAt(arm), "hhh hsh hhh hhh hsh hsh ");
    // Chosen back as the default, nothing's chosen.
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    CHECK_TRUE(Get(arm.shoulderAngle)->poseSoftOn == 0 && Get(arm.shoulderAngle)->poseSoftOff == 0);

    // The tip's x made to drive the move to B: at B soft, as it moves, though
    // the move from B only measures it, and so it follows B as the joints have
    // it there; and at A, unlocked, soft too. And the upper link's length made
    // to drive it: hard at both still, as it's the same at every pose.
    Get(arm.tipX)->poseFree &= ~(1 << 1);
    Get(arm.upperLength)->poseFree &= ~(1 << 1);
    CHECK_EQ_STR(SoftAt(arm), "hsh hsh hhh hhh hsh hsh ");
    CHECK_TRUE(Get(arm.tipX)->CanBeSoftAtPose(1) && Get(arm.tipX)->ArrivesOnlyAt(1));
    CHECK_TRUE(!Get(arm.tipX)->ArrivesOnlyAt(0) && !Get(arm.tipX)->ArrivesOnlyAt(2));
    SS.SetPoseLocked(hg, 0, false);
    CHECK_EQ_STR(SoftAt(arm), "ssh ssh hhh hhh ssh ssh ");
    Get(arm.tipX)->poseFree |= (1 << 1);
    Get(arm.upperLength)->poseFree |= (1 << 1);
    SS.SetPoseLocked(hg, 0, true);
    CHECK_TRUE(G()->poseLockOn == 0 && G()->poseLockOff == 0);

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
    SS.SetPoseSoft(arm.shoulderAngle, 1, false);
    SS.SetPoseSoft(arm.tipY, 2, true);
    SS.InsertPose(hg, 0);
    CHECK_TRUE(G()->PoseCount() == 4);
    CHECK_EQ_STR(SoftAt(arm), "hshh hssh hhhh hhhh hsss hsss ");
    SS.DeletePose(hg, 1);
    CHECK_EQ_STR(SoftAt(arm), "hhh hsh hhh hhh hss hss ");

    // C linked to A, which it's then the same as: chosen at C, it's chosen at
    // A, the first of them, and shown at both; and with nothing chosen at A,
    // hard at both, as A's locked.
    CHECK_TRUE(SS.LinkPose(hg, 2, 0));
    CHECK_TRUE(G()->PoseRoot(2) == 0);
    CHECK_TRUE(!Get(arm.tipY)->SoftAtPose(0) && !Get(arm.tipY)->SoftAtPose(2));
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

    SS.SetPoseSoft(arm.shoulderAngle, 1, false);
    SS.SetPoseSoft(arm.tipX, 2, true);
    std::string chosen = SoftAt(arm);
    // A second set, a copy of the first, then its own chosen otherwise.
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    CHECK_EQ_STR(SoftAt(arm), chosen);
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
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

// A post, fixed, of radius r.
static hRequest Post(Vector at, double r) {
    hRequest post = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(post.entity(1))->PointForceTo(at);
    SK.GetEntity(post.entity(32))->NormalForceTo(Quaternion::From(Vector::From(1, 0, 0),
                                                                   Vector::From(0, 1, 0)));
    SK.GetEntity(post.entity(64))->DistanceForceTo(r);
    AddConstraint(Constraint::Type::DIAMETER, {}, {}, post.entity(0), {}, 2 * r);
    Fix(post.entity(1));
    return post;
}

static hConstraint Rule(Constraint::Type type, hEntity a, hEntity b, double margin, bool prod) {
    hConstraint hc = AddConstraint(type, {}, {}, a, b, margin);
    Get(hc)->reshapesPoses = prod ? 1 : 0;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return hc;
}

// How much a rule keeps to, more than it must, at each step of the moves,
// walked with those values; NaN where a step can't be solved.
static std::vector<double> MarginsAlong(hConstraint rule,
                                        const std::vector<SolveSpaceUI::PoseOverride> &with = {}) {
    auto &collect = SS.prodCollect;
    int last = (G()->PoseCount() - 1) * G()->PoseSteps();
    collect.on = true;
    collect.rules = { rule };
    collect.dims.clear();
    collect.margin.assign(1, std::vector<double>(last + 1, NAN));
    collect.value.clear();
    SolveSpaceUI::PoseWalkResult r;
    SS.WalkPoseWith(SS.GW.activeGroup, with, &r);
    std::vector<double> m = collect.margin[0];
    collect = {};
    return m;
}

// The least of them; or minus a lot, if any step can't be solved.
static double Least(const std::vector<double> &m) {
    double least = VERY_POSITIVE;
    for(double v : m) least = std::isfinite(v) ? min(least, v) : -VERY_POSITIVE;
    return least;
}

static std::vector<double> PoseValues(hConstraint hc) {
    std::vector<double> v;
    for(int i = 0; i < G()->PoseCount(); i++) v.push_back(Get(hc)->poseValue[i]);
    return v;
}

// The arm at its three poses, and a post that the tip's kept apart from, by a
// prod, where the tip goes half way from A to B, which the moves break.
struct Prodded {
    Arm         arm;
    hConstraint prod;
};

// Where the tip is, so far from A to B, u: the shoulder going from 30 to 60
// and the elbow from 45 to 30.
static Vector TipAt(double u) {
    double a1 = (30 + 30 * u) * PI / 180, a2 = a1 + (45 - 15 * u) * PI / 180;
    return Vector::From(10 * cos(a1) + 8 * cos(a2), 10 * sin(a1) + 8 * sin(a2), 0);
}

// So far from A to B, u, a post of radius r, a little off the way, kept apart
// by so much.
static Prodded ProddedArm(double u = 0.5, double r = 1, double margin = 0.5) {
    Prodded p;
    p.arm = ThreePoses();
    Vector at = TipAt(u);
    hRequest post = Post(at.Plus(Vector::From(0.3 * r, 0, 0)), r);
    p.prod = Rule(Constraint::Type::OVERLAP_APART, p.arm.tip, post.entity(0), margin, true);
    return p;
}

// Pushed clear, by the soft values at B: kept apart all along the moves; and
// nothing hard changed, here A and C. B taught again as it now is, what only
// measures there too. Undone, as it was.
TEST_CASE(prod_pushed_clear_by_the_soft_values) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    CHECK_TRUE(Least(MarginsAlong(p.prod)) < -0.5);
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle),
                        upper = PoseValues(arm.upperLength);

    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(Least(MarginsAlong(p.prod)) >= 0);
    std::vector<double> shoulderNow = PoseValues(arm.shoulderAngle),
                        elbowNow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(EXACT(shoulderNow[0] == shoulder[0] && shoulderNow[2] == shoulder[2]));
    CHECK_TRUE(EXACT(elbowNow[0] == elbow[0] && elbowNow[2] == elbow[2]));
    CHECK_TRUE(PoseValues(arm.upperLength) == upper);
    CHECK_TRUE(fabs(shoulderNow[1] - shoulder[1]) + fabs(elbowNow[1] - elbow[1]) > 0.1);
    // The tip's x and y, which only measure, as they are at B now.
    double s = G()->poseS;
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_EQ_EPS(Get(arm.tipX)->poseValue[1], Get(arm.tipX)->MeasuredValue());
    CHECK_EQ_EPS(Get(arm.tipY)->poseValue[1], Get(arm.tipY)->MeasuredValue());
    CHECK_TRUE(SS.MovePoseTo(hg, s));

    SS.UndoUndo();
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);
}

// With just the elbow soft at B, the shoulder made hard there, the change is
// the least that keeps it: less, and it's broken somewhere along the moves.
TEST_CASE(prod_changes_the_least) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm(0.85, 0.4, 0.2);
    hGroup hg = SS.GW.activeGroup;
    hConstraint elbow = p.arm.elbowAngle;
    SS.SetPoseSoft(p.arm.shoulderAngle, 1, false);
    CHECK_TRUE(Get(elbow)->SoftAtPose(1) && !Get(p.arm.shoulderAngle)->SoftAtPose(1));
    double was = Get(elbow)->poseValue[1];
    CHECK_TRUE(SS.PushProdsClear(hg));
    double now = Get(elbow)->poseValue[1], change = now - was;
    CHECK_TRUE(fabs(change) > 0.1);
    SS.UndoUndo();
    // Found again by halves: the least change, that way, that keeps it.
    double lo = 0, hi = change;
    for(int i = 0; i < 40; i++) {
        double mid = (lo + hi) / 2;
        // As much as the prod keeps to, a little more than just apart.
        double least = Least(MarginsAlong(p.prod, { { elbow, 1, was + mid } }));
        if(least >= 1e3 * LENGTH_EPS) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    CHECK_TRUE(fabs(change - hi) < 1e-3 * fabs(change) + 1e-4);
}

// With both joints soft at B, a change that's less, the same way, any less,
// doesn't keep it.
TEST_CASE(prod_changes_no_more_than_it_must) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    double shoulder = Get(arm.shoulderAngle)->poseValue[1],
           elbow = Get(arm.elbowAngle)->poseValue[1];
    CHECK_TRUE(SS.PushProdsClear(hg));
    double ds = Get(arm.shoulderAngle)->poseValue[1] - shoulder,
           de = Get(arm.elbowAngle)->poseValue[1] - elbow;
    SS.UndoUndo();
    double less = Least(MarginsAlong(p.prod, { { arm.shoulderAngle, 1, shoulder + 0.98 * ds },
                                               { arm.elbowAngle, 1, elbow + 0.98 * de } }));
    CHECK_TRUE(less < 1e3 * LENGTH_EPS);
}

// With just the shoulder soft at B, the elbow made hard there, that post
// can't be pushed clear: turning the shoulder at B only slides where the tip
// goes through it along the moves, since how far the tip is from the shoulder
// at each step is the elbow's, which it passes either way.
TEST_CASE(prod_only_slides_along_with_the_shoulder) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm(0.85, 0.4, 0.2);
    hGroup hg = SS.GW.activeGroup;
    hConstraint shoulder = p.arm.shoulderAngle;
    SS.SetPoseSoft(p.arm.elbowAngle, 1, false);
    CHECK_TRUE(Get(shoulder)->SoftAtPose(1) && !Get(p.arm.elbowAngle)->SoftAtPose(1));
    double was = Get(shoulder)->poseValue[1];
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(EXACT(Get(shoulder)->poseValue[1] == was));
}

// It can't be pushed clear by what's hard: everything hard, B locked as A
// and C are by default; or the joints soft at B, as by default, but where the
// tip is there hard, which a two-link arm can't keep but by bending as it
// does. Nothing's changed then.
TEST_CASE(prod_cant_push_what_is_hard) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    SS.SetPoseLocked(hg, 1, true);
    CHECK_EQ_STR(SoftAt(arm), "hhh hhh hhh hhh hhh hhh ");
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);

    SS.SetPoseLocked(hg, 1, false);
    CHECK_TRUE(Get(arm.shoulderAngle)->SoftAtPose(1) && Get(arm.elbowAngle)->SoftAtPose(1));
    SS.SetPoseSoft(arm.tipX, 1, false);
    SS.SetPoseSoft(arm.tipY, 1, false);
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);
}

// Another rule that holds all along the moves holds still, after: the tip
// kept inside a disc round the shoulder, of all but the arm's whole reach.
TEST_CASE(prod_keeps_the_rules_that_hold) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    hRequest reach = Post(Vector::From(0, 0, 0), 17.95);
    hConstraint inside = Rule(Constraint::Type::OVERLAP_INSIDE, arm.tip, reach.entity(0), 0,
                              false);
    CHECK_TRUE(Least(MarginsAlong(inside)) >= 0);
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(Least(MarginsAlong(p.prod)) >= 0);
    CHECK_TRUE(Least(MarginsAlong(inside)) >= 0);
}

// A pose linked to another changes with it: C the same as A, both unlocked,
// and so soft, the post on the way from A to B, and B locked.
TEST_CASE(prod_moves_linked_poses_together) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    CHECK_TRUE(SS.LinkPose(hg, 2, 0));
    SS.SetPoseLocked(hg, 2, false);
    SS.SetPoseLocked(hg, 1, true);
    CHECK_TRUE(Get(arm.shoulderAngle)->SoftAtPose(0) && Get(arm.elbowAngle)->SoftAtPose(2));
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle);
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(Least(MarginsAlong(p.prod)) >= 0);
    std::vector<double> now = PoseValues(arm.shoulderAngle);
    CHECK_TRUE(EXACT(now[0] == now[2]) && fabs(now[0] - shoulder[0]) > 0.1);
    CHECK_TRUE(EXACT(now[1] == shoulder[1]));
}

// Of another motion set, nothing's changed: its poses are its own.
TEST_CASE(prod_leaves_other_motion_sets_alone) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle);
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) != shoulder);
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
}

// What a dimension measures at each step of the moves, walked with those
// values.
static std::vector<double> ValuesAlong(hConstraint hc,
                                       const std::vector<SolveSpaceUI::PoseOverride> &with = {}) {
    auto &collect = SS.prodCollect;
    int last = (G()->PoseCount() - 1) * G()->PoseSteps();
    collect.on = true;
    collect.rules.clear();
    collect.dims = { hc };
    collect.margin.clear();
    collect.value.assign(1, std::vector<double>(last + 1, NAN));
    SolveSpaceUI::PoseWalkResult r;
    SS.WalkPoseWith(SS.GW.activeGroup, with, &r);
    std::vector<double> v = collect.value[0];
    collect = {};
    return v;
}

static double Most(const std::vector<double> &v) {
    double most = -VERY_POSITIVE;
    for(double x : v) most = max(most, x);
    return most;
}

// Locked against drags, it's hard for prods too, at every pose, and can't be
// made soft: the elbow alone pushes the post clear, the shoulder as it was.
// What only measures is soft by default, at a pose that isn't locked, unless
// it's chosen to define the pose, which makes it hard there by default.
TEST_CASE(prod_lock_and_defines_make_it_hard) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm(0.85, 0.4, 0.2);
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    CHECK_TRUE(Get(arm.shoulderAngle)->SoftAtPose(1) && Get(arm.elbowAngle)->SoftAtPose(1));
    Get(arm.shoulderAngle)->poseLocked = 1;
    CHECK_TRUE(!Get(arm.shoulderAngle)->SoftAtPose(1));
    int was = Get(arm.shoulderAngle)->poseSoftOn;
    SS.SetPoseSoft(arm.shoulderAngle, 2, true);
    CHECK_TRUE(Get(arm.shoulderAngle)->poseSoftOn == was);
    double shoulder = Get(arm.shoulderAngle)->poseValue[1],
           elbow = Get(arm.elbowAngle)->poseValue[1];
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(EXACT(Get(arm.shoulderAngle)->poseValue[1] == shoulder));
    CHECK_TRUE(fabs(Get(arm.elbowAngle)->poseValue[1] - elbow) > 0.1);

    CHECK_TRUE(Get(arm.tipX)->SoftAtPose(1) && Get(arm.tipY)->SoftAtPose(1));
    SS.SetPoseDefines(arm.tipX, 1, true);
    CHECK_TRUE(!Get(arm.tipX)->SoftAtPose(1) && Get(arm.tipY)->SoftAtPose(1));
    // At C, hard while it's locked, as it is by default; unlocked, soft.
    CHECK_TRUE(!Get(arm.tipX)->SoftAtPose(2));
    SS.SetPoseLocked(hg, 2, false);
    CHECK_TRUE(Get(arm.tipX)->SoftAtPose(2));
}

// What a dimension measures at a pose, the group moved there and back.
static double MeasuredAt(hConstraint hc, int pose) {
    hGroup hg = SS.GW.activeGroup;
    double s = G()->poseS;
    SS.MovePoseTo(hg, pose);
    double v = Get(hc)->MeasuredValue();
    SS.MovePoseTo(hg, s);
    return v;
}

// One that only measures, added after the poses were taught, and so learned
// at each, as the arm's reach from the shoulder to the tip: locked against
// drags, a prod keeps it at every pose too, as a drag keeps it. At B, that
// holds how the elbow's bent, which leaves the shoulder alone to slide the
// post along the moves; so nothing's changed, and what held it is said, as a
// pin is. Unlocked, the elbow pushes it clear.
TEST_CASE(prod_keeps_a_locked_dimension_added_after_teaching) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm(0.85, 0.4, 0.2);
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    hConstraint reach = AddConstraint(Constraint::Type::PT_PT_DISTANCE, arm.shoulder, arm.tip,
                                      {}, {}, 0);
    Get(reach)->reference = true;
    Get(reach)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Get(reach)->HasAllPoses());
    CHECK_TRUE(Get(arm.shoulderAngle)->SoftAtPose(1) && Get(arm.elbowAngle)->SoftAtPose(1));
    CHECK_TRUE(SS.LockAgainstShaping({ reach }, true));
    double atB = MeasuredAt(reach, 1);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);

    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);
    CHECK_EQ_EPS(MeasuredAt(reach, 1), atB);
    std::string held = "B (locked dimension: " + Get(reach)->DescriptionString() + ")";
    CHECK_TRUE(SS.prodBlocked.said.find(held) != std::string::npos);

    CHECK_TRUE(SS.LockAgainstShaping({ reach }, false));
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(Least(MarginsAlong(p.prod)) >= 0);
    CHECK_TRUE(fabs(MeasuredAt(reach, 1) - atB) > 1e-3);
}

// A plain angle, which can't be posed, and has no value at each pose: the way
// the upper link points, locked against drags, is kept by a prod at every
// pose, as a drag keeps it, and the elbow alone pushes the post clear. And
// with the way the lower link points locked too, nothing's left at B to push
// it, so nothing's changed, and both are said. Unlocked, it's turned. It was
// turned, locked, and nothing said.
TEST_CASE(prod_keeps_a_locked_plain_angle) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm(0.85, 0.4, 0.2);
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    std::vector<hConstraint> pointing;
    for(hEntity end : { arm.elbow, arm.tip }) {
        hConstraint hc = AddConstraint(Constraint::Type::ANGLE, {}, {}, arm.baseLine,
                                       end.request().entity(0), 0);
        Get(hc)->reference = true;
        Get(hc)->ModifyToSatisfy();
        pointing.push_back(hc);
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hConstraint upper = pointing[0], lower = pointing[1];
    CHECK_FALSE(Get(upper)->CanBePosed() || Get(upper)->HasAllPoses());
    CHECK_TRUE(SS.LockAgainstShaping({ upper }, true));
    double atB = MeasuredAt(upper, 1);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);

    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(Least(MarginsAlong(p.prod)) >= 0);
    CHECK_TRUE(fabs(MeasuredAt(upper, 1) - atB) < 1e-3);
    CHECK_TRUE(fabs(Get(arm.shoulderAngle)->poseValue[1] - shoulder[1]) < 1e-3);
    CHECK_TRUE(fabs(Get(arm.elbowAngle)->poseValue[1] - elbow[1]) > 0.1);
    SS.UndoUndo();
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);

    CHECK_TRUE(SS.LockAgainstShaping({ lower }, true));
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);
    std::string held = "B (locked dimensions: " + Get(upper)->DescriptionString() + ", " +
                       Get(lower)->DescriptionString() + ")";
    CHECK_TRUE(SS.prodBlocked.said.find(held) != std::string::npos);

    CHECK_TRUE(SS.LockAgainstShaping({ upper, lower }, false));
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(fabs(MeasuredAt(upper, 1) - atB) > 1e-3);
}

// Another rule, broken somewhere along the moves before the prod's dragged,
// is no worse after: broken by no more than it was at its worst, wherever it's
// broken along the moves now.
TEST_CASE(prod_keeps_the_broken_no_worse) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    // A second post, kept apart from too, that the tip goes through from B to
    // C, near C, nine tenths of the way: the shoulder at 87, the elbow at 12.
    double a1 = 87 * PI / 180, a2 = 99 * PI / 180;
    Vector at = Vector::From(10 * cos(a1) + 8 * cos(a2), 10 * sin(a1) + 8 * sin(a2), 0);
    hRequest other = Post(at, 0.6);
    hConstraint apart = Rule(Constraint::Type::OVERLAP_APART, arm.tip, other.entity(0), 0, false);
    std::vector<double> before = MarginsAlong(apart);
    CHECK_TRUE(Least(before) < -0.1);

    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(Least(MarginsAlong(p.prod)) >= 0);
    std::vector<double> after = MarginsAlong(apart);
    CHECK_TRUE(Least(after) >= Least(before) - 1e-3);
}

// What only measures stays within its limits all along the moves: of how
// far the tip reaches from the shoulder, which goes as the elbow does, the
// least or the most, whichever pushing the prod clear takes further past
// where it went before, limited to half as far, isn't taken past that.
TEST_CASE(prod_keeps_limits) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    hConstraint reach = AddConstraint(Constraint::Type::PT_PT_DISTANCE, arm.shoulder, arm.tip,
                                      {}, {}, 0);
    Get(reach)->reference = true;
    Get(reach)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Get(reach)->HasAllPoses());
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    struct Way {
        hConstraint c;
        bool        most;
        double      was, pushed;
    } ways[2] = { { reach, true }, { reach, false } };
    auto extreme = [&](const Way &w) {
        std::vector<double> v = ValuesAlong(w.c);
        if(w.most) return Most(v);
        for(double &x : v) x = -x;
        return -Most(v);
    };
    for(Way &w : ways) w.was = extreme(w);
    CHECK_TRUE(SS.PushProdsClear(hg));
    Way *furthest = NULL;
    for(Way &w : ways) {
        w.pushed = extreme(w);
        double past = w.most ? w.pushed - w.was : w.was - w.pushed;
        if(!furthest || past > (furthest->most ? furthest->pushed - furthest->was
                                               : furthest->was - furthest->pushed)) {
            furthest = &w;
        }
    }
    double past = furthest->most ? furthest->pushed - furthest->was
                                 : furthest->was - furthest->pushed;
    CHECK_TRUE(past > 0.1);
    SS.UndoUndo();

    double limit = (furthest->was + furthest->pushed) / 2;
    Constraint *c = Get(furthest->c);
    c->limits = furthest->most ? Constraint::LIMIT_MAX : Constraint::LIMIT_MIN;
    (furthest->most ? c->limitMax : c->limitMin) = limit;
    bool cleared = SS.PushProdsClear(hg);
    double now = extreme(*furthest);
    CHECK_TRUE(furthest->most ? now <= limit + 1e-6 : now >= limit - 1e-6);
    // Kept within it, cleared still, another way; or if there's none, not
    // changed at all.
    if(cleared) {
        CHECK_TRUE(Least(MarginsAlong(p.prod)) >= 0);
    } else {
        CHECK_EQ_EPS(now, furthest->was);
    }
}

// Where the moves are blended at B, a small post on the corner that the blend
// cuts, which the moves themselves keep clear of: the rule's broken in the
// blend, and so listed with the move to B; and as a prod, which pushes only
// the moves, it's said to be broken there still.
TEST_CASE(prod_broken_in_a_blend_is_found) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    // From B, back the way it came, the elbow bending on: a sharp corner at B,
    // which the blend cuts.
    Get(arm.shoulderAngle)->poseValue[2] = 35;
    Get(arm.elbowAngle)->poseValue[2] = 60;
    G()->poseTime[1] = 2;
    G()->poseTime[2] = 2;
    G()->poseBlend[1] = 1.5;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.posePreview.blendPaths.size() == 1);
    const std::vector<Vector> &blend = SS.posePreview.blendPaths[0];
    CHECK_TRUE(blend.size() > 4);
    // Where the blend goes furthest from the moves, as they go between their
    // steps too; and how far.
    const std::vector<Vector> &path = SS.posePreview.paths[0];
    auto apart = [&](Vector p) {
        double d = VERY_POSITIVE;
        for(size_t i = 1; i < path.size(); i++) {
            Vector a = path[i - 1], ab = path[i].Minus(a);
            double t = (ab.MagSquared() > 0) ? p.Minus(a).Dot(ab) / ab.MagSquared() : 0;
            t = max(0.0, min(1.0, t));
            d = min(d, p.Minus(a.Plus(ab.ScaledBy(t))).Magnitude());
        }
        return d;
    };
    Vector mid = blend[0];
    double d = 0;
    for(Vector p : blend) {
        if(apart(p) > d) {
            d = apart(p);
            mid = p;
        }
    }
    CHECK_TRUE(d > 0.05);
    hRequest post = Post(mid, d / 3);
    hConstraint rule = Rule(Constraint::Type::OVERLAP_APART, arm.tip, post.entity(0), 0, false);
    SS.UpdatePoseWalk();
    CHECK_TRUE(Least(MarginsAlong(rule)) > 0);
    const auto &past = SS.poseWalk.pastLimits;
    CHECK_TRUE(past.size() == 2 &&
               std::find(past[0].begin(), past[0].end(), rule) != past[0].end());
    CHECK_TRUE(SS.BlendsBreakingProds(hg).empty());
    Get(rule)->reshapesPoses = 1;
    std::vector<int> at = SS.BlendsBreakingProds(hg);
    CHECK_TRUE(at.size() == 1 && at[0] == 1);
}

// The arm driven by where its tip is, its joints free: the tip goes straight
// from pose to pose, and the elbow could be bent either way, a branch flip.
// A post on the way the elbow goes, everything hard, B locked as A and C are
// by default, can't be pushed clear; with the elbow bent the other way, in
// every pose, it's clear: that flip's found, and nothing's changed after, nor
// anything to undo.
TEST_CASE(prod_other_branch_found) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    for(hConstraint hc : { arm.tipX, arm.tipY }) {
        Get(hc)->poseFree &= ~((1 << 1) | (1 << 2));
    }
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) {
        Get(hc)->reference = true;
        Get(hc)->poseFree |= (1 << 1) | (1 << 2);
        Get(hc)->poseHeld &= ~((1 << 1) | (1 << 2));
    }
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.elbow);
    SS.TogglePosePreview(hg);
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.posePreview.paths.size() == 1);
    const std::vector<Vector> &path = SS.posePreview.paths[0];
    int mid = G()->PoseSteps() / 2 - SS.posePreview.firstStep;
    hRequest post = Post(path[mid], 0.5);
    hConstraint prod = Rule(Constraint::Type::OVERLAP_APART, arm.elbow, post.entity(0), 0.2, true);
    CHECK_TRUE(Least(MarginsAlong(prod)) < 0);
    std::vector<double> tipX = PoseValues(arm.tipX), elbow = PoseValues(arm.elbowAngle);
    // The tip, driving and moving, is soft at B by default.
    CHECK_TRUE(Get(arm.tipX)->SoftAtPose(1));
    SS.SetPoseLocked(hg, 1, true);

    CHECK_FALSE(SS.PushProdsClear(hg));
    int undoable = SS.undo.cnt;
    int flip = SS.FlipThatLetsProdsClear(hg);
    CHECK_TRUE(flip >= 0);
    CHECK_TRUE(PoseValues(arm.tipX) == tipX);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);
    CHECK_TRUE(SS.undo.cnt == undoable && SS.redo.cnt == 0);
    CHECK_TRUE(Least(MarginsAlong(prod)) < 0);
}

// A post, a prod, beside the way the tip goes half way from A to B, clear of
// it; and where it would be on it.
struct DraggedPost {
    Prodded p;
    hEntity centre;
    Vector  clear, on;
};

static DraggedPost PostToDrag() {
    DraggedPost d;
    d.p.arm = ThreePoses();
    double a1 = 45 * PI / 180, a2 = 82.5 * PI / 180;
    d.on = Vector::From(10 * cos(a1) + 8 * cos(a2), 10 * sin(a1) + 8 * sin(a2), 0)
               .Plus(Vector::From(0.3, 0, 0));
    d.clear = d.on.Plus(Vector::From(6, 0, 0));
    hRequest post = Post(d.clear, 1);
    d.centre = post.entity(1);
    d.p.prod = Rule(Constraint::Type::OVERLAP_APART, d.p.arm.tip, post.entity(0), 0.5, true);
    return d;
}

// The post dragged, as the mouse would, a step at a time, each step solved,
// then the poses reshaped, as each frame of a drag is.
static void DragPost(const DraggedPost &d, Vector to, int steps) {
    Vector from = SK.GetEntity(d.centre)->PointGetNum();
    for(int i = 1; i <= steps; i++) {
        SK.GetEntity(d.centre)->PointForceTo(from.Plus(to.Minus(from).ScaledBy((double)i / steps)));
        SS.MarkGroupDirty(SS.GW.activeGroup);
        // Walked at every step, not put off for as long as the last walk
        // took, which on a busy machine left what's checked a walk behind.
        SS.poseWalk.nextWalk = 0;
        SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
        SS.StepProdDrag();
    }
}

static void StartDrag(const DraggedPost &d) {
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    hEntity he = d.centre;
    SS.GW.pending.points.Add(&he);
    SS.UndoRemember();
    SS.StartProdDrag({ d.centre });
    // As long as each step takes, so that it's the same however fast, or
    // however busy the machine.
    SS.prodDrag.budget = 0;
}

// Dragged onto the way the tip goes, the post pushes the soft values at B,
// the moves kept clear of it at every step of the drag; dragged back, B goes
// back as it was; let go, B is taught as it's left, and one undo takes back
// both the drag and the poses.
TEST_CASE(prod_dragged_reshapes_live) {
    CHECK_LOAD("../poses/workplane.slvs");
    DraggedPost d = PostToDrag();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = d.p.arm;
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(Least(MarginsAlong(d.p.prod)) > 0);

    StartDrag(d);
    CHECK_TRUE(SS.prodDrag.active);
    Vector from = d.clear;
    for(int i = 1; i <= 12; i++) {
        DragPost(d, from.Plus(d.on.Minus(from).ScaledBy(i / 12.0)), 1);
        CHECK_TRUE(Least(MarginsAlong(d.p.prod)) >= 0);
    }
    CHECK_TRUE(SK.GetEntity(d.centre)->PointGetNum().Equals(d.on, 1e-6));
    std::vector<double> pushed = PoseValues(arm.shoulderAngle);
    CHECK_TRUE(fabs(pushed[1] - shoulder[1]) + fabs(PoseValues(arm.elbowAngle)[1] - elbow[1]) > 0.1);
    CHECK_TRUE(EXACT(pushed[0] == shoulder[0] && pushed[2] == shoulder[2]));

    // Back where it began: B as it was.
    DragPost(d, d.clear, 12);
    CHECK_TRUE(fabs(PoseValues(arm.shoulderAngle)[1] - shoulder[1]) < 1e-6);
    CHECK_TRUE(fabs(PoseValues(arm.elbowAngle)[1] - elbow[1]) < 1e-6);

    // And on again, and let go.
    DragPost(d, d.on, 12);
    SS.GW.ClearPending();
    CHECK_TRUE(!SS.prodDrag.active);
    CHECK_TRUE(!SS.prodPushed.empty());
    CHECK_TRUE(PoseValues(arm.shoulderAngle) != shoulder);
    CHECK_TRUE(Least(MarginsAlong(d.p.prod)) >= 0);
    SS.UndoUndo();
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);
    CHECK_TRUE(SK.GetEntity(d.centre)->PointGetNum().Equals(d.clear, 1e-6));
}

// With nothing soft, B locked as A and C are by default, the post dragged
// onto the way the tip goes stops where it would break the moves, as against
// a stop; and nothing's changed.
TEST_CASE(prod_dragged_stops_where_it_cant_push) {
    CHECK_LOAD("../poses/workplane.slvs");
    DraggedPost d = PostToDrag();
    const Arm &arm = d.p.arm;
    SS.SetPoseLocked(SS.GW.activeGroup, 1, true);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle);
    StartDrag(d);
    CHECK_TRUE(SS.prodDrag.active);
    Vector from = d.clear;
    for(int i = 1; i <= 12; i++) {
        DragPost(d, from.Plus(d.on.Minus(from).ScaledBy(i / 12.0)), 1);
        CHECK_TRUE(Least(MarginsAlong(d.p.prod)) >= 0);
    }
    Vector at = SK.GetEntity(d.centre)->PointGetNum();
    CHECK_TRUE(!at.Equals(d.on, 0.5));
    SS.GW.ClearPending();
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
}

// The post's centre held by its distances from the line through the shoulder,
// across, and from the base line, not where it's dragged: the first of those.
static hConstraint PostHeldByDistances(const DraggedPost &d) {
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = d.p.arm;
    // Where the post is across, from the line through the shoulder.
    hEntity across = Entity::NO_ENTITY;
    for(const Entity &e : SK.entity) {
        if(e.group == hg && e.type == Entity::Type::LINE_SEGMENT &&
           SK.GetEntity(e.point[0])->PointGetNum().Equals(Vector::From(0, -5, 0))) {
            across = e.h;
        }
    }
    if(across.v == 0) return {};
    // The post's centre held by its distance from that line, not where dragged.
    for(Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::WHERE_DRAGGED && c.ptA == d.centre) c.tag = 1;
        else c.tag = 0;
    }
    SK.constraint.RemoveTagged();
    hConstraint x = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, d.centre, {}, across, {},
                                  d.clear.x);
    hConstraint y = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, d.centre, {}, arm.baseLine,
                                  {}, d.clear.y);
    Get(x)->ModifyToSatisfy();
    Get(y)->ModifyToSatisfy();
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return x;
}

// A value typed that moves the post onto the way the tip goes pushes the
// soft values at B, as once dragging would.
TEST_CASE(prod_moved_by_a_value_typed_pushes) {
    CHECK_LOAD("../poses/workplane.slvs");
    DraggedPost d = PostToDrag();
    const Arm &arm = d.p.arm;
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    hConstraint x = PostHeldByDistances(d);
    CHECK_TRUE(x.v != 0);
    CHECK_TRUE(G()->IsSolvedOkay());
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle);
    CHECK_TRUE(Least(MarginsAlong(d.p.prod)) > 0);
    StubUndoMenus();
    double was = Get(x)->valA;
    CHECK_TRUE(Get(x)->ApplyEditedValue(ssprintf("%.6f", (was < 0 ? -1 : 1) * d.on.x)));
    SS.GenerateAll();
    SS.PushProdsAfterEdit(x);
    CHECK_TRUE(PoseValues(arm.shoulderAngle) != shoulder);
    CHECK_TRUE(Least(MarginsAlong(d.p.prod)) >= 0);
}

// Stepped there by its spinners, the same, with nothing more done: the step
// pushes as typing does. It didn't, and the prod was left broken.
TEST_CASE(prod_moved_by_a_value_stepped_pushes) {
    CHECK_LOAD("../poses/workplane.slvs");
    DraggedPost d = PostToDrag();
    const Arm &arm = d.p.arm;
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    hConstraint x = PostHeldByDistances(d);
    CHECK_TRUE(x.v != 0);
    CHECK_TRUE(G()->IsSolvedOkay());
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle);
    StubUndoMenus();
    // One step of the spinners, so far.
    double was = fabs(Get(x)->valA), nudgeWas = SS.nudgeLength;
    SS.nudgeLength = fabs(fabs(d.on.x) - was);
    CHECK_TRUE(Get(x)->Nudge(fabs(d.on.x) > was ? 1 : -1));
    SS.nudgeLength = nudgeWas;
    SS.GenerateAll();
    CHECK_TRUE(fabs(fabs(Get(x)->valA) - fabs(d.on.x)) < 1e-6);
    CHECK_TRUE(PoseValues(arm.shoulderAngle) != shoulder);
    CHECK_TRUE(Least(MarginsAlong(d.p.prod)) >= 0);
}

static bool Has(const std::vector<hConstraint> &list, hConstraint hc) {
    return std::find(list.begin(), list.end(), hc) != list.end();
}

// A loop of lines, each fixed where it is, round the corners given; its first.
static hEntity FixedLoop(const std::vector<Vector> &corners) {
    hEntity first;
    for(size_t i = 0; i < corners.size(); i++) {
        hRequest hr = AddLine(corners[i], corners[(i + 1) % corners.size()]);
        for(int e : { 1, 2 }) Fix(hr.entity(e));
        if(i == 0) first = hr.entity(0);
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return first;
}

// At each step from the first pose to the last, as the walk shows it, with
// the tip's path previewed: past a limit, or a rule broken, as x; else a dot.
static std::string FlagsAlong(const Arm &arm) {
    hGroup hg = SS.GW.activeGroup;
    if(SS.posePreview.group != hg) {
        SS.GW.ClearSelection();
        SS.GW.MakeSelected(arm.tip);
        SS.TogglePosePreview(hg);
    }
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    std::string s;
    int last = (G()->PoseCount() - 1) * G()->PoseSteps();
    for(int k = 0; k <= last; k++) {
        int j = k - SS.posePreview.firstStep;
        bool past = j >= 0 && j < (int)SS.posePreview.flags.size() &&
                    SS.posePreview.flags[j] == SolveSpaceUI::POSE_SAMPLE_PAST_LIMIT;
        s += past ? 'x' : '.';
    }
    return s;
}

// Half way from A to B, and the next step: where the tip is at each, the
// middle between them, how far apart they are, and the way across, square to
// that, away from the shoulder.
struct StepsBetween {
    int    k;
    Vector p, q, mid, along, across;
    double apart;
};
static StepsBetween HalfWay() {
    StepsBetween b;
    int steps = G()->PoseSteps();
    b.k = steps / 2;
    b.p = TipAt((double)b.k / steps);
    b.q = TipAt((double)(b.k + 1) / steps);
    b.mid = b.p.Plus(b.q).ScaledBy(0.5);
    b.apart = b.q.Minus(b.p).Magnitude();
    b.along = b.q.Minus(b.p).WithMagnitude(1);
    b.across = Vector::From(b.along.y, -b.along.x, 0);
    if(b.across.Dot(b.mid) < 0) b.across = b.across.ScaledBy(-1);
    return b;
}

// Kept apart all along, between the steps too: a post that the tip goes
// through between two steps of the moves, too small to come near it at
// either. Each step on its own keeps apart from it, by a third of the way
// between them; but the step after, as the walk comes to it, is shown
// broken, in that move, and keeps to it no more than the tip goes into it.
TEST_CASE(between_steps_post_gone_through) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    int last = 2 * G()->PoseSteps();
    StepsBetween b = HalfWay();
    double r = b.apart / 6;
    hRequest post = Post(b.mid.Plus(b.across.ScaledBy(0.3 * r)), r);
    hConstraint rule = Rule(Constraint::Type::OVERLAP_APART, arm.tip, post.entity(0), 0, false);
    for(int k : { b.k, b.k + 1 }) {
        CHECK_TRUE(SS.MovePoseTo(hg, (double)k / G()->PoseSteps()));
        CHECK_TRUE(SS.OverlapMargin(*Get(rule)) > b.apart / 4);
    }
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    std::vector<double> m = MarginsAlong(rule);
    CHECK_TRUE((int)m.size() == last + 1);
    for(int k = 0; k <= last; k++) {
        if(k == b.k + 1) {
            CHECK_TRUE(m[k] < -0.6 * r && m[k] > -0.8 * r);
        } else {
            CHECK_TRUE(m[k] > b.apart / 4);
        }
    }
    std::string flags(last + 1, '.');
    flags[b.k + 1] = 'x';
    CHECK_EQ_STR(FlagsAlong(arm), flags);
    CHECK_TRUE(Has(SS.poseWalk.pastLimits[0], rule) && !Has(SS.poseWalk.pastLimits[1], rule));
}

// And a post as small, as far along, but well clear of where the tip goes:
// kept to all along, nothing shown broken.
TEST_CASE(between_steps_post_well_clear) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    int last = 2 * G()->PoseSteps();
    StepsBetween b = HalfWay();
    double r = b.apart / 6;
    hRequest post = Post(b.mid.Plus(b.across.ScaledBy(2 * b.apart)), r);
    hConstraint rule = Rule(Constraint::Type::OVERLAP_APART, arm.tip, post.entity(0), 0, false);
    std::vector<double> m = MarginsAlong(rule);
    CHECK_TRUE(Least(m) > b.apart);
    CHECK_EQ_STR(FlagsAlong(arm), std::string(last + 1, '.'));
    CHECK_TRUE(!Has(SS.poseWalk.pastLimits[0], rule) && !Has(SS.poseWalk.pastLimits[1], rule));
}

// Kept inside all along: a region whose edge comes in, as a notch, a little
// across where the tip goes between two steps, but near neither; the tip at
// every step inside it, by more than a tenth of the way between them, but
// between those two, out of it, into the notch, which the step after shows.
TEST_CASE(between_steps_inside_gone_out_of) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    int last = 2 * G()->PoseSteps();
    StepsBetween b = HalfWay();
    auto at = [&](double along, double across) {
        return b.mid.Plus(b.along.ScaledBy(along)).Plus(b.across.ScaledBy(across));
    };
    // A square much bigger than the arm's reach, but for its side away from
    // the shoulder, which comes in, either side, to a point just past half way
    // between the steps.
    hEntity region = FixedLoop({ at(-1.5, 1.5), at(0, -0.05), at(1.5, 1.5), at(40, 1.5),
                                 at(40, -40), at(-40, -40), at(-40, 1.5) });
    hConstraint rule = Rule(Constraint::Type::OVERLAP_INSIDE, arm.tip, region, 0, false);
    std::vector<double> m = MarginsAlong(rule);
    for(int k = 0; k <= last; k++) {
        if(k == b.k + 1) {
            CHECK_TRUE(m[k] < -0.02);
        } else {
            CHECK_TRUE(m[k] > b.apart / 10);
        }
    }
    std::string flags(last + 1, '.');
    flags[b.k + 1] = 'x';
    CHECK_EQ_STR(FlagsAlong(arm), flags);
}

// A prod that the moves break only between two steps, as a post the tip goes
// through between them: pushed clear, by the soft values at B, all the way,
// between the steps too.
TEST_CASE(prod_pushed_clear_between_steps) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    StepsBetween b = HalfWay();
    double r = b.apart / 6;
    hRequest post = Post(b.mid.Plus(b.across.ScaledBy(0.3 * r)), r);
    hConstraint prod = Rule(Constraint::Type::OVERLAP_APART, arm.tip, post.entity(0), 0, true);
    CHECK_TRUE(Least(MarginsAlong(prod)) < -0.5 * r);
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(Least(MarginsAlong(prod)) >= 0);
    CHECK_TRUE(PoseValues(arm.shoulderAngle) != shoulder || PoseValues(arm.elbowAngle) != elbow);
}

// Whether each pose is locked: l or u, as by default; L or U, as chosen.
static std::string LocksAt() {
    std::string s;
    for(int i = 0; i < G()->PoseCount(); i++) {
        char c = G()->PoseLocked(i) ? 'l' : 'u';
        s += (G()->PoseLockChosen(i) >= 0) ? (char)toupper(c) : c;
    }
    return s;
}

// By default the first and last poses are locked, with nothing chosen: there,
// everything's hard, though the joints would be soft by their own default.
// Elsewhere, the joints are soft, and what only measures; the links' lengths,
// the same at every pose, are hard, even where nothing's locked.
TEST_CASE(pose_locks_by_default_the_first_and_last) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    CHECK_EQ_STR(LocksAt(), "lul");
    CHECK_TRUE(G()->poseLockOn == 0 && G()->poseLockOff == 0);
    for(int i : { 0, 2 }) {
        CHECK_TRUE(G()->PoseLockedByDefault(i) && G()->PoseLockChosen(i) < 0);
        CHECK_TRUE(Get(arm.shoulderAngle)->SoftAtPoseByDefault(i));
        CHECK_TRUE(!Get(arm.shoulderAngle)->SoftAtPoseUnchosen(i));
        CHECK_TRUE(!Get(arm.shoulderAngle)->SoftAtPose(i));
    }
    CHECK_TRUE(!G()->PoseLockedByDefault(1) && Get(arm.shoulderAngle)->SoftAtPoseUnchosen(1));
    CHECK_EQ_STR(SoftAt(arm), "hsh hsh hhh hhh hsh hsh ");

    // Both ends unlocked, as chosen: soft there too, as by their own default.
    SS.SetPoseLocked(hg, 0, false);
    SS.SetPoseLocked(hg, 2, false);
    CHECK_EQ_STR(LocksAt(), "UuU");
    CHECK_TRUE(G()->poseLockOn == 0 && G()->poseLockOff == 5);
    CHECK_EQ_STR(SoftAt(arm), "sss sss hhh hhh sss sss ");
    // Locked again, the default again, as if never chosen.
    SS.SetPoseLocked(hg, 2, true);
    CHECK_EQ_STR(LocksAt(), "Uul");
    CHECK_TRUE(G()->poseLockOn == 0 && G()->poseLockOff == 1);
    // And B locked, as chosen: hard at every pose but A.
    SS.SetPoseLocked(hg, 1, true);
    CHECK_EQ_STR(LocksAt(), "ULl");
    CHECK_TRUE(G()->poseLockOn == 2);
    CHECK_EQ_STR(SoftAt(arm), "shh shh hhh hhh shh shh ");
    // Undone, one at a time.
    SS.UndoUndo();
    CHECK_EQ_STR(LocksAt(), "Uul");
    SS.UndoUndo();
    CHECK_EQ_STR(LocksAt(), "UuU");
}

// A soft tick by hand beats the lock a pose has by default, as the first or
// last. But a lock chosen beats every tick at the pose, which can't then be
// changed; unlocked, they're as they were.
TEST_CASE(pose_lock_and_ticks_by_hand) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    // At A, locked by default, the shoulder ticked soft, but not the elbow.
    SS.SetPoseSoft(arm.shoulderAngle, 0, true);
    CHECK_TRUE(Get(arm.shoulderAngle)->SoftAtPose(0) && Get(arm.shoulderAngle)->poseSoftOn == 1);
    CHECK_TRUE(!Get(arm.elbowAngle)->SoftAtPose(0));
    // At B, the tip's x chosen to define it, and so hard by default, ticked
    // soft.
    SS.SetPoseDefines(arm.tipX, 1, true);
    CHECK_TRUE(!Get(arm.tipX)->SoftAtPose(1));
    SS.SetPoseSoft(arm.tipX, 1, true);
    CHECK_TRUE(Get(arm.tipX)->SoftAtPose(1) && Get(arm.tipX)->poseSoftOn == 2);

    // B locked: everything there hard, ticked or not.
    SS.SetPoseLocked(hg, 1, true);
    CHECK_EQ_STR(LocksAt(), "lLl");
    CHECK_TRUE(G()->poseLockOn == 2 && G()->poseLockOff == 0);
    CHECK_TRUE(!Get(arm.tipX)->SoftAtPose(1));
    CHECK_TRUE(!Get(arm.shoulderAngle)->SoftAtPose(1) && !Get(arm.elbowAngle)->SoftAtPose(1));
    CHECK_TRUE(Get(arm.shoulderAngle)->SoftAtPose(0));
    // Nor can anything there be ticked now, either way.
    int undoable = SS.undo.cnt;
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    SS.SetPoseSoft(arm.tipX, 1, false);
    CHECK_TRUE(SS.undo.cnt == undoable);
    CHECK_TRUE(Get(arm.tipX)->poseSoftOn == 2 && Get(arm.tipX)->poseSoftOff == 0);
    CHECK_TRUE(Get(arm.elbowAngle)->poseSoftOn == 0 && Get(arm.elbowAngle)->poseSoftOff == 0);

    // Unlocked, as ticked, and as by default.
    SS.SetPoseLocked(hg, 1, false);
    CHECK_EQ_STR(LocksAt(), "lul");
    CHECK_TRUE(G()->poseLockOn == 0 && G()->poseLockOff == 0);
    CHECK_TRUE(Get(arm.tipX)->SoftAtPose(1));
    CHECK_TRUE(Get(arm.shoulderAngle)->SoftAtPose(1) && Get(arm.elbowAngle)->SoftAtPose(1));
    // Undone, locked again; and again, as before it was.
    SS.UndoUndo();
    CHECK_EQ_STR(LocksAt(), "lLl");
    CHECK_TRUE(!Get(arm.tipX)->SoftAtPose(1));
    SS.UndoUndo();
    CHECK_EQ_STR(LocksAt(), "lul");
    CHECK_TRUE(Get(arm.tipX)->SoftAtPose(1));
}

// The arm taught at two poses, A and B, by its joints, in pose mode.
static Arm TwoPoses() {
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 30);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    return arm;
}

// With just two poses, each is the first or the last, and so locked: a prod
// can push nothing, till one's unlocked; then it pushes that one's joints, and
// the other's are as they were.
TEST_CASE(pose_locks_of_two_poses) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = TwoPoses();
    hGroup hg = SS.GW.activeGroup;
    hRequest post = Post(TipAt(0.85).Plus(Vector::From(0.12, 0, 0)), 0.4);
    hConstraint prod = Rule(Constraint::Type::OVERLAP_APART, arm.tip, post.entity(0), 0.2, true);
    CHECK_EQ_STR(LocksAt(), "ll");
    CHECK_TRUE(Least(MarginsAlong(prod)) < -0.2);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);

    SS.SetPoseLocked(hg, 1, false);
    CHECK_EQ_STR(LocksAt(), "lU");
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(Least(MarginsAlong(prod)) >= 0);
    std::vector<double> shoulderNow = PoseValues(arm.shoulderAngle),
                        elbowNow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(EXACT(shoulderNow[0] == shoulder[0] && elbowNow[0] == elbow[0]));
    CHECK_TRUE(fabs(shoulderNow[1] - shoulder[1]) + fabs(elbowNow[1] - elbow[1]) > 0.1);
}

// Of poses linked, the same position used again, chosen at the first of them,
// and shown at all; locked by default if any of them is the first or last.
// And unlinked, or the first of them deleted, it's as it was, at each.
TEST_CASE(pose_locks_of_linked_poses) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    // B linked to A, the first: locked by default, as A is. Unlocked at B,
    // that's chosen at A, and both are.
    CHECK_TRUE(SS.LinkPose(hg, 1, 0));
    CHECK_EQ_STR(LocksAt(), "lll");
    CHECK_TRUE(G()->PoseLockedByDefault(1));
    SS.SetPoseLocked(hg, 1, false);
    CHECK_EQ_STR(LocksAt(), "UUl");
    CHECK_TRUE(G()->poseLockOn == 0 && G()->poseLockOff == 1);
    CHECK_TRUE(Get(arm.shoulderAngle)->SoftAtPose(0) && Get(arm.shoulderAngle)->SoftAtPose(1));
    SS.UndoUndo();
    SS.UndoUndo();
    CHECK_EQ_STR(LocksAt(), "lul");
    CHECK_TRUE(!G()->PoseIsLinked(1));

    // A pose put in after B, where the group is, and linked to B: both
    // between the first and the last, and so unlocked by default. Locked at
    // the one put in, it's chosen at B, and both are.
    SS.InsertPose(hg, 1);
    CHECK_EQ_STR(LocksAt(), "luul");
    CHECK_TRUE(SS.LinkPose(hg, 2, 1));
    CHECK_EQ_STR(LocksAt(), "luul");
    SS.SetPoseLocked(hg, 2, true);
    CHECK_EQ_STR(LocksAt(), "lLLl");
    CHECK_TRUE(G()->poseLockOn == 2 && G()->poseLockOff == 0);
    CHECK_TRUE(!Get(arm.shoulderAngle)->SoftAtPose(1) && !Get(arm.shoulderAngle)->SoftAtPose(2));
    // Unlinked, it's locked still, as it was, as chosen of its own.
    SS.UnlinkPose(hg, 2);
    CHECK_EQ_STR(LocksAt(), "lLLl");
    CHECK_TRUE(G()->poseLockOn == 6);
    // Unlocked of its own, then linked again, as B; and B deleted, it's the
    // first of those linked no more, and has B's lock.
    SS.SetPoseLocked(hg, 2, false);
    CHECK_EQ_STR(LocksAt(), "lLul");
    CHECK_TRUE(SS.LinkPose(hg, 2, 1));
    CHECK_EQ_STR(LocksAt(), "lLLl");
    SS.DeletePose(hg, 1);
    CHECK_EQ_STR(LocksAt(), "lLl");
    CHECK_TRUE(G()->poseLockOn == 2 && G()->poseLockOff == 0);
}

// A pose put in, or deleted, takes its lock with it, as what's chosen at it;
// and by default the first and last are locked, whichever they are now.
TEST_CASE(pose_locks_through_poses_put_in_and_deleted) {
    CHECK_LOAD("../poses/workplane.slvs");
    ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseLocked(hg, 1, true);
    SS.SetPoseLocked(hg, 2, false);
    CHECK_EQ_STR(LocksAt(), "lLU");
    // One after C: the last now, locked by default; and C, between, unlocked
    // as chosen.
    SS.InsertPose(hg, 2);
    CHECK_EQ_STR(LocksAt(), "lLUl");
    CHECK_TRUE(G()->poseLockOn == 2 && G()->poseLockOff == 4);
    // And one after A.
    SS.InsertPose(hg, 0);
    CHECK_EQ_STR(LocksAt(), "luLUl");
    CHECK_TRUE(G()->poseLockOn == 4 && G()->poseLockOff == 8);
    // A deleted: the one put in after it the first now, locked by default.
    SS.DeletePose(hg, 0);
    CHECK_EQ_STR(LocksAt(), "lLUl");
    CHECK_TRUE(G()->poseLockOn == 2 && G()->poseLockOff == 4);
    // The last deleted: C the last now, but unlocked as chosen.
    SS.DeletePose(hg, 3);
    CHECK_EQ_STR(LocksAt(), "lLU");
    SS.UndoUndo();
    CHECK_EQ_STR(LocksAt(), "lLUl");
}

// Saved and loaded again, the locks chosen, the group's own and each motion
// set's, which has its own, as it has its own poses: each written on the line
// of which poses it has, after them, which is all that a version from before
// reads. A file without any doesn't mention them.
TEST_CASE(pose_locks_saved_and_of_each_motion_set) {
    CHECK_LOAD("../poses/workplane.slvs");
    ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    Platform::Path path = helper->GetAssetPath(__FILE__, "locks.slvs", "out");
    std::string data;
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(ReadFile(path, &data));
    CHECK_TRUE(data.find("poseLock") == std::string::npos);

    SS.SetPoseLocked(hg, 1, true);
    SS.SetPoseLocked(hg, 2, false);
    CHECK_EQ_STR(LocksAt(), "lLU");
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    CHECK_EQ_STR(LocksAt(), "lLU");
    SS.SetPoseLocked(hg, 1, false);
    SS.SetPoseLocked(hg, 0, false);
    CHECK_EQ_STR(LocksAt(), "UuU");
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    CHECK_EQ_STR(LocksAt(), "lLU");

    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(ReadFile(path, &data));
    CHECK_TRUE(data.find("Group.poseLockOn=2\n") != std::string::npos);
    CHECK_TRUE(data.find("Group.poseLockOff=4\n") != std::string::npos);
    CHECK_TRUE(data.find("MotionSet.posesTaught=7 2 4\n") != std::string::npos);
    CHECK_TRUE(data.find("MotionSet.posesTaught=7 0 5\n") != std::string::npos);
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_EQ_STR(LocksAt(), "lLU");
    CHECK_TRUE(SS.SwitchMotionSet(SS.GW.activeGroup, 1));
    CHECK_EQ_STR(LocksAt(), "UuU");
    CHECK_TRUE(SS.SwitchMotionSet(SS.GW.activeGroup, 0));
    CHECK_EQ_STR(LocksAt(), "lLU");
}

// With the defaults alone, nothing ticked: a post on the way from A to B is
// pushed clear by B's joints, and nothing else changes, A's nor C's, nor the
// links' lengths, exactly. With B locked too, it can't be, and nothing's
// changed.
TEST_CASE(prod_pushed_clear_by_the_defaults) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    CHECK_TRUE(Least(MarginsAlong(p.prod)) < -0.5);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle),
                        upper = PoseValues(arm.upperLength),
                        lower = PoseValues(arm.lowerLength);
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(Least(MarginsAlong(p.prod)) >= 0);
    std::vector<double> shoulderNow = PoseValues(arm.shoulderAngle),
                        elbowNow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(EXACT(shoulderNow[0] == shoulder[0] && shoulderNow[2] == shoulder[2]));
    CHECK_TRUE(EXACT(elbowNow[0] == elbow[0] && elbowNow[2] == elbow[2]));
    CHECK_TRUE(PoseValues(arm.upperLength) == upper);
    CHECK_TRUE(PoseValues(arm.lowerLength) == lower);
    CHECK_TRUE(fabs(shoulderNow[1] - shoulder[1]) + fabs(elbowNow[1] - elbow[1]) > 0.1);

    SS.UndoUndo();
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    SS.SetPoseLocked(hg, 1, true);
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);
    CHECK_TRUE(PoseValues(arm.upperLength) == upper);
    CHECK_TRUE(PoseValues(arm.lowerLength) == lower);
}

// How long a whole walk of the moves takes, the least of many, with rules
// along it, run only with WALK_TIMING set: the arm, with the tip kept apart
// from a post, kept inside the region with a notch, and its lower link kept
// apart from a polygon of many sides near where it goes; and a file's, if
// POSE_PLAY_FILE names one.
TEST_CASE(walk_timing) {
    if(!getenv("WALK_TIMING")) return;
    auto leastOf = [](int times) {
        double least = VERY_POSITIVE;
        for(int i = 0; i < times; i++) {
            auto t0 = std::chrono::steady_clock::now();
            SolveSpaceUI::PoseWalkResult r;
            SS.WalkPoseWith(SS.GW.activeGroup, {}, &r);
            least = min(least, std::chrono::duration<double, std::milli>(
                                   std::chrono::steady_clock::now() - t0).count());
        }
        return least;
    };
    for(int c = 0; c < 4; c++) {
        CHECK_LOAD("../poses/workplane.slvs");
        Arm arm = ThreePoses();
        StepsBetween b = HalfWay();
        const char *what = "the arm, no rules";
        if(c == 1) {
            hRequest post = Post(b.mid.Plus(b.across.ScaledBy(1)), 0.5);
            Rule(Constraint::Type::OVERLAP_APART, arm.tip, post.entity(0), 0.2, false);
            what = "the tip apart from a post";
        } else if(c == 2) {
            auto at = [&](double along, double across) {
                return b.mid.Plus(b.along.ScaledBy(along)).Plus(b.across.ScaledBy(across));
            };
            hEntity region = FixedLoop({ at(-1.5, 1.5), at(0, 0.5), at(1.5, 1.5), at(40, 1.5),
                                         at(40, -40), at(-40, -40), at(-40, 1.5) });
            Rule(Constraint::Type::OVERLAP_INSIDE, arm.tip, region, 0, false);
            what = "the tip inside a region with a notch";
        } else if(c == 3) {
            std::vector<Vector> corners;
            for(int i = 0; i < 100; i++) {
                double t = 2 * PI * i / 100;
                corners.push_back(b.mid.Plus(b.across.ScaledBy(5)).Plus(
                    Vector::From(4 * cos(t), 4 * sin(t), 0)));
            }
            hEntity polygon = FixedLoop(corners);
            hEntity lower = {};
            for(const Entity &e : SK.entity) {
                if(e.type == Entity::Type::LINE_SEGMENT && e.point[1] == arm.tip) lower = e.h;
            }
            Rule(Constraint::Type::OVERLAP_APART, lower, polygon, 0.2, false);
            what = "the lower link apart from a 100-gon";
        }
        leastOf(3);
        fprintf(stderr, "%s: a walk %.3f ms\n", what, leastOf(40));
    }
    if(const char *file = getenv("POSE_PLAY_FILE")) {
        StubUndoMenus();
        CHECK_TRUE(SS.LoadFromFile(Platform::Path::From(file)));
        SS.AfterNewFile();
        for(Group &g : SK.group) {
            if(g.poseMode) SS.GW.activeGroup = g.h;
        }
        leastOf(3);
        fprintf(stderr, "%s: a walk %.3f ms\n", file, leastOf(40));
    }
}

// How long pushing a prod clear takes, and how many walks of the moves, run
// only with PROD_TIMING set: for each of the cases above.
TEST_CASE(prod_timing) {
    if(!getenv("PROD_TIMING")) return;
    struct Case {
        const char *name;
        double      u, r, margin;
        bool        shoulder, elbow;
    } cases[] = {
        { "both joints soft at B, post half way", 0.5, 1, 0.5, true, true },
        { "the elbow soft at B, post near B", 0.85, 0.4, 0.2, false, true },
        { "the shoulder soft at B, which can't", 0.85, 0.4, 0.2, true, false },
    };
    for(const Case &cs : cases) {
        for(int run = 0; run < 3; run++) {
            CHECK_LOAD("../poses/workplane.slvs");
            Prodded p = ProddedArm(cs.u, cs.r, cs.margin);
            hGroup hg = SS.GW.activeGroup;
            SS.SetPoseSoft(p.arm.shoulderAngle, 1, cs.shoulder);
            SS.SetPoseSoft(p.arm.elbowAngle, 1, cs.elbow);
            auto t0 = std::chrono::steady_clock::now();
            SolveSpaceUI::PoseReshape pr;
            SS.StartPoseReshape(hg, &pr);
            bool cleared = SS.StepPoseReshape(&pr);
            double ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0).count();
            auto w0 = std::chrono::steady_clock::now();
            MarginsAlong(p.prod);
            double walkMs = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - w0).count();
            fprintf(stderr, "%s: %s, %.1f ms, %d walks, %d rounds; a walk %.2f ms\n", cs.name,
                    cleared ? "cleared" : "not cleared", ms, pr.walks, pr.rounds, walkMs);
        }
    }
    // And a drag, each of its steps: the solve there, and then the poses.
    for(int run = 0; run < 3; run++) {
        CHECK_LOAD("../poses/workplane.slvs");
        DraggedPost d = PostToDrag();
        SS.SetPoseSoft(d.p.arm.shoulderAngle, 1, true);
        SS.SetPoseSoft(d.p.arm.elbowAngle, 1, true);
        StartDrag(d);
        double most = 0, total = 0;
        int frames = 24;
        Vector from = d.clear;
        for(int i = 1; i <= frames; i++) {
            auto t0 = std::chrono::steady_clock::now();
            DragPost(d, from.Plus(d.on.Minus(from).ScaledBy((double)i / frames)), 1);
            double ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0).count();
            most = max(most, ms);
            total += ms;
        }
        SS.GW.ClearPending();
        fprintf(stderr, "dragged onto the moves, %d steps: %.1f ms a step, the longest %.1f ms\n",
                frames, total / frames, most);
    }
}
