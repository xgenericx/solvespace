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

// With just the shoulder soft at B, the change is the least that keeps it:
// less, and it's broken somewhere along the moves.
TEST_CASE(prod_changes_the_least) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm(0.85, 0.4, 0.2);
    hGroup hg = SS.GW.activeGroup;
    hConstraint elbow = p.arm.elbowAngle;
    SS.SetPoseSoft(elbow, 1, true);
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

// With just the shoulder soft at B, that post can't be pushed clear: turning
// the shoulder at B only slides where the tip goes through it along the moves,
// since how far the tip is from the shoulder at each step is the elbow's,
// which it passes either way.
TEST_CASE(prod_only_slides_along_with_the_shoulder) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm(0.85, 0.4, 0.2);
    hGroup hg = SS.GW.activeGroup;
    hConstraint shoulder = p.arm.shoulderAngle;
    SS.SetPoseSoft(shoulder, 1, true);
    double was = Get(shoulder)->poseValue[1];
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(EXACT(Get(shoulder)->poseValue[1] == was));
}

// It can't be pushed clear by what's hard: everything hard, as by default;
// or the joints soft at B but where the tip is there hard, which a two-link
// arm can't keep but by bending as it does. Nothing's changed then.
TEST_CASE(prod_cant_push_what_is_hard) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);

    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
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

// A pose linked to another changes with it: C the same as A, both soft, the
// post on the way from A to B, and B hard.
TEST_CASE(prod_moves_linked_poses_together) {
    CHECK_LOAD("../poses/workplane.slvs");
    Prodded p = ProddedArm();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = p.arm;
    CHECK_TRUE(SS.LinkPose(hg, 2, 0));
    SS.SetPoseSoft(arm.shoulderAngle, 0, true);
    SS.SetPoseSoft(arm.elbowAngle, 0, true);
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
            if(cs.shoulder) SS.SetPoseSoft(p.arm.shoulderAngle, 1, true);
            if(cs.elbow) SS.SetPoseSoft(p.arm.elbowAngle, 1, true);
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
}
