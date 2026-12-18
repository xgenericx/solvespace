#include "solvespace.h"

#include "harness.h"

// Pins: at a pose, a point held where it is, or a line where it starts and the
// way it points; kept by a prod as it reshapes the poses, and dragged, pulling
// the pose after it.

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

static void RemoveTheTwoLines() {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

// A joint angle from one line to the next.
static hConstraint Joint(hEntity from, hEntity to) {
    hConstraint hc = AddConstraint(Constraint::Type::ANGLE, {}, {}, from, to, 0);
    Get(hc)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ hc }, Command::JOINT_ANGLE);
    return hc;
}

// Where the tip is, in x and y, as reference dimensions, from a line along x
// and one along y, each fixed.
static void TipMeasured(hEntity tip, hEntity baseLine, hConstraint *tipX, hConstraint *tipY) {
    hRequest across = AddLine(Vector::From(0, -5, 0), Vector::From(0, 5, 0));
    for(int i : { 1, 2 }) Fix(across.entity(i));
    *tipY = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, tip, {}, baseLine, {}, 0);
    *tipX = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, tip, {}, across.entity(0), {}, 0);
    for(hConstraint hc : { *tipX, *tipY }) {
        Get(hc)->reference = true;
        Get(hc)->ModifyToSatisfy();
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

namespace {
// A planar arm, as the prods' tests have: a fixed base line along x to the
// shoulder at the origin, then two links, each with a length, and at each
// joint a joint angle; and where its tip is, measured.
struct Arm {
    hEntity shoulder, elbow, tip, baseLine, lower;
    hConstraint shoulderAngle, elbowAngle, upperLength, lowerLength;
    hConstraint tipX, tipY;
};
}

static Arm MakeArm(double shoulderDegrees, double elbowDegrees, double upper, double lower) {
    RemoveTheTwoLines();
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
    arm.lower = link2.entity(0);
    arm.baseLine = base.entity(0);
    for(int i : { 1, 2 }) Fix(base.entity(i));
    Constraint::ConstrainCoincident(base.entity(2), link1.entity(1));
    Constraint::ConstrainCoincident(link1.entity(2), link2.entity(1));
    arm.upperLength = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                    link1.entity(1), link1.entity(2), {}, {}, upper);
    arm.lowerLength = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                    link2.entity(1), link2.entity(2), {}, {}, lower);
    arm.shoulderAngle = Joint(base.entity(0), link1.entity(0));
    arm.elbowAngle = Joint(link1.entity(0), link2.entity(0));
    TipMeasured(arm.tip, arm.baseLine, &arm.tipX, &arm.tipY);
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

// And with three links, of lengths 8, 7 and 6, the shoulder, elbow and wrist
// each a joint; the middle link the line from the elbow to the wrist.
struct Arm3 {
    hEntity elbow, wrist, tip, middle, baseLine;
    hConstraint joint[3], length[3];
    hConstraint tipX, tipY;
};
static const double LINK[3] = { 8, 7, 6 };

static Arm3 MakeArm3(const double degrees[3]) {
    RemoveTheTwoLines();
    Arm3 arm = {};
    hRequest base = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0));
    for(int i : { 1, 2 }) Fix(base.entity(i));
    arm.baseLine = base.entity(0);
    Vector at = Vector::From(0, 0, 0);
    double a = 0;
    hRequest links[3];
    for(int i = 0; i < 3; i++) {
        a += degrees[i] * PI / 180;
        Vector to = at.Plus(Vector::From(LINK[i] * cos(a), LINK[i] * sin(a), 0));
        links[i] = AddLine(at, to);
        at = to;
    }
    Constraint::ConstrainCoincident(base.entity(2), links[0].entity(1));
    for(int i = 0; i < 2; i++) {
        Constraint::ConstrainCoincident(links[i].entity(2), links[i + 1].entity(1));
    }
    for(int i = 0; i < 3; i++) {
        arm.length[i] = AddConstraint(Constraint::Type::PT_PT_DISTANCE, links[i].entity(1),
                                      links[i].entity(2), {}, {}, LINK[i]);
    }
    arm.joint[0] = Joint(base.entity(0), links[0].entity(0));
    arm.joint[1] = Joint(links[0].entity(0), links[1].entity(0));
    arm.joint[2] = Joint(links[1].entity(0), links[2].entity(0));
    arm.elbow = links[0].entity(2);
    arm.wrist = links[1].entity(2);
    arm.tip = links[2].entity(2);
    arm.middle = links[1].entity(0);
    TipMeasured(arm.tip, arm.baseLine, &arm.tipX, &arm.tipY);
    return arm;
}

static const double POSE3[3][3] = { { 30, 40, 30 }, { 60, 30, 20 }, { 90, 15, 10 } };

static Arm3 ThreePoses3() {
    Arm3 arm = MakeArm3(POSE3[0]);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    for(int k = 1; k < 3; k++) {
        for(int i = 0; i < 3; i++) SetValue(arm.joint[i], POSE3[k][i]);
        SS.TeachPose(hg, k);
    }
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    return arm;
}

// Where the tip of an arm is, its joints so, as the poses' values are.
static Vector Reach(const double degrees[], const double links[], int n) {
    Vector at = Vector::From(0, 0, 0);
    double a = 0;
    for(int i = 0; i < n; i++) {
        a += degrees[i] * PI / 180;
        at = at.Plus(Vector::From(links[i] * cos(a), links[i] * sin(a), 0));
    }
    return at;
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

static hConstraint Prod(hEntity a, hEntity b, double margin) {
    hConstraint hc = AddConstraint(Constraint::Type::OVERLAP_APART, {}, {}, a, b, margin);
    Get(hc)->reshapesPoses = 1;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return hc;
}

// How much a rule keeps to, more than it must, at each step of the moves, the
// least of it; or minus a lot, if any step can't be solved.
static double LeastAlong(hConstraint rule) {
    auto &collect = SS.prodCollect;
    int last = (G()->PoseCount() - 1) * G()->PoseSteps();
    collect.on = true;
    collect.rules = { rule };
    collect.dims.clear();
    collect.margin.assign(1, std::vector<double>(last + 1, NAN));
    collect.value.clear();
    SolveSpaceUI::PoseWalkResult r;
    SS.WalkPoseWith(SS.GW.activeGroup, {}, &r);
    std::vector<double> m = collect.margin[0];
    collect = {};
    double least = VERY_POSITIVE;
    for(double v : m) least = std::isfinite(v) ? min(least, v) : -VERY_POSITIVE;
    return least;
}

static std::vector<double> PoseValues(hConstraint hc) {
    std::vector<double> v;
    for(int i = 0; i < G()->PoseCount(); i++) v.push_back(Get(hc)->poseValue[i]);
    return v;
}

// Where a point is at a pose, or between, as the group's moved there.
static Vector At(hEntity he, double s) {
    SS.MovePoseTo(SS.GW.activeGroup, s);
    return SK.GetEntity(he)->PointGetNum();
}

// The group moved to a pose, and a pin there toggled.
static bool PinAt(hEntity he, int pose) {
    SS.MovePoseTo(SS.GW.activeGroup, pose);
    return SS.TogglePosePin(he);
}

static const Group::PosePin &PinOf(int i) {
    return G()->posePins[i];
}

static bool Has(const std::string &s, const char *part) {
    return s.find(part) != std::string::npos;
}

// A pin's made at the pose the group is at, or that's being edited, of a point
// or a line of the group, where it is; toggled again, it's gone. Not out of
// pose mode, nor between poses, nor of anything else.
TEST_CASE(pins_made_and_toggled) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;

    SS.SetPoseMode(hg, false);
    CHECK_FALSE(SS.TogglePosePin(arm.tip));
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_FALSE(SS.TogglePosePin(arm.tip));
    hRequest post = Post(Vector::From(30, 30, 0), 1);
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_FALSE(SS.TogglePosePin(post.entity(0)));
    CHECK_FALSE(SS.TogglePosePin(Request::HREQUEST_REFERENCE_XY.entity(1)));
    CHECK_TRUE(G()->posePins.empty());

    // At B, the tip, where it is.
    Vector tip = SK.GetEntity(arm.tip)->PointGetNum();
    CHECK_TRUE(SS.TogglePosePin(arm.tip));
    CHECK_TRUE(G()->posePins.size() == 1);
    CHECK_TRUE(PinOf(0).poseId == G()->poseId[1] && PinOf(0).entity == arm.tip);
    CHECK_TRUE(PinOf(0).at.EqualsExactly(tip) && PinOf(0).dir.Magnitude() == 0);
    CHECK_TRUE(G()->PosePinOf(arm.tip, 1) == 0 && G()->PosePinOf(arm.tip, 2) < 0);
    // Again, gone; undone, back.
    CHECK_TRUE(SS.TogglePosePin(arm.tip));
    CHECK_TRUE(G()->posePins.empty());
    SS.UndoUndo();
    CHECK_TRUE(G()->posePins.size() == 1);

    // The lower link, as a line: where it starts, and the way it points.
    Vector elbow = SK.GetEntity(arm.elbow)->PointGetNum();
    CHECK_TRUE(SS.TogglePosePin(arm.lower));
    CHECK_TRUE(G()->posePins.size() == 2);
    CHECK_TRUE(PinOf(1).at.EqualsExactly(elbow));
    tip = SK.GetEntity(arm.tip)->PointGetNum();
    CHECK_TRUE(PinOf(1).dir.Equals(tip.Minus(elbow).WithMagnitude(1), 1e-9));

    // While C is edited, at C.
    SS.EditPose(hg, 2);
    CHECK_TRUE(SS.TogglePosePin(arm.tip));
    CHECK_TRUE(G()->posePins.size() == 3 && PinOf(2).poseId == G()->poseId[2]);
    SS.StopPoseEdit(hg);

    // By the menu, of what's selected: one point, or one line, only.
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.elbow);
    MotionWindow::MenuMotion(Command::MOTION_TOGGLE_PIN);
    CHECK_TRUE(G()->posePins.size() == 4 && PinOf(3).entity == arm.elbow);
    CHECK_TRUE(PinOf(3).poseId == G()->poseId[0]);
    SS.GW.MakeSelected(arm.tip);
    MotionWindow::MenuMotion(Command::MOTION_TOGGLE_PIN);
    CHECK_TRUE(G()->posePins.size() == 4);
    SS.GW.ClearSelection();
}

// Of a three-link arm, the tip pinned at B, and a post on the way the wrist
// goes from A to B, most of the way: pushed clear, the arm bends round it,
// at B, the tip still where it was pinned there; A and C as they were. And
// without the pin, it's pushed clear too, but the tip at B goes elsewhere.
TEST_CASE(pin_holds_tip_while_three_links_bend_round_a_post) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm3 arm = ThreePoses3();
    hGroup hg = SS.GW.activeGroup;
    double along[3];
    for(int i = 0; i < 3; i++) along[i] = POSE3[0][i] + 0.7 * (POSE3[1][i] - POSE3[0][i]);
    hRequest post = Post(Reach(along, LINK, 2).Plus(Vector::From(0.1, 0, 0)), 0.15);
    hConstraint prod = Prod(arm.wrist, post.entity(0), 0.05);
    CHECK_TRUE(LeastAlong(prod) < -0.1);
    Vector tipAtB = At(arm.tip, 1);
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(LeastAlong(prod) >= 0);
    CHECK_TRUE(!At(arm.tip, 1).Equals(tipAtB, 1e-2));
    SS.UndoUndo();
    CHECK_TRUE(At(arm.tip, 1).Equals(tipAtB, 1e-6));

    CHECK_TRUE(PinAt(arm.tip, 1));
    Vector pinned = PinOf(0).at;
    std::vector<double> joints[3];
    for(int i = 0; i < 3; i++) joints[i] = PoseValues(arm.joint[i]);

    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(LeastAlong(prod) >= 0);
    CHECK_TRUE(At(arm.tip, 1).Equals(pinned, 1e-3));
    double changed = 0;
    for(int i = 0; i < 3; i++) {
        std::vector<double> now = PoseValues(arm.joint[i]);
        CHECK_TRUE(EXACT(now[0] == joints[i][0] && now[2] == joints[i][2]));
        changed += fabs(now[1] - joints[i][1]);
    }
    CHECK_TRUE(changed > 1);
}

// Of a two-link arm, the tip pinned at B holds both joints there, and A's
// locked: a post on the way from A to B can't be pushed clear, and nothing's
// changed. What stopped it is said: A, locked, and B's pin. Unpinned, it can.
TEST_CASE(pin_on_two_links_cant_be_pushed) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    double mid[2] = { 45, 37.5 }, links[2] = { 10, 8 };
    hRequest post = Post(Reach(mid, links, 2).Plus(Vector::From(0.3, 0, 0)), 1);
    hConstraint prod = Prod(arm.tip, post.entity(0), 0.5);
    CHECK_TRUE(PinAt(arm.tip, 1));
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);
    const auto &blocked = SS.prodBlocked;
    CHECK_TRUE(blocked.group == hg);
    CHECK_TRUE(blocked.poses.size() == 2 && blocked.poses[0] == 0 && blocked.poses[1] == 1);
    CHECK_TRUE(blocked.pins.size() == 1 && blocked.pins[0] == 0);
    CHECK_TRUE(Has(blocked.said, "A (locked)"));
    CHECK_TRUE(Has(blocked.said, ("B (pinned: " + SS.PosePinName(PinOf(0))).c_str()));

    // B locked too: said so.
    SS.SetPoseLocked(hg, 1, true);
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(Has(SS.prodBlocked.said, "B (locked; pinned: "));
    SS.SetPoseLocked(hg, 1, false);

    CHECK_TRUE(SS.TogglePosePin(arm.tip));
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(LeastAlong(prod) >= 0);
    CHECK_TRUE(SS.prodBlocked.said.empty());
}

// The middle link of a three-link arm pinned at B, as a line, where it starts
// and the way it points; and the tip pinned at B a turn of the wrist from
// where it is. Pushed, B's pulled to the tip's pin, and only the wrist turns:
// the middle link starts where it did, and points the same way.
TEST_CASE(pin_of_a_line_keeps_its_way) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm3 arm = ThreePoses3();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(PinAt(arm.middle, 1));
    CHECK_TRUE(PinAt(arm.tip, 1));
    {
        SolveSpaceUI::PoseReshape pr;
        CHECK_TRUE(SS.StartPoseReshape(hg, &pr));
        CHECK_TRUE(pr.pinRows.size() == 5 && pr.pinPoints.size() == 3);
    }
    Vector way = PinOf(0).dir, wrist = At(arm.wrist, 1), tip = At(arm.tip, 1);
    G()->posePins[1].at = wrist.Plus(tip.Minus(wrist).RotatedAbout(Vector::From(0, 0, 1),
                                                                   10 * PI / 180));
    std::vector<double> joints[3];
    for(int i = 0; i < 3; i++) joints[i] = PoseValues(arm.joint[i]);
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(At(arm.tip, 1).Equals(PinOf(1).at, 1e-3));
    Vector a = At(arm.elbow, 1), b = At(arm.wrist, 1);
    CHECK_TRUE(a.Equals(PinOf(0).at, 1e-3));
    CHECK_TRUE(b.Minus(a).WithMagnitude(1).Dot(way) > 1 - 1e-6);
    std::vector<double> now[3];
    for(int i = 0; i < 3; i++) now[i] = PoseValues(arm.joint[i]);
    CHECK_TRUE(fabs(now[0][1] - joints[0][1]) < 1e-2);
    CHECK_TRUE(fabs(now[1][1] - joints[1][1]) < 1e-2);
    CHECK_TRUE(fabs(fabs(now[2][1] - joints[2][1]) - 10) < 1e-2);
    for(int i = 0; i < 3; i++) {
        CHECK_TRUE(EXACT(now[i][0] == joints[i][0] && now[i][2] == joints[i][2]));
    }

    // Turned round, the other way to its pin, it's not held, and can't be.
    G()->posePins[0].dir = way.ScaledBy(-1);
    CHECK_FALSE(SS.PushProdsClear(hg));
    G()->posePins[0].dir = way;
    CHECK_TRUE(SS.PushProdsClear(hg));
}

// Of a three-link arm, the joints at B, as degrees, that put the tip at tip,
// the shoulder at t; the wrist, of the two ways it could be, nearer near.
static bool Reach3(double t, Vector tip, Vector near, double q[3]) {
    double a = t * PI / 180;
    Vector elbow = Vector::From(LINK[0] * cos(a), LINK[0] * sin(a), 0), d = tip.Minus(elbow);
    double D = d.Magnitude();
    if(D > LINK[1] + LINK[2] || D < fabs(LINK[1] - LINK[2])) return false;
    double along = (LINK[1] * LINK[1] - LINK[2] * LINK[2] + D * D) / (2 * D),
           h = sqrt(max(0.0, LINK[1] * LINK[1] - along * along));
    Vector m = elbow.Plus(d.ScaledBy(along / D)),
           across = Vector::From(-d.y, d.x, 0).WithMagnitude(1);
    Vector w1 = m.Plus(across.ScaledBy(h)), w2 = m.Minus(across.ScaledBy(h));
    Vector w = (w1.Minus(near).Magnitude() < w2.Minus(near).Magnitude()) ? w1 : w2;
    double b2 = atan2(w.y - elbow.y, w.x - elbow.x) * 180 / PI,
           b3 = atan2(tip.y - w.y, tip.x - w.x) * 180 / PI;
    q[0] = t;
    q[1] = b2 - t;
    q[2] = b3 - b2;
    return true;
}

// Dragged a little, a step at a time, the tip's pin at B pulls B after it,
// the least change that puts the tip there: of all the ways to, turning the
// shoulder either way a little more, the joints changed as the least change
// counts them, by their ranges, change more. A's and C's values, and every
// link's length, exactly as they were; B taught as it's left.
TEST_CASE(pin_dragged_pulls_its_pose_the_least) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm3 arm = ThreePoses3();
    CHECK_TRUE(PinAt(arm.tip, 1));
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0));
    std::vector<double> joints[3], lengths[3];
    for(int i = 0; i < 3; i++) {
        joints[i] = PoseValues(arm.joint[i]);
        lengths[i] = PoseValues(arm.length[i]);
    }
    Vector from = PinOf(0).at, to = from.Plus(Vector::From(0.6, -0.4, 0));
    StubUndoMenus();
    CHECK_TRUE(SS.StartPinDrag(0));
    // As long as each step takes, so that what is found is the same however
    // fast this runs.
    SS.pinDrag.budget = 0;
    for(int i = 1; i <= 10; i++) SS.PinDragTo(from.Plus(to.Minus(from).ScaledBy(i / 10.0)));
    CHECK_TRUE(PinOf(0).at.Equals(to, 1e-12));
    SS.EndPinDrag();
    CHECK_TRUE(!SS.pinDrag.active);
    CHECK_TRUE(!SS.prodPushed.empty());
    CHECK_TRUE(At(arm.tip, 1).Equals(to, 1e-3));
    double q[3], scale[3];
    for(int i = 0; i < 3; i++) {
        std::vector<double> now = PoseValues(arm.joint[i]);
        CHECK_TRUE(EXACT(now[0] == joints[i][0] && now[2] == joints[i][2]));
        CHECK_TRUE(PoseValues(arm.length[i]) == lengths[i]);
        q[i] = now[1];
        double least = joints[i][0], most = joints[i][0];
        for(double v : joints[i]) {
            least = min(least, v);
            most = max(most, v);
        }
        scale[i] = max(most - least, 1.0);
    }
    // What the tip measures at B, taught again there.
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 1));
    CHECK_EQ_EPS(Get(arm.tipX)->poseValue[1], Get(arm.tipX)->MeasuredValue());
    auto cost = [&](const double v[3]) {
        double c = 0;
        for(int i = 0; i < 3; i++) c += pow((v[i] - joints[i][1]) / scale[i], 2);
        return c;
    };
    Vector wrist = SK.GetEntity(arm.wrist)->PointGetNum();
    for(double by : { -0.5, 0.5 }) {
        double other[3];
        CHECK_TRUE(Reach3(q[0] + by, to, wrist, other));
        for(int i = 1; i < 3; i++) other[i] += 360 * round((q[i] - other[i]) / 360);
        CHECK_TRUE(cost(other) > cost(q));
    }
}

// With a focus, only its prods must be kept; the others, as any rule, are
// kept no worse. A post on the tip at A, which is locked, can't be pushed
// clear: then all the prods can't be, but one elsewhere, on its own, can, and
// the other's no worse. A prod dragged is its own focus; and a pin's drag has
// none, keeping every prod no worse.
TEST_CASE(prods_of_a_focus_must_be_kept_the_rest_no_worse) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    double mid[2] = { 45, 37.5 }, atA[2] = { 30, 45 }, links[2] = { 10, 8 };
    hRequest post = Post(Reach(mid, links, 2).Plus(Vector::From(0.3, 0, 0)), 1);
    hConstraint pushed = Prod(arm.tip, post.entity(0), 0.5);
    hRequest stuck = Post(Reach(atA, links, 2).Plus(Vector::From(0.2, 0, 0)), 0.4);
    hConstraint held = Prod(arm.tip, stuck.entity(0), 0.1);
    double heldWas = LeastAlong(held);
    CHECK_TRUE(LeastAlong(pushed) < -0.5 && heldWas < -0.1);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle);
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(std::find(SS.prodBlocked.poses.begin(), SS.prodBlocked.poses.end(), 0) !=
               SS.prodBlocked.poses.end());

    std::vector<hConstraint> focus = { pushed };
    CHECK_TRUE(SS.PushProdsClear(hg, &focus));
    CHECK_TRUE(LeastAlong(pushed) >= 0);
    CHECK_TRUE(LeastAlong(held) >= heldWas - 1e-3);
    SS.UndoUndo();

    // Of a prod dragged, it's what must be kept; the other's kept no worse.
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.StartProdDrag({ post.entity(1) });
    CHECK_TRUE(SS.prodDrag.active);
    const auto &pr = SS.prodDrag.pr;
    CHECK_TRUE(pr.prods.size() == 1 && pr.prods[0] == pushed);
    CHECK_TRUE(std::find(pr.kept.begin(), pr.kept.end(), held) != pr.kept.end());
    SS.GW.ClearPending();
    // And a pin's, neither.
    CHECK_TRUE(PinAt(arm.elbow, 1));
    StubUndoMenus();
    CHECK_TRUE(SS.StartPinDrag(0));
    CHECK_TRUE(SS.pinDrag.pr.prods.empty() && SS.pinDrag.pr.kept.size() == 2);
    SS.EndPinDrag();
}

// On the screen, a pin's grabbed by its head, up and to the right of what it
// holds; and dragged, it's taken where the mouse is, in the workplane, or in
// 3d in the plane through where it was, square to the view. Drawn as it is,
// hovered, and stopping a push.
TEST_CASE(pin_on_the_screen) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    SS.GW.scale = 20;
    CHECK_TRUE(PinAt(arm.tip, 1));
    Vector at = PinOf(0).at;
    Point2d p = SS.GW.ProjectPoint(at);
    CHECK_TRUE(SS.GW.PosePinAt(p.Plus(Point2d::From(8, 16)), 10) == 0);
    CHECK_TRUE(SS.GW.PosePinAt(p.Plus(Point2d::From(-30, -30)), 10) < 0);
    SS.GW.pending.pinThrough = at;
    SS.GW.pending.pinOffset = Vector::From(0, 0, 0);
    Vector origin, u, v, n, view = SS.GW.projRight.Cross(SS.GW.projUp);
    CHECK_TRUE(G()->PosePinPlane(&origin, &u, &v, &n));
    Vector to = SS.GW.PinDraggedTo(p.Plus(Point2d::From(20, 10)));
    CHECK_TRUE(fabs(to.Minus(origin).Dot(n)) < 1e-9);
    // Where the mouse is, looked through, along the view.
    Vector seen = SS.GW.UnProjectPoint(p.Plus(Point2d::From(20, 10)));
    CHECK_TRUE(to.Minus(seen).Cross(view).Magnitude() < 1e-9);
    SS.GW.SetWorkplaneFreeIn3d();
    CHECK_FALSE(G()->PosePinPlane(&origin, &u, &v, &n));
    to = SS.GW.PinDraggedTo(p.Plus(Point2d::From(20, 10)));
    CHECK_TRUE(fabs(to.Minus(at).Dot(view)) < 1e-9);
    CHECK_TRUE(to.Minus(seen).Cross(view).Magnitude() < 1e-9);
    SS.GW.pending.pinThrough = SS.GW.pending.pinOffset = Vector::From(0, 0, 0);

    // Drawn, hovered, and red as it stops a push.
    double mid[2] = { 45, 37.5 }, links[2] = { 10, 8 };
    hRequest post = Post(Reach(mid, links, 2).Plus(Vector::From(0.3, 0, 0)), 1);
    Prod(arm.tip, post.entity(0), 0.5);
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(SS.prodBlocked.pins.size() == 1);
    SS.GW.hoveredPin = 1;
    CHECK_TRUE(Test::RenderGraphics(300, 200) != nullptr);
    SS.GW.hoveredPin = 0;
}

namespace {
// The property browser and the motion window, drawn as they would be, for as
// long as this lasts.
class WindowsShown {
public:
    WindowsShown() {
        SS.TW.canvas = std::make_shared<CairoPixmapRenderer>();
        SS.MW.canvas = std::make_shared<CairoPixmapRenderer>();
    }
    ~WindowsShown() {
        SS.TW.canvas = nullptr;
        SS.MW.canvas = nullptr;
        SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
        SS.TW.scrollPos = 0;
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
static bool Click(TextGridWindow *w, int r, const std::string &what) {
    if(r < 0) return false;
    size_t c = RowText(w, r).find(what);
    if(c == std::string::npos) return false;
    auto item = w->meta[r][c];
    if(item.link == TextGridWindow::NOT_A_LINK || !item.f) return false;
    item.f(item.link, item.data);
    SS.TW.Show();
    return true;
}

// In the list of poses, each pose's lock, clicked to lock it, or unlock it;
// each pose's pins, under it, each with a link to let go of it; and what
// last stopped a push.
TEST_CASE(pins_and_locks_in_the_list_of_poses) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    WindowsShown shown;
    TextGridWindow *tw = &SS.TW;
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    CHECK_TRUE(PinAt(arm.tip, 1));
    SS.TW.Show();
    int a = FindRow(tw, "[insert after]"), b = FindRow(tw, "[insert after]", a + 1);
    CHECK_TRUE(a >= 0 && b > a);
    CHECK_TRUE(FindRow(tw, "pinned " + SS.PosePinName(PinOf(0))) == b + 1);
    CHECK_TRUE(Click(tw, b, "lock"));
    CHECK_TRUE(G()->PoseLockChosen(1) == 1);
    CHECK_TRUE(Click(tw, a, "lock"));
    CHECK_TRUE(G()->PoseLockChosen(0) == 0 && !G()->PoseLocked(0));
    CHECK_TRUE(Click(tw, a, "lock"));
    CHECK_TRUE(G()->PoseLockChosen(0) < 0 && G()->PoseLocked(0));

    // A push that's stopped, said so: along the foot of the sketch, as
    // SayProdResult() has it, not in the list, where it would move the rows
    // below.
    double mid[2] = { 45, 37.5 }, links[2] = { 10, 8 };
    hRequest post = Post(Reach(mid, links, 2).Plus(Vector::From(0.3, 0, 0)), 1);
    Prod(arm.tip, post.entity(0), 0.5);
    CHECK_FALSE(SS.PushProdsClear(hg));
    SS.TW.Show();
    CHECK_TRUE(SS.prodBlocked.group == hg && SS.prodBlocked.said.find("held by ") == 0);
    CHECK_TRUE(FindRow(tw, "stopped:") < 0);
    CHECK_TRUE(Click(tw, FindRow(tw, "pinned "), "[unpin]"));
    CHECK_TRUE(G()->posePins.empty());
    CHECK_TRUE(FindRow(tw, "pinned ") < 0);
}

// Dragged out past where the arm can reach, the pin stops where it last could
// hold it, as a prod stops; and what stopped it is said, its pin.
TEST_CASE(pin_dragged_out_of_reach_stops) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    CHECK_TRUE(PinAt(arm.tip, 1));
    Vector from = PinOf(0).at, way = from.WithMagnitude(1);
    CHECK_TRUE(from.Magnitude() < 17.5);
    StubUndoMenus();
    CHECK_TRUE(SS.StartPinDrag(0));
    // As long as each step takes, so that where it stops is the same however
    // fast this runs.
    SS.pinDrag.budget = 0;
    for(double r = from.Magnitude() + 0.1; r < 19; r += 0.1) SS.PinDragTo(way.ScaledBy(r));
    double reached = PinOf(0).at.Magnitude();
    CHECK_TRUE(reached > 17.6 && reached <= 18 + 1e-9);
    CHECK_TRUE(PinOf(0).at.Equals(way.ScaledBy(reached), 1e-9));
    CHECK_TRUE(SS.prodBlocked.pins.size() == 1 && SS.prodBlocked.pins[0] == 0);
    CHECK_TRUE(Has(SS.prodBlocked.said, "B (pinned: "));
    SS.EndPinDrag();
    CHECK_TRUE(At(arm.tip, 1).Equals(PinOf(0).at, 1e-3));
}

// At a pose that's locked, a pin can't pull anything: dragged, it stays where
// it is, nothing's changed, and that it's locked is said.
TEST_CASE(pin_at_a_locked_pose_cant_be_pulled) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseLocked(hg, 1, true);
    CHECK_TRUE(PinAt(arm.tip, 1));
    Vector from = PinOf(0).at;
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    StubUndoMenus();
    CHECK_TRUE(SS.StartPinDrag(0));
    SS.PinDragTo(from.Plus(Vector::From(0.2, 0.1, 0)));
    CHECK_TRUE(PinOf(0).at.EqualsExactly(from));
    CHECK_TRUE(Has(SS.prodBlocked.said, "B (locked; pinned: "));
    SS.EndPinDrag();
    CHECK_TRUE(PinOf(0).at.EqualsExactly(from));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);
}

// The way the upper link points, a plain angle, locked against drags, is kept
// by a pin's drag as a prod keeps it, as a drag does: the tip pinned at B,
// dragged straight out from the elbow, which only turning the shoulder could
// reach, stays where it is, nothing's changed, and that the angle's locked is
// said. Unlocked, the pin pulls the shoulder round. It was turned, and
// nothing said.
TEST_CASE(pin_drag_keeps_a_locked_plain_angle) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hConstraint upper = AddConstraint(Constraint::Type::ANGLE, {}, {}, arm.baseLine,
                                      arm.elbow.request().entity(0), 0);
    Get(upper)->reference = true;
    Get(upper)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_FALSE(Get(upper)->CanBePosed());
    StubUndoMenus();
    CHECK_TRUE(SS.LockAgainstShaping({ upper }, true));
    CHECK_TRUE(PinAt(arm.tip, 1));
    Vector from = PinOf(0).at, out = from.Minus(At(arm.elbow, 1)).WithMagnitude(1);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(SS.StartPinDrag(0));
    SS.pinDrag.budget = 0;
    SS.PinDragTo(from.Plus(out.ScaledBy(0.2)));
    CHECK_TRUE(PinOf(0).at.EqualsExactly(from));
    std::string held = "B (pinned: " + SS.PosePinName(PinOf(0)) +
                       "; locked dimension: " + Get(upper)->DescriptionString() + ")";
    CHECK_TRUE(Has(SS.prodBlocked.said, held.c_str()));
    SS.EndPinDrag();
    CHECK_TRUE(PinOf(0).at.EqualsExactly(from));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);

    CHECK_TRUE(SS.LockAgainstShaping({ upper }, false));
    CHECK_TRUE(SS.StartPinDrag(0));
    SS.pinDrag.budget = 0;
    SS.PinDragTo(from.Plus(out.ScaledBy(0.2)));
    SS.EndPinDrag();
    CHECK_TRUE(At(arm.tip, 1).Equals(from.Plus(out.ScaledBy(0.2)), 1e-3));
    CHECK_TRUE(fabs(Get(arm.shoulderAngle)->poseValue[1] - shoulder[1]) > 0.1);
}

// One undo takes back a pin's drag, and the poses with it.
TEST_CASE(pin_drag_undone) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    CHECK_TRUE(PinAt(arm.tip, 1));
    Vector from = PinOf(0).at;
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    StubUndoMenus();
    int undoable = SS.undo.cnt;
    CHECK_TRUE(SS.StartPinDrag(0));
    for(int i = 1; i <= 5; i++) SS.PinDragTo(from.Plus(Vector::From(-0.1 * i, 0.05 * i, 0)));
    SS.EndPinDrag();
    CHECK_TRUE(SS.undo.cnt == undoable + 1);
    CHECK_TRUE(PoseValues(arm.shoulderAngle) != shoulder);
    SS.UndoUndo();
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);
    CHECK_TRUE(G()->posePins.size() == 1 && PinOf(0).at.EqualsExactly(from));
}

namespace {
// A graphics window that shows nothing, 800 by 600, so that the mouse can be
// moved over it, pressed and let go, as it is over the real one.
class NullWindow : public Platform::Window {
public:
    double GetPixelDensity() override { return 96; }
    double GetDevicePixelRatio() override { return 1; }
    bool IsVisible() override { return true; }
    void SetVisible(bool visible) override {}
    void Focus() override {}
    bool IsFullScreen() override { return false; }
    void SetFullScreen(bool fullScreen) override {}
    void SetTitle(const std::string &title) override {}
    void SetMenuBar(Platform::MenuBarRef menuBar) override {}
    void GetContentSize(double *width, double *height) override {
        *width = 800;
        *height = 600;
    }
    void SetMinContentSize(double width, double height) override {}
    void FreezePosition(Platform::SettingsRef settings, const std::string &key) override {}
    void ThawPosition(Platform::SettingsRef settings, const std::string &key) override {}
    void SetCursor(Cursor cursor) override {}
    void SetTooltip(const std::string &text, double x, double y, double width,
                    double height) override {}
    bool IsEditorVisible() override { return false; }
    void ShowEditor(double x, double y, double fontHeight, double minWidth, bool isMonospace,
                    const std::string &text) override {}
    void HideEditor() override {}
    void SetScrollbarVisible(bool visible) override {}
    void ConfigureScrollbar(double min, double max, double pageSize) override {}
    double GetScrollbarPosition() override { return 0; }
    void SetScrollbarPosition(double pos) override {}
    void Invalidate() override {}
};

// The mouse over it, for as long as this lasts: moved, each time as if the
// window had been painted since, and then what that schedules done, as the
// window's refresh would. With the window, the menus' items that it shows
// ticked, those there aren't stood in for.
class MouseOver {
public:
    MouseOver() {
        SS.GW.window = std::make_shared<NullWindow>();
        GraphicsWindow &gw = SS.GW;
        for(Platform::MenuItemRef *item :
            { &gw.showGridMenuItem, &gw.dimSolidModelMenuItem, &gw.perspectiveProjMenuItem,
              &gw.explodeMenuItem, &gw.showToolbarMenuItem, &gw.showTextWndMenuItem,
              &gw.showMotionWndMenuItem, &gw.fullScreenMenuItem, &gw.unitsMmMenuItem,
              &gw.unitsMetersMenuItem, &gw.unitsInchesMenuItem, &gw.unitsFeetInchesMenuItem,
              &gw.inWorkplaneMenuItem, &gw.in3dMenuItem, &gw.undoMenuItem, &gw.redoMenuItem }) {
            if(*item) continue;
            *item = std::make_shared<NullMenuItem>();
            stoodIn.push_back(item);
        }
    }
    ~MouseOver() {
        SS.GW.ClearPending();
        SS.GW.window = nullptr;
        for(Platform::MenuItemRef *item : stoodIn) *item = nullptr;
    }
    std::vector<Platform::MenuItemRef *> stoodIn;
    void Move(Point2d p, bool leftDown) {
        SS.GW.havePainted = true;
        SS.GW.MouseMoved(p.x, p.y, leftDown, false, false, false, false);
        SS.Refresh();
    }
};
}

// Dragged with the mouse, as over the window: its head hovered, pressed,
// moved and let go; the pin where the mouse took it, its pose after it, the
// others as they were; and one undo takes it all back.
TEST_CASE(pin_dragged_with_the_mouse) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    SS.GW.scale = 20;
    CHECK_TRUE(PinAt(arm.tip, 1));
    StubUndoMenus();
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    int undoable = SS.undo.cnt;
    Vector from = PinOf(0).at;
    MouseOver mouse;
    Point2d head = SS.GW.ProjectPoint(from).Plus(Point2d::From(8, 16));
    mouse.Move(head, false);
    CHECK_TRUE(SS.GW.hoveredPin == 1);
    SS.GW.MouseLeftDown(head.x, head.y, false, false);
    // Not selected by it, as the pin's taken it.
    CHECK_TRUE(SS.GW.selection.IsEmpty());
    // 20 pixels left and 10 down, in toward the shoulder, so within reach;
    // in steps, begun once it's gone 3.
    bool began = false;
    for(int i = 1; i <= 10; i++) {
        mouse.Move(head.Plus(Point2d::From(-2 * i, -i)), true);
        if(!began && SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_PIN) {
            began = true;
            CHECK_TRUE(i == 2 && SS.pinDrag.active);
            // As long as each step takes, so that it's the same however fast.
            SS.pinDrag.budget = 0;
        }
    }
    CHECK_TRUE(began);
    Point2d last = head.Plus(Point2d::From(-20, -10));
    SS.GW.MouseLeftUp(last.x, last.y, false, false);
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    CHECK_FALSE(SS.pinDrag.active);
    Point2d moved = SS.GW.ProjectPoint(PinOf(0).at).Minus(SS.GW.ProjectPoint(from));
    CHECK_TRUE(moved.Minus(Point2d::From(-20, -10)).Magnitude() < 1e-6);
    CHECK_TRUE(At(arm.tip, 1).Equals(PinOf(0).at, 1e-3));
    std::vector<double> now = PoseValues(arm.shoulderAngle), elbowNow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(now[1] != shoulder[1] || elbowNow[1] != elbow[1]);
    CHECK_TRUE(EXACT(now[0] == shoulder[0] && now[2] == shoulder[2] &&
                     elbowNow[0] == elbow[0] && elbowNow[2] == elbow[2]));
    CHECK_TRUE(SS.undo.cnt == undoable + 1);
    SS.UndoUndo();
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder && PoseValues(arm.elbowAngle) == elbow);
    CHECK_TRUE(PinOf(0).at.EqualsExactly(from));
}

static bool SamePins(const std::vector<Group::PosePin> &a, const std::vector<Group::PosePin> &b) {
    if(a.size() != b.size()) return false;
    for(size_t i = 0; i < a.size(); i++) {
        if(a[i].poseId != b[i].poseId || a[i].entity != b[i].entity) return false;
        if(!a[i].at.EqualsExactly(b[i].at) || !a[i].dir.EqualsExactly(b[i].dir)) return false;
    }
    return true;
}

// Saved and loaded again, the pins as they were, exactly, with the poses'
// numbers they're at; a file with none saves as it did before, not even the
// numbers; and each motion set has its own.
TEST_CASE(pins_saved_and_of_each_motion_set) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    Platform::Path path = helper->GetAssetPath(__FILE__, "pins.slvs", "out");
    // Each line as it's saved, but for its value; which, as the solve leaves
    // the parameters, saving again may change in the last places, pins or
    // none.
    auto saved = [&](std::string *keys, std::string *text) {
        if(!SS.SaveToFile(path) || !ReadFile(path, text)) return false;
        keys->clear();
        size_t start = 0;
        while(start < text->size()) {
            size_t end = text->find('\n', start);
            if(end == std::string::npos) end = text->size() - 1;
            std::string line = text->substr(start, end + 1 - start);
            *keys += line.substr(0, line.find('=')) + "\n";
            start = end + 1;
        }
        return true;
    };
    std::string before, after, data;
    CHECK_TRUE(saved(&before, &data));
    CHECK_TRUE(SS.TogglePosePin(arm.tip));
    CHECK_TRUE(SS.TogglePosePin(arm.tip));
    CHECK_TRUE(G()->posePins.empty());
    CHECK_TRUE(saved(&after, &data));
    CHECK_TRUE(after == before);
    CHECK_TRUE(!Has(data, "PoseConfig.pin") && !Has(data, "MotionSet.pin"));
    CHECK_TRUE(!Has(data, "Group.poseIdA"));

    CHECK_TRUE(PinAt(arm.tip, 1));
    CHECK_TRUE(PinAt(arm.lower, 2));
    std::vector<Group::PosePin> main = G()->posePins;
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    CHECK_TRUE(SamePins(G()->posePins, main));
    CHECK_TRUE(PinAt(arm.tip, 1));
    CHECK_TRUE(PinAt(arm.elbow, 0));
    std::vector<Group::PosePin> second = G()->posePins;
    CHECK_TRUE(second.size() == 2 && !SamePins(second, main));
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    CHECK_TRUE(SamePins(G()->posePins, main));

    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(ReadFile(path, &data));
    CHECK_TRUE(Has(data, "PoseConfig.pin=") && Has(data, "MotionSet.pin="));
    CHECK_TRUE(Has(data, "Group.poseIdA="));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_TRUE(SamePins(G()->posePins, main));
    CHECK_TRUE(SS.SwitchMotionSet(SS.GW.activeGroup, 1));
    CHECK_TRUE(SamePins(G()->posePins, second));
}

// A pin stays at its pose, by its number, as poses are put in and deleted
// before it; toggled at a pose linked with it, the same position, it's that
// pin; its pose deleted, it goes to another linked with it, or with none, it's
// gone; and it's gone with what it's of.
TEST_CASE(pins_through_poses_put_in_linked_and_deleted) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(PinAt(arm.tip, 1));
    CHECK_TRUE(PinAt(arm.elbow, 1));
    int id = PinOf(0).poseId;
    SS.InsertPose(hg, 0);
    SS.StopPoseEdit(hg);
    CHECK_TRUE(G()->PoseIndexOfId(id) == 2 && G()->posePins.size() == 2);
    SS.DeletePose(hg, 0);
    CHECK_TRUE(G()->PoseIndexOfId(id) == 1 && G()->posePins.size() == 2);

    // C linked to B: at C, it's B's pin, and toggled there, gone.
    CHECK_TRUE(SS.LinkPose(hg, 2, 1));
    CHECK_TRUE(G()->PosePinOf(arm.tip, 2) == 0);
    CHECK_TRUE(PinAt(arm.tip, 2));
    CHECK_TRUE(G()->posePins.size() == 1 && PinOf(0).entity == arm.elbow);
    SS.UndoUndo();
    CHECK_TRUE(G()->posePins.size() == 2);
    // B deleted, its pins go to C, the same position.
    SS.DeletePose(hg, 1);
    CHECK_TRUE(G()->posePins.size() == 2);
    CHECK_TRUE(PinOf(0).poseId == G()->poseId[1] && PinOf(1).poseId == G()->poseId[1]);
    // And the tip's link deleted, its pin's gone; the elbow's stays.
    SK.request.RemoveById(arm.tip.request());
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->posePins.size() == 1 && PinOf(0).entity == arm.elbow);
    // And C deleted, with nothing linked to it, so is that.
    SS.DeletePose(hg, 1);
    CHECK_TRUE(G()->posePins.empty());
}

// In a group without a workplane, a pin holds where its point is in 3d, by
// three rows, and a line's way by two; dragged in the plane the arm's in, it
// pulls; out of that, it can't, and stops.
TEST_CASE(pin_in_3d) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    SS.GW.SetWorkplaneFreeIn3d();
    CHECK_TRUE(PinAt(arm.tip, 1));
    CHECK_TRUE(PinAt(arm.lower, 2));
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    {
        SolveSpaceUI::PoseReshape pr;
        CHECK_TRUE(SS.StartPoseReshape(hg, &pr));
        CHECK_TRUE(pr.pinRows.size() == 3 + 5);
    }
    // The line's let go of, and the tip's dragged.
    CHECK_TRUE(PinAt(arm.lower, 2));
    CHECK_TRUE(G()->posePins.size() == 1);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle);
    Vector from = PinOf(0).at, to = from.Plus(Vector::From(0.3, -0.2, 0));
    StubUndoMenus();
    CHECK_TRUE(SS.StartPinDrag(0));
    for(int i = 1; i <= 5; i++) SS.PinDragTo(from.Plus(to.Minus(from).ScaledBy(i / 5.0)));
    CHECK_TRUE(PinOf(0).at.Equals(to, 1e-12));
    SS.PinDragTo(to.Plus(Vector::From(0, 0, 0.5)));
    CHECK_TRUE(PinOf(0).at.Equals(to, 1e-12));
    SS.EndPinDrag();
    CHECK_TRUE(At(arm.tip, 1).Equals(to, 1e-3));
    std::vector<double> now = PoseValues(arm.shoulderAngle);
    CHECK_TRUE(EXACT(now[0] == shoulder[0] && now[2] == shoulder[2]) && now[1] != shoulder[1]);
}
