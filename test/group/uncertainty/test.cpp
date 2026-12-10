#include "solvespace.h"
#include <Eigen/Dense>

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

namespace {
// A planar arm, fully constrained: a fixed base line along x to the shoulder
// at the origin, then two links, each with a length, and at each joint a
// joint angle, measured from straight on.
struct Arm {
    hEntity shoulder, elbow, tip, baseLine, forearm;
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
    arm.forearm = link2.entity(0);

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

// Where the tip is, in x and y, as reference dimensions: from a fixed line
// through the shoulder across the base line, and from the base line.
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

static void DriveByTip(const Arm &arm) {
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) {
        TextWindow::ScreenPoseState('f', hc.v);
    }
    for(hConstraint hc : { arm.tipX, arm.tipY }) TextWindow::ScreenPoseState('d', hc.v);
}

// Where the tip is for these joint angles and lengths.
static Vector Reach(double shoulderDegrees, double elbowDegrees, double upper, double lower) {
    double a1 = shoulderDegrees * PI / 180, a2 = (shoulderDegrees + elbowDegrees) * PI / 180;
    return Vector::From(upper * cos(a1) + lower * cos(a2), upper * sin(a1) + lower * sin(a2), 0);
}

// The ± of the joints and the lengths, as typed: each as three standard
// deviations.
static const double JOINT_PM = 0.3, LENGTH_PM = 0.15;

static bool GiveArmUncertainty(const Arm &arm) {
    return SS.SetConstraintUncertainty(arm.shoulderAngle, /*fixed=*/false, "0.3") &&
           SS.SetConstraintUncertainty(arm.elbowAngle, false, "0.3") &&
           SS.SetConstraintUncertainty(arm.upperLength, /*fixed=*/true, "0.15") &&
           SS.SetConstraintUncertainty(arm.lowerLength, true, "0.15");
}

// The tip's spread, by its closed form: of each input, how far the tip goes
// for it, by its standard deviation.
static Eigen::Matrix2d ReachSpread(double q1, double q2, double l1, double l2) {
    double base[4] = { q1, q2, l1, l2 }, sd[4] = { JOINT_PM / 3, JOINT_PM / 3, LENGTH_PM / 3,
                                                   LENGTH_PM / 3 };
    Eigen::Matrix<double, 2, 4> A;
    for(int k = 0; k < 4; k++) {
        double p[4], m[4];
        std::copy(base, base + 4, p);
        std::copy(base, base + 4, m);
        p[k] += 1e-6;
        m[k] -= 1e-6;
        Vector a = Reach(p[0], p[1], p[2], p[3]), b = Reach(m[0], m[1], m[2], m[3]);
        A(0, k) = (a.x - b.x) / 2e-6 * sd[k];
        A(1, k) = (a.y - b.y) / 2e-6 * sd[k];
    }
    return A * A.transpose();
}

static Eigen::Matrix3d SpreadOf(const SolveSpaceUI::UncertaintyPoint &p) {
    Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
    for(int i = 0; i < p.axes; i++) {
        Eigen::Vector3d a(p.axis[i].x, p.axis[i].y, p.axis[i].z);
        C += a * a.transpose();
    }
    return C;
}

static const SolveSpaceUI::UncertaintyPoint *PointFound(hEntity he) {
    for(const auto &p : SS.uncertainty.points) {
        if(p.point == he) return &p;
    }
    return NULL;
}

static const SolveSpaceUI::UncertaintyDim *DimFound(hConstraint hc) {
    for(const auto &d : SS.uncertainty.dims) {
        if(d.dim == hc) return &d;
    }
    return NULL;
}

static bool Tracks(hEntity he) {
    StubUndoMenus();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(he);
    return SS.TrackSelectedUncertainty();
}

static bool Near(const Eigen::MatrixXd &a, const Eigen::MatrixXd &b, double rel = 1e-6) {
    return (a - b).cwiseAbs().maxCoeff() <= rel * std::max(1e-12, b.cwiseAbs().maxCoeff());
}

// Each dimension's ±, what repeats and what's fixed, how it's spread and
// whether it's an axis, and what's tracked: saved and loaded again; a ±
// typed negative refused; and each change undone, as one.
TEST_CASE(saved_and_undone) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_FALSE(SS.SetConstraintUncertainty(arm.upperLength, true, "-1"));
    SS.ToggleConstraintUncUniform(arm.elbowAngle);
    CHECK_TRUE(Get(arm.lowerLength)->IsActuated() == false);
    SS.ToggleConstraintActuated(arm.lowerLength);
    CHECK_TRUE(Get(arm.lowerLength)->IsActuated());
    CHECK_TRUE(Tracks(arm.tip));
    CHECK_TRUE(G()->uncTracked.size() == 1);

    Platform::Path path = helper->GetAssetPath(__FILE__, "uncertainty.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    StubUndoMenus();
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->uncRepeat, JOINT_PM);
    CHECK_EQ_EPS(Get(arm.upperLength)->uncFixed, LENGTH_PM);
    CHECK_TRUE(Get(arm.elbowAngle)->uncUniform != 0);
    CHECK_TRUE(Get(arm.lowerLength)->IsActuated());
    CHECK_TRUE(Get(arm.shoulderAngle)->IsActuated());
    CHECK_TRUE(G()->uncTracked.size() == 1 && G()->uncTracked[0] == arm.tip);
    CHECK_EQ_EPS(Get(arm.elbowAngle)->UncertaintySigma(), JOINT_PM / sqrt(3.0));
    CHECK_EQ_EPS(Get(arm.shoulderAngle)->UncertaintySigma(), JOINT_PM / 3);

    // Tracked again, untracked; undone, tracked again.
    CHECK_TRUE(Tracks(arm.tip));
    CHECK_TRUE(G()->uncTracked.empty());
    SS.UndoUndo();
    CHECK_TRUE(G()->uncTracked.size() == 1);
    SS.UndoUndo();
    CHECK_TRUE(Get(arm.shoulderAngle)->uncRepeat == JOINT_PM);
}

// The tip of an arm, held by its joints and lengths, each with a ±: its
// ellipse just as the closed form has it, its spread's shares from the
// inputs together all of it; and the dimensions that measure where it is,
// each a ± of its own, just as much.
TEST_CASE(point_as_the_closed_form_has_it) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(Tracks(arm.tip));
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.FindUncertainty(hg));
    const auto &u = SS.uncertainty;
    CHECK_TRUE(u.inputs.size() == 4);
    const auto *p = PointFound(arm.tip);
    CHECK_TRUE(p != NULL);
    CHECK_TRUE(p->axes == 2);
    Eigen::Matrix3d C = SpreadOf(*p);
    CHECK_TRUE(Near(C.topLeftCorner<2, 2>(), ReachSpread(30, 45, 10, 8)));
    CHECK_TRUE(fabs(C(2, 2)) < 1e-12);
    double total = 0;
    for(const auto &s : p->shares) total += s.share;
    CHECK_TRUE(fabs(total - 1) < 1e-3);
    const auto *dx = DimFound(arm.tipX), *dy = DimFound(arm.tipY);
    CHECK_TRUE(dx && dy);
    CHECK_TRUE(fabs(dx->sigma - sqrt(C(0, 0))) < 1e-6 * sqrt(C(0, 0)));
    CHECK_TRUE(fabs(dy->sigma - sqrt(C(1, 1))) < 1e-6 * sqrt(C(1, 1)));

    // Shown so on the dimension's label, once it's drawn as found.
    SS.uncertainty.current = SS.UncertaintyShown();
    CHECK_TRUE(SS.uncertainty.current);
    CHECK_TRUE(Get(arm.tipX)->ShownLabel().find("±") != std::string::npos);
    CHECK_TRUE(Get(arm.upperLength)->ShownLabel().find("±") == std::string::npos);
}

// Found, and everything's just as it was: every parameter, every dimension,
// and what the group's solve found. Found though the group's degrees of
// freedom aren't counted as it's solved, as they're counted as it's held.
TEST_CASE(leaves_everything_as_it_was) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(Tracks(arm.tip));
    hGroup hg = SS.GW.activeGroup;
    std::vector<double> params;
    for(const Param &p : SK.param) params.push_back(p.val);
    std::vector<Constraint> constraints;
    for(const Constraint &c : SK.constraint) constraints.push_back(c);
    SolveResult how = G()->solved.how;
    int dof = G()->solved.dof;
    G()->dofCheckOk = false;
    G()->suppressDofCalculation = true;
    uint64_t key = SS.UncertaintyKey(hg);
    CHECK_TRUE(SS.FindUncertainty(hg));
    CHECK_FALSE(G()->dofCheckOk);
    CHECK_TRUE(G()->suppressDofCalculation);
    size_t i = 0;
    bool same = true;
    for(const Param &p : SK.param) same = same && (p.val == params[i++]);
    CHECK_TRUE(same && i == params.size());
    i = 0;
    for(const Constraint &c : SK.constraint) same = same && c.Equals(constraints[i++]);
    CHECK_TRUE(same);
    CHECK_TRUE(G()->solved.how == how && G()->solved.dof == dof);
    CHECK_TRUE(SS.UncertaintyKey(hg) == key);
    CHECK_TRUE(SS.UncertaintyShown());
}

// At a pose the tip's position drives, the tip held there: found as the
// robot reaches it, by its joints, so the same as by the closed form at the
// joints there. A ± given to what only aims the pose isn't an input. And
// with one of the axes it drives not marked as one, what's left free is
// said, and nothing found.
TEST_CASE(pose_aimed_by_the_tip) {
    CHECK_LOAD("workplane.slvs");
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
    CHECK_TRUE(SS.MovePoseTo(hg, 2));
    CHECK_TRUE(Solved());
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(SS.SetConstraintUncertainty(arm.tipX, false, "0.1"));
    CHECK_TRUE(Tracks(arm.tip));
    CHECK_TRUE(SS.FindUncertainty(hg));
    const auto &u = SS.uncertainty;
    CHECK_TRUE(u.inputs.size() == 4);
    CHECK_TRUE(std::find(u.aiming.begin(), u.aiming.end(), arm.tipX) != u.aiming.end());
    const auto *p = PointFound(arm.tip);
    CHECK_TRUE(p != NULL);
    double q1 = Get(arm.shoulderAngle)->JointAngleValue(), q2 = Get(arm.elbowAngle)->JointAngleValue();
    CHECK_TRUE(Near(SpreadOf(*p).topLeftCorner<2, 2>(), ReachSpread(q1, q2, 10, 8), 1e-5));

    Get(arm.shoulderAngle)->uncActuated = Constraint::UNC_ACTUATED_NO;
    CHECK_FALSE(SS.FindUncertainty(hg));
    CHECK_TRUE(SS.uncertainty.why.find("degree") != std::string::npos);
    Get(arm.shoulderAngle)->uncActuated = Constraint::UNC_ACTUATED_DEFAULT;
    CHECK_TRUE(SS.FindUncertainty(hg));
}

// A rigid tool on the forearm, tracked by a line of it: where it may be, as
// the ways it most likely goes, each a shift and a turn; together just the
// spread that the closed form gives each of its points. The forearm's length,
// which the body holds, isn't an input, its ± though it has.
TEST_CASE(rigid_body_where_it_may_be) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    Vector tip = PointAt(arm.tip), elbow = PointAt(arm.elbow);
    hRequest bracket = AddLine(tip.Plus(Vector::From(0.5, 0.5, 0)), tip.Plus(Vector::From(2, 3, 0)));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(SS.MakeRigid({ arm.forearm, bracket.entity(0) }));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Tracks(bracket.entity(0)));
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.FindUncertainty(hg));
    const auto &u = SS.uncertainty;
    CHECK_TRUE(u.bodies.size() == 1 && u.points.empty());
    CHECK_TRUE(std::find(u.inputs.begin(), u.inputs.end(), arm.lowerLength) == u.inputs.end());
    CHECK_TRUE(u.inputs.size() == 3);
    const auto &b = u.bodies[0];
    CHECK_TRUE(!b.modes.empty() && b.modes.size() <= 3);
    CHECK_TRUE(!b.edges.empty());

    // The bracket's far end, by the closed form: where the elbow is, and the
    // forearm turned, by the shoulder and the elbow, and the upper arm's
    // length; the body as it is.
    Vector end = PointAt(bracket.entity(2));
    double sd[3] = { JOINT_PM / 3, JOINT_PM / 3, LENGTH_PM / 3 };
    auto placed = [&](double q1, double q2, double l1) {
        double a = q1 * PI / 180, turn = (q1 + q2 - 75) * PI / 180;
        Vector e = Vector::From(l1 * cos(a), l1 * sin(a), 0), r = end.Minus(elbow);
        return e.Plus(Vector::From(r.x * cos(turn) - r.y * sin(turn),
                                   r.x * sin(turn) + r.y * cos(turn), 0));
    };
    Eigen::Matrix<double, 2, 3> A;
    double base[3] = { 30, 45, 10 };
    for(int k = 0; k < 3; k++) {
        double p[3], m[3];
        std::copy(base, base + 3, p);
        std::copy(base, base + 3, m);
        p[k] += 1e-6;
        m[k] -= 1e-6;
        Vector d = placed(p[0], p[1], p[2]).Minus(placed(m[0], m[1], m[2]));
        A(0, k) = d.x / 2e-6 * sd[k];
        A(1, k) = d.y / 2e-6 * sd[k];
    }
    Eigen::Matrix2d C = Eigen::Matrix2d::Zero();
    for(const auto &m : b.modes) {
        Vector d = m.shift.Plus(m.turn.Cross(end.Minus(b.about)));
        Eigen::Vector2d v(d.x, d.y);
        C += v * v.transpose();
    }
    CHECK_TRUE(Near(C, A * A.transpose(), 1e-5));
}

// What aims a pose without being a dimension, as the last link kept
// vertical, which the wrist, an axis the robot drives, then holds too:
// released, as the robot meets it by driving the wrist; the wrist's ± then
// tilting the link, as it would.
TEST_CASE(aim_that_isnt_a_dimension_released) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    Vector tip = PointAt(arm.tip);
    hRequest link3 = AddLine(tip, tip.Plus(Vector::From(0, -3, 0)));
    Constraint::ConstrainCoincident(arm.tip, link3.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link3.entity(1), link3.entity(2), {}, {}, 3);
    Constraint::Constrain(Constraint::Type::VERTICAL, Entity::NO_ENTITY, Entity::NO_ENTITY,
                          link3.entity(0));
    hConstraint wrist = AddConstraint(Constraint::Type::ANGLE, {}, {}, arm.forearm,
                                      link3.entity(0), 0);
    Get(wrist)->ModifyToSatisfy();
    Get(wrist)->reference = true;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ wrist }, Command::JOINT_ANGLE);
    CHECK_TRUE(Solved());
    CHECK_FALSE(Get(wrist)->IsActuated());
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(SS.SetConstraintUncertainty(wrist, false, "0.3"));
    SS.ToggleConstraintActuated(wrist);
    CHECK_TRUE(Get(wrist)->IsActuated());
    CHECK_TRUE(Tracks(link3.entity(2)));
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.FindUncertainty(hg));
    const auto &u = SS.uncertainty;
    CHECK_TRUE(std::find(u.inputs.begin(), u.inputs.end(), wrist) != u.inputs.end());
    CHECK_TRUE(u.released.size() == 1 &&
               Get(u.released[0])->type == Constraint::Type::VERTICAL);
    const auto *p = PointFound(link3.entity(2));
    CHECK_TRUE(p != NULL);
    // By the closed form: the tip, and the link from it, turned by all
    // three joints, the wrist with the rest.
    auto end = [](const double *q) {
        Vector t = Reach(q[0], q[1], q[3], q[4]);
        double a = (q[0] + q[1] + q[2]) * PI / 180;
        return t.Plus(Vector::From(3 * cos(a), 3 * sin(a), 0));
    };
    double base[5] = { 30, 45, -165, 10, 8 },
           sd[5] = { JOINT_PM / 3, JOINT_PM / 3, JOINT_PM / 3, LENGTH_PM / 3, LENGTH_PM / 3 };
    Eigen::Matrix<double, 2, 5> A;
    for(int k = 0; k < 5; k++) {
        double pl[5], mi[5];
        std::copy(base, base + 5, pl);
        std::copy(base, base + 5, mi);
        pl[k] += 1e-6;
        mi[k] -= 1e-6;
        Vector d = end(pl).Minus(end(mi));
        A(0, k) = d.x / 2e-6 * sd[k];
        A(1, k) = d.y / 2e-6 * sd[k];
    }
    CHECK_TRUE(Near(SpreadOf(*p).topLeftCorner<2, 2>(), A * A.transpose(), 1e-5));
    // Found again, the release kept, and the same.
    Eigen::Matrix3d before = SpreadOf(*p);
    CHECK_TRUE(SS.FindUncertainty(hg));
    CHECK_TRUE(Near(SpreadOf(*PointFound(link3.entity(2))), before));
    CHECK_TRUE(Solved());
}

// Likewise in a group allowed to be held twice over, where the solve doesn't
// say by what.
TEST_CASE(aim_released_where_held_twice_over_is_allowed) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    Vector tip = PointAt(arm.tip);
    hRequest link3 = AddLine(tip, tip.Plus(Vector::From(0, -3, 0)));
    Constraint::ConstrainCoincident(arm.tip, link3.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link3.entity(1), link3.entity(2), {}, {}, 3);
    hConstraint vertical = Constraint::Constrain(Constraint::Type::VERTICAL, Entity::NO_ENTITY,
                                                 Entity::NO_ENTITY, link3.entity(0));
    hConstraint wrist = AddConstraint(Constraint::Type::ANGLE, {}, {}, arm.forearm,
                                      link3.entity(0), 0);
    Get(wrist)->ModifyToSatisfy();
    Get(wrist)->reference = true;
    // And what's only measured, which this one alone has.
    hConstraint across = AddConstraint(Constraint::Type::PT_PT_DISTANCE, arm.shoulder,
                                       link3.entity(2), {}, {}, 0);
    Get(across)->reference = true;
    Get(across)->ModifyToSatisfy();
    G()->allowRedundant = true;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ wrist }, Command::JOINT_ANGLE);
    CHECK_TRUE(Solved());
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(SS.SetConstraintUncertainty(wrist, false, "0.3"));
    SS.ToggleConstraintActuated(wrist);
    CHECK_TRUE(Tracks(link3.entity(2)));
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.FindUncertainty(hg));
    const auto &u = SS.uncertainty;
    CHECK_TRUE(u.released.size() == 1 && u.released[0] == vertical);
    CHECK_TRUE(DimFound(across) != NULL && DimFound(across)->sigma > 0);
    CHECK_TRUE(G()->allowRedundant);
    CHECK_FALSE(Get(vertical)->reference);
}

// Shown in the sketch: the tip's ellipses and the tool's outlines where it
// may be, drawn larger, saying how much, as they're small at this scale.
TEST_CASE(shown_in_the_sketch) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    Vector tip = PointAt(arm.tip);
    hRequest bracket = AddLine(tip.Plus(Vector::From(0.5, 0.5, 0)), tip.Plus(Vector::From(2, 3, 0)));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(SS.MakeRigid({ arm.forearm, bracket.entity(0) }));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Tracks(arm.elbow));
    CHECK_TRUE(Tracks(bracket.entity(0)));
    CHECK_TRUE(SS.FindUncertainty(SS.GW.activeGroup));
    SS.GW.ClearSelection();
    SS.GW.scale = 14;
    CHECK_RENDER("render.png");
}

static bool Says(TextGridWindow &w, const char *what) {
    bool said = false;
    for(int r = 0; r < w.rows; r++) {
        std::string s;
        for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
            uint32_t ch = w.text[r][c];
            s += (ch < 0x80) ? (char)ch : '?';
        }
        if(s.find(what) != std::string::npos) said = true;
    }
    return said;
}

// Found again once anything it's found from changes, as it is once nothing's
// moving, and not shown till then; and listed in the motion window, and on
// each dimension's page.
TEST_CASE(found_again_and_listed) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(Tracks(arm.tip));
    SS.uncertainty.key = 0;
    SS.UpdateUncertainty();
    CHECK_TRUE(SS.UncertaintyShown());
    double was = PointFound(arm.tip)->axis[0].Magnitude();

    CHECK_TRUE(SS.SetConstraintUncertainty(arm.shoulderAngle, false, "3"));
    CHECK_FALSE(SS.UncertaintyShown());
    SS.UpdateUncertainty();
    CHECK_TRUE(SS.UncertaintyShown());
    CHECK_TRUE(PointFound(arm.tip)->axis[0].Magnitude() > 2 * was);

    SS.GW.showMotionWindow = true;
    SS.MW.tab = MotionWindow::TAB_UNCERTAINTY;
    SS.MW.canvas = std::make_shared<CairoPixmapRenderer>();
    SS.MW.Show();
    CHECK_TRUE(Says(SS.MW, "inputs"));
    CHECK_TRUE(Says(SS.MW, "99% within"));
    CHECK_TRUE(Says(SS.MW, "measured"));
    CHECK_TRUE(Says(SS.MW, "found in"));
    SS.MW.canvas = nullptr;
    SS.MW.tab = MotionWindow::TAB_TIMING;
    SS.GW.showMotionWindow = false;

    SS.TW.canvas = std::make_shared<CairoPixmapRenderer>();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.shoulderAngle);
    SS.TW.Show();
    CHECK_TRUE(Says(SS.TW, " repeat  3"));
    CHECK_TRUE(Says(SS.TW, "an axis the robot drives"));
    CHECK_TRUE(Says(SS.TW, "spread evenly"));
    SS.TW.canvas = nullptr;
    SS.GW.ClearSelection();
}

// A passive joint, which only measures: its spread found from the geometry,
// as the joints that drive go, not left at none. With the last link kept
// vertical, the wrist turns back what the shoulder and elbow turn, so it's
// spread as they are together.
TEST_CASE(passive_joint_measured) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    Vector tip = PointAt(arm.tip);
    hRequest link3 = AddLine(tip, tip.Plus(Vector::From(0, -3, 0)));
    Constraint::ConstrainCoincident(arm.tip, link3.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link3.entity(1), link3.entity(2), {}, {}, 3);
    Constraint::Constrain(Constraint::Type::VERTICAL, Entity::NO_ENTITY, Entity::NO_ENTITY,
                          link3.entity(0));
    hConstraint wrist = AddConstraint(Constraint::Type::ANGLE, {}, {}, arm.forearm,
                                      link3.entity(0), 0);
    Get(wrist)->ModifyToSatisfy();
    Get(wrist)->reference = true;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ wrist }, Command::JOINT_ANGLE);
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(Tracks(link3.entity(2)));
    CHECK_TRUE(SS.FindUncertainty(SS.GW.activeGroup));
    const auto *d = DimFound(wrist);
    CHECK_TRUE(d != NULL);
    CHECK_TRUE(fabs(d->sigma - sqrt(2.0) * JOINT_PM / 3) < 1e-4 * d->sigma);
}

// What a solve held at its limit, as it was there: held as it is instead,
// so a reference past its limits still only measures, and a joint still
// takes its ±. And the limit held again after.
TEST_CASE(held_at_a_limit) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(Tracks(arm.tip));
    Get(arm.tipX)->limitHeld = Constraint::LIMIT_MAX;
    Get(arm.elbowAngle)->limitHeld = Constraint::LIMIT_MIN;
    CHECK_TRUE(SS.FindUncertainty(SS.GW.activeGroup));
    CHECK_TRUE(Near(SpreadOf(*PointFound(arm.tip)).topLeftCorner<2, 2>(), ReachSpread(30, 45, 10, 8)));
    CHECK_TRUE(Get(arm.tipX)->limitHeld == Constraint::LIMIT_MAX);
    CHECK_TRUE(Get(arm.elbowAngle)->limitHeld == Constraint::LIMIT_MIN);
}

// A pose the tip's position drives, its height the same at every pose, as
// along a level line: released all the same, as what aims the pose, not
// held as if it were the mechanism's own.
TEST_CASE(aimed_the_same_at_every_pose) {
    CHECK_LOAD("workplane.slvs");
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
    Constraint *y = Get(arm.tipY);
    for(int i = 0; i < 3; i++) y->poseValue[i] = y->poseValue[2];
    SS.MarkGroupDirty(hg);
    CHECK_TRUE(SS.MovePoseTo(hg, 2));
    CHECK_TRUE(Solved());
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(Tracks(arm.tip));
    CHECK_TRUE(SS.FindUncertainty(hg));
    CHECK_TRUE(DimFound(arm.tipY) != NULL);
    double q1 = Get(arm.shoulderAngle)->JointAngleValue(), q2 = Get(arm.elbowAngle)->JointAngleValue();
    CHECK_TRUE(Near(SpreadOf(*PointFound(arm.tip)).topLeftCorner<2, 2>(), ReachSpread(q1, q2, 10, 8), 1e-5));
}

// With one input alone, a point's spread is along a line; held at 99% as
// a spread along a line is, not as one in a plane.
TEST_CASE(spread_along_a_line) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    CHECK_TRUE(SS.SetConstraintUncertainty(arm.shoulderAngle, false, "0.3"));
    CHECK_TRUE(Tracks(arm.tip));
    CHECK_TRUE(SS.FindUncertainty(SS.GW.activeGroup));
    const auto *p = PointFound(arm.tip);
    CHECK_TRUE(p != NULL && p->axes == 1);
    CHECK_EQ_EPS(SolveSpaceUI::UncertaintyRadius(1, 2), 2.576);
    CHECK_EQ_EPS(SolveSpaceUI::UncertaintyRadius(2, 2), 3.035);
    // The tip turns about the shoulder, as far as it is from it.
    double r = PointAt(arm.tip).Magnitude();
    CHECK_TRUE(fabs(p->axis[0].Magnitude() - r * (0.1 * PI / 180)) < 1e-6);
}

// The ± on a label is of the sketch as it's drawn on the screen: not on what
// else draws it after, as an export does.
TEST_CASE(labels_only_as_drawn) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(Tracks(arm.tip));
    CHECK_TRUE(SS.FindUncertainty(SS.GW.activeGroup));
    CHECK_TRUE(SS.UncertaintyShown());
    CHECK_RENDER("render_labels.png");
    CHECK_FALSE(SS.uncertainty.current);
    CHECK_TRUE(Get(arm.tipX)->ShownLabel().find("±") == std::string::npos);
}

// Found again as a dimension's limits change, which change what holds the
// mechanism, though nothing moves.
TEST_CASE(found_again_as_limits_change) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    CHECK_TRUE(GiveArmUncertainty(arm));
    CHECK_TRUE(Tracks(arm.tip));
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.FindUncertainty(hg));
    uint64_t key = SS.UncertaintyKey(hg);
    Get(arm.upperLength)->limits = Constraint::LIMIT_MAX;
    Get(arm.upperLength)->limitMax = 20;
    CHECK_TRUE(SS.UncertaintyKey(hg) != key);
    SS.ScheduleUncertainty();
    CHECK_FALSE(SS.UncertaintyShown());
    // Not found at all while it's not shown.
    SS.uncertainty.hidden = true;
    CHECK_FALSE(SS.UncertaintyWanted(hg));
    SS.uncertainty.hidden = false;
    CHECK_TRUE(SS.UncertaintyWanted(hg));
}

// Out of pose mode, with poses taught: just a sketch, held by all that holds
// it, though it differs from pose to pose, as a joint not marked an axis.
TEST_CASE(out_of_pose_mode) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 30);
    CHECK_FALSE(G()->PoseModeActive());
    CHECK_TRUE(GiveArmUncertainty(arm));
    Get(arm.shoulderAngle)->uncActuated = Constraint::UNC_ACTUATED_NO;
    CHECK_TRUE(Tracks(arm.tip));
    CHECK_TRUE(SS.FindUncertainty(hg));
    CHECK_TRUE(Near(SpreadOf(*PointFound(arm.tip)).topLeftCorner<2, 2>(), ReachSpread(30, 45, 10, 8)));
}
