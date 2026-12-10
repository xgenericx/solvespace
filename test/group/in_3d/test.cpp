#include "solvespace.h"

#include "harness.h"

// The ratios, lists of dimensions, joint angles, followers and poses, in a
// sketch in 3d, drawn in no workplane.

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

static bool Near(Vector a, Vector b) {
    return a.Minus(b).Magnitude() < 1e-5;
}

static Group *G() {
    return SK.GetGroup(SS.GW.activeGroup);
}

static bool Solved() {
    return G()->IsSolvedOkay();
}

static Constraint *Get(hConstraint hc) {
    return SK.GetConstraint(hc);
}

// Make the active group a sketch in 3d, after the fixture's sketch in a
// workplane, emptied of its two lines.
static void Sketch3d() {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    Group g = {};
    g.type = Group::Type::DRAWING_3D;
    g.name = "sketch-in-3d";
    g.visible = true;
    g.color = RGBi(100, 100, 100);
    g.scale = 1;
    g.order = SK.GetGroup(SS.GW.activeGroup)->order + 1;
    SK.group.AddAndAssignId(&g);
    SS.GW.activeGroup = g.h;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SK.GetGroup(g.h)->Activate();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

static hConstraint AddConstraint(Constraint::Type type, hEntity ptA, hEntity ptB,
                                 hEntity entityA, hEntity entityB, double value,
                                 hEntity workplane = Entity::FREE_IN_3D) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = workplane;
    c.type = type;
    c.ptA = ptA;
    c.ptB = ptB;
    c.entityA = entityA;
    c.entityB = entityB;
    c.valA = value;
    return Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
}

static void Lock(hEntity point) {
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, point,
                          Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
}

static void RunCommand(std::vector<hConstraint> constraints, std::vector<hEntity> entities,
                       Command cmd) {
    StubUndoMenus();
    SS.GW.ClearSelection();
    for(hConstraint hc : constraints) SS.GW.MakeSelected(hc);
    for(hEntity he : entities) SS.GW.MakeSelected(he);
    Constraint::MenuConstrain(cmd);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static void SetValue(hConstraint hc, double value) {
    Get(hc)->ApplyEditedValue(ssprintf("%.17g", value));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static double LineLength(hEntity line) {
    Entity *e = SK.GetEntity(line);
    return PointAt(e->point[0]).Minus(PointAt(e->point[1])).Magnitude();
}

// The reference workplane whose normal is n: XY, YZ or ZX.
static hEntity ReferencePlane(Vector n) {
    for(int i = 1; i <= 3; i++) {
        hEntity he = hRequest{ (uint32_t)i }.entity(0);
        if(SK.GetEntity(he)->Normal()->NormalN().Equals(n)) return he;
    }
    return Entity::NO_ENTITY;
}

// A tripod: three fixed feet, and from each a leg to an apex that they share,
// which the three lengths of the legs place in 3d.
struct Tripod {
    Vector feet[3];
    hEntity apex;
    hEntity legs[3];
    hConstraint lengths[3];
};

static Tripod MakeTripod(Vector apex) {
    Tripod t = {};
    t.feet[0] = Vector::From(0, 0, 0);
    t.feet[1] = Vector::From(20, 0, 0);
    t.feet[2] = Vector::From(0, 20, 0);
    hEntity top[3];
    for(int i = 0; i < 3; i++) {
        hRequest leg = AddLine(t.feet[i], apex);
        t.legs[i] = leg.entity(0);
        top[i] = leg.entity(2);
        Lock(leg.entity(1));
    }
    t.apex = top[0];
    Constraint::ConstrainCoincident(top[0], top[1]);
    Constraint::ConstrainCoincident(top[0], top[2]);
    for(int i = 0; i < 3; i++) {
        hEntity foot = SK.GetEntity(t.legs[i])->point[0];
        t.lengths[i] = AddConstraint(Constraint::Type::PT_PT_DISTANCE, foot, top[i], {}, {},
                                     apex.Minus(t.feet[i]).Magnitude());
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return t;
}

// Where the apex is, above the plane of the feet, for these lengths of legs.
static Vector Trilaterate(double d0, double d1, double d2) {
    double x = (d0*d0 - d1*d1 + 400) / 40, y = (d0*d0 - d2*d2 + 400) / 40;
    return Vector::From(x, y, sqrt(d0*d0 - x*x - y*y));
}

// Move the apex to there, by the lengths of the legs.
static void PutApex(Tripod *t, Vector at) {
    for(int i = 0; i < 3; i++) Get(t->lengths[i])->valA = at.Minus(t->feet[i]).Magnitude();
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static double Lerp(double a, double b, double t) {
    return a + t * (b - a);
}

// The tripod taught three poses, its apex at each of these.
static const Vector APEX_A = Vector::From(5, 5, 10),
                    APEX_B = Vector::From(12, 6, 8),
                    APEX_C = Vector::From(6, 12, 12);

static Tripod TaughtTripod() {
    Tripod t = MakeTripod(APEX_A);
    SS.TeachPose(SS.GW.activeGroup, 0);
    PutApex(&t, APEX_B);
    SS.TeachPose(SS.GW.activeGroup, 1);
    PutApex(&t, APEX_C);
    SS.TeachPose(SS.GW.activeGroup, 2);
    return t;
}

// The length of each leg at S, going from pose to pose.
static double LegAt(const Tripod &t, int i, double s) {
    const Vector apexes[3] = { APEX_A, APEX_B, APEX_C };
    int k = (s < 1) ? 0 : 1;
    double from = apexes[k].Minus(t.feet[i]).Magnitude(),
           to   = apexes[k + 1].Minus(t.feet[i]).Magnitude();
    return Lerp(from, to, s - k);
}

TEST_CASE(group_is_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    CHECK_TRUE(G()->type == Group::Type::DRAWING_3D);
    CHECK_TRUE(SS.GW.ActiveWorkplane() == Entity::FREE_IN_3D);
    hRequest hr = AddLine(Vector::From(1, 2, 3), Vector::From(4, 5, 6));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetRequest(hr)->workplane == Entity::FREE_IN_3D);
    CHECK_TRUE(Near(PointAt(hr.entity(2)), Vector::From(4, 5, 6)));
    for(Vector n : { Vector::From(0, 0, 1), Vector::From(1, 0, 0), Vector::From(0, 1, 0) }) {
        CHECK_TRUE(ReferencePlane(n) != Entity::NO_ENTITY);
    }
}

// Length ratios between any number of lines in 3d, by their true lengths:
// fixing the length of the one that they're all in ratio to scales them all.
TEST_CASE(ratio_of_3d_lines) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    hRequest a = AddLine(Vector::From(0, 0, 0), Vector::From(3, 4, 12));
    hRequest b = AddLine(Vector::From(10, 0, 0), Vector::From(10, 6, 8));
    hRequest c = AddLine(Vector::From(0, 10, 0), Vector::From(2, 12, 1));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    double la = LineLength(a.entity(0)), lb = LineLength(b.entity(0)), lc = LineLength(c.entity(0));
    CHECK_EQ_EPS(la, 13);

    RunCommand({}, { a.entity(0), b.entity(0), c.entity(0) }, Command::RATIO);
    int ratios = 0;
    for(const Constraint &k : SK.constraint) {
        if(k.type != Constraint::Type::LENGTH_RATIO) continue;
        ratios++;
        CHECK_TRUE(k.workplane == Entity::FREE_IN_3D);
        CHECK_TRUE(k.entityA == a.entity(0));
        CHECK_EQ_EPS(k.valA, la / LineLength(k.entityB));
    }
    CHECK_TRUE(ratios == 2);
    CHECK_TRUE(Solved());

    hConstraint length = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                       a.entity(1), a.entity(2), {}, {}, 26);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(LineLength(a.entity(0)), 26);
    CHECK_EQ_EPS(LineLength(b.entity(0)), 2 * lb);
    CHECK_EQ_EPS(LineLength(c.entity(0)), 2 * lc);
    CHECK_TRUE(length.v != 0);
}

// The list of dimensions works on 3d ones: making one a reference frees what
// it held, and a value given moves the sketch in 3d.
TEST_CASE(dimension_list_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    Tripod t = MakeTripod(APEX_A);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);

    TextWindow::ScreenToggleConstraintReference(0, t.lengths[2].v);
    CHECK_TRUE(Get(t.lengths[2])->reference);
    CHECK_TRUE(G()->solved.dof == 1);
    TextWindow::ScreenToggleConstraintReference(0, t.lengths[2].v);
    CHECK_TRUE(G()->solved.dof == 0);

    Vector to = Vector::From(6, 7, 9);
    SetValue(t.lengths[0], to.Minus(t.feet[0]).Magnitude());
    SetValue(t.lengths[1], to.Minus(t.feet[1]).Magnitude());
    SetValue(t.lengths[2], to.Minus(t.feet[2]).Magnitude());
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(t.apex), to));
}

// Poses of a sketch in 3d: at every S, the legs are in proportion between
// the poses, and the apex is where those lengths put it.
TEST_CASE(poses_move_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    Tripod t = TaughtTripod();
    CHECK_TRUE(G()->PoseCount() == 3);
    CHECK_TRUE(Near(PointAt(t.apex), APEX_C));
    SS.SetPoseMode(SS.GW.activeGroup, true);
    CHECK_TRUE(G()->solved.dof == 0);

    for(double s : { 0.0, 0.5, 1.0, 1.25, 2.0, 0.75, 1.5 }) {
        CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, s));
        CHECK_TRUE(Solved());
        for(int i = 0; i < 3; i++) CHECK_EQ_EPS(Get(t.lengths[i])->valA, LegAt(t, i, s));
        CHECK_TRUE(Near(PointAt(t.apex), Trilaterate(LegAt(t, 0, s), LegAt(t, 1, s),
                                                     LegAt(t, 2, s))));
    }
    CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, 0));
    CHECK_TRUE(Near(PointAt(t.apex), APEX_A));
}

// The apex's position, as its signed distances from the three planes of the
// references: which only measure, until chosen to drive a move.
static void AddApexPosition(Tripod *t, hConstraint position[3]) {
    const Vector normals[3] = {
        Vector::From(1, 0, 0), Vector::From(0, 1, 0), Vector::From(0, 0, 1) };
    for(int i = 0; i < 3; i++) {
        position[i] = AddConstraint(Constraint::Type::PT_PLANE_DISTANCE, t->apex, {},
                                    ReferencePlane(normals[i]), {}, 0);
        Get(position[i])->reference = true;
        Get(position[i])->ModifyToSatisfy();
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

// A move in 3d driven by the apex's position rather than the legs goes in a
// straight line, the legs only measuring.
TEST_CASE(straight_move_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    Tripod t = MakeTripod(APEX_A);
    hConstraint position[3];
    AddApexPosition(&t, position);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    PutApex(&t, APEX_B);
    SS.TeachPose(hg, 1);
    for(int i = 0; i < 3; i++) CHECK_TRUE(Get(position[i])->poseFree & (1 << 1));

    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.05));
    // The legs free; the position drives.
    for(int i = 0; i < 3; i++) SS.SetPoseState(t.lengths[i], Constraint::POSE_FREE);
    for(int i = 0; i < 3; i++) SS.SetPoseState(position[i], Constraint::POSE_DRIVES);
    for(int i = 0; i < 3; i++) {
        CHECK_TRUE(Get(position[i])->IsPoseDriver());
        CHECK_TRUE(Get(t.lengths[i])->ActsAsReference());
    }
    for(double s : { 0.0, 0.25, 0.5, 0.75, 1.0, 0.4 }) {
        CHECK_TRUE(SS.MovePoseTo(hg, s));
        CHECK_TRUE(Solved());
        CHECK_TRUE(G()->solved.dof == 0);
        CHECK_TRUE(Near(PointAt(t.apex), APEX_A.Plus(APEX_B.Minus(APEX_A).ScaledBy(s))));
        // The legs measure where that is.
        CHECK_EQ_EPS(Get(t.lengths[0])->valA, PointAt(t.apex).Magnitude());
    }

    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.group == hg);
    CHECK_TRUE(SS.poseWalk.segmentDof.size() == 1);
    CHECK_TRUE(SS.poseWalk.segmentDof[0] == 0);
    CHECK_TRUE(SS.poseWalk.segmentSolved[0]);
}

// Dragging the apex in 3d moves along the moves, from one to the next, and
// stops at the last pose.
TEST_CASE(drag_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    Tripod t = TaughtTripod();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0));

    // Along the path that the apex takes, and on beyond its end, the way
    // that the path was going there.
    auto pathAt = [&](double s) {
        return Trilaterate(LegAt(t, 0, s), LegAt(t, 1, s), LegAt(t, 2, s));
    };
    Vector onward = pathAt(2).Minus(pathAt(1.95));
    SS.GW.pending.point = t.apex;
    for(int step = 1; step <= 60; step++) {
        double s = step / 20.0;
        Vector target = (s <= 2) ? pathAt(s)
                                 : APEX_C.Plus(onward.ScaledBy((s - 2) * 20));
        SK.GetEntity(t.apex)->PointForceTo(target);
        SS.MarkGroupDirty(hg);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        CHECK_TRUE(Solved());
        CHECK_TRUE(G()->poseS >= 0 && G()->poseS <= 2);
    }
    SS.GW.pending.point = {};
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_EQ_EPS(G()->poseS, 2);
    CHECK_TRUE(Near(PointAt(t.apex), APEX_C));
    CHECK_TRUE(G()->solved.dof == 0);
}

// The preview in 3d: the path of the apex, and the legs at each step.
TEST_CASE(preview_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    Tripod t = TaughtTripod();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 1.5));

    SS.GW.ClearSelection();
    SS.GW.MakeSelected(t.apex);
    SS.TogglePosePreview(hg);
    int steps = G()->PoseSteps();
    CHECK_TRUE(SS.posePreview.paths.size() == 1);
    CHECK_TRUE((int)SS.posePreview.paths[0].size() == 2 * steps + 1);
    for(int k = 0; k <= 2 * steps; k++) {
        double s = (double)k / steps;
        CHECK_TRUE(SS.posePreview.flags[k] == SolveSpaceUI::POSE_SAMPLE_OK);
        CHECK_TRUE(Near(SS.posePreview.paths[0][k],
                        Trilaterate(LegAt(t, 0, s), LegAt(t, 1, s), LegAt(t, 2, s))));
        // All three legs move, each a single line.
        CHECK_TRUE(SS.posePreview.frames[k].size() == 3);
    }
    // And everything is as it was.
    CHECK_EQ_EPS(G()->poseS, 1.5);
    CHECK_TRUE(Near(PointAt(t.apex),
                    Trilaterate(LegAt(t, 0, 1.5), LegAt(t, 1, 1.5), LegAt(t, 2, 1.5))));
}

namespace {
// Two links meeting at a joint, drawn in 3d.
struct Joint {
    hEntity base, joint, tip;
    hEntity linkA, linkB;
    hConstraint angle;
};
}

static Joint MakeJoint(Vector base, Vector joint, Vector tip, hEntity workplane) {
    Joint j = {};
    hRequest ra = AddLine(base, joint), rb = AddLine(joint, tip);
    j.linkA = ra.entity(0);
    j.linkB = rb.entity(0);
    j.base = ra.entity(1);
    j.joint = ra.entity(2);
    j.tip = rb.entity(2);
    Constraint::ConstrainCoincident(ra.entity(2), rb.entity(1));
    Lock(j.base);
    Lock(j.joint);
    j.angle = AddConstraint(Constraint::Type::ANGLE, {}, {}, j.linkA, j.linkB, 0, workplane);
    Get(j.angle)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return j;
}

// The angle at the joint, as seen along the normal n, from straight on past
// it to the second link.
static double AngleAbout(const Joint &j, Vector n) {
    Vector a = PointAt(j.joint).Minus(PointAt(j.base)),
           b = PointAt(j.tip).Minus(PointAt(j.joint));
    a = a.Minus(n.ScaledBy(n.Dot(a)));
    b = b.Minus(n.ScaledBy(n.Dot(b)));
    return atan2(n.Dot(a.Cross(b)), a.Dot(b)) * 180 / PI;
}

// A joint angle in a workplane of a sketch in 3d works as in a sketch in that
// workplane, about its normal, even with the links out of it; one that isn't
// in a workplane can't be, without an axis to turn about.
TEST_CASE(joint_in_a_plane_of_a_3d_group) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    hEntity xy = ReferencePlane(Vector::From(0, 0, 1));
    Joint j = MakeJoint(Vector::From(0, 0, 0), Vector::From(10, 0, 3),
                        Vector::From(15, 5, 6), xy);
    RunCommand({ j.angle }, {}, Command::JOINT_ANGLE);
    CHECK_TRUE(Get(j.angle)->IsJointAngle());
    CHECK_EQ_EPS(Get(j.angle)->valA, 45);
    CHECK_EQ_EPS(AngleAbout(j, Vector::From(0, 0, 1)), 45);

    for(double degrees : { 450.0, -30.0, 180.0 }) {
        SetValue(j.angle, degrees);
        CHECK_TRUE(Solved());
        double at = AngleAbout(j, Vector::From(0, 0, 1)), d = fmod(fabs(at - degrees), 360);
        CHECK_TRUE(std::min(d, 360 - d) < 1e-6);
    }

    Joint free = MakeJoint(Vector::From(0, 20, 0), Vector::From(10, 20, 3),
                           Vector::From(15, 25, 6), Entity::FREE_IN_3D);
    RunCommand({ free.angle }, {}, Command::JOINT_ANGLE);
    CHECK_FALSE(Get(free.angle)->IsJointAngle());
}

// In 3d, not in a workplane, a joint angle turns about an axis chosen for it,
// a line segment, however it's tilted; and by the right hand rule about the
// line's direction, counting turns, as in a workplane.
TEST_CASE(joint_about_an_axis_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    Joint j = MakeJoint(Vector::From(0, 20, 0), Vector::From(10, 20, 3),
                        Vector::From(15, 25, 6), Entity::FREE_IN_3D);
    Vector along = Vector::From(1, 2, 4).WithMagnitude(1);
    hRequest axis = AddLine(PointAt(j.joint), PointAt(j.joint).Plus(along.ScaledBy(5)));
    Lock(axis.entity(1));
    Lock(axis.entity(2));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    // A line's direction is from its second point to its first.
    Vector n = SK.GetEntity(axis.entity(0))->VectorGetNum().WithMagnitude(1);
    CHECK_TRUE(n.Equals(along.ScaledBy(-1)));

    RunCommand({ j.angle }, { axis.entity(0) }, Command::JOINT_ANGLE);
    CHECK_TRUE(Get(j.angle)->IsJointAngle());
    CHECK_TRUE(Get(j.angle)->entityC == axis.entity(0));
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(j.angle)->valA, AngleAbout(j, n));
    for(double degrees : { 450.0, -30.0, 170.0 }) {
        SetValue(j.angle, degrees);
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(Get(j.angle)->valA, degrees);
        double at = AngleAbout(j, n), d = fmod(fabs(at - degrees), 360);
        CHECK_TRUE(std::min(d, 360 - d) < 1e-6);
    }

    // Toggled, it's the plain angle again, and back, about the same axis.
    RunCommand({ j.angle }, {}, Command::JOINT_ANGLE);
    CHECK_FALSE(Get(j.angle)->IsJointAngle());
    RunCommand({ j.angle }, {}, Command::JOINT_ANGLE);
    CHECK_TRUE(Get(j.angle)->IsJointAngle());
    CHECK_TRUE(Get(j.angle)->entityC == axis.entity(0));

    // Not about one of its own lines.
    Joint k = MakeJoint(Vector::From(0, -20, 0), Vector::From(10, -20, 3),
                        Vector::From(15, -15, 6), Entity::FREE_IN_3D);
    RunCommand({ k.angle }, { k.linkA }, Command::JOINT_ANGLE);
    CHECK_FALSE(Get(k.angle)->IsJointAngle());
    // And in a workplane, only about its normal.
    hEntity xy = ReferencePlane(Vector::From(0, 0, 1));
    Joint w = MakeJoint(Vector::From(30, 0, 0), Vector::From(40, 0, 3),
                        Vector::From(45, 5, 6), xy);
    RunCommand({ w.angle }, { axis.entity(0) }, Command::JOINT_ANGLE);
    CHECK_FALSE(Get(w.angle)->IsJointAngle());
}

// An arm in 3d: a turret turning about a fixed upright axis, and on it a
// shoulder, turning about a pin across the turret, which turns with it.
struct Arm3d {
    hEntity upright, across, turret, pin, link;
    hEntity elbow;
    hConstraint base, shoulder;
};
static const Vector SHOULDER = Vector::From(0, 0, 0);

// Where the elbow is for these joint angles: the turret at the base angle
// round from x, and the link raised by minus the shoulder angle from it.
static Vector ElbowAt(double baseDegrees, double shoulderDegrees) {
    double a = baseDegrees * PI / 180, e = -shoulderDegrees * PI / 180;
    Vector h = Vector::From(cos(a), sin(a), 0);
    return SHOULDER.Plus(h.ScaledBy(10 * cos(e))).Plus(Vector::From(0, 0, 10 * sin(e)));
}

static Arm3d MakeArm3d(double baseDegrees, double shoulderDegrees) {
    Arm3d arm = {};
    double a = baseDegrees * PI / 180;
    Vector h = Vector::From(cos(a), sin(a), 0), p = Vector::From(-sin(a), cos(a), 0);
    // Fixed: the upright, pointing up, and the line along x that the turret
    // turns from.
    hRequest upright = AddLine(SHOULDER, SHOULDER.Minus(Vector::From(0, 0, 10))),
             across = AddLine(SHOULDER.Plus(Vector::From(10, 0, 0)), SHOULDER);
    for(hRequest r : { upright, across }) {
        Lock(r.entity(1));
        Lock(r.entity(2));
    }
    // Each from its far end to the shoulder, so pointing out from it.
    hRequest turret = AddLine(SHOULDER.Plus(h.ScaledBy(5)), SHOULDER),
             pin = AddLine(SHOULDER.Plus(p.ScaledBy(3)), SHOULDER),
             link = AddLine(ElbowAt(baseDegrees, shoulderDegrees), SHOULDER);
    for(hRequest r : { turret, pin, link }) {
        Constraint::ConstrainCoincident(r.entity(2), upright.entity(1));
    }
    arm.upright = upright.entity(0);
    arm.across = across.entity(0);
    arm.turret = turret.entity(0);
    arm.pin = pin.entity(0);
    arm.link = link.entity(0);
    arm.elbow = link.entity(1);
    auto perpendicular = [](hEntity a, hEntity b) {
        Constraint::Constrain(Constraint::Type::PERPENDICULAR, Entity::NO_ENTITY,
                              Entity::NO_ENTITY, a, b);
    };
    perpendicular(arm.turret, arm.upright);
    perpendicular(arm.pin, arm.upright);
    perpendicular(arm.pin, arm.turret);
    perpendicular(arm.link, arm.pin);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, turret.entity(1), turret.entity(2), {}, {}, 5);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, pin.entity(1), pin.entity(2), {}, {}, 3);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link.entity(1), link.entity(2), {}, {}, 10);

    arm.base = AddConstraint(Constraint::Type::ANGLE, {}, {}, arm.across, arm.turret, 0);
    arm.shoulder = AddConstraint(Constraint::Type::ANGLE, {}, {}, arm.turret, arm.link, 0);
    for(hConstraint hc : { arm.base, arm.shoulder }) Get(hc)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ arm.base }, { arm.upright }, Command::JOINT_ANGLE);
    RunCommand({ arm.shoulder }, { arm.pin }, Command::JOINT_ANGLE);
    return arm;
}

// The arm's joints read the angles that it was drawn at, and set, put it
// where those angles do, the shoulder's axis turning with the turret.
TEST_CASE(arm_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    Arm3d arm = MakeArm3d(20, -45);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_EQ_EPS(Get(arm.base)->valA, 20);
    CHECK_EQ_EPS(Get(arm.shoulder)->valA, -45);

    for(auto angles : std::vector<std::pair<double, double>>{
            { 30, -45 }, { 30, -60 }, { 120, 30 }, { 450, -10 }, { -90, 0 } }) {
        SetValue(arm.base, angles.first);
        SetValue(arm.shoulder, angles.second);
        CHECK_TRUE(Solved());
        CHECK_TRUE(G()->solved.dof == 0);
        CHECK_EQ_EPS(Get(arm.base)->valA, angles.first);
        CHECK_EQ_EPS(Get(arm.shoulder)->valA, angles.second);
        CHECK_TRUE(Near(PointAt(arm.elbow), ElbowAt(angles.first, angles.second)));
        // The pin is across the turret, however it's turned.
        double a = angles.first * PI / 180;
        Vector pin = SK.GetEntity(arm.pin)->VectorGetNum().WithMagnitude(1);
        CHECK_TRUE(pin.Equals(Vector::From(-sin(a), cos(a), 0)));
    }

    // Measured the other way round, with U, the arm doesn't move.
    Vector elbow = PointAt(arm.elbow);
    RunCommand({ arm.shoulder }, {}, Command::OTHER_ANGLE);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(arm.elbow), elbow));
    CHECK_EQ_EPS(Get(arm.shoulder)->valA, 180);
    RunCommand({ arm.shoulder }, {}, Command::OTHER_ANGLE);
    RunCommand({ arm.shoulder }, {}, Command::OTHER_ANGLE);
    RunCommand({ arm.shoulder }, {}, Command::OTHER_ANGLE);
    CHECK_EQ_EPS(Get(arm.shoulder)->valA, 0);
    CHECK_TRUE(Near(PointAt(arm.elbow), elbow));
}

// Poses of the arm in 3d move it in joint space: each joint in proportion.
TEST_CASE(arm_poses_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    Arm3d arm = MakeArm3d(0, -45);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.base, 90);
    SetValue(arm.shoulder, -20);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(Get(arm.base)->DrivesChosenMove());
    CHECK_TRUE(Get(arm.shoulder)->DrivesChosenMove());
    for(double s : { 0.5, 0.0, 0.25, 1.0 }) {
        CHECK_TRUE(SS.MovePoseTo(hg, s));
        CHECK_TRUE(Solved());
        CHECK_TRUE(G()->solved.dof == 0);
        CHECK_TRUE(Near(PointAt(arm.elbow), ElbowAt(90 * s, -45 + 25 * s)));
    }
}

// Saved and loaded, a joint angle in 3d keeps its axis; and a version that
// doesn't know about joint angles opens it as the plain angle between its
// lines, which, for links square to the axis, is the same.
TEST_CASE(arm_in_3d_saved) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    Arm3d arm = MakeArm3d(30, -60);
    hGroup hg = SS.GW.activeGroup;
    Vector elbow = PointAt(arm.elbow);

    Platform::Path path = helper->GetAssetPath(__FILE__, "arm3d.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    SS.GW.activeGroup = hg;
    SK.GetGroup(hg)->Activate();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Get(arm.shoulder)->IsJointAngle());
    CHECK_TRUE(Get(arm.shoulder)->entityC == arm.pin);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(arm.elbow), elbow));

    std::string data, old;
    CHECK_TRUE(ReadFile(path, &data));
    size_t start = 0;
    while(start < data.size()) {
        size_t end = data.find('\n', start);
        if(end == std::string::npos) end = data.size() - 1;
        std::string line = data.substr(start, end + 1 - start);
        if(line.find("jointAngle") == std::string::npos) old += line;
        start = end + 1;
    }
    CHECK_TRUE(WriteFile(path, old));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    SS.GW.activeGroup = hg;
    SK.GetGroup(hg)->Activate();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_FALSE(Get(arm.shoulder)->IsJointAngle());
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(arm.elbow), elbow));
}

// The arm in 3d, seen from an angle, with its joint angles drawn about their
// axes.
TEST_CASE(render_arm_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    MakeArm3d(30, -45);
    CHECK_TRUE(Solved());
    SS.GW.scale = 45;
    CHECK_RENDER_ISO("render_arm.png");
}

// A length in 3d can follow a joint angle, in proportion.
TEST_CASE(follower_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    Tripod t = MakeTripod(APEX_A);
    hEntity xy = ReferencePlane(Vector::From(0, 0, 1));
    Joint j = MakeJoint(Vector::From(0, -20, 0), Vector::From(10, -20, 0),
                        Vector::From(15, -15, 0), xy);
    RunCommand({ j.angle }, {}, Command::JOINT_ANGLE);
    double leg = Get(t.lengths[0])->valA;
    RunCommand({ j.angle, t.lengths[0] }, {}, Command::RATIO);
    CHECK_TRUE(Get(t.lengths[0])->jointLeader == j.angle);
    CHECK_EQ_EPS(Get(t.lengths[0])->jointRatio, leg / 45);

    SetValue(j.angle, 50);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(Get(t.lengths[0])->valA, leg * 50 / 45);
    CHECK_EQ_EPS(PointAt(t.apex).Magnitude(), leg * 50 / 45);
}

// A line in 3d, not in any workplane, can follow a joint angle by how far its
// end is from its start along a rail, back through zero and beyond.
TEST_CASE(line_follows_joint_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    hEntity xy = ReferencePlane(Vector::From(0, 0, 1));
    Joint j = MakeJoint(Vector::From(0, -20, 0), Vector::From(10, -20, 0),
                        Vector::From(15, -15, 0), xy);
    RunCommand({ j.angle }, {}, Command::JOINT_ANGLE);
    Vector start = Vector::From(0, 0, 5), end = Vector::From(6, 3, 7);
    hRequest line = AddLine(start, end);
    Lock(line.entity(1));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Vector along = end.Minus(start).WithMagnitude(1);
    double extent = end.Minus(start).Magnitude();

    RunCommand({ j.angle }, { line.entity(0) }, Command::RATIO);
    hConstraint follower = {};
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::PROJ_PT_DISTANCE) follower = c.h;
    }
    CHECK_TRUE(follower.v != 0);
    CHECK_TRUE(Get(follower)->workplane == Entity::FREE_IN_3D);

    for(double degrees : { 90.0, 0.0, -45.0 }) {
        SetValue(j.angle, degrees);
        CHECK_TRUE(Solved());
        double at = PointAt(line.entity(2)).Minus(PointAt(line.entity(1))).Dot(along);
        CHECK_EQ_EPS(at, extent * degrees / 45);
    }
}

// Saved and loaded in 3d; and a version that doesn't know about poses opens
// the sketch as it was when it was saved.
TEST_CASE(save_and_older_versions_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    Tripod t = TaughtTripod();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 1.5));
    Vector apex = PointAt(t.apex);

    Platform::Path path = helper->GetAssetPath(__FILE__, "tripod.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    SS.GW.activeGroup = hg;
    SK.GetGroup(hg)->Activate();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->type == Group::Type::DRAWING_3D);
    CHECK_TRUE(G()->PoseModeActive());
    CHECK_TRUE(G()->PoseCount() == 3);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(t.apex), apex));
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(Near(PointAt(t.apex), APEX_A));
    CHECK_TRUE(SS.MovePoseTo(hg, 1.5));

    CHECK_TRUE(SS.SaveToFile(path));
    std::string data, old;
    CHECK_TRUE(ReadFile(path, &data));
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
    SS.GW.activeGroup = hg;
    SK.GetGroup(hg)->Activate();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_FALSE(G()->PoseModeActive());
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(t.apex), apex));
}

// The tripod in 3d, seen from an angle, with the path of its apex and its
// legs at each step.
TEST_CASE(render_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Sketch3d();
    Tripod t = TaughtTripod();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 1.5));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(t.apex);
    SS.TogglePosePreview(hg);
    CHECK_RENDER_ISO("render.png");
}
