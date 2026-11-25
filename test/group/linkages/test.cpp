#include "solvespace.h"

#include "harness.h"

// Linkages that close a loop, as four-bars and parallelograms do, moved
// between their poses: a loop can be assembled two ways for the same joint
// angles, so each move must keep the way it was taught, whether walked for
// the preview, played, or blended where two moves meet.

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

static Group *G() {
    return SK.GetGroup(SS.GW.activeGroup);
}

static bool Solved() {
    return G()->IsSolvedOkay();
}

static void Regenerate() {
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static bool Near(Vector a, Vector b, double tol = 1e-4) {
    return a.Minus(b).Magnitude() < tol;
}

static hConstraint AddConstraint(Constraint::Type type, hEntity ptA, hEntity ptB,
                                 hEntity entityA, hEntity entityB, double value,
                                 bool reference = false) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = type;
    c.ptA = ptA;
    c.ptB = ptB;
    c.entityA = entityA;
    c.entityB = entityB;
    c.valA = value;
    c.reference = reference;
    return Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
}

static void Pin(hEntity point) {
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, point, Entity::NO_ENTITY,
                          Entity::NO_ENTITY, Entity::NO_ENTITY);
}

// A joint angle from one line to another, as the sketch is, or a reference.
static hConstraint Joint(hEntity from, hEntity to, bool reference) {
    hConstraint hc = AddConstraint(Constraint::Type::ANGLE, {}, {}, from, to, 0, reference);
    SK.GetConstraint(hc)->ModifyToSatisfy();
    Regenerate();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(hc);
    Constraint::MenuConstrain(Command::JOINT_ANGLE);
    SS.GW.ClearSelection();
    Regenerate();
    return hc;
}

static void SetValue(hConstraint hc, double value) {
    SK.GetConstraint(hc)->ApplyEditedValue(ssprintf("%.17g", value));
    Regenerate();
}

// Dragged through each of the points in turn, as by the mouse; then let go.
static void DragThrough(hEntity he, const std::vector<Vector> &path) {
    SS.GW.pending.point = he;
    for(Vector p : path) {
        SK.GetEntity(he)->PointForceTo(p);
        Regenerate();
    }
    SS.GW.pending.point = {};
    Regenerate();
}

static std::vector<Vector> Round(Vector centre, Vector from, double turns, double step = 5) {
    std::vector<Vector> path;
    Vector r = from.Minus(centre);
    double a0 = atan2(r.y, r.x), radius = r.Magnitude();
    int steps = (int)ceil(fabs(turns) / step);
    for(int i = 1; i <= steps; i++) {
        double a = a0 + turns * PI / 180 * i / steps;
        path.push_back(centre.Plus(Vector::From(cos(a), sin(a), 0).ScaledBy(radius)));
    }
    return path;
}

static std::vector<Vector> Straight(Vector from, Vector to, int steps = 20) {
    std::vector<Vector> path;
    for(int i = 1; i <= steps; i++) path.push_back(from.Plus(to.Minus(from).ScaledBy(1.0 * i / steps)));
    return path;
}

// A four-bar on a fixed ground line from g1 at the origin to g2 along x: its
// crank from g1, its rocker from g2, and the coupler between them, with a
// point p off the coupler, held by its distance from each end; each link's
// length held, and the coupler and rocker meeting above the line from the
// crank's end to g2, or if crossed, below it; p a little off the middle of
// the coupler, or the apex of a triangle on it with sides as long. With joint
// angles, if asked: the crank's from the ground, which drives; and the
// rocker's, which only measures.
struct FourBar {
    hRequest    ground, crank, coupler, rocker;
    hEntity     g2, c, r, p;
    hConstraint crankAngle, rockerAngle;
};

static FourBar MakeFourBar(double groundLen, double crankLen, double couplerLen,
                           double rockerLen, double crankDegrees, bool joints,
                           bool crossed = false, bool apex = false) {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    Regenerate();
    double a = crankDegrees * PI / 180;
    Vector G1 = Vector::From(0, 0, 0), G2 = Vector::From(groundLen, 0, 0),
           C = Vector::From(crankLen * cos(a), crankLen * sin(a), 0);
    Vector d = G2.Minus(C);
    double l = d.Magnitude(),
           x = (l * l + couplerLen * couplerLen - rockerLen * rockerLen) / (2 * l),
           h = sqrt(max(0.0, couplerLen * couplerLen - x * x));
    Vector u = d.ScaledBy(1 / l), n = Vector::From(-u.y, u.x, 0);
    Vector R = C.Plus(u.ScaledBy(x)).Plus(n.ScaledBy(crossed ? -h : h)),
           P = C.Plus(R.Minus(C).ScaledBy(0.5)).Plus(n.ScaledBy(2));
    if(apex) P = C.Plus(R.Minus(C).RotatedAbout(Vector::From(0, 0, 1), PI / 3));

    FourBar f = {};
    auto line = [&](Vector from, Vector to) {
        hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
        SK.GetEntity(hr.entity(1))->PointForceTo(from);
        SK.GetEntity(hr.entity(2))->PointForceTo(to);
        return hr;
    };
    auto length = [&](hRequest hr) {
        AddConstraint(Constraint::Type::PT_PT_DISTANCE, hr.entity(1), hr.entity(2), {}, {},
                      PointAt(hr.entity(1)).Minus(PointAt(hr.entity(2))).Magnitude());
    };
    f.ground = line(G1, G2);
    Pin(f.ground.entity(1));
    Pin(f.ground.entity(2));
    f.crank = line(G1, C);
    f.coupler = line(C, R);
    f.rocker = line(G2, R);
    hRequest toP = line(C, P), fromP = line(R, P);
    Constraint::ConstrainCoincident(f.ground.entity(1), f.crank.entity(1));
    Constraint::ConstrainCoincident(f.crank.entity(2), f.coupler.entity(1));
    Constraint::ConstrainCoincident(f.ground.entity(2), f.rocker.entity(1));
    Constraint::ConstrainCoincident(f.coupler.entity(2), f.rocker.entity(2));
    Constraint::ConstrainCoincident(f.coupler.entity(1), toP.entity(1));
    Constraint::ConstrainCoincident(f.coupler.entity(2), fromP.entity(1));
    Constraint::ConstrainCoincident(toP.entity(2), fromP.entity(2));
    for(hRequest hr : { f.crank, f.coupler, f.rocker, toP, fromP }) length(hr);
    Regenerate();
    f.g2 = f.ground.entity(2);
    f.c = f.crank.entity(2);
    f.r = f.coupler.entity(2);
    f.p = toP.entity(2);
    if(joints) {
        f.crankAngle = Joint(f.ground.entity(0), f.crank.entity(0), /*reference=*/false);
        f.rockerAngle = Joint(f.ground.entity(0), f.rocker.entity(0), /*reference=*/true);
    }
    return f;
}

// Which way it's assembled: which side of the line from the crank's end to
// the rocker's pivot the coupler and rocker meet.
static double Side(const FourBar &f) {
    Vector c = PointAt(f.c);
    return PointAt(f.r).Minus(c).Cross(PointAt(f.g2).Minus(c)).z;
}

// A four-bar with no dimensions but its lengths, taught by dragging: its
// crank half way round to B, which adds the crank's joint angle, from how it
// was dragged, then its coupler's point a little way to C. Done, it's at C
// as it was dragged there, and goes back to A and B as each was, assembled
// as they were: not crossed, as if the crank's angle, which A and B were
// taught without, had been where it is at C.
TEST_CASE(four_bar_dragged_keeps_its_assembly) {
    CHECK_LOAD("workplane.slvs");
    FourBar f = MakeFourBar(10, 3, 9, 7, 60, /*joints=*/false);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 1);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.TeachPose(hg, 0);
    std::vector<Vector> taught = { PointAt(f.r) };
    DragThrough(f.c, Round(Vector::From(0, 0, 0), PointAt(f.c), 180));
    SS.TeachPose(hg, 1);
    taught.push_back(PointAt(f.r));
    DragThrough(f.p, Straight(PointAt(f.p), PointAt(f.p).Plus(Vector::From(1.5, 1, 0))));
    SS.TeachPose(hg, 2);
    taught.push_back(PointAt(f.r));
    SS.StopPoseEdit(hg);
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(Near(PointAt(f.r), taught[2]));

    for(int i : { 1, 0, 1, 2 }) {
        CHECK_TRUE(SS.MovePoseTo(hg, i));
        CHECK_TRUE(Solved());
        CHECK_TRUE(Near(PointAt(f.r), taught[i]));
    }
    SolveSpaceUI::PoseWalkResult walk;
    CHECK_TRUE(SS.WalkPoseWith(hg, {}, &walk));
    const std::vector<Vector> *path = walk.PathOf(f.r);
    CHECK_TRUE(path != NULL);
    if(!path) return;
    for(int i = 0; i < 3; i++) CHECK_TRUE(Near((*path)[i * walk.steps], taught[i]));

    // And so too as it would be from a file saved before the crank's angle
    // was kept with A and B, so that they have nothing of it.
    uint32_t own = 0;
    for(Constraint &c : SK.constraint) {
        if(c.group == hg && c.IsJointAngle()) own = c.h.param(0).v;
    }
    CHECK_TRUE(own != 0);
    Group *g = G();
    for(int i : { 0, 1 }) {
        Group::Config &config = g->poseConfig[i];
        config.erase(std::remove_if(config.begin(), config.end(),
                                    [&](const std::pair<uint32_t, double> &kept) {
                                        return kept.first == own;
                                    }),
                     config.end());
    }
    SS.ForgetPoseWalkCache();
    CHECK_TRUE(SS.WalkPoseWith(hg, {}, &walk));
    path = walk.PathOf(f.r);
    CHECK_TRUE(path != NULL);
    if(!path) return;
    for(int i = 0; i < 3; i++) CHECK_TRUE(Near((*path)[i * walk.steps], taught[i]));
}

// A parallelogram, its crank driven from 30 degrees round through the point
// at 180 where all four links line up, and from where it could go on crossed,
// as an antiparallelogram: the preview's walk goes on as a parallelogram, and
// so does playing it, a step at a time, though a step lands right there.
TEST_CASE(parallelogram_played_through_straight) {
    CHECK_LOAD("workplane.slvs");
    FourBar f = MakeFourBar(10, 4, 10, 4, 30, /*joints=*/true);
    CHECK_TRUE(Solved());
    hGroup hg = SS.GW.activeGroup;
    double v = SK.GetConstraint(f.crankAngle)->valA;
    for(double turned : { 0.0, 120.0, 180.0, 300.0 }) {
        SetValue(f.crankAngle, v + turned);
        CHECK_TRUE(Solved());
        SS.TeachPose(hg, G()->PoseCount());
    }
    SS.SetPoseMode(hg, true);
    // Across the coupler from the crank, as far as the ground.
    auto parallel = [&](Vector c, Vector r) {
        return Near(r.Minus(c), Vector::From(10, 0, 0), 1e-4);
    };
    SolveSpaceUI::PoseWalkResult walk;
    CHECK_TRUE(SS.WalkPoseWith(hg, {}, &walk));
    const std::vector<Vector> *pc = walk.PathOf(f.c), *pr = walk.PathOf(f.r);
    CHECK_TRUE(pc && pr);
    if(!pc || !pr) return;
    for(size_t k = 0; k < pc->size(); k++) CHECK_TRUE(parallel((*pc)[k], (*pr)[k]));

    int steps = G()->PoseSteps();
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    for(int k = 1; k <= 3 * steps; k++) {
        CHECK_TRUE(SS.MovePoseTo(hg, (double)k / steps));
        CHECK_TRUE(Solved());
        CHECK_TRUE(parallel(PointAt(f.c), PointAt(f.r)));
    }
}

// A crank and rocker, driven by its crank into B and by its rocker out of
// it, the two moves blended at B: the blend holds the crank, from where the
// one move has it to where the other does, and the rocker only measures,
// since the loop can't be held by both at once; so it's solved, and played
// all the way through.
TEST_CASE(blend_of_a_loop_driven_two_ways) {
    CHECK_LOAD("workplane.slvs");
    FourBar f = MakeFourBar(10, 3, 9, 7, 60, /*joints=*/true);
    CHECK_TRUE(Solved());
    hGroup hg = SS.GW.activeGroup;
    double v = SK.GetConstraint(f.crankAngle)->valA;
    for(double turned : { 0.0, 60.0, 120.0 }) {
        SetValue(f.crankAngle, v + turned);
        SS.TeachPose(hg, G()->PoseCount());
    }
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 1.5));
    SS.SetPoseState(f.crankAngle, Constraint::POSE_FREE);
    SS.SetPoseState(f.rockerAngle, Constraint::POSE_DRIVES);
    CHECK_TRUE(SK.GetConstraint(f.crankAngle)->PoseStateIn(1) == Constraint::POSE_DRIVES);
    CHECK_TRUE(SK.GetConstraint(f.rockerAngle)->PoseStateIn(2) == Constraint::POSE_DRIVES);
    G()->poseTime[1] = 2;
    G()->poseTime[2] = 2;
    G()->poseBlend[1] = 1;
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    Regenerate();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(SS.poseTiming.blend[1] > 0);
    CHECK_TRUE(SS.poseTiming.joints.size() == 2);
    CHECK_TRUE(SS.poseTiming.blendWindows[1].solved);
    std::vector<char> blended = SS.poseTiming.blendWindows[1].blended;
    CHECK_TRUE(blended.size() == 2);
    for(size_t ji = 0; ji < blended.size() && ji < SS.poseTiming.joints.size(); ji++) {
        CHECK_TRUE((bool)blended[ji] == (SS.poseTiming.joints[ji] == f.crankAngle));
    }

    double length = SS.PoseTimelineLength(hg), side = Side(f);
    for(int i = 0; i <= 100; i++) {
        CHECK_TRUE(SS.MovePoseToTime(hg, length * i / 100));
        CHECK_TRUE(Side(f) * side > 0);
    }
}


// Where the coupler's end r is, of a four-bar whose ground, crank and rocker
// are as given, with its rocker at the angle given from the ground's
// direction, and its crank's end on the side of the line from g1 to r given.
struct Placed {
    Vector c, r;
};
static Placed PlaceByRocker(double groundLen, double len, double rockerDegrees, double side) {
    double t = rockerDegrees * PI / 180;
    Vector r = Vector::From(groundLen + len * cos(t), len * sin(t), 0);
    double l = r.Magnitude(), h = sqrt(max(0.0, len * len - l * l / 4));
    Vector n = Vector::From(-r.y / l, r.x / l, 0);
    return { r.ScaledBy(0.5).Plus(n.ScaledBy(side * h)), r };
}

// A triple rocker, all three links as long, its ground twice as long and a
// little more, as drawn and dragged: taught at A next to where its crank and
// coupler line up, then dragged by the apex of a triangle on its coupler,
// through there, the rocker turning back a little first, as it must, to B,
// where the crank's end is on the other side of the line from g1 to the
// coupler's end. The rocker can't drive that move, which driven from where
// it is at A to where it is at B never comes to where it turns back, and so
// arrives crossed; the joint between the coupler and the rocker, which goes
// one way all along, does. And so the moves arrive at B as it was taught,
// edited or not; and if the rocker is made to drive instead, walked from A
// they arrive crossed, which the walk says, at B; or at A, walked from B.
TEST_CASE(four_bar_dragged_through_where_it_lines_up) {
    CHECK_LOAD("workplane.slvs");
    const double ground = 81.154613642795965, len = 35.193895014622861;
    // Where the rocker turns back: where g1 to r is as long as the crank and
    // coupler together.
    double turn = -121.834;
    while(PlaceByRocker(ground, len, turn, 1).r.Magnitude() < 2 * len) turn += 1e-4;
    Placed a = PlaceByRocker(ground, len, -121.834, 1);
    double crankAt = atan2(a.c.y, a.c.x) * 180 / PI;
    FourBar f = MakeFourBar(ground, len, len, len, crankAt, /*joints=*/false,
                            /*crossed=*/true, /*apex=*/true);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 1);
    CHECK_TRUE(Near(PointAt(f.r), a.r, 1e-3));
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.TeachPose(hg, 0);

    // Along the way, as the apex goes.
    std::vector<Vector> path;
    auto apexOf = [&](const Placed &p) {
        return p.c.Plus(p.r.Minus(p.c).RotatedAbout(Vector::From(0, 0, 1), PI / 3));
    };
    for(int i = 1; i <= 10; i++) {
        path.push_back(apexOf(PlaceByRocker(ground, len, -121.834 + (turn - -121.834) * i / 10, 1)));
    }
    for(int i = 1; i <= 100; i++) {
        path.push_back(apexOf(PlaceByRocker(ground, len, turn + (-220.494 - turn) * i / 100, -1)));
    }
    DragThrough(f.p, path);
    Placed b = PlaceByRocker(ground, len, -220.494, -1);
    CHECK_TRUE(Near(PointAt(f.r), b.r, 1e-2));
    CHECK_TRUE(Near(PointAt(f.c), b.c, 1e-2));
    SS.TeachPose(hg, 1);
    Vector taughtC = PointAt(f.c);
    SS.StopPoseEdit(hg);
    CHECK_TRUE(G()->solved.dof == 0);

    // What drives it, added from the drag: a joint angle, not the rocker's.
    std::vector<Constraint *> added;
    for(Constraint &c : SK.constraint) {
        if(c.group == hg && c.poseAuto) added.push_back(&c);
    }
    CHECK_TRUE(added.size() == 1);
    if(added.size() != 1) return;
    Constraint *by = added[0];
    CHECK_TRUE(by->IsJointAngle());
    CHECK_FALSE(by->entityB == f.rocker.entity(0) && by->entityA != f.coupler.entity(0));
    hConstraint driver = by->h;

    for(double s : { 0.0, 1.0 }) {
        CHECK_TRUE(SS.MovePoseTo(hg, s));
        CHECK_TRUE(Solved());
    }
    CHECK_TRUE(Near(PointAt(f.c), taughtC, 1e-3));
    SS.EditPose(hg, 1);
    CHECK_TRUE(Near(PointAt(f.c), taughtC, 1e-3));
    SS.StopPoseEdit(hg);
    CHECK_TRUE(Near(PointAt(f.c), taughtC, 1e-3));
    std::string why;
    CHECK_TRUE(SS.PoseMovesArriveAsDefined(hg, &why));
    CHECK_TRUE(SS.poseWalk.assembledOtherwise.size() == 2 && !SS.poseWalk.assembledOtherwise[1]);

    // The rocker driving instead.
    hConstraint rocker = Joint(f.ground.entity(0), f.rocker.entity(0), /*reference=*/true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    SS.SetPoseState(driver, Constraint::POSE_FREE);
    SS.SetPoseState(rocker, Constraint::POSE_DRIVES);
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    SolveSpaceUI::PoseWalkResult walk;
    CHECK_TRUE(SS.WalkPoseWith(hg, {}, &walk));
    const std::vector<Vector> *pc = walk.PathOf(f.c);
    CHECK_TRUE(pc && !Near((*pc)[walk.steps], taughtC, 1e-3));
    CHECK_FALSE(SS.PoseMovesArriveAsDefined(hg, &why));
    // At B, walked from A; or at A, if walked from B, where the group is,
    // as it is while what drives the move has just been changed.
    const std::vector<char> &otherwise = SS.poseWalk.assembledOtherwise;
    CHECK_TRUE(otherwise.size() == 2 && (otherwise[0] || otherwise[1]));
    CHECK_TRUE(why.find("put together otherwise") != std::string::npos);
}
