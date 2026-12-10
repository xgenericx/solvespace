#include "solvespace.h"

#include "harness.h"

// Teaching poses by dragging: a group without the dimensions that would drive
// it, dragged into each pose, gets them from what the drags moved, as the
// poses are taught; joint angles first, the crank of a four-bar rather than
// its rocker, what didn't move held, and a joint's turns counted along the
// drag.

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

// Without the fixture's two free lines, so that what's drawn is all there is.
static void Clear() {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    Regenerate();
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

static void Pin(hEntity point) {
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, point, Entity::NO_ENTITY,
                          Entity::NO_ENTITY, Entity::NO_ENTITY);
}

namespace {
// Lines between places, each joined where they meet, with its length held.
struct Net {
    std::vector<Vector>     at;
    std::vector<hEntity>    point;

    int Place(Vector p) {
        at.push_back(p);
        point.push_back({});
        return (int)at.size() - 1;
    }
    hRequest Line(int i, int j) {
        hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
        SK.GetEntity(hr.entity(1))->PointForceTo(at[i]);
        SK.GetEntity(hr.entity(2))->PointForceTo(at[j]);
        for(int k : { i, j }) {
            hEntity mine = hr.entity(k == i ? 1 : 2);
            if(point[k].v) {
                Constraint::ConstrainCoincident(point[k], mine);
            } else {
                point[k] = mine;
            }
        }
        AddConstraint(Constraint::Type::PT_PT_DISTANCE, hr.entity(1), hr.entity(2), {}, {},
                      at[i].Minus(at[j]).Magnitude());
        return hr;
    }
};
}

static bool Near(Vector a, Vector b, double tol = 1e-4) {
    return a.Minus(b).Magnitude() < tol;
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

// Round a circle about centre from where the point is, by turns degrees, a
// little at a time.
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

static std::vector<Constraint *> Added() {
    std::vector<Constraint *> added;
    for(Constraint &c : SK.constraint) {
        if(c.group == SS.GW.activeGroup && c.poseAuto) added.push_back(&c);
    }
    return added;
}

namespace {
struct Arm {
    hEntity  base, elbow, tip;
    hRequest upper, lower;
};
}

static Arm MakeArm(Vector at) {
    Net net;
    int base = net.Place(at), elbow = net.Place(at.Plus(Vector::From(6, 8, 0))),
        tip = net.Place(at.Plus(Vector::From(12, 0, 0)));
    Arm arm;
    arm.upper = net.Line(base, elbow);
    arm.lower = net.Line(elbow, tip);
    arm.base = net.point[base];
    arm.elbow = net.point[elbow];
    arm.tip = net.point[tip];
    Pin(arm.base);
    return arm;
}

// An arm with its base pinned and its links' lengths, but no joint angles:
// taught at A, dragged by its tip, and taught at B, it has a joint angle at
// its shoulder, from the workplane's axis, and at its elbow, which drive the
// move between them, which arrives where it was dragged to. The drag shaped
// B, not A.
TEST_CASE(arm_dragged_gets_joint_angles) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Arm arm = MakeArm(Vector::From(0, 0, 0));
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 2);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.TeachPose(hg, 0);
    CHECK_TRUE(G()->PoseNext());
    CHECK_TRUE(Added().empty());
    DragThrough(arm.tip, Straight(PointAt(arm.tip), Vector::From(4, 12, 0)));
    Vector tipB = PointAt(arm.tip);
    CHECK_TRUE(Near(tipB, Vector::From(4, 12, 0), 1e-3));
    CHECK_FALSE(SS.poseTrail.moved.empty());
    SS.TeachPose(hg, 1);
    CHECK_TRUE(G()->PoseCount() == 2);
    // And then shaping C, till it's done.
    CHECK_TRUE(G()->PoseNext());
    SS.StopPoseEdit(hg);
    CHECK_TRUE(G()->PoseCount() == 2);

    std::vector<Constraint *> added = Added();
    CHECK_TRUE(added.size() == 2);
    for(Constraint *c : added) CHECK_TRUE(c->IsJointAngle() && c->HasAllPoses());
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(G()->PosesMove());
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    CHECK_TRUE(Near(PointAt(arm.tip), Vector::From(12, 0, 0)));
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(Solved());
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_TRUE(Near(PointAt(arm.tip), tipB));
}

// Taught twice, with nothing changed: no copy of A, so nothing's added.
TEST_CASE(nothing_moved_nothing_added) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    MakeArm(Vector::From(0, 0, 0));
    Regenerate();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.TeachPose(hg, 0);
    SS.TeachPose(hg, 1);
    CHECK_TRUE(G()->PoseCount() == 1);
    SS.StopPoseEdit(hg);
    CHECK_TRUE(G()->PoseCount() == 1);
    CHECK_TRUE(Added().empty());
    CHECK_TRUE(G()->solved.dof == 2);
}

// A crank-rocker four-bar, its pivots pinned and its links' lengths held:
// its crank dragged three quarters of a turn, the crank, which turns all the
// way, drives it, not the rocker, which turns back on the way; by its angle
// from the axis at the ground, three quarters of a turn on at B.
TEST_CASE(four_bar_driven_by_its_crank) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Net net;
    int g1 = net.Place(Vector::From(0, 0, 0)), g2 = net.Place(Vector::From(10, 0, 0)),
        c = net.Place(Vector::From(1.5, 2.5980762, 0)), r = net.Place(Vector::From(8.7693, 7.9047, 0));
    hRequest crank = net.Line(g1, c);
    net.Line(c, r);
    hRequest rocker = net.Line(r, g2);
    Pin(net.point[g1]);
    Pin(net.point[g2]);
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 1);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.TeachPose(hg, 0);
    double rockerWas = atan2(PointAt(rocker.entity(1)).y, PointAt(rocker.entity(1)).x - 10);
    DragThrough(crank.entity(2), Round(Vector::From(0, 0, 0), PointAt(crank.entity(2)), 270));
    CHECK_TRUE(Solved());
    CHECK_FALSE(fabs(atan2(PointAt(rocker.entity(1)).y, PointAt(rocker.entity(1)).x - 10) -
                     rockerWas) < 1e-3);
    SS.TeachPose(hg, 1);

    std::vector<Constraint *> added = Added();
    CHECK_TRUE(added.size() == 1);
    if(added.size() == 1) {
        Constraint *d = added[0];
        CHECK_TRUE(d->IsJointAngle());
        CHECK_TRUE(d->entityB == crank.entity(0));
        CHECK_TRUE(fabs(fabs(d->poseValue[1] - d->poseValue[0]) - 270) < 0.5);
    }
    CHECK_TRUE(G()->solved.dof == 0);
}

// An arm swung round by its tip, a turn and a half, and done, which teaches
// B: its shoulder's joint angle is a turn and a half on at B, not half a turn
// back; and half way, three quarters of a turn on.
TEST_CASE(turns_counted_along_the_drag) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Arm arm = MakeArm(Vector::From(0, 0, 0));
    Regenerate();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.TeachPose(hg, 0);
    DragThrough(arm.tip, Round(Vector::From(0, 0, 0), PointAt(arm.tip), 540));
    SS.StopPoseEdit(hg);
    CHECK_TRUE(G()->PoseCount() == 2);
    CHECK_TRUE(G()->PosesMove());

    Constraint *shoulder = NULL;
    for(Constraint *c : Added()) {
        if(c->entityB == arm.upper.entity(0) && c->entityA != arm.lower.entity(0)) shoulder = c;
    }
    CHECK_TRUE(shoulder != NULL);
    if(!shoulder) return;
    CHECK_TRUE(fabs(shoulder->poseValue[1] - shoulder->poseValue[0] - 540) < 1);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(Solved());
    CHECK_TRUE(fabs(shoulder->JointAngleValue() - shoulder->poseValue[0] - 270) < 1);
}

// An arm, and a block that slides along a rail: with only the arm dragged to
// B, the slide is dimensioned too, by where the block is along the rail, the
// same at A and B. Dragged at C, the block still moves, since what was added
// drives every move, and is free while a pose is shaped; and going back to
// B, it's where it was there.
TEST_CASE(held_until_it_moves) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Arm arm = MakeArm(Vector::From(0, 0, 0));
    hRequest rail = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(rail.entity(1))->PointForceTo(Vector::From(20, -5, 0));
    SK.GetEntity(rail.entity(2))->PointForceTo(Vector::From(40, -5, 0));
    Pin(rail.entity(1));
    Pin(rail.entity(2));
    hRequest block = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    hEntity at = block.entity(0);
    SK.GetEntity(at)->PointForceTo(Vector::From(25, -5, 0));
    AddConstraint(Constraint::Type::PT_ON_LINE, at, {}, rail.entity(0), {}, 0);
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 3);
    hGroup hg = SS.GW.activeGroup;
    // Where solving it onto the rail put it.
    Vector start = PointAt(at);
    SS.SetPoseMode(hg, true);
    SS.TeachPose(hg, 0);
    DragThrough(arm.tip, Straight(PointAt(arm.tip), Vector::From(4, 12, 0)));
    CHECK_TRUE(Near(PointAt(at), start, 1e-6));
    SS.TeachPose(hg, 1);
    CHECK_TRUE(G()->solved.dof == 0);
    Constraint *slide = NULL;
    for(Constraint *c : Added()) {
        if(c->type == Constraint::Type::PROJ_PT_DISTANCE && c->ptB == at) slide = c;
    }
    CHECK_TRUE(slide != NULL);
    if(!slide) return;
    // Driving the move to B, from where it was at A to the same.
    CHECK_TRUE(slide->PoseStateIn(1) == Constraint::POSE_DRIVES);
    CHECK_TRUE(fabs(slide->poseValue[1] - slide->poseValue[0]) < 1e-9);

    // Then the block dragged along, and done, which teaches C.
    CHECK_TRUE(G()->PoseNext());
    DragThrough(at, Straight(PointAt(at), Vector::From(33, -5, 0)));
    CHECK_TRUE(Near(PointAt(at), Vector::From(33, -5, 0), 1e-3));
    SS.StopPoseEdit(hg);
    CHECK_TRUE(G()->PoseCount() == 3);
    slide = NULL;
    for(Constraint *c : Added()) {
        if(c->type == Constraint::Type::PROJ_PT_DISTANCE && c->ptB == at) slide = c;
    }
    CHECK_TRUE(slide != NULL);
    if(!slide) return;
    CHECK_TRUE(fabs(fabs(slide->poseValue[2] - slide->poseValue[1]) - (33 - start.x)) < 1e-3);
    CHECK_TRUE(slide->PoseStateIn(2) == Constraint::POSE_DRIVES);
    CHECK_TRUE(SS.MovePoseTo(hg, 1));
    CHECK_TRUE(Near(PointAt(at), start, 1e-3));
    CHECK_TRUE(SS.MovePoseTo(hg, 2));
    CHECK_TRUE(Near(PointAt(at), Vector::From(33, -5, 0), 1e-3));
}

// Out of pose mode the same: taught at A, swung round three quarters of a
// turn, and taught at B, the arm gets its joint angles as B is taught, the
// shoulder's turned on by three quarters of a turn, counted along the drag.
TEST_CASE(out_of_pose_mode_too) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Arm arm = MakeArm(Vector::From(0, 0, 0));
    Regenerate();
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    CHECK_FALSE(G()->poseMode);
    DragThrough(arm.tip, Round(Vector::From(0, 0, 0), PointAt(arm.tip), 270));
    SS.TeachPose(hg, 1);
    CHECK_TRUE(G()->PoseCount() == 2);
    CHECK_TRUE(Added().size() == 2);
    CHECK_TRUE(G()->solved.dof == 0);
    Constraint *shoulder = NULL;
    for(Constraint *c : Added()) {
        if(c->entityB == arm.upper.entity(0) && c->entityA != arm.lower.entity(0)) shoulder = c;
    }
    CHECK_TRUE(shoulder != NULL);
    if(!shoulder) return;
    CHECK_TRUE(fabs(shoulder->poseValue[1] - shoulder->poseValue[0] - 270) < 1);
}

// Taught by typing the values of what's dimensioned, with something else
// left free that never moves, nothing's added.
TEST_CASE(typed_poses_add_nothing) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Arm arm = MakeArm(Vector::From(0, 0, 0));
    Regenerate();
    CHECK_TRUE(SS.DimensionAsChain(arm.base, {}));
    hRequest loose = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(loose.entity(1))->PointForceTo(Vector::From(30, 0, 0));
    SK.GetEntity(loose.entity(2))->PointForceTo(Vector::From(35, 5, 0));
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 4);
    Constraint *elbow = NULL;
    for(Constraint &c : SK.constraint) {
        if(c.group == SS.GW.activeGroup && c.IsJointAngle() && c.entityA == arm.upper.entity(0)) {
            elbow = &c;
        }
    }
    CHECK_TRUE(elbow != NULL);
    if(!elbow) return;
    hConstraint he = elbow->h;
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SK.GetConstraint(he)->ApplyEditedValue(ssprintf("%.17g", SK.GetConstraint(he)->valA - 20));
    Regenerate();
    SS.TeachPose(hg, 1);
    CHECK_TRUE(G()->PoseCount() == 2);
    CHECK_TRUE(Added().empty());
    CHECK_TRUE(G()->solved.dof == 4);
}
