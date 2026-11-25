#include "solvespace.h"

#include "harness.h"

// Rigid bodies: points and curves held in their shape by where each is in a
// frame of the body's own, however the body moves; how free a shape is by its
// own constraints; and dimensioned till it's determined.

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

static int Rigids() {
    int n = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::RIGID) n++;
    }
    return n;
}

// Drag a point to another, a little at a time, as by the mouse; then let go.
static void DragPointTo(hEntity he, Vector target) {
    SS.GW.pending.point = he;
    Vector from = PointAt(he);
    for(int i = 1; i <= 20; i++) {
        SK.GetEntity(he)->PointForceTo(from.Plus(target.Minus(from).ScaledBy(i / 20.0)));
        Regenerate();
    }
    SS.GW.pending.point = {};
    Regenerate();
}

// How far apart each two of some points are.
static std::vector<double> Apart(const std::vector<hEntity> &points) {
    std::vector<double> d;
    for(size_t i = 0; i < points.size(); i++) {
        for(size_t j = i + 1; j < points.size(); j++) {
            d.push_back(PointAt(points[i]).Minus(PointAt(points[j])).Magnitude());
        }
    }
    return d;
}

static bool Same(const std::vector<double> &a, const std::vector<double> &b) {
    if(a.size() != b.size()) return false;
    for(size_t i = 0; i < a.size(); i++) {
        if(fabs(a[i] - b[i]) > 1e-6) return false;
    }
    return true;
}

// Four lines joined into a closed four-sided shape, each with its length, which
// still leaves it free to fold: one freedom of its own shape.
struct Quad {
    hRequest                    line[4];
    hConstraint                 length[4];
    std::vector<hEntity>        points;
    std::vector<hEntity>        lines;
};

static Quad MakeQuad(bool lengths) {
    Quad q = {};
    Vector c[4] = { Vector::From(0, 0, 0), Vector::From(10, 0, 0), Vector::From(12, 6, 0),
                    Vector::From(1, 7, 0) };
    for(int i = 0; i < 4; i++) {
        q.line[i] = AddLine(c[i], c[(i + 1) % 4]);
        q.lines.push_back(q.line[i].entity(0));
        q.points.push_back(q.line[i].entity(1));
        q.points.push_back(q.line[i].entity(2));
    }
    for(int i = 0; i < 4; i++) {
        Constraint::ConstrainCoincident(q.line[i].entity(2), q.line[(i + 1) % 4].entity(1));
    }
    for(int i = 0; i < 4 && lengths; i++) {
        q.length[i] = AddConstraint(Constraint::Type::PT_PT_DISTANCE, q.line[i].entity(1),
                                    q.line[i].entity(2), {}, {},
                                    c[i].Minus(c[(i + 1) % 4]).Magnitude());
    }
    Regenerate();
    return q;
}

// Made rigid, by the menu: its own constraints only measure, it has no freedom
// of its own, and the group has only how it moves as a whole; dragged, it
// keeps its shape; undone and redone, saved and loaded; and unrigid again.
TEST_CASE(floppy_quad_made_rigid) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Quad q = MakeQuad(/*lengths=*/true);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 4);
    CHECK_TRUE(SS.ShapeFreedoms(q.lines) == 1);

    SS.GW.ClearSelection();
    for(hEntity l : q.lines) SS.GW.MakeSelected(l);
    MotionWindow::MenuMotion(Command::MOTION_MAKE_RIGID);
    // One for each of its eight points but the first.
    CHECK_TRUE(Rigids() == 7);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 3);
    CHECK_TRUE(SS.ShapeFreedoms(q.lines) == 0);
    for(hConstraint hc : q.length) CHECK_TRUE(SK.GetConstraint(hc)->heldByRigid);
    std::vector<SolveSpaceUI::RigidBody> bodies = SS.RigidBodiesOf(SS.GW.activeGroup);
    CHECK_TRUE(bodies.size() == 1);
    CHECK_TRUE(bodies[0].points.size() == 8);
    CHECK_TRUE(SK.constraint.FindByIdNoOops(bodies[0].label) != NULL);

    // Dragged by a corner, all of it goes with it, as it is.
    std::vector<double> apart = Apart(q.points);
    hEntity corner = q.line[2].entity(1);
    Vector target = PointAt(corner).Plus(Vector::From(3, -4, 0));
    DragPointTo(corner, target);
    CHECK_TRUE(Solved());
    // As near as a drag gets it, which weighs what's dragged, not exactly.
    CHECK_TRUE(PointAt(corner).Minus(target).Magnitude() < 1e-2);
    CHECK_TRUE(Same(Apart(q.points), apart));

    SS.UndoUndo();
    CHECK_TRUE(Rigids() == 0);
    CHECK_TRUE(G()->solved.dof == 4);
    SS.UndoRedo();
    CHECK_TRUE(Rigids() == 7);

    Platform::Path path = helper->GetAssetPath(__FILE__, "rigid.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    std::string data;
    CHECK_TRUE(ReadFile(path, &data));
    CHECK_TRUE(data.find("Constraint.rigidSpan=") != std::string::npos);
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_TRUE(Rigids() == 7);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 3);

    SS.GW.ClearSelection();
    SS.GW.MakeSelected(q.lines[1]);
    MotionWindow::MenuMotion(Command::MOTION_UNRIGID);
    CHECK_TRUE(Rigids() == 0);
    CHECK_TRUE(G()->solved.dof == 4);
    for(hConstraint hc : q.length) CHECK_FALSE(SK.GetConstraint(hc)->heldByRigid);
}

static std::vector<double> Sorted(std::vector<double> d) {
    std::sort(d.begin(), d.end());
    return d;
}

// Copied and pasted, turned, the copy's rigid too, a body of its own; pasted
// mirrored and twice the size, the same, at twice the size; each keeps its
// shape when dragged.
TEST_CASE(copied_and_pasted_rigid) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Quad q = MakeQuad(/*lengths=*/true);
    CHECK_TRUE(SS.MakeRigid(q.lines));
    std::vector<double> apart = Sorted(Apart(q.points));
    SS.GW.ClearSelection();
    for(hEntity l : q.lines) SS.GW.MakeSelected(l);
    SS.GW.CopySelection();
    SS.GW.ClearSelection();
    SS.GW.PasteClipboard(Vector::From(30, 0, 0), PI / 6, 1);
    Regenerate();
    std::vector<SolveSpaceUI::RigidBody> bodies = SS.RigidBodiesOf(SS.GW.activeGroup);
    CHECK_TRUE(bodies.size() == 2);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 6);
    CHECK_TRUE(bodies[1].points.size() == 8);
    CHECK_TRUE(Same(Sorted(Apart(bodies[1].points)), apart));

    SS.GW.ClearSelection();
    SS.GW.PasteClipboard(Vector::From(0, -40, 0), 0, -2);
    Regenerate();
    bodies = SS.RigidBodiesOf(SS.GW.activeGroup);
    CHECK_TRUE(bodies.size() == 3);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 9);
    std::vector<double> twice;
    for(double d : apart) twice.push_back(2 * d);
    CHECK_TRUE(Same(Sorted(Apart(bodies[2].points)), twice));
    int held = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.heldByRigid) held++;
    }
    // Each body's four lengths and four corners.
    CHECK_TRUE(held == 24);

    for(size_t b : { 1, 2 }) {
        std::vector<hEntity> points = bodies[b].points;
        std::vector<double> before = Apart(points);
        DragPointTo(points[3], PointAt(points[3]).Plus(Vector::From(-2, 5, 0)));
        CHECK_TRUE(Solved());
        CHECK_TRUE(Same(Apart(points), before));
    }
}

// Made rigid with more of it, the body it's of is made one with it; and
// deleted by its label, all of it goes, and nothing else.
TEST_CASE(merged_and_deleted_whole) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Quad q = MakeQuad(/*lengths=*/false);
    CHECK_TRUE(SS.MakeRigid({ q.lines[0], q.lines[1] }));
    CHECK_TRUE(SS.RigidBodiesOf(SS.GW.activeGroup).size() == 1);
    CHECK_TRUE(SS.MakeRigid({ q.lines[1], q.lines[2] }));
    std::vector<SolveSpaceUI::RigidBody> bodies = SS.RigidBodiesOf(SS.GW.activeGroup);
    CHECK_TRUE(bodies.size() == 1);
    CHECK_TRUE(bodies[0].points.size() == 6);
    CHECK_TRUE(Solved());
    // The three lines it's of hold their shape; and the fourth with them,
    // joined at both its ends to theirs.
    CHECK_TRUE(SS.ShapeFreedoms({ q.lines[0], q.lines[1], q.lines[2] }) == 0);
    CHECK_TRUE(SS.ShapeFreedoms(q.lines) == 0);

    // As deleting the selection does, which needs a window.
    int constraints = SK.constraint.n;
    SK.constraint.ClearTags();
    SK.constraint.Tag(bodies[0].label, 1);
    Constraint::TagWholeRigidBodies();
    SK.constraint.RemoveTagged();
    Regenerate();
    CHECK_TRUE(Rigids() == 0);
    CHECK_TRUE(SK.constraint.n == constraints - 5);
    CHECK_TRUE(Solved());
}

// A line, an arc and a circle, held as one: not redundant, though the arc
// keeps its own radius; and dragged by the circle, all keep their shape and
// the circle its radius.
TEST_CASE(arc_and_circle_held) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    hRequest line = AddLine(Vector::From(0, 0, 0), Vector::From(8, 0, 0));
    hRequest arc = SS.GW.AddRequest(Request::Type::ARC_OF_CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(arc.entity(1))->PointForceTo(Vector::From(4, 5, 0));
    SK.GetEntity(arc.entity(2))->PointForceTo(Vector::From(7, 5, 0));
    SK.GetEntity(arc.entity(3))->PointForceTo(Vector::From(4, 8, 0));
    hRequest circle = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(circle.entity(1))->PointForceTo(Vector::From(12, 3, 0));
    SK.GetEntity(circle.entity(64))->DistanceForceTo(2);
    Regenerate();
    CHECK_TRUE(Solved());
    std::vector<hEntity> all = { line.entity(0), arc.entity(0), circle.entity(0) };
    CHECK_TRUE(SS.ShapeFreedoms(all) > 0);
    CHECK_TRUE(SS.MakeRigid(all));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 3);
    CHECK_TRUE(SS.ShapeFreedoms(all) == 0);
    bool arcEnd = false, radius = false;
    for(const Constraint &c : SK.constraint) {
        if(c.type != Constraint::Type::RIGID) continue;
        if(c.ptA.v && c.entityC == arc.entity(0)) arcEnd = true;
        if(!c.ptA.v && c.entityC == circle.entity(0)) radius = true;
    }
    CHECK_TRUE(arcEnd);
    CHECK_TRUE(radius);

    std::vector<hEntity> points = { line.entity(1), line.entity(2), arc.entity(1),
                                    arc.entity(2), arc.entity(3), circle.entity(1) };
    std::vector<double> apart = Apart(points);
    DragPointTo(circle.entity(1), Vector::From(15, -2, 0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(Same(Apart(points), apart));
    CHECK_TRUE(fabs(SK.GetEntity(circle.entity(0))->CircleGetRadiusNum() - 2) < 1e-6);

    // Pasted mirrored, which swaps the ends of the arc: rigid as it is, and
    // not redundant.
    SS.GW.ClearSelection();
    for(hEntity he : all) SS.GW.MakeSelected(he);
    SS.GW.CopySelection();
    SS.GW.ClearSelection();
    SS.GW.PasteClipboard(Vector::From(0, -30, 0), 0, -1);
    Regenerate();
    std::vector<SolveSpaceUI::RigidBody> bodies = SS.RigidBodiesOf(SS.GW.activeGroup);
    CHECK_TRUE(bodies.size() == 2);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 6);
    CHECK_TRUE(bodies[1].circles.size() == 1);
    CHECK_TRUE(Same(Sorted(Apart(bodies[1].points)), Sorted(Apart(bodies[0].points))));
}

// Not what has a joint within it, nor what's held in its shape by what it's
// joined to as well, as a line pinned at both ends.
TEST_CASE(joints_and_pins_refused) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    hRequest a = AddLine(Vector::From(0, 0, 0), Vector::From(10, 0, 0));
    hRequest b = AddLine(Vector::From(10, 0, 0), Vector::From(15, 5, 0));
    Constraint::ConstrainCoincident(a.entity(2), b.entity(1));
    hConstraint joint = AddConstraint(Constraint::Type::ANGLE, {}, {}, a.entity(0), b.entity(0), 0);
    SK.GetConstraint(joint)->ModifyToSatisfy();
    Regenerate();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(joint);
    Constraint::MenuConstrain(Command::JOINT_ANGLE);
    Regenerate();
    CHECK_TRUE(SK.GetConstraint(joint)->IsJointAngle());
    CHECK_FALSE(SS.MakeRigid({ a.entity(0), b.entity(0) }));
    CHECK_TRUE(Rigids() == 0);
    // Each on its own, with the joint between them, is fine.
    CHECK_TRUE(SS.MakeRigid({ a.entity(0) }));
    CHECK_TRUE(SS.MakeRigid({ b.entity(0) }));
    CHECK_TRUE(SS.RigidBodiesOf(SS.GW.activeGroup).size() == 2);
    CHECK_TRUE(Solved());

    hRequest pinned = AddLine(Vector::From(0, -5, 0), Vector::From(6, -5, 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, pinned.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Regenerate();
    int before = Rigids();
    CHECK_FALSE(SS.MakeRigid({ pinned.entity(0) }));
    CHECK_TRUE(Rigids() == before);
    CHECK_TRUE(Solved());
}

// Free in 3d: held in a frame of three of its points, so that it moves and
// turns as a whole, six ways, and no other.
TEST_CASE(body_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    G()->activeWorkplane = Entity::FREE_IN_3D;
    hRequest a = AddLine(Vector::From(0, 0, 0), Vector::From(10, 0, 0));
    hRequest b = AddLine(Vector::From(0, 4, 1), Vector::From(3, 9, 5));
    hRequest c = AddLine(Vector::From(-2, 1, 7), Vector::From(6, -3, 2));
    Regenerate();
    CHECK_TRUE(SK.GetEntity(a.entity(1))->type == Entity::Type::POINT_IN_3D);
    CHECK_TRUE(G()->solved.dof == 18);
    std::vector<hEntity> lines = { a.entity(0), b.entity(0), c.entity(0) };
    CHECK_TRUE(SS.ShapeFreedoms(lines) == 12);
    CHECK_TRUE(SS.MakeRigid(lines));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 6);
    CHECK_TRUE(SS.ShapeFreedoms(lines) == 0);
    std::vector<hEntity> points;
    for(hRequest r : { a, b, c }) {
        points.push_back(r.entity(1));
        points.push_back(r.entity(2));
    }
    std::vector<double> apart = Apart(points);
    DragPointTo(b.entity(2), Vector::From(1, 12, 9));
    CHECK_TRUE(Solved());
    CHECK_TRUE(Same(Apart(points), apart));

    // A line alone in 3d turns about itself without changing shape, which a
    // frame can't be made of.
    hRequest alone = AddLine(Vector::From(20, 0, 0), Vector::From(25, 1, 1));
    Regenerate();
    CHECK_FALSE(SS.MakeRigid({ alone.entity(0) }));
}

static void SetValue(hConstraint hc, double value) {
    SK.GetConstraint(hc)->ApplyEditedValue(ssprintf("%.17g", value));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

// An arm of two links taught two poses, its first link with a bracket drawn on
// it, loose; made rigid with the link in pose mode, the bracket goes with it
// through the moves as previewed, as it is on the link; and the envelope of
// each body is of the link with its bracket, and of the other link.
TEST_CASE(rigid_link_in_pose_mode) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    hRequest base = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0));
    hRequest link1 = AddLine(Vector::From(0, 0, 0), Vector::From(10, 0, 0));
    hRequest link2 = AddLine(Vector::From(10, 0, 0), Vector::From(18, 0, 0));
    hRequest bracket = AddLine(Vector::From(4, 0.5, 0), Vector::From(6, 3, 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(base.entity(2), link1.entity(1));
    Constraint::ConstrainCoincident(link1.entity(2), link2.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link1.entity(1), link1.entity(2), {}, {}, 10);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link2.entity(1), link2.entity(2), {}, {}, 8);
    hConstraint shoulder = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                         base.entity(0), link1.entity(0), 0);
    hConstraint elbow = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                      link1.entity(0), link2.entity(0), 0);
    SK.GetConstraint(shoulder)->ModifyToSatisfy();
    SK.GetConstraint(elbow)->ModifyToSatisfy();
    Regenerate();
    for(hConstraint hc : { shoulder, elbow }) {
        SS.GW.ClearSelection();
        SS.GW.MakeSelected(hc);
        Constraint::MenuConstrain(Command::JOINT_ANGLE);
        Regenerate();
    }
    hGroup hg = SS.GW.activeGroup;
    SetValue(shoulder, 10);
    SetValue(elbow, 20);
    SS.TeachPose(hg, 0);
    SetValue(shoulder, 120);
    SetValue(elbow, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->PoseModeActive());

    CHECK_TRUE(SS.MakeRigid({ link1.entity(0), bracket.entity(0) }));
    CHECK_TRUE(Solved());
    // With the elbow's joint, which is between it and the other link.
    CHECK_FALSE(SK.GetConstraint(elbow)->heldByRigid);

    SS.TogglePosePreview(hg);
    SS.UpdatePoseWalk();
    const auto &pp = SS.posePreview;
    CHECK_FALSE(pp.frames.empty());
    // Where each of the two is in the frames, piece by piece.
    auto indexOf = [&](hEntity he) {
        auto it = std::find(pp.curves.begin(), pp.curves.end(), he);
        return (it == pp.curves.end()) ? -1 : (int)(it - pp.curves.begin());
    };
    int il = indexOf(link1.entity(0)), ib = indexOf(bracket.entity(0));
    CHECK_TRUE(il >= 0 && ib >= 0);
    auto ends = [&](size_t j, int m) {
        size_t start = 0;
        for(int k = 0; k < m; k++) start += (size_t)pp.curvePieces[j][k];
        size_t n = (size_t)pp.curvePieces[j][m];
        return std::make_pair(pp.frames[j][start].first, pp.frames[j][start + n - 1].second);
    };
    std::vector<double> first;
    bool kept = true;
    int ok = 0;
    for(size_t j = 0; j < pp.frames.size(); j++) {
        if(pp.flags[j] != SolveSpaceUI::POSE_SAMPLE_OK) continue;
        ok++;
        auto l = ends(j, il), b = ends(j, ib);
        std::vector<double> d = { l.first.Minus(b.first).Magnitude(),
                                  l.first.Minus(b.second).Magnitude(),
                                  l.second.Minus(b.first).Magnitude(),
                                  l.second.Minus(b.second).Magnitude() };
        if(first.empty()) first = d;
        if(!Same(d, first)) kept = false;
    }
    CHECK_TRUE(ok > 10);
    CHECK_TRUE(kept);

    SS.poseEnvelope.shown = SS.poseEnvelope.perBody = true;
    SS.poseEnvelope.key = 0;
    SS.UpdatePoseEnvelope();
    CHECK_TRUE(SS.poseEnvelope.bodies == 2);
    SS.poseEnvelope.shown = SS.poseEnvelope.perBody = false;
}

// Dimensioned till its shape is determined: a closed shape with nothing,
// its four lengths, then an angle where two of its lines meet; one with its
// lengths, just the angle; and none where what it's joined to holds it, nor
// on a rigid body.
TEST_CASE(fully_dimensioned) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Quad q = MakeQuad(/*lengths=*/false);
    CHECK_TRUE(SS.ShapeFreedoms(q.lines) == 5);
    uint32_t last = 0;
    for(const Constraint &c : SK.constraint) last = max(last, c.h.v);
    CHECK_TRUE(SS.FullyDimension(q.lines) == 5);
    CHECK_TRUE(SS.ShapeFreedoms(q.lines) == 0);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 3);
    std::vector<const Constraint *> added;
    for(const Constraint &c : SK.constraint) {
        if(c.h.v > last) added.push_back(&c);
    }
    CHECK_TRUE(added.size() == 5);
    for(int i = 0; i < 4; i++) {
        CHECK_TRUE(added[i]->type == Constraint::Type::PT_PT_DISTANCE);
        CHECK_TRUE(added[i]->ptA == q.line[i].entity(1) && added[i]->ptB == q.line[i].entity(2));
    }
    CHECK_TRUE(added[4]->type == Constraint::Type::ANGLE);
    // Already determined: nothing.
    CHECK_TRUE(SS.FullyDimension(q.lines) == 0);

    CHECK_LOAD("workplane.slvs");
    Clear();
    Quad l = MakeQuad(/*lengths=*/true);
    CHECK_TRUE(SS.FullyDimension(l.lines) == 1);
    CHECK_TRUE(SS.ShapeFreedoms(l.lines) == 0);
    CHECK_TRUE(Solved());

    // Pinned at both ends, its length is held already.
    hRequest pinned = AddLine(Vector::From(0, -5, 0), Vector::From(6, -5, 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, pinned.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Regenerate();
    int constraints = SK.constraint.n;
    CHECK_TRUE(SS.ShapeFreedoms({ pinned.entity(0) }) == 1);
    CHECK_TRUE(SS.FullyDimension({ pinned.entity(0) }) == 0);
    CHECK_TRUE(SK.constraint.n == constraints);

    hRequest held = AddLine(Vector::From(0, -9, 0), Vector::From(6, -10, 0));
    Regenerate();
    CHECK_TRUE(SS.MakeRigid({ held.entity(0) }));
    CHECK_TRUE(SS.FullyDimension({ held.entity(0) }) == -1);
}

// An arm of two links through three poses, its first link carrying a bracket,
// two more lines and an arc, all one rigid body with it: made so before its
// poses are taught, or after, in pose mode, when the poses have the bracket,
// lines and arc where they were drawn, not on the link. The tip's path
// previewed. And with a hand, a body of its own, hung from the end of the
// link's tab, free to swing there.
struct RigidArm {
    hRequest    base, link1, link2, arc, bracket, side, tab, hand, finger;
    hConstraint shoulder, elbow;
};
static RigidArm MakeRigidArm(bool rigidFirst, bool withHand = false) {
    StubUndoMenus();
    Clear();
    RigidArm a;
    a.base = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0));
    a.link1 = AddLine(Vector::From(0, 0, 0), Vector::From(10, 0, 0));
    a.link2 = AddLine(Vector::From(10, 0, 0), Vector::From(18, 0, 0));
    hRequest bracket = AddLine(Vector::From(4, 0.5, 0), Vector::From(6, 3, 0)),
             side = AddLine(Vector::From(2, -1, 0), Vector::From(3, -3, 0)),
             tab = AddLine(Vector::From(7, 1, 0), Vector::From(8, -1, 0));
    a.bracket = bracket;
    a.side = side;
    a.tab = tab;
    a.arc = SS.GW.AddRequest(Request::Type::ARC_OF_CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(a.arc.entity(1))->PointForceTo(Vector::From(5, -2, 0));
    SK.GetEntity(a.arc.entity(2))->PointForceTo(Vector::From(7, -2, 0));
    SK.GetEntity(a.arc.entity(3))->PointForceTo(Vector::From(5, 0, 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, a.base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(a.base.entity(2), a.link1.entity(1));
    Constraint::ConstrainCoincident(a.link1.entity(2), a.link2.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, a.link1.entity(1), a.link1.entity(2), {}, {}, 10);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, a.link2.entity(1), a.link2.entity(2), {}, {}, 8);
    a.shoulder = AddConstraint(Constraint::Type::ANGLE, {}, {}, a.base.entity(0), a.link1.entity(0), 0);
    a.elbow = AddConstraint(Constraint::Type::ANGLE, {}, {}, a.link1.entity(0), a.link2.entity(0), 0);
    SK.GetConstraint(a.shoulder)->ModifyToSatisfy();
    SK.GetConstraint(a.elbow)->ModifyToSatisfy();
    Regenerate();
    for(hConstraint hc : { a.shoulder, a.elbow }) {
        SS.GW.ClearSelection();
        SS.GW.MakeSelected(hc);
        Constraint::MenuConstrain(Command::JOINT_ANGLE);
        Regenerate();
    }
    hGroup hg = SS.GW.activeGroup;
    std::vector<hEntity> body = { a.link1.entity(0), bracket.entity(0), side.entity(0),
                                  tab.entity(0), a.arc.entity(0) };
    if(rigidFirst) SS.MakeRigid(body);
    if(withHand) {
        a.hand = AddLine(Vector::From(8, -1, 0), Vector::From(8, -9, 0));
        a.finger = AddLine(Vector::From(9, -5, 0), Vector::From(9.5, -6, 0));
        Constraint::ConstrainCoincident(a.tab.entity(2), a.hand.entity(1));
        Regenerate();
        SS.MakeRigid({ a.hand.entity(0), a.finger.entity(0) });
        Regenerate();
    }
    double shoulder[3] = { 10, 60, 120 }, elbow[3] = { 20, 40, 60 };
    for(int i = 0; i < 3; i++) {
        SetValue(a.shoulder, shoulder[i]);
        SetValue(a.elbow, elbow[i]);
        SS.TeachPose(hg, i);
    }
    SS.SetPoseMode(hg, true);
    if(!rigidFirst) SS.MakeRigid(body);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(a.link2.entity(2));
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    return a;
}

// Where each of the group's points is at each step, as walked, and what was
// found of the moves; walked afresh, with the body's points placed by its
// frame or not.
struct Walked {
    std::vector<std::vector<Vector>>    at;
    std::vector<int>                    flags, dof, mismatch;
};
static Walked WalkPlaced(bool placed) {
    SS.poseWalk.byRigid = placed;
    SS.ForgetPoseWalkCache();
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    SS.poseWalk.byRigid = true;
    return { SS.poseWalk.pointsAt, SS.posePreview.flags, SS.poseWalk.segmentDof,
             SS.poseWalk.mismatch };
}
// How far apart the same point at the same step is, at most, of two walks; and
// how many were compared.
static double MostApart(const Walked &a, const Walked &b, int *compared) {
    double most = 0;
    *compared = 0;
    for(size_t i = 0; i < a.at.size() && i < b.at.size(); i++) {
        for(size_t k = 0; k < a.at[i].size() && k < b.at[i].size(); k++) {
            Vector p = a.at[i][k], q = b.at[i][k];
            if(!std::isfinite(p.x) || !std::isfinite(q.x)) continue;
            most = std::max(most, p.Minus(q).Magnitude());
            (*compared)++;
        }
    }
    return most;
}

// Walked, each point of the body placed where its frame puts it, rather than
// solved for: the same at every step, to the solver's tolerance, with the
// same freedoms, flags and mismatches, and the arc an arc all along; solved
// for with two unknowns fewer for each point placed, the arc's end too. And
// so while anything's dragged, but for the point dragged, which is pulled
// toward the mouse, and held by the body as it was.
TEST_CASE(walked_with_its_points_placed_by_its_frame) {
    CHECK_LOAD("workplane.slvs");
    RigidArm a = MakeRigidArm(/*rigidFirst=*/true);
    CHECK_TRUE(Solved());
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.poseWalk.byRigid && !SS.sys.placeByRigid);
    size_t params = 0;
    auto unknowns = [&](bool placed, int *dof) {
        SS.sys.placeByRigid = placed;
        SS.poseWalk.byRigid = placed;
        SS.SolveGroup(hg, /*andFindFree=*/false);
        SS.sys.placeByRigid = false;
        SS.poseWalk.byRigid = true;
        *dof = G()->solved.dof;
        params = SS.sys.placed.size();
        return SS.sys.mat.n;
    };
    int dofFull, dofPlaced;
    int full = unknowns(false, &dofFull), placed = unknowns(true, &dofPlaced);
    CHECK_TRUE(Solved());
    // Of the body's eleven points, all but the two its frame is of, each of
    // its two coordinates; the arc's end too.
    CHECK_TRUE(params == 2 * 9);
    CHECK_TRUE(placed + 2 * 7 <= full);
    CHECK_TRUE(dofPlaced == dofFull);
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.GW.pending.point = a.link2.entity(2);
    int dragFull = unknowns(false, &dofFull), dragPlaced = unknowns(true, &dofPlaced);
    CHECK_TRUE(params == 2 * 9);
    CHECK_TRUE(dragPlaced + 2 * 7 <= dragFull);
    CHECK_TRUE(dofPlaced == dofFull);
    // Its own point dragged, the bracket's corner: all the others placed.
    hEntity corner = a.bracket.entity(2);
    SS.GW.pending.point = corner;
    unknowns(true, &dofPlaced);
    CHECK_TRUE(params == 2 * 8);
    for(const System::Placed &pl : SS.sys.placed) {
        CHECK_TRUE(pl.param->h != SK.GetEntity(corner)->param[0] &&
                   pl.param->h != SK.GetEntity(corner)->param[1]);
    }
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    SS.GW.pending.point = {};
    Regenerate();

    Walked before = WalkPlaced(false), after = WalkPlaced(true);
    CHECK_TRUE(after.flags == before.flags);
    CHECK_TRUE(after.dof == before.dof);
    CHECK_TRUE(after.mismatch == before.mismatch);
    int compared;
    CHECK_TRUE(MostApart(before, after, &compared) < 1e-8);
    CHECK_TRUE(compared > 300);
    auto indexOf = [&](hEntity he) {
        const auto &pts = SS.poseWalk.points;
        return (int)(std::find(pts.begin(), pts.end(), he) - pts.begin());
    };
    int c = indexOf(a.arc.entity(1)), s = indexOf(a.arc.entity(2)), e = indexOf(a.arc.entity(3));
    double worst = 0;
    int steps = 0;
    for(size_t k = 0; k < after.at[c].size(); k++) {
        Vector pc = after.at[c][k];
        if(!std::isfinite(pc.x)) continue;
        worst = std::max(worst, fabs(after.at[s][k].Minus(pc).Magnitude() -
                                     after.at[e][k].Minus(pc).Magnitude()));
        steps++;
    }
    CHECK_TRUE(steps > 30 && worst < 1e-8);
}

// The parameters of the points that the arm's first link carries: of the
// bracket, the two lines and the arc.
static std::vector<hParam> CarriedParams(const RigidArm &a) {
    std::vector<hParam> params;
    for(hRequest hr : { a.bracket, a.side, a.tab, a.arc }) {
        for(int i = 1; i <= 3; i++) {
            Entity *pt = SK.entity.FindByIdNoOops(hr.entity(i));
            if(!pt || !pt->IsPoint()) continue;
            params.push_back(pt->param[0]);
            params.push_back(pt->param[1]);
        }
    }
    return params;
}

// The bracket, the lines and the arc off the link in the first pose, as it was
// taught, as if taught before the body was made as it is; which the moves
// start from. How many of their parameters were moved.
static int MoveOffInFirstPose(const RigidArm &a) {
    Group *g = SK.GetGroup(SS.GW.activeGroup);
    std::vector<hParam> carried = CarriedParams(a);
    int moved = 0;
    for(auto &kept : g->poseConfig[g->PoseRoot(0)]) {
        for(hParam hp : carried) {
            if(hp.v != kept.first) continue;
            kept.second += 4;
            moved++;
        }
    }
    return moved;
}

// From where the body's points are far from where its frame puts them, as a
// pose taught before the body was made as it is has them: solved as they are,
// not placed, as with them placed there at once the solve may not find its
// way; which brings the body into its shape, and then solved again, placed,
// from there. Just as solved without placing. And from where the body is in
// its shape but for its arc's end, across the arc's centre from where the
// body has it, the arc turned inside out: put where the body has it, placed
// or not, as the body holds all of where it is.
TEST_CASE(solved_from_out_of_its_shape_then_placed) {
    CHECK_LOAD("workplane.slvs");
    RigidArm a = MakeRigidArm(/*rigidFirst=*/true);
    CHECK_TRUE(Solved());
    hGroup hg = SS.GW.activeGroup;
    auto values = []() {
        std::vector<double> at;
        for(const Param &p : SK.param) at.push_back(p.val);
        return at;
    };
    auto put = [](const std::vector<double> &at) {
        size_t i = 0;
        for(Param &p : SK.param) p.val = at[i++];
    };
    auto apart = [](const std::vector<double> &x, const std::vector<double> &y) {
        double most = 0;
        for(size_t i = 0; i < x.size() && i < y.size(); i++) {
            most = std::max(most, fabs(x[i] - y[i]));
        }
        return most;
    };
    for(hParam hp : CarriedParams(a)) SK.GetParam(hp)->val += 4;
    std::vector<double> off = values();
    SS.poseWalk.byRigid = false;
    SS.SolveGroup(hg, /*andFindFree=*/false);
    SS.poseWalk.byRigid = true;
    CHECK_TRUE(Solved());
    std::vector<double> without = values();

    // Not placed, from there, the body's points out of shape; then in it.
    put(off);
    SS.WriteEqSystemForGroup(hg);
    SS.sys.placeByRigid = true;
    int dof;
    List<hConstraint> bad = {};
    SolveResult how = SS.sys.Solve(G(), &dof, &bad, /*andFindBad=*/false,
                                   /*andFindFree=*/false, /*forceDofCheck=*/false);
    SS.sys.placeByRigid = false;
    bad.Clear();
    Platform::FreeAllTemporary();
    CHECK_TRUE(how == SolveResult::OKAY);
    CHECK_TRUE(SS.sys.placed.empty());
    CHECK_TRUE(SS.sys.unshaped.size() == 2 * 9);
    CHECK_TRUE(SS.sys.placeAgain);
    // So, as the group's solved, again, placed.
    put(off);
    SS.sys.placeByRigid = true;
    SS.SolveGroup(hg, /*andFindFree=*/false);
    SS.sys.placeByRigid = false;
    CHECK_TRUE(Solved());
    CHECK_TRUE(SS.sys.placed.size() == 2 * 9);
    CHECK_FALSE(SS.sys.placeAgain);
    CHECK_TRUE(apart(values(), without) < 1e-8);

    // Its arc's end across the centre.
    hEntity end = a.arc.entity(3);
    Vector centre = PointAt(a.arc.entity(1)), was = PointAt(end);
    SK.GetEntity(end)->PointForceTo(centre.ScaledBy(2).Minus(was));
    std::vector<double> across = values();
    SS.poseWalk.byRigid = false;
    SS.SolveGroup(hg, /*andFindFree=*/false);
    SS.poseWalk.byRigid = true;
    CHECK_TRUE(Solved());
    CHECK_TRUE(PointAt(end).Minus(was).Magnitude() < 1e-8);
    put(across);
    SS.sys.placeByRigid = true;
    SS.SolveGroup(hg, /*andFindFree=*/false);
    SS.sys.placeByRigid = false;
    CHECK_TRUE(Solved());
    CHECK_TRUE(SS.sys.placed.size() == 2 * 9);
    CHECK_TRUE(PointAt(end).Minus(was).Magnitude() < 1e-8);
}

// The points of the arm's bodies off where their frames put them, as guessing
// on from the last two steps along a move leaves bodies that turn, each point
// straight on rather than round: solved as they are, not placed, and then
// again. But put back where their frames put them first, solved placed, at
// once; the hand too, its frame hung from a point of the link's body, which
// the link's frame puts, and the hand's frame then goes with.
TEST_CASE(put_back_in_shape_after_guessing_on) {
    CHECK_LOAD("workplane.slvs");
    RigidArm a = MakeRigidArm(/*rigidFirst=*/true, /*withHand=*/true);
    CHECK_TRUE(Solved());
    hGroup hg = SS.GW.activeGroup;
    // Each point turned on about the shoulder, straight on along where it
    // would go, as far as a tenth of a radian round.
    Entity *shoulder = SK.GetEntity(a.link1.entity(1));
    double pu = SK.GetParam(shoulder->param[0])->val, pv = SK.GetParam(shoulder->param[1])->val;
    for(Entity &e : SK.entity) {
        if(e.group != hg || e.type != Entity::Type::POINT_IN_2D) continue;
        Param *u = SK.GetParam(e.param[0]), *v = SK.GetParam(e.param[1]);
        double du = u->val - pu, dv = v->val - pv;
        u->val -= 0.1 * dv;
        v->val += 0.1 * du;
    }
    std::vector<double> guessed;
    for(const Param &p : SK.param) guessed.push_back(p.val);
    auto put = [&]() {
        size_t i = 0;
        for(Param &p : SK.param) p.val = guessed[i++];
    };
    auto solve = [&]() {
        SS.WriteEqSystemForGroup(hg);
        SS.sys.placeByRigid = true;
        int dof;
        List<hConstraint> bad = {};
        SolveResult how = SS.sys.Solve(G(), &dof, &bad, /*andFindBad=*/false,
                                       /*andFindFree=*/false, /*forceDofCheck=*/false);
        SS.sys.placeByRigid = false;
        bad.Clear();
        Platform::FreeAllTemporary();
        return how == SolveResult::OKAY;
    };
    CHECK_TRUE(solve());
    CHECK_FALSE(SS.sys.unshaped.empty());
    CHECK_TRUE(SS.sys.placeAgain);

    put();
    SolveSpaceUI::PutRigidPointsInShape(hg);
    // The hand still hung from the tab.
    CHECK_TRUE(PointAt(a.hand.entity(1)).Equals(PointAt(a.tab.entity(2)), LENGTH_EPS));
    CHECK_TRUE(solve());
    CHECK_TRUE(SS.sys.unshaped.empty());
    CHECK_FALSE(SS.sys.placeAgain);
    // Of the link's body, its nine points but its frame's, and but the tab's
    // end, which is the hand's frame's; and the hand's finger.
    CHECK_TRUE(SS.sys.placed.size() == 2 * (8 + 2));
}

// The moves walked from a first pose taught with the body out of the shape it
// now has: every step solved, the body's points placed, just as walked
// without placing.
TEST_CASE(walked_placed_from_a_pose_taught_out_of_its_shape) {
    CHECK_LOAD("workplane.slvs");
    RigidArm a = MakeRigidArm(/*rigidFirst=*/true);
    CHECK_TRUE(MoveOffInFirstPose(a) == 2 * 9);
    Walked without = WalkPlaced(false), with = WalkPlaced(true);
    for(int f : with.flags) CHECK_TRUE(f != SolveSpaceUI::POSE_SAMPLE_FAILED);
    CHECK_TRUE(with.flags == without.flags);
    CHECK_TRUE(with.dof == without.dof);
    CHECK_TRUE(with.mismatch == without.mismatch);
    int compared;
    CHECK_TRUE(MostApart(with, without, &compared) < 1e-8);
    CHECK_TRUE(compared > 300);
}

// Played, with the body's points placed by its frame, each frame where moving
// to its time without that puts everything, as nearly as each is solved; and
// solved so only for the frame.
TEST_CASE(played_with_its_points_placed_by_its_frame) {
    CHECK_LOAD("workplane.slvs");
    MakeRigidArm(/*rigidFirst=*/true);
    hGroup hg = SS.GW.activeGroup;
    SS.MovePoseTo(hg, 0);
    SS.TogglePosePlay(hg);
    CHECK_TRUE(SS.posePlay.playing);
    auto points = [&]() {
        std::vector<Vector> at;
        SK.ForEachEntityOf(hg, [&](const Entity &e) {
            if(e.IsPoint()) at.push_back(e.PointGetNum());
        });
        return at;
    };
    int frames = 0;
    double worst = 0;
    while(SS.posePlay.playing && frames < 60) {
        SS.posePlay.lastMillis -= 100;
        SS.posePlay.timer->onTimeout();
        CHECK_FALSE(SS.sys.placeByRigid);
        frames++;
        std::vector<Vector> played = points();
        SS.MovePoseToTime(hg, SS.posePlay.time);
        std::vector<Vector> moved = points();
        for(size_t i = 0; i < played.size() && i < moved.size(); i++) {
            worst = std::max(worst, played[i].Minus(moved[i]).Magnitude());
        }
    }
    if(SS.posePlay.playing) SS.StopPosePlay();
    CHECK_TRUE(frames > 5);
    CHECK_TRUE(worst < LENGTH_EPS);
}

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

// The mouse over the sketch, for as long as this lasts: moved, each time as if
// the window had been painted since, and then what that schedules done, as
// the window's refresh would; the menus' items that it ticks stood in for.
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

// The middle pose shaped by dragging the tip with the mouse, the paths
// previewed: walked as it's dragged, and let go, at every step, with the
// body's points placed by its frame; the pose where the drag left it.
static void ShapeWithTheMouse(Test::Helper *helper, const RigidArm &a) {
    hGroup hg = SS.GW.activeGroup;
    SS.EditPose(hg, 1);
    CHECK_TRUE(G()->PoseEditing() == 1);
    SS.GW.scale = 20;
    SS.poseWalk.sliceMs = 1000000;
    hEntity tip = a.link2.entity(2);
    Vector from = PointAt(tip);
    double elbowWas = SK.GetConstraint(a.elbow)->poseValue[1];
    bool dragged = false, skipped = false;
    int walkedWhole = 0;
    {
        MouseOver mouse;
        Point2d head = SS.GW.ProjectPoint(from);
        mouse.Move(head, false);
        CHECK_TRUE(SS.GW.hover.entity.v != 0);
        SS.GW.MouseLeftDown(head.x, head.y, false, false);
        for(int i = 1; i <= 10; i++) {
            mouse.Move(head.Plus(Point2d::From(-2 * i, -i)), true);
            if(SS.GW.pending.operation != GraphicsWindow::Pending::DRAGGING_POINTS) continue;
            dragged = true;
            for(int f : SS.posePreview.flags) {
                if(f == SolveSpaceUI::POSE_SAMPLE_SKIPPED) skipped = true;
            }
            // Each step walked, and shown, while dragged, nothing left for
            // once it's let go.
            bool shown = !SS.poseWalk.inProgress && !SS.poseWalk.dirty;
            for(const auto &frame : SS.posePreview.frames) shown = shown && !frame.empty();
            if(shown) walkedWhole++;
        }
        Point2d end = head.Plus(Point2d::From(-20, -10));
        SS.GW.MouseLeftUp(end.x, end.y, false, false);
        SS.Refresh();
    }
    SS.poseWalk.sliceMs = 0;
    CHECK_TRUE(dragged);
    CHECK_FALSE(skipped);
    CHECK_TRUE(walkedWhole > 0);
    CHECK_TRUE(Solved());
    CHECK_FALSE(SS.poseWalk.inProgress || SS.poseWalk.dirty);
    CHECK_TRUE(PointAt(tip).Minus(from).Magnitude() > 0.5);
    CHECK_TRUE(fabs(SK.GetConstraint(a.elbow)->poseValue[1] - elbowWas) > 1e-3);
}

// So shaped, just as walked without the body's points placed.
TEST_CASE(pose_shaped_with_the_mouse_walked_placed) {
    CHECK_LOAD("workplane.slvs");
    RigidArm a = MakeRigidArm(/*rigidFirst=*/true);
    ShapeWithTheMouse(helper, a);
    Walked shown = { SS.poseWalk.pointsAt, SS.posePreview.flags, SS.poseWalk.segmentDof,
                     SS.poseWalk.mismatch };
    for(int f : shown.flags) CHECK_TRUE(f != SolveSpaceUI::POSE_SAMPLE_SKIPPED);
    Walked without = WalkPlaced(false);
    CHECK_TRUE(without.flags == shown.flags);
    CHECK_TRUE(without.dof == shown.dof);
    int compared;
    CHECK_TRUE(MostApart(shown, without, &compared) < 1e-8);
    CHECK_TRUE(compared > 300);
}

// Made rigid after its poses were taught, which have the bracket, the lines
// and the arc where they were drawn, not on the link; and so shaped with the
// mouse, then walked: the body keeps its shape at every step, each point
// placed where its frame puts it; the arc's end too, where the body has it,
// not across the arc's centre from there, where the arc's radius and the
// body's hold of its end alone also meet.
TEST_CASE(walked_in_its_shape_from_poses_taught_before) {
    CHECK_LOAD("workplane.slvs");
    RigidArm a = MakeRigidArm(/*rigidFirst=*/false);
    CHECK_TRUE(Solved());
    ShapeWithTheMouse(helper, a);
    Walked w = WalkPlaced(true);
    std::vector<hEntity> body;
    for(const Constraint &c : SK.constraint) {
        if(c.type != Constraint::Type::RIGID || !c.ptA.v) continue;
        for(hEntity he : { c.ptA, c.ptB, c.entityA }) {
            if(std::find(body.begin(), body.end(), he) == body.end()) body.push_back(he);
        }
    }
    CHECK_TRUE(body.size() == 11);
    std::vector<size_t> at;
    for(hEntity he : body) {
        const auto &pts = SS.poseWalk.points;
        at.push_back((size_t)(std::find(pts.begin(), pts.end(), he) - pts.begin()));
    }
    std::vector<double> shape;
    double worst = 0;
    int steps = 0;
    for(size_t k = 0; k < w.at[at[0]].size(); k++) {
        std::vector<double> d;
        for(size_t i = 0; i < at.size(); i++) {
            for(size_t j = i + 1; j < at.size(); j++) {
                d.push_back(w.at[at[i]][k].Minus(w.at[at[j]][k]).Magnitude());
            }
        }
        if(!std::isfinite(d[0])) continue;
        if(shape.empty()) shape = d;
        for(size_t i = 0; i < d.size(); i++) worst = std::max(worst, fabs(d[i] - shape[i]));
        steps++;
    }
    CHECK_TRUE(steps > 30);
    // As closely as the solve holds the frame's two points apart.
    CHECK_TRUE(worst < 1e-7);
}

// With the paths previewed, another motion set chosen in the property browser,
// whose first pose was taught with the body out of the shape it now has: its
// moves walked as with a window, in slices, as the window's timer and refresh
// go on with them, and all of it shown, every step, each with its ghost frame,
// the body's points placed; just as walked without placing. And so again,
// back and forth.
TEST_CASE(motion_set_chosen_with_its_paths_previewed_placed) {
    CHECK_LOAD("workplane.slvs");
    RigidArm a = MakeRigidArm(/*rigidFirst=*/true);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    CHECK_TRUE(G()->activeMotionSet == 1);
    CHECK_TRUE(MoveOffInFirstPose(a) == 2 * 9);
    MouseOver mouse;
    auto choose = [&](int i) {
        TextWindow::ScreenMotionSet('s', TextWindow::PoseLink(hg, i));
        SS.Refresh();
        int slices = 0;
        while(SS.poseWalk.dirty && SS.poseWalk.slice && slices < 1000) {
            SS.poseWalk.slice->onTimeout();
            SS.Refresh();
            slices++;
        }
        return slices;
    };
    for(int round = 0; round < 2; round++) {
        for(int i : { 0, 1 }) {
            choose(i);
            CHECK_TRUE(G()->activeMotionSet == i);
            CHECK_FALSE(SS.poseWalk.dirty || SS.poseWalk.inProgress);
            CHECK_TRUE(SS.posePreview.group == hg);
            Walked shown = { SS.poseWalk.pointsAt, SS.posePreview.flags, SS.poseWalk.segmentDof,
                             SS.poseWalk.mismatch };
            CHECK_TRUE(shown.flags.size() > 30);
            for(int f : shown.flags) {
                CHECK_TRUE(f != SolveSpaceUI::POSE_SAMPLE_FAILED &&
                           f != SolveSpaceUI::POSE_SAMPLE_SKIPPED);
            }
            for(const auto &frame : SS.posePreview.frames) CHECK_FALSE(frame.empty());
            Walked without = WalkPlaced(false);
            CHECK_TRUE(without.flags == shown.flags);
            CHECK_TRUE(without.dof == shown.dof);
            int compared;
            CHECK_TRUE(MostApart(shown, without, &compared) < 1e-8);
            CHECK_TRUE(compared > 300);
        }
    }
}

// A short line held over the end of a link, its end none of the way along the
// base from there, so above it or below it, its joint with the link measured;
// a pose shaped by dragging the line's end from above the link's end to below
// and back, again and again, through drag after drag, with the mouse, the link
// turning a little too, either way: the line flips over each time, and its
// joint turns half way round, but never gains or loses a turn, back where it
// was, but for the link's turning, whenever the line is. Not held vertical,
// which in a group with poses keeps pointing the way it does, and so wouldn't
// flip over.
TEST_CASE(joint_flipped_over_by_dragging_keeps_its_turns) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Clear();
    hRequest base = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0)),
             link = AddLine(Vector::From(0, 0, 0), Vector::From(10, 0, 0)),
             tool = AddLine(Vector::From(10, 0, 0), Vector::From(10, 2, 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(base.entity(2), link.entity(1));
    Constraint::ConstrainCoincident(link.entity(2), tool.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link.entity(1), link.entity(2), {}, {}, 10);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, tool.entity(1), tool.entity(2), {}, {}, 2);
    AddConstraint(Constraint::Type::PROJ_PT_DISTANCE, tool.entity(1), tool.entity(2),
                  base.entity(0), {}, 0);
    hConstraint shoulder =
                    AddConstraint(Constraint::Type::ANGLE, {}, {}, base.entity(0), link.entity(0), 0),
                wrist = AddConstraint(Constraint::Type::ANGLE, {}, {}, link.entity(0), tool.entity(0), 0);
    for(hConstraint hc : { shoulder, wrist }) {
        SK.GetConstraint(hc)->ModifyToSatisfy();
        Regenerate();
        SS.GW.ClearSelection();
        SS.GW.MakeSelected(hc);
        Constraint::MenuConstrain(Command::JOINT_ANGLE);
        Regenerate();
    }
    // Measuring, as the line's held upright.
    SK.GetConstraint(wrist)->reference = true;
    Regenerate();
    CHECK_TRUE(Solved());
    hGroup hg = SS.GW.activeGroup;
    double shoulderAt[3] = { 10, 40, 70 };
    for(int i = 0; i < 3; i++) {
        SetValue(shoulder, shoulderAt[i]);
        SS.TeachPose(hg, i);
    }
    SS.SetPoseMode(hg, true);
    SS.EditPose(hg, 1);
    CHECK_TRUE(G()->PoseEditing() == 1);
    CHECK_TRUE(SK.GetConstraint(wrist)->JointAngleHasParam());
    auto valueOf = [&](hConstraint hc) { return SK.GetParam(SK.GetConstraint(hc)->valP)->val; };
    auto upright = [&]() { return PointAt(tool.entity(2)).y > PointAt(tool.entity(1)).y; };
    CHECK_TRUE(upright());
    // The wrist as it would be with the line kept upright as the link turns
    // with the shoulder; and half a turn from that, flipped over.
    const double wristWas = valueOf(wrist), shoulderWas = valueOf(shoulder);
    auto value = [&]() { return valueOf(wrist) + (valueOf(shoulder) - shoulderWas); };
    SS.GW.scale = 20;
    int flips = 0, moves = 0;
    bool wasUp = true;
    auto check = [&]() {
        bool up = upright();
        if(up != wasUp) flips++;
        wasUp = up;
        double d = value() - wristWas;
        return up ? fabs(d) < 1e-5 : fabs(fabs(d) - 180) < 1e-5;
    };
    {
        MouseOver mouse;
        for(int drag = 0; drag < 4; drag++) {
            Point2d head = SS.GW.ProjectPoint(PointAt(tool.entity(2)));
            mouse.Move(head, false);
            CHECK_TRUE(SS.GW.hover.entity == tool.entity(2));
            SS.GW.MouseLeftDown(head.x, head.y, false, false);
            // An odd number of times, so that each drag starts the other way.
            for(int i = 1; i <= 7; i++) {
                // Over to the other side, a little to one side of the joint
                // or the other, so that the link turns too, as much each
                // way, or one way flipping over and the other way back.
                Vector joint = PointAt(tool.entity(1));
                const double aside[4] = { 0.3, 3, 3, 1.5 };
                const bool alternate[4] = { true, true, false, true };
                double side = upright() ? -3 : 3, by = aside[drag];
                if(alternate[drag] && upright()) by = -by;
                mouse.Move(SS.GW.ProjectPoint(joint.Plus(Vector::From(by, side, 0))), true);
                CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_POINTS);
                CHECK_TRUE(Solved());
                CHECK_TRUE(check());
                moves++;
            }
            Point2d end = SS.GW.ProjectPoint(PointAt(tool.entity(2)));
            SS.GW.MouseLeftUp(end.x, end.y, false, false);
            SS.Refresh();
            CHECK_TRUE(check());
        }
    }
    CHECK_TRUE(moves == 28);
    CHECK_TRUE(flips >= 20);
}

// Taken along the moves otherwise than walked or played, as when scrubbed
// along the plots, or stepped: solved with the body's points placed by its
// frame all the same, each time; and just where it is without placing.
TEST_CASE(moved_along_the_moves_placed) {
    CHECK_LOAD("workplane.slvs");
    MakeRigidArm(/*rigidFirst=*/true);
    hGroup hg = SS.GW.activeGroup;
    bool solvedAll = true;
    auto goAlong = [&](bool placed, size_t *fewest) {
        SS.poseWalk.byRigid = placed;
        std::vector<Vector> at;
        *fewest = SIZE_MAX;
        auto here = [&]() {
            solvedAll = solvedAll && Solved();
            *fewest = std::min(*fewest, SS.sys.placed.size());
            SK.ForEachEntityOf(hg, [&](const Entity &e) {
                if(e.IsPoint()) at.push_back(e.PointGetNum());
            });
        };
        for(int i = 0; i <= 16; i++) {
            solvedAll = SS.MovePoseTo(hg, 2.0 * i / 16) && solvedAll;
            here();
        }
        for(int i = 0; i < 3; i++) {
            SS.StepPose(hg, -1);
            here();
        }
        SS.poseWalk.byRigid = true;
        return at;
    };
    size_t placedAlways, placedNever;
    std::vector<Vector> solved = goAlong(false, &placedNever),
                        placed = goAlong(true, &placedAlways);
    CHECK_TRUE(solvedAll);
    CHECK_TRUE(placedNever == 0);
    CHECK_TRUE(placedAlways == 2 * 9);
    CHECK_TRUE(solved.size() == placed.size() && solved.size() > 100);
    double worst = 0;
    for(size_t i = 0; i < solved.size() && i < placed.size(); i++) {
        worst = std::max(worst, solved[i].Minus(placed[i]).Magnitude());
    }
    CHECK_TRUE(worst < 1e-8);
}

// The arc's centre dragged with the mouse, the middle pose shaped, round the
// shoulder in jumps of an eighth of a turn: the body only turned, after each,
// its points all as far apart as they were; its arc not turned inside out,
// its end across the centre, as the arc and the body's hold of the end
// alone would let it be.
TEST_CASE(arc_centre_dragged_round_keeps_the_body) {
    CHECK_LOAD("workplane.slvs");
    RigidArm a = MakeRigidArm(/*rigidFirst=*/true);
    hGroup hg = SS.GW.activeGroup;
    SS.EditPose(hg, 1);
    CHECK_TRUE(G()->PoseEditing() == 1);
    SS.GW.scale = 20;
    SS.poseWalk.sliceMs = 1000000;
    std::vector<hEntity> points = { a.link1.entity(1), a.link1.entity(2) };
    for(hRequest hr : { a.bracket, a.side, a.tab }) {
        points.push_back(hr.entity(1));
        points.push_back(hr.entity(2));
    }
    for(int i = 1; i <= 3; i++) points.push_back(a.arc.entity(i));
    auto apart = [&]() {
        std::vector<double> d;
        for(size_t i = 0; i < points.size(); i++) {
            for(size_t j = i + 1; j < points.size(); j++) {
                d.push_back(PointAt(points[i]).Minus(PointAt(points[j])).Magnitude());
            }
        }
        return d;
    };
    const std::vector<double> was = apart();
    hEntity centre = a.arc.entity(1);
    Vector pivot = PointAt(a.link1.entity(1));
    double worst = 0;
    int dragged = 0;
    {
        MouseOver mouse;
        for(int k = 1; k <= 16; k++) {
            Vector from = PointAt(centre), off = from.Minus(pivot);
            double t = (k % 2 ? 1 : -1) * PI / 4 * (1 + k % 3);
            Vector to = pivot.Plus(Vector::From(off.x * cos(t) - off.y * sin(t),
                                                off.x * sin(t) + off.y * cos(t), 0));
            Point2d head = SS.GW.ProjectPoint(from), tail = SS.GW.ProjectPoint(to);
            mouse.Move(head, false);
            if(SS.GW.hover.entity != centre) continue;
            SS.GW.MouseLeftDown(head.x, head.y, false, false);
            for(int i = 1; i <= 4; i++) {
                mouse.Move(head.Plus(tail.Minus(head).ScaledBy(i / 4.0)), true);
            }
            if(SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_POINTS) dragged++;
            SS.GW.MouseLeftUp(tail.x, tail.y, false, false);
            SS.Refresh();
            std::vector<double> now = apart();
            for(size_t i = 0; i < was.size(); i++) worst = std::max(worst, fabs(now[i] - was[i]));
        }
    }
    SS.poseWalk.sliceMs = 0;
    CHECK_TRUE(dragged >= 12);
    CHECK_TRUE(Solved());
    CHECK_TRUE(worst < 1e-6);
}

// Any of a rigid body's RIGID constraints selected, all that it holds can be
// selected: its lines and curves, a circle by its radius held, and nothing
// else; from its page too.
TEST_CASE(all_it_holds_selected) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    hRequest line = AddLine(Vector::From(0, 0, 0), Vector::From(8, 0, 0));
    hRequest arc = SS.GW.AddRequest(Request::Type::ARC_OF_CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(arc.entity(1))->PointForceTo(Vector::From(4, 5, 0));
    SK.GetEntity(arc.entity(2))->PointForceTo(Vector::From(7, 5, 0));
    SK.GetEntity(arc.entity(3))->PointForceTo(Vector::From(4, 8, 0));
    hRequest circle = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(circle.entity(1))->PointForceTo(Vector::From(12, 3, 0));
    SK.GetEntity(circle.entity(64))->DistanceForceTo(2);
    hRequest other = AddLine(Vector::From(0, 20, 0), Vector::From(8, 20, 0));
    Regenerate();
    std::vector<hEntity> all = { line.entity(0), arc.entity(0), circle.entity(0) };
    CHECK_TRUE(SS.MakeRigid(all));
    Regenerate();
    std::vector<hConstraint> rigid;
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::RIGID) rigid.push_back(c.h);
    }
    CHECK_TRUE(rigid.size() > 2);
    for(hConstraint hc : { rigid.front(), rigid.back() }) {
        std::vector<hEntity> held = SS.RigidBodyEntities(hc);
        std::sort(held.begin(), held.end(), [](hEntity a, hEntity b) { return a.v < b.v; });
        std::vector<hEntity> want = all;
        std::sort(want.begin(), want.end(), [](hEntity a, hEntity b) { return a.v < b.v; });
        CHECK_TRUE(held == want);
    }
    CHECK_TRUE(SS.RigidBodyEntities(hConstraint{ 0 }).empty());
    // Selected, from its page.
    SS.TW.canvas = std::make_shared<CairoPixmapRenderer>();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(rigid[0]);
    SS.TW.Show();
    bool clicked = false;
    for(int r = 0; r < SS.TW.rows && !clicked; r++) {
        std::string s;
        for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
            uint32_t ch = SS.TW.text[r][c];
            s += (ch < 0x80) ? (char)ch : '?';
        }
        size_t at = s.find("[select them all]");
        if(at == std::string::npos) continue;
        CHECK_TRUE(s.find("holds 3 lines, curves and points rigid") != std::string::npos);
        auto item = SS.TW.meta[r][at];
        CHECK_TRUE(item.f != NULL);
        item.f(item.link, item.data);
        clicked = true;
    }
    CHECK_TRUE(clicked);
    SS.GW.GroupSelection();
    CHECK_TRUE(SS.GW.gs.entities == 3 && SS.GW.gs.constraints == 0 && SS.GW.gs.points == 0);
    for(hEntity he : all) CHECK_TRUE(SS.GW.IsSelected(he));
    CHECK_FALSE(SS.GW.IsSelected(other.entity(0)));
    SS.TW.canvas = nullptr;
    SS.GW.ClearSelection();
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
}
