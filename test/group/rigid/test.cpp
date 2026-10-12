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
