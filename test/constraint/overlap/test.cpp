#include "solvespace.h"

#include "harness.h"

// The headless build has no menus, but the constraints record undo state,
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

// The workplane fixture without its two free lines.
static void Clean() {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static void Regenerate() {
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static Vector At(hEntity he) {
    return SK.GetEntity(he)->PointGetNum();
}

static void Fix(hEntity point) {
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, point, Entity::NO_ENTITY,
                          Entity::NO_ENTITY);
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

static hEntity AddPoint(Vector p) {
    hRequest hr = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(0))->PointForceTo(p);
    return hr.entity(0);
}

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

static hRequest FixedLine(Vector a, Vector b) {
    hRequest hr = AddLine(a, b);
    Fix(hr.entity(1));
    Fix(hr.entity(2));
    return hr;
}

// A circle of radius r, its radius held, and its centre too, if fixed.
static hRequest AddCircle(Vector c, double r, bool fixed) {
    hRequest hr = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(c);
    SK.GetEntity(hr.entity(32))->NormalForceTo(Quaternion::From(Vector::From(1, 0, 0),
                                                                 Vector::From(0, 1, 0)));
    SK.GetEntity(hr.entity(64))->DistanceForceTo(r);
    AddConstraint(Constraint::Type::DIAMETER, {}, {}, hr.entity(0), {}, 2 * r);
    if(fixed) Fix(hr.entity(1));
    return hr;
}

// A square from lo to hi, its corners joined and fixed: a closed loop.
static hRequest FixedSquare(double lo, double hi) {
    Vector p[4] = { Vector::From(lo, lo, 0), Vector::From(hi, lo, 0),
                    Vector::From(hi, hi, 0), Vector::From(lo, hi, 0) };
    hRequest first = {};
    hRequest last = {};
    for(int i = 0; i < 4; i++) {
        hRequest hr = AddLine(p[i], p[(i + 1) % 4]);
        if(i == 0) first = hr;
        if(last.v) Constraint::ConstrainCoincident(last.entity(2), hr.entity(1));
        last = hr;
    }
    Constraint::ConstrainCoincident(last.entity(2), first.entity(1));
    for(const Request &r : SK.request) {
        if(r.h.v >= first.v && r.h.v <= last.v) Fix(r.h.entity(1));
    }
    return first;
}

static hConstraint Rule(Constraint::Type type, hEntity a, hEntity b, double margin = 0) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = type;
    c.entityA = a;
    c.entityB = b;
    c.valA = margin;
    hConstraint hc = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    Regenerate();
    return hc;
}

// Dragged there, in so many steps, as the mouse would.
static void DragTo(hEntity point, Vector to, int steps = 20) {
    SS.GW.pending.point = point;
    Vector from = At(point);
    for(int i = 1; i <= steps; i++) {
        SK.GetEntity(point)->PointForceTo(from.Plus(to.Minus(from).ScaledBy((double)i / steps)));
        Regenerate();
    }
    SS.GW.pending.point = {};
    Regenerate();
}

static bool Broken(hConstraint hc) {
    return SK.GetConstraint(hc)->overlapBroken;
}

static bool Solved() {
    return SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay();
}

// A point kept apart from a disk, by a margin: dragged into it, it stops at
// the margin, and dragged round it, it slides along it.
TEST_CASE(apart_slides_round) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest disk = AddCircle(Vector::From(0, 0, 0), 5, /*fixed=*/true);
    hEntity p = AddPoint(Vector::From(10, 0, 0));
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, p, disk.entity(0), 1);
    CHECK_TRUE(!Broken(hc) && Solved());
    DragTo(p, Vector::From(0, 0, 0));
    CHECK_TRUE(Solved() && !Broken(hc));
    CHECK_EQ_EPS(At(p).Magnitude(), 6);
    CHECK_TRUE(At(p).x > 5.9);
    DragTo(p, Vector::From(0, 3, 0));
    CHECK_EQ_EPS(At(p).Magnitude(), 6);
    CHECK_TRUE(At(p).y > 2);
    // Away again, it's free.
    DragTo(p, Vector::From(20, 0, 0));
    CHECK_TRUE(At(p).Equals(Vector::From(20, 0, 0)));
}

// Dragged in one step right through a line, which it would be apart from
// again at the end: it stops at the line, on its own side.
TEST_CASE(apart_not_dragged_through) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest wall = FixedLine(Vector::From(0, -5, 0), Vector::From(0, 5, 0));
    hEntity p = AddPoint(Vector::From(3, 0, 0));
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, p, wall.entity(0), 0.5);
    DragTo(p, Vector::From(-3, 0, 0), /*steps=*/1);
    CHECK_TRUE(Solved() && !Broken(hc));
    CHECK_EQ_EPS(At(p).x, 0.5);
}

// Two circles, the moving one dragged into the other, which it's to stay
// apart from: it stops with them just apart, by the margin.
TEST_CASE(apart_circles) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest big = AddCircle(Vector::From(0, 0, 0), 5, /*fixed=*/true);
    hRequest small = AddCircle(Vector::From(10, 0, 0), 2, /*fixed=*/false);
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, small.entity(0), big.entity(0), 0.5);
    DragTo(small.entity(1), Vector::From(1, 0, 0));
    CHECK_TRUE(Solved() && !Broken(hc));
    CHECK_EQ_EPS(At(small.entity(1)).Magnitude(), 7.5);
}

// A point kept inside a closed square: dragged out, it stops at its edge;
// and toward its corner, in the corner.
TEST_CASE(inside_square) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest side = FixedSquare(0, 10);
    hEntity p = AddPoint(Vector::From(2, 3, 0));
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_INSIDE, p, side.entity(0));
    CHECK_TRUE(!Broken(hc) && SS.OverlapSideIsRegion(*SK.GetConstraint(hc), true));
    DragTo(p, Vector::From(20, 3, 0));
    CHECK_TRUE(Solved() && !Broken(hc));
    CHECK_EQ_EPS(At(p).x, 10);
    CHECK_EQ_EPS(At(p).y, 3);
    DragTo(p, Vector::From(20, 20, 0));
    CHECK_TRUE(At(p).Equals(Vector::From(10, 10, 0), 1e-5));
}

// A circle kept inside another, by a margin: dragged out, it stops inside it.
TEST_CASE(inside_circle) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest big = AddCircle(Vector::From(0, 0, 0), 10, /*fixed=*/true);
    hRequest small = AddCircle(Vector::From(0, 0, 0), 2, /*fixed=*/false);
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_INSIDE, small.entity(0), big.entity(0), 1);
    DragTo(small.entity(1), Vector::From(20, 0, 0));
    CHECK_TRUE(Solved() && !Broken(hc));
    CHECK_EQ_EPS(At(small.entity(1)).x, 7);
}

// A circle kept overlapping a square: dragged away, it stays touching it.
TEST_CASE(overlapping_stays_touching) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest side = FixedSquare(0, 10);
    hRequest ball = AddCircle(Vector::From(5, 5, 0), 2, /*fixed=*/false);
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_OVERLAPS, ball.entity(0), side.entity(0));
    CHECK_TRUE(!Broken(hc));
    DragTo(ball.entity(1), Vector::From(30, 5, 0));
    CHECK_TRUE(Solved() && !Broken(hc));
    CHECK_EQ_EPS(At(ball.entity(1)).x, 12);
    // And by a depth: at least so far in.
    SK.GetConstraint(hc)->valA = 1;
    Regenerate();
    DragTo(ball.entity(1), Vector::From(30, 5, 0));
    CHECK_TRUE(Solved() && !Broken(hc));
    CHECK_EQ_EPS(At(ball.entity(1)).x, 11);
}

// A circle kept from being all inside another: dragged in, it stops with its
// edge just reaching the other's.
TEST_CASE(not_inside_stays_out) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest big = AddCircle(Vector::From(0, 0, 0), 10, /*fixed=*/true);
    hRequest small = AddCircle(Vector::From(11, 0, 0), 2, /*fixed=*/false);
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_NOT_INSIDE, small.entity(0), big.entity(0));
    CHECK_TRUE(!Broken(hc));
    DragTo(small.entity(1), Vector::From(0, 0, 0));
    CHECK_TRUE(Solved() && !Broken(hc));
    CHECK_EQ_EPS(At(small.entity(1)).Magnitude(), 8);
}

// Just the curve, not what it's part of: a point kept apart from one side of
// a square, but free inside it.
TEST_CASE(just_the_curve) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest side = FixedSquare(0, 10);
    hEntity p = AddPoint(Vector::From(5, 5, 0));
    Regenerate();
    // Only checked, as the filled square, it's broken, inside it.
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = Constraint::Type::OVERLAP_APART;
    c.entityA = p;
    c.entityB = side.entity(0);
    c.reference = true;
    hConstraint hc = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    Regenerate();
    CHECK_TRUE(Broken(hc));
    SK.GetConstraint(hc)->other2 = true;
    SK.GetConstraint(hc)->reference = false;
    Regenerate();
    CHECK_TRUE(!Broken(hc) && At(p).Equals(Vector::From(5, 5, 0)));
    // Then dragged across its side, it stops at it, just apart, inside.
    DragTo(p, Vector::From(5, -5, 0));
    CHECK_TRUE(Solved() && !Broken(hc));
    CHECK_TRUE(At(p).y > 0 && At(p).y < 2e-3);
}

// A rigid body, as a whole, kept apart from a disk: dragged by one corner, it
// stops, all of it, turning or sliding as it must, never into it.
TEST_CASE(rigid_body_apart) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest disk = AddCircle(Vector::From(0, 0, 0), 3, /*fixed=*/true);
    hRequest a = AddLine(Vector::From(10, 0, 0), Vector::From(14, 0, 0));
    hRequest b = AddLine(Vector::From(14, 0, 0), Vector::From(12, 3, 0));
    hRequest c = AddLine(Vector::From(12, 3, 0), Vector::From(10, 0, 0));
    Constraint::ConstrainCoincident(a.entity(2), b.entity(1));
    Constraint::ConstrainCoincident(b.entity(2), c.entity(1));
    Constraint::ConstrainCoincident(c.entity(2), a.entity(1));
    Regenerate();
    CHECK_TRUE(SS.MakeRigid({ a.entity(0), b.entity(0), c.entity(0) }));
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, a.entity(0), disk.entity(0), 0.5);
    DragTo(a.entity(1), Vector::From(0, 0, 0));
    CHECK_TRUE(Solved() && !Broken(hc));
    // Its shape as it was.
    CHECK_EQ_EPS(At(a.entity(1)).Minus(At(a.entity(2))).Magnitude(), 4);
    for(hRequest hr : { a, b, c }) {
        Vector p = At(hr.entity(1)), q = At(hr.entity(2));
        double s, t;
        (void)s;
        (void)t;
        // Every edge at least the margin from the disk's edge.
        for(int i = 0; i <= 100; i++) {
            Vector x = p.Plus(q.Minus(p).ScaledBy(i / 100.0));
            CHECK_TRUE(x.Magnitude() > 3.5 - 1e-4);
        }
    }
}

// A rule only checked, not held: broken where the drag takes it, and shown so.
TEST_CASE(checked_only) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest disk = AddCircle(Vector::From(0, 0, 0), 5, /*fixed=*/true);
    hEntity p = AddPoint(Vector::From(10, 0, 0));
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, p, disk.entity(0));
    SK.GetConstraint(hc)->reference = true;
    DragTo(p, Vector::From(1, 0, 0));
    CHECK_TRUE(At(p).Equals(Vector::From(1, 0, 0)));
    CHECK_TRUE(Broken(hc));
    CHECK_TRUE(SK.GetConstraint(hc)->Label().find("broken") != std::string::npos);
}

// Inside, or not, only a closed shape: refused for an open one.
TEST_CASE(inside_needs_a_closed_shape) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest line = FixedLine(Vector::From(0, 0, 0), Vector::From(10, 0, 0));
    hEntity p = AddPoint(Vector::From(5, 5, 0));
    Regenerate();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(p);
    SS.GW.MakeSelected(line.entity(0));
    int before = SK.constraint.n;
    Constraint::MenuConstrain(Command::KEEP_INSIDE);
    CHECK_TRUE(SK.constraint.n == before);
    // But apart, from the menu, as selected.
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(p);
    SS.GW.MakeSelected(line.entity(0));
    Constraint::MenuConstrain(Command::KEEP_APART);
    CHECK_TRUE(SK.constraint.n == before + 1);
    const Constraint *c = NULL;
    for(const Constraint &k : SK.constraint) {
        if(k.type == Constraint::Type::OVERLAP_APART) c = &k;
    }
    CHECK_TRUE(c && c->entityA == p && c->entityB == line.entity(0));
}

// In 3d, a point kept apart from a line, by how far apart in 3d: dragged
// across it, it stops short of it.
TEST_CASE(apart_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest wall = FixedLine(Vector::From(0, -5, 0), Vector::From(0, 5, 0));
    hEntity p = AddPoint(Vector::From(3, 0, 0));
    Regenerate();
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = Entity::FREE_IN_3D;
    c.type = Constraint::Type::OVERLAP_APART;
    c.entityA = p;
    c.entityB = wall.entity(0);
    c.valA = 1;
    hConstraint hc = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    Regenerate();
    DragTo(p, Vector::From(-3, 0, 0));
    CHECK_TRUE(Solved() && !Broken(hc));
    CHECK_EQ_EPS(At(p).x, 1);
}

// Held on two sides at once: a point in a slot, dragged out across its end
// and both its sides, stays in it.
TEST_CASE(inside_slot) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest side = FixedSquare(0, 10);
    hEntity p = AddPoint(Vector::From(5, 5, 0));
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_INSIDE, p, side.entity(0), 1);
    for(Vector to : { Vector::From(30, 40, 0), Vector::From(-30, 7, 0), Vector::From(4, -50, 0) }) {
        DragTo(p, to);
        CHECK_TRUE(Solved() && !Broken(hc));
        Vector at = At(p);
        CHECK_TRUE(at.x > 1 - 1e-6 && at.x < 9 + 1e-6 && at.y > 1 - 1e-6 && at.y < 9 + 1e-6);
    }
    CHECK_TRUE(At(p).Equals(Vector::From(4, 1, 0), 1e-5));
}

// Along the moves between poses, broken where a move takes it: shown so,
// as past a limit, in that move; and not where it isn't.
TEST_CASE(broken_along_the_moves) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hGroup hg = SS.GW.activeGroup;
    hRequest base = FixedLine(Vector::From(-6, 0, 0), Vector::From(0, 0, 0));
    hRequest link = AddLine(Vector::From(0, 0, 0), Vector::From(8, 0, 0));
    Constraint::ConstrainCoincident(base.entity(2), link.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link.entity(1), link.entity(2), {}, {}, 8);
    hConstraint turn = AddConstraint(Constraint::Type::ANGLE, {}, {}, base.entity(0),
                                     link.entity(0), 0);
    SK.GetConstraint(turn)->ModifyToSatisfy();
    Regenerate();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(turn);
    Constraint::MenuConstrain(Command::JOINT_ANGLE);
    SS.GW.ClearSelection();
    Regenerate();
    SS.TeachPose(hg, 0);
    Vector from = At(link.entity(2));
    SK.GetConstraint(turn)->valA = SK.GetConstraint(turn)->valA + 90;
    Regenerate();
    SS.TeachPose(hg, 1);
    Vector to = At(link.entity(2));
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    // In its way half way, but at neither end.
    hRequest post = AddCircle(from.Plus(to).WithMagnitude(8), 1, true);
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, link.entity(2), post.entity(0));
    CHECK_TRUE(!Broken(hc));
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.group == hg && SS.poseWalk.pastLimits.size() == 1);
    const std::vector<hConstraint> &past = SS.poseWalk.pastLimits[0];
    CHECK_TRUE(std::find(past.begin(), past.end(), hc) != past.end());
    // And not with the post out of the way.
    SK.GetConstraint(hc)->entityB = base.entity(0);
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    const std::vector<hConstraint> &none = SS.poseWalk.pastLimits[0];
    CHECK_TRUE(std::find(none.begin(), none.end(), hc) == none.end());
}

static std::string RowText(TextGridWindow *w, int r) {
    std::string s;
    for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
        uint32_t ch = w->text[r][c];
        s += (ch < 0x80 && ch != 0) ? (char)ch : ' ';
    }
    return s;
}
static int FindRow(TextGridWindow *w, const std::string &what) {
    for(int r = 0; r < w->rows; r++) {
        if(RowText(w, r).find(what) != std::string::npos) return r;
    }
    return -1;
}

// On its page: what each of the two is; just the curve, or what it's part
// of, chosen there; and whether it holds.
TEST_CASE(rule_page) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    SS.TW.canvas = std::make_shared<CairoPixmapRenderer>();
    hRequest side = FixedSquare(0, 10);
    hEntity p = AddPoint(Vector::From(20, 5, 0));
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, p, side.entity(0), 2);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(hc);
    SS.TW.Show();
    TextWindow *tw = &SS.TW;
    int r = FindRow(tw, " first ");
    CHECK_TRUE(r >= 0 && RowText(tw, r).find("the point") != std::string::npos);
    r = FindRow(tw, " second ");
    CHECK_TRUE(r >= 0 && RowText(tw, r).find("4 curves") != std::string::npos);
    CHECK_TRUE(RowText(tw, r).find("filled") != std::string::npos);
    CHECK_TRUE(FindRow(tw, "holds") >= 0);
    // Just that curve, from its checkbox.
    TextWindow::ScreenOverlapSide('b', hc.v);
    CHECK_TRUE(SK.GetConstraint(hc)->other2);
    Regenerate();
    SS.TW.Show();
    r = FindRow(tw, " second ");
    CHECK_TRUE(RowText(tw, r).find("4 curves") == std::string::npos);
    SS.GW.ClearSelection();
    SS.TW.canvas = nullptr;
}

// Saved, and loaded, as it was.
TEST_CASE(saved) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    hRequest disk = AddCircle(Vector::From(0, 0, 0), 5, /*fixed=*/true);
    hEntity p = AddPoint(Vector::From(10, 0, 0));
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, p, disk.entity(0), 1.5);
    SK.GetConstraint(hc)->other2 = true;
    Platform::Path path = helper->GetAssetPath(__FILE__, "rule.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    Constraint *c = SK.GetConstraint(hc);
    CHECK_TRUE(c->type == Constraint::Type::OVERLAP_APART && c->entityA == p);
    CHECK_TRUE(c->other2 && !c->other);
    CHECK_EQ_EPS(c->valA, 1.5);
}
