#include <chrono>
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

// A polygon, its sides joined end to end, made a rigid body.
static std::vector<hRequest> RigidPolygon(const std::vector<Vector> &corners) {
    std::vector<hRequest> sides;
    for(size_t i = 0; i < corners.size(); i++) {
        sides.push_back(AddLine(corners[i], corners[(i + 1) % corners.size()]));
    }
    std::vector<hEntity> curves;
    for(size_t i = 0; i < sides.size(); i++) {
        Constraint::ConstrainCoincident(sides[i].entity(2), sides[(i + 1) % sides.size()].entity(1));
        curves.push_back(sides[i].entity(0));
    }
    Regenerate();
    SS.MakeRigid(curves);
    Regenerate();
    return sides;
}

static std::vector<hRequest> RigidTriangle(Vector p, Vector q, Vector r) {
    return RigidPolygon({ p, q, r });
}

// A rigid body held where it is, as it is: a corner, and the way of a side
// that's level already, so it's not turned; or let go.
static std::vector<hConstraint> Hold(const std::vector<hRequest> &body) {
    hRequest level = body[0];
    for(hRequest hr : body) {
        if(fabs(At(hr.entity(1)).y - At(hr.entity(2)).y) <
           fabs(At(level.entity(1)).y - At(level.entity(2)).y)) {
            level = hr;
        }
    }
    std::vector<hConstraint> held;
    held.push_back(Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, level.entity(1),
                                         Entity::NO_ENTITY, Entity::NO_ENTITY));
    held.push_back(Constraint::Constrain(Constraint::Type::HORIZONTAL, Entity::NO_ENTITY,
                                         Entity::NO_ENTITY, level.entity(0)));
    Regenerate();
    return held;
}

static void LetGo(const std::vector<hConstraint> &held) {
    for(hConstraint h : held) SK.constraint.RemoveById(h);
    Regenerate();
}

// Places all along a polygon's sides, finely.
static std::vector<Vector> AlongSides(const std::vector<hRequest> &sides) {
    std::vector<Vector> along;
    for(hRequest hr : sides) {
        Vector p = At(hr.entity(1)), q = At(hr.entity(2));
        for(int i = 0; i <= 200; i++) along.push_back(p.Plus(q.Minus(p).ScaledBy(i / 200.0)));
    }
    return along;
}

static double GapToSides(Vector x, const std::vector<hRequest> &sides) {
    double gap = VERY_POSITIVE;
    for(hRequest o : sides) {
        Vector s = At(o.entity(1)), d = At(o.entity(2)).Minus(s);
        double t = max(0.0, min(1.0, x.Minus(s).Dot(d) / d.MagSquared()));
        gap = min(gap, x.Minus(s.Plus(d.ScaledBy(t))).Magnitude());
    }
    return gap;
}

// How near the sides of two polygons come, finely.
static double PolygonsGap(const std::vector<hRequest> &a, const std::vector<hRequest> &b) {
    double gap = VERY_POSITIVE;
    for(Vector x : AlongSides(a)) gap = min(gap, GapToSides(x, b));
    for(Vector x : AlongSides(b)) gap = min(gap, GapToSides(x, a));
    return gap;
}

// By its corners, each where a side starts, so where two meet is one place;
// and where a side crosses level with x kept along it, however level it is.
static bool InPolygon(Vector x, const std::vector<hRequest> &sides) {
    bool in = false;
    for(size_t i = 0; i < sides.size(); i++) {
        Vector a = At(sides[i].entity(1)), b = At(sides[(i + 1) % sides.size()].entity(1));
        if((a.y > x.y) == (b.y > x.y)) continue;
        double at = a.x + (x.y - a.y) * (b.x - a.x) / (b.y - a.y);
        if(x.x < max(min(a.x, b.x), min(max(a.x, b.x), at))) in = !in;
    }
    return in;
}

// How far a place is inside a polygon; as negative, how far out. Touching is
// nothing.
static double InBy(Vector x, const std::vector<hRequest> &b) {
    double gap = GapToSides(x, b);
    return (InPolygon(x, b) || gap < 1e-9) ? gap : -gap;
}

// How far each place along one polygon is inside another, the least; as
// negative, how far out the furthest out is: from places along it, then
// exactly, either side of the least of those.
static double LeastInside(const std::vector<hRequest> &a, const std::vector<hRequest> &b) {
    const int STEPS = 200;
    double least = VERY_POSITIVE, at = 0;
    hRequest side = a[0];
    for(hRequest hr : a) {
        Vector p = At(hr.entity(1)), q = At(hr.entity(2));
        for(int i = 0; i <= STEPS; i++) {
            double in = InBy(p.Plus(q.Minus(p).ScaledBy((double)i / STEPS)), b);
            if(in < least) {
                least = in;
                at = (double)i / STEPS;
                side = hr;
            }
        }
    }
    Vector p = At(side.entity(1)), q = At(side.entity(2));
    auto f = [&](double s) { return InBy(p.Plus(q.Minus(p).ScaledBy(s)), b); };
    const double g = (sqrt(5.0) - 1) / 2;
    for(double lo0 : { at - 1.0 / STEPS, at }) {
        double lo = max(0.0, lo0), hi = min(1.0, lo0 + 1.0 / STEPS);
        double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = f(x1), f2 = f(x2);
        for(int it = 0; it < 60; it++) {
            if(f1 < f2) {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - g * (hi - lo);
                f1 = f(x1);
            } else {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + g * (hi - lo);
                f2 = f(x2);
            }
        }
        least = min(least, min(f1, f2));
    }
    return least;
}

// Whether all of one polygon is inside another, by a margin at least.
static bool AllInside(const std::vector<hRequest> &a, const std::vector<hRequest> &b,
                      double margin) {
    // As closely as a rule's kept to: within a tenth of a micron.
    return LeastInside(a, b) > margin - 1.1e-4;
}

// Two rigid bodies, each as a whole by one of its sides, kept apart: the one
// dragged stops at the other, held still; or, the other free, pushes it.
TEST_CASE(rigid_bodies_apart) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    std::vector<hRequest> a = RigidTriangle(Vector::From(10, 0, 0), Vector::From(14, 0, 0),
                                            Vector::From(12, 3, 0));
    std::vector<hRequest> b = RigidTriangle(Vector::From(-2, -2, 0), Vector::From(2, -2, 0),
                                            Vector::From(0, 2, 0));
    CHECK_TRUE(SS.RigidBodiesOf(SS.GW.activeGroup).size() == 2);
    // The second held where it is.
    std::vector<hConstraint> held = Hold(b);
    CHECK_TRUE(Solved());
    hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, a[0].entity(0), b[1].entity(0), 0.5);
    CHECK_TRUE(!Broken(hc) && Solved());
    DragTo(a[0].entity(1), Vector::From(0, 0, 0));
    CHECK_TRUE(Solved() && !Broken(hc));
    CHECK_TRUE(PolygonsGap(a, b) > 0.5 - 1e-4);
    CHECK_EQ_EPS(At(a[0].entity(1)).Minus(At(a[0].entity(2))).Magnitude(), 4);

    // Let go, the second is pushed along, as a whole, still apart.
    LetGo(held);
    Vector was = At(b[0].entity(1));
    DragTo(a[0].entity(1), Vector::From(-10, 0, 0));
    CHECK_TRUE(Solved() && !Broken(hc));
    CHECK_TRUE(PolygonsGap(a, b) > 0.5 - 1e-4);
    CHECK_TRUE(!At(b[0].entity(1)).Equals(was, 1e-3));
    CHECK_EQ_EPS(At(b[0].entity(1)).Minus(At(b[0].entity(2))).Magnitude(), 4);
}

// Two rigid bodies joined at a corner, as links of an arm are: they always
// touch there, so kept apart, the rule's broken, shown so, and the rest solved.
TEST_CASE(rigid_bodies_joined_cant_be_apart) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    std::vector<hRequest> a = RigidTriangle(Vector::From(0, 0, 0), Vector::From(4, 0, 0),
                                            Vector::From(2, 3, 0));
    std::vector<hRequest> b = RigidTriangle(Vector::From(4, 0, 0), Vector::From(8, 0, 0),
                                            Vector::From(6, 3, 0));
    CHECK_TRUE(SS.RigidBodiesOf(SS.GW.activeGroup).size() == 2);
    Constraint::ConstrainCoincident(a[0].entity(2), b[0].entity(1));
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, a[1].entity(0), b[1].entity(0));
    CHECK_TRUE(Broken(hc));
    CHECK_TRUE(Solved());
}

// A rigid polygon kept inside another, an L, by a margin: dragged out, it
// stays in, turning as it must; into the L's notch, it stays at the inside
// corner; and round it, into the L's other arm. And the L let go, it's
// carried along by the one inside.
TEST_CASE(rigid_body_inside_rigid_body) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    std::vector<hRequest> l = RigidPolygon({ Vector::From(0, 0, 0), Vector::From(10, 0, 0),
                                             Vector::From(10, 4, 0), Vector::From(4, 4, 0),
                                             Vector::From(4, 10, 0), Vector::From(0, 10, 0) });
    std::vector<hRequest> a = RigidTriangle(Vector::From(6, 1, 0), Vector::From(8, 1, 0),
                                            Vector::From(7, 2.5, 0));
    CHECK_TRUE(SS.RigidBodiesOf(SS.GW.activeGroup).size() == 2);
    std::vector<hConstraint> held = Hold(l);
    CHECK_TRUE(Solved());
    hConstraint hc = Rule(Constraint::Type::OVERLAP_INSIDE, a[0].entity(0), l[2].entity(0), 0.5);
    CHECK_TRUE(SS.OverlapSideIsRegion(*SK.GetConstraint(hc), true));
    CHECK_TRUE(!Broken(hc) && Solved() && AllInside(a, l, 0.5));

    DragTo(a[0].entity(1), Vector::From(20, 1, 0));
    CHECK_TRUE(Solved() && !Broken(hc) && AllInside(a, l, 0.5));
    CHECK_EQ_EPS(At(a[0].entity(1)).Minus(At(a[0].entity(2))).Magnitude(), 2);

    DragTo(a[0].entity(1), Vector::From(8, 8, 0));
    CHECK_TRUE(Solved() && !Broken(hc) && AllInside(a, l, 0.5));

    DragTo(a[0].entity(1), Vector::From(2, 8, 0));
    CHECK_TRUE(Solved() && !Broken(hc) && AllInside(a, l, 0.5));
    Vector mid = At(a[0].entity(1)).Plus(At(a[1].entity(1))).Plus(At(a[2].entity(1)))
                     .ScaledBy(1.0 / 3);
    CHECK_TRUE(mid.y > 4.5);

    LetGo(held);
    Vector was = At(l[0].entity(1));
    DragTo(a[0].entity(1), Vector::From(-20, 8, 0));
    CHECK_TRUE(Solved() && !Broken(hc) && AllInside(a, l, 0.5));
    CHECK_TRUE(At(l[0].entity(1)).x < was.x - 5);
    CHECK_EQ_EPS(At(l[0].entity(1)).Minus(At(l[0].entity(2))).Magnitude(), 10);
}

// A polygon of n corners round c, at radius r, turned by turn: as regular as
// it is, or each corner out or in by up to wobble of r, from a seed; or a
// star, every other corner in to half the way.
static std::vector<Vector> Polygon(Vector c, int n, double r, double turn, double wobble,
                                   bool star, unsigned seed) {
    std::vector<Vector> corners;
    for(int k = 0; k < n; k++) {
        seed = seed * 1103515245u + 12345u;
        double jitter = wobble * (((seed >> 8) % 2001) / 1000.0 - 1);
        double rk = r * (1 + jitter) * ((star && k % 2 == 1) ? 0.5 : 1),
               t = turn + 2 * PI * k / n;
        corners.push_back(c.Plus(Vector::From(rk * cos(t), rk * sin(t), 0)));
    }
    return corners;
}

struct PolygonShape {
    int    n;
    double wobble;
    bool   star;
};

// A rigid polygon kept inside another, each of these shapes, by these
// margins: dragged by its corners every way, out and in, in steps and in one,
// with the outer one held, or not. How many drags left it so, of how many,
// and the furthest past the margin any did.
static void InsideAnyPolygon(Test::Helper *helper, const std::vector<PolygonShape> &outers,
                             const std::vector<PolygonShape> &inners,
                             const std::vector<double> &margins, int drags,
                             int *failed, int *total, double *worst, int from = 0) {
    *failed = *total = 0;
    *worst = 0;
    int ci = from;
    for(const PolygonShape &o : outers) {
        for(const PolygonShape &in : inners) {
            for(double margin : margins) {
                ci++;
                if(!helper->CheckLoad(__FILE__, __LINE__, "workplane.slvs")) return;
                Clean();
                std::vector<hRequest> b = RigidPolygon(Polygon(Vector::From(0, 0, 0), o.n, 10,
                                                               PI / 2, o.wobble, o.star, ci));
                double rIn = o.star ? 1.6 : (o.n == 3 ? 2.5 : 3.5);
                std::vector<hRequest> a = RigidPolygon(Polygon(Vector::From(0, 0, 0), in.n, rIn,
                                                               0.3 * ci, in.wobble, false,
                                                               7 * ci));
                if(ci % 4 != 0) Hold(b);
                hConstraint hc = Rule(Constraint::Type::OVERLAP_INSIDE, a[0].entity(0),
                                      b[0].entity(0), margin);
                for(int i = 0; i < drags; i++) {
                    double t = 2 * PI * i / drags + 0.1 * ci;
                    Vector to = Vector::From(30 * cos(t), 30 * sin(t), 0);
                    if(i % 3 == 2) to = Vector::From(2 * cos(t), 2 * sin(t), 0);
                    DragTo(a[i % in.n].entity(1), to, (i % 5 == 4) ? 1 : 10);
                    (*total)++;
                    double least = LeastInside(a, b);
                    if(!Solved() || Broken(hc) || least < margin - 1.1e-4) {
                        (*failed)++;
                        *worst = max(*worst, margin - least);
                        printf("outer %d%s, inner %d, margin %.1f, drag %d: solved=%d "
                               "broken=%d, least in %.4g\n", o.n, o.star ? " star" : "", in.n,
                               margin, i, Solved(), Broken(hc), least);
                    }
                }
            }
        }
    }
}

// Kept inside polygons of any number of sides, regular or not, convex or
// not, a rigid polygon dragged every way never leaves, nor comes nearer the
// edge than its margin.
TEST_CASE(inside_any_polygon) {
    CHECK_LOAD("workplane.slvs");
    int failed, total;
    double worst;
    InsideAnyPolygon(helper, { { 3, 0, false }, { 5, 0, false }, { 8, 0, false }, { 12, 0, false },
                       { 8, 0.3, false }, { 10, 0, true } },
                     { { 3, 0, false }, { 5, 0, false } }, { 0.0, 0.5 }, 6,
                     &failed, &total, &worst);
    CHECK_TRUE(failed == 0);
    CHECK_TRUE(total == 6 * 2 * 2 * 6);
}

// Those found to get out, held with a corner level with a side of what
// they're in, or where two of its sides meet, or a level side, which a line
// across from there once crossed wrongly: just as they were, now held.
TEST_CASE(inside_held_level_with_a_side) {
    CHECK_LOAD("workplane.slvs");
    int failed, total, all = 0;
    double worst;
    InsideAnyPolygon(helper, { { 3, 0, false } }, { { 9, 0, false } }, { 0.0 }, 16,
                     &failed, &total, &worst, 12);
    all += failed;
    InsideAnyPolygon(helper, { { 6, 0, false } }, { { 3, 0, false } }, { 0.0 }, 16,
                     &failed, &total, &worst, 45);
    all += failed;
    InsideAnyPolygon(helper, { { 20, 0, true } }, { { 4, 0, false } }, { 0.0 }, 16,
                     &failed, &total, &worst, 318);
    all += failed;
    InsideAnyPolygon(helper, { { 20, 0, true } }, { { 6, 0.3, false } }, { 0.0 }, 16,
                     &failed, &total, &worst, 324);
    all += failed;
    CHECK_TRUE(all == 0);
}

// And many more, only if asked for, by OVERLAP_EXPLORE.
TEST_CASE(inside_every_polygon) {
    if(!getenv("OVERLAP_EXPLORE")) return;
    CHECK_LOAD("workplane.slvs");
    std::vector<PolygonShape> outers;
    for(int n = 3; n <= 16; n++) outers.push_back({ n, 0, false });
    for(int n : { 5, 8, 11, 15 }) outers.push_back({ n, 0.3, false });
    for(int n : { 8, 10, 14, 20 }) outers.push_back({ n, 0, true });
    outers.push_back({ 12, 0.2, true });
    int failed, total;
    double worst;
    InsideAnyPolygon(helper, outers, { { 3, 0, false }, { 4, 0, false }, { 5, 0, false },
                               { 6, 0.3, false }, { 9, 0, false } },
                     { 0.0, 0.25, 0.5 }, 16, &failed, &total, &worst);
    printf("%d of %d drags failed; worst %.4g past the margin\n", failed, total, worst);
    CHECK_TRUE(failed == 0);
}

// Kept apart from polygons, convex or not, a rigid polygon dragged right
// through them stops outside, never nearer than the margin.
TEST_CASE(apart_any_polygon) {
    CHECK_LOAD("workplane.slvs");
    int ci = 0;
    for(PolygonShape o : std::vector<PolygonShape>{ { 4, 0, false }, { 7, 0.3, false },
                                                     { 10, 0, true } }) {
        for(int m : { 3, 6 }) {
            ci++;
            CHECK_LOAD("workplane.slvs");
            Clean();
            std::vector<hRequest> b = RigidPolygon(Polygon(Vector::From(0, 0, 0), o.n, 5,
                                                           PI / 2, o.wobble, o.star, ci));
            Hold(b);
            std::vector<hRequest> a = RigidPolygon(Polygon(Vector::From(12, 0, 0), m, 1.5, 0.2,
                                                           0, false, ci));
            hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, a[0].entity(0),
                                  b[0].entity(0), 0.5);
            CHECK_TRUE(!Broken(hc));
            for(int i = 0; i < 8; i++) {
                double t = PI + 2 * PI * i / 8;
                DragTo(a[0].entity(1), Vector::From(12 * cos(t), 12 * sin(t), 0).ScaledBy(-1),
                       (i % 4 == 3) ? 1 : 12);
                CHECK_TRUE(Solved() && !Broken(hc));
                CHECK_TRUE(PolygonsGap(a, b) > 0.5 - 1.1e-4);
                CHECK_TRUE(!InPolygon(At(a[0].entity(1)), b));
            }
        }
    }
}

// Kept not all inside polygons, convex or not, a rigid polygon dragged to
// their middles keeps a corner out, by the margin at least.
TEST_CASE(not_inside_any_polygon) {
    CHECK_LOAD("workplane.slvs");
    int ci = 0;
    for(PolygonShape o : std::vector<PolygonShape>{ { 3, 0, false }, { 6, 0, false },
                                                     { 9, 0.3, false }, { 12, 0, true } }) {
        ci++;
        CHECK_LOAD("workplane.slvs");
        Clean();
        std::vector<hRequest> b = RigidPolygon(Polygon(Vector::From(0, 0, 0), o.n, 6, PI / 2,
                                                       o.wobble, o.star, ci));
        Hold(b);
        std::vector<hRequest> a = RigidPolygon(Polygon(Vector::From(14, 0, 0), 4, 1.5, 0.4, 0,
                                                       false, ci));
        hConstraint hc = Rule(Constraint::Type::OVERLAP_NOT_INSIDE, a[0].entity(0),
                              b[0].entity(0), 0.5);
        CHECK_TRUE(!Broken(hc));
        for(Vector to : { Vector::From(0, 0, 0), Vector::From(1, 1, 0), Vector::From(-1, 0.5, 0) }) {
            DragTo(a[0].entity(1), to, 15);
            CHECK_TRUE(Solved() && !Broken(hc));
            CHECK_TRUE(-LeastInside(a, b) > 0.5 - 1.1e-4);
        }
    }
}

// Kept inside a rigid outline of lines and arcs, a stadium, a rigid triangle
// dragged every way stays in, by its margin, round the arcs as along the
// lines.
TEST_CASE(inside_lines_and_arcs) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    // The stadium: round the ends at (-4, 0) and (4, 0), of radius 3.
    auto arc = [](Vector c, Vector from, Vector to) {
        hRequest hr = SS.GW.AddRequest(Request::Type::ARC_OF_CIRCLE, /*rememberForUndo=*/false);
        SK.GetEntity(hr.entity(1))->PointForceTo(c);
        SK.GetEntity(hr.entity(2))->PointForceTo(from);
        SK.GetEntity(hr.entity(3))->PointForceTo(to);
        return hr;
    };
    hRequest top = AddLine(Vector::From(4, 3, 0), Vector::From(-4, 3, 0)),
             left = arc(Vector::From(-4, 0, 0), Vector::From(-4, 3, 0), Vector::From(-4, -3, 0)),
             bottom = AddLine(Vector::From(-4, -3, 0), Vector::From(4, -3, 0)),
             right = arc(Vector::From(4, 0, 0), Vector::From(4, -3, 0), Vector::From(4, 3, 0));
    Constraint::ConstrainCoincident(top.entity(2), left.entity(2));
    Constraint::ConstrainCoincident(left.entity(3), bottom.entity(1));
    Constraint::ConstrainCoincident(bottom.entity(2), right.entity(2));
    Constraint::ConstrainCoincident(right.entity(3), top.entity(1));
    Regenerate();
    CHECK_TRUE(SS.MakeRigid({ top.entity(0), left.entity(0), bottom.entity(0), right.entity(0) }));
    Regenerate();
    std::vector<hRequest> outline = { top, bottom };
    std::vector<hConstraint> held = Hold(outline);
    std::vector<hRequest> a = RigidTriangle(Vector::From(-1, -1, 0), Vector::From(1, -1, 0),
                                            Vector::From(0, 1, 0));
    hConstraint hc = Rule(Constraint::Type::OVERLAP_INSIDE, a[0].entity(0), left.entity(0), 0.5);
    CHECK_TRUE(SS.OverlapSideIsRegion(*SK.GetConstraint(hc), true));
    CHECK_TRUE(!Broken(hc));
    // How far in, along the triangle, at least: a stadium is all within its
    // radius of the line between its ends' centres.
    auto leastIn = [&]() {
        Vector c1 = At(left.entity(1)), c2 = At(right.entity(1));
        double least = VERY_POSITIVE;
        for(Vector x : AlongSides(a)) {
            Vector d = c2.Minus(c1);
            double s = max(0.0, min(1.0, x.Minus(c1).Dot(d) / d.MagSquared()));
            least = min(least, 3 - x.Minus(c1.Plus(d.ScaledBy(s))).Magnitude());
        }
        return least;
    };
    for(int i = 0; i < 12; i++) {
        double t = 2 * PI * i / 12 + 0.2;
        DragTo(a[i % 3].entity(1), Vector::From(20 * cos(t), 20 * sin(t), 0), (i % 4 == 3) ? 1 : 10);
        CHECK_TRUE(Solved() && !Broken(hc));
        CHECK_TRUE(leastIn() > 0.5 - 1.1e-4);
    }
}

// How long a rule takes to judge, and a drag step to solve with one, for
// shapes of so many sides: only asked for, by OVERLAP_TIMING, and shown.
static double Microseconds(const std::function<void()> &f, int times) {
    auto start = std::chrono::steady_clock::now();
    for(int i = 0; i < times; i++) f();
    std::chrono::duration<double, std::micro> took = std::chrono::steady_clock::now() - start;
    return took.count() / times;
}

TEST_CASE(timing) {
    if(!getenv("OVERLAP_TIMING")) return;
    struct Case { const char *what; int outer, inner; bool rigidOuter; Constraint::Type type; };
    std::vector<Case> cases = {
        { "12-gon in 12-gon, rigid",   12,   12, true,  Constraint::Type::OVERLAP_INSIDE },
        { "triangle in 100-gon",       100,  3,  false, Constraint::Type::OVERLAP_INSIDE },
        { "triangle in 1000-gon",      1000, 3,  false, Constraint::Type::OVERLAP_INSIDE },
        { "40-gon in 400-gon",         400,  40, false, Constraint::Type::OVERLAP_INSIDE },
        { "triangle apart from 400-gon", 400, 3, false, Constraint::Type::OVERLAP_APART },
    };
    for(const Case &k : cases) {
        CHECK_LOAD("workplane.slvs");
        Clean();
        std::vector<Vector> outer = Polygon(Vector::From(0, 0, 0), k.outer, 10, PI / 2, 0, false, 1);
        std::vector<hRequest> b;
        if(k.rigidOuter) {
            b = RigidPolygon(outer);
        } else {
            // Fixed where it is, every corner, as a loop of lines.
            for(size_t i = 0; i < outer.size(); i++) {
                b.push_back(FixedLine(outer[i], outer[(i + 1) % outer.size()]));
            }
            Regenerate();
        }
        Vector at = (k.type == Constraint::Type::OVERLAP_APART) ? Vector::From(14, 0, 0)
                                                                 : Vector::From(0, 0, 0);
        std::vector<hRequest> a = RigidPolygon(Polygon(at, k.inner, 2, 0.3, 0, false, 2));
        if(k.rigidOuter) Hold(b);
        double plain = Microseconds([&]() { Regenerate(); }, 10);
        hConstraint hc = Rule(k.type, a[0].entity(0), b[0].entity(0), 0.5);
        double judge = Microseconds([&]() { SS.OverlapBrokenNow(*SK.GetConstraint(hc)); }, 50);
        double held = Microseconds([&]() { Regenerate(); }, 10);
        // Dragged out, to be held at the edge, every step.
        Vector to = (k.type == Constraint::Type::OVERLAP_APART) ? Vector::From(0, 0, 0)
                                                                 : Vector::From(30, 3, 0);
        double drag = Microseconds([&]() { DragTo(a[0].entity(1), to, 20); }, 1) / 21;
        printf("%-30s judge %9.1f us   regenerate %9.1f us (without the rule %9.1f)   "
               "drag step %9.1f us   broken=%d\n",
               k.what, judge, held, plain, drag, Broken(hc));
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

static bool Has(const std::vector<hConstraint> &list, hConstraint hc) {
    return std::find(list.begin(), list.end(), hc) != list.end();
}

// A link that turns round the origin, by a joint angle, a quarter turn from
// its first pose to its second, its length so at the first and the second;
// in pose mode, at the first.
struct TurningLink {
    hRequest    base, link;
    hConstraint turn, length;
};
static TurningLink MakeTurningLink(double length, double lengthAfter) {
    TurningLink t;
    hGroup hg = SS.GW.activeGroup;
    t.base = FixedLine(Vector::From(-6, 0, 0), Vector::From(0, 0, 0));
    t.link = AddLine(Vector::From(0, 0, 0), Vector::From(length, 0, 0));
    Constraint::ConstrainCoincident(t.base.entity(2), t.link.entity(1));
    t.length = AddConstraint(Constraint::Type::PT_PT_DISTANCE, t.link.entity(1), t.link.entity(2),
                             {}, {}, length);
    t.turn = AddConstraint(Constraint::Type::ANGLE, {}, {}, t.base.entity(0), t.link.entity(0), 0);
    SK.GetConstraint(t.turn)->ModifyToSatisfy();
    Regenerate();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(t.turn);
    Constraint::MenuConstrain(Command::JOINT_ANGLE);
    SS.GW.ClearSelection();
    Regenerate();
    SS.TeachPose(hg, 0);
    SK.GetConstraint(t.turn)->valA = SK.GetConstraint(t.turn)->valA + 90;
    SK.GetConstraint(t.length)->valA = lengthAfter;
    Regenerate();
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    return t;
}

// Walked again; and at each step, as the walk shows it, with that point's
// path previewed: past a limit, or a rule broken, as x, else a dot.
static std::string WalkedFlags(hEntity shown) {
    hGroup hg = SS.GW.activeGroup;
    if(SS.posePreview.group != hg) {
        SS.GW.ClearSelection();
        SS.GW.MakeSelected(shown);
        SS.TogglePosePreview(hg);
    }
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    std::string s;
    int last = (SK.GetGroup(hg)->PoseCount() - 1) * SK.GetGroup(hg)->PoseSteps();
    for(int k = 0; k <= last; k++) {
        int j = k - SS.posePreview.firstStep;
        bool past = j >= 0 && j < (int)SS.posePreview.flags.size() &&
                    SS.posePreview.flags[j] == SolveSpaceUI::POSE_SAMPLE_PAST_LIMIT;
        s += past ? 'x' : '.';
    }
    return s;
}

// Where a point is at a step of the walk, as last walked.
static Vector WalkedAt(hEntity he, int k) {
    for(size_t i = 0; i < SS.poseWalk.points.size(); i++) {
        if(SS.poseWalk.points[i] == he) return SS.poseWalk.pointsAt[i][k];
    }
    return Vector::From(NAN, NAN, NAN);
}

// Whether two short lines cross, in x and y.
static bool Cross(Vector a, Vector b, Vector c, Vector d) {
    auto side = [](Vector p, Vector q, Vector x) {
        return (q.x - p.x) * (x.y - p.y) - (q.y - p.y) * (x.x - p.x);
    };
    return side(a, b, c) * side(a, b, d) < 0 && side(c, d, a) * side(c, d, b) < 0;
}

// Kept apart, both moving: a point that turns with the link, just ahead of
// it, as near it as the margin and a little more at every step, and never
// nearer between. Where the point goes from one step to the next crosses
// where the link is at the second; but seen from the link, the point doesn't
// move, so nothing's broken between them. And with the link getting longer as
// it turns, which can't be seen from, as it changes shape: as the steps have
// it, which keep to it.
TEST_CASE(apart_between_steps_both_moving) {
    for(double after : { 8.0, 9.0 }) {
        CHECK_LOAD("workplane.slvs");
        Clean();
        TurningLink t = MakeTurningLink(8, after);
        // Ahead of it, the way it turns.
        WalkedFlags(t.link.entity(2));
        double ahead = (WalkedAt(t.link.entity(2), 1).y > 0) ? 1 : -1;
        double r = 4, d = 0.1;
        hEntity p = AddPoint(Vector::From(sqrt(r * r - d * d), ahead * d, 0));
        AddConstraint(Constraint::Type::PT_PT_DISTANCE, t.link.entity(1), p, {}, {}, r);
        hConstraint off = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, p, {},
                                        t.link.entity(0), {}, d);
        SK.GetConstraint(off)->ModifyToSatisfy();
        Regenerate();
        hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, p, t.link.entity(0), d / 2);
        int last = SK.GetGroup(SS.GW.activeGroup)->PoseSteps();
        CHECK_EQ_STR(WalkedFlags(p), std::string(last + 1, '.'));
        CHECK_TRUE(!Has(SS.poseWalk.pastLimits[0], hc));
        // Where it goes crosses where the link comes to, at every step.
        for(int k = 1; k <= last; k++) {
            CHECK_TRUE(Cross(WalkedAt(p, k - 1), WalkedAt(p, k), WalkedAt(t.link.entity(1), k),
                             WalkedAt(t.link.entity(2), k)));
        }
    }
}

// Kept apart, the first fixed and the second moving: a post kept apart from
// the link, which turns over it between two steps, too small to come near it
// at either. Seen from the link, the post sweeps through it; so the step
// after, as the walk comes to it, is shown broken.
TEST_CASE(apart_between_steps_seen_from_the_second) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    TurningLink t = MakeTurningLink(8, 8);
    hEntity end = t.link.entity(2);
    int last = SK.GetGroup(SS.GW.activeGroup)->PoseSteps(), k = last / 2;
    CHECK_EQ_STR(WalkedFlags(end), std::string(last + 1, '.'));
    Vector a = WalkedAt(end, k), b = WalkedAt(end, k + 1);
    double apart = a.Minus(b).Magnitude() * 6 / 8;
    hRequest post = AddCircle(a.Plus(b).WithMagnitude(6), apart / 6, /*fixed=*/true);
    Regenerate();
    hConstraint hc = Rule(Constraint::Type::OVERLAP_APART, post.entity(0), t.link.entity(0));
    std::string flags(last + 1, '.');
    flags[k + 1] = 'x';
    CHECK_EQ_STR(WalkedFlags(end), flags);
    CHECK_TRUE(Has(SS.poseWalk.pastLimits[0], hc));
    // Not at either step on its own.
    for(int at : { k, k + 1 }) {
        CHECK_TRUE(SS.MovePoseTo(SS.GW.activeGroup, (double)at / last));
        CHECK_TRUE(!SS.OverlapBrokenNow(*SK.GetConstraint(hc)));
    }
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

namespace {
// A graphics window that shows nothing, for what deleting tells it.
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
}

// What's selected deleted, as from the menu, with a window to be told, and
// the menus' items that it ticks stood in for.
static void Delete(const std::vector<hEntity> &entities,
                   const std::vector<hConstraint> &constraints = {}) {
    SS.GW.window = std::make_shared<NullWindow>();
    GraphicsWindow &gw = SS.GW;
    std::vector<Platform::MenuItemRef *> stoodIn;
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
    SS.GW.ClearSelection();
    for(hEntity he : entities) SS.GW.MakeSelected(he);
    for(hConstraint hc : constraints) SS.GW.MakeSelected(hc);
    SS.UndoRemember();
    SS.GW.DeleteSelection();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.window = nullptr;
    for(Platform::MenuItemRef *item : stoodIn) *item = nullptr;
}

static bool Exists(hConstraint hc) {
    return SK.constraint.FindByIdNoOops(hc) != NULL;
}

// A triangle, a, b and c joined end to end, a disk kept apart from it and a
// point kept inside it; a rigid body, if asked.
struct Kept {
    hRequest    a, b, c, disk;
    hConstraint apart, inside;
};
static Kept TriangleKept(bool rigid) {
    Kept k = {};
    k.disk = AddCircle(Vector::From(0, 0, 0), 3, /*fixed=*/true);
    k.a = AddLine(Vector::From(10, 0, 0), Vector::From(14, 0, 0));
    k.b = AddLine(Vector::From(14, 0, 0), Vector::From(12, 3, 0));
    k.c = AddLine(Vector::From(12, 3, 0), Vector::From(10, 0, 0));
    Constraint::ConstrainCoincident(k.a.entity(2), k.b.entity(1));
    Constraint::ConstrainCoincident(k.b.entity(2), k.c.entity(1));
    Constraint::ConstrainCoincident(k.c.entity(2), k.a.entity(1));
    Regenerate();
    if(rigid) SS.MakeRigid({ k.a.entity(0), k.b.entity(0), k.c.entity(0) });
    hEntity point = AddPoint(Vector::From(12, 1, 0));
    Regenerate();
    k.apart = Rule(Constraint::Type::OVERLAP_APART, k.a.entity(0), k.disk.entity(0), 0.5);
    k.inside = Rule(Constraint::Type::OVERLAP_INSIDE, point, k.a.entity(0));
    return k;
}

// A rule goes with what it keeps apart, or inside: the curve it was made
// on, or any other of the loop that counts as it, or all the rest of it; and
// it's back with it, undone.
TEST_CASE(rules_deleted_with_their_loop) {
    for(int which = 0; which < 3; which++) {
        CHECK_LOAD("workplane.slvs");
        Clean();
        Kept k = TriangleKept(/*rigid=*/false);
        if(which == 0) Delete({ k.a.entity(0) });
        if(which == 1) Delete({ k.b.entity(0) });
        if(which == 2) Delete({ k.b.entity(0), k.c.entity(0) });
        CHECK_TRUE(!Exists(k.apart) && !Exists(k.inside));
        SS.UndoUndo();
        CHECK_TRUE(Exists(k.apart) && Exists(k.inside));
    }
    // But not with what isn't of either side.
    CHECK_LOAD("workplane.slvs");
    Clean();
    Kept k = TriangleKept(/*rigid=*/false);
    hRequest other = AddLine(Vector::From(-20, 0, 0), Vector::From(-20, 5, 0));
    Regenerate();
    Delete({ other.entity(0) });
    CHECK_TRUE(Exists(k.apart) && Exists(k.inside));
}

// Of a rigid body: by its label, the body gone, it goes; but not for a line
// of it, which leaves the body.
TEST_CASE(rules_deleted_with_their_rigid_body) {
    CHECK_LOAD("workplane.slvs");
    Clean();
    Kept k = TriangleKept(/*rigid=*/true);
    hConstraint label = {};
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::RIGID) {
            label = c.h;
            break;
        }
    }
    CHECK_TRUE(label.v != 0);
    Delete({}, { label });
    CHECK_TRUE(!Exists(k.apart) && !Exists(k.inside));
    SS.UndoUndo();
    CHECK_TRUE(Exists(k.apart) && Exists(k.inside));
    Delete({ k.b.entity(0) });
    CHECK_TRUE(Exists(k.apart));
}
