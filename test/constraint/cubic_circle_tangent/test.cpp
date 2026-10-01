#include "solvespace.h"

#include "harness.h"

// A circle or an arc tangent to a cubic spline anywhere along it, where they
// touch, at a place along the spline that the solver finds: in a workplane,
// or in 3d; started from where the spline is nearest the circle, whichever
// side of it the circle is, or between where it goes in and comes out if it
// crosses; rolling along a spline of several segments, from one to the next;
// and round inside a closed one, past its start.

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

static Group *G() {
    return SK.GetGroup(SS.GW.activeGroup);
}

static bool Solved() {
    return G()->IsSolvedOkay();
}

static void Regenerate() {
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static Vector PointAt(hEntity he) {
    return SK.GetEntity(he)->PointGetNum();
}

static bool Near(Vector a, Vector b) {
    return a.Minus(b).Magnitude() < 1e-6;
}

// The fixture's sketch, without the two lines in it.
static void Empty() {
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    Regenerate();
}

// Held where it is, or where it's put.
static void Lock(hEntity point) {
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, point,
                          Entity::NO_ENTITY, Entity::NO_ENTITY);
}

// A spline with these points, in order, held where they are: for one that's
// not closed, its start, the handle after that, any that it goes through, the
// handle before its end, and its end; for one that is, those it goes through.
static hEntity AddCubic(std::vector<Vector> points, bool periodic = false) {
    hRequest hr = SS.GW.AddRequest(periodic ? Request::Type::CUBIC_PERIODIC :
                                              Request::Type::CUBIC,
                                   /*rememberForUndo=*/false);
    SK.GetRequest(hr)->extraPoints = (int)points.size() - (periodic ? 3 : 4);
    Regenerate();
    for(size_t i = 0; i < points.size(); i++) {
        SK.GetEntity(hr.entity(1 + (int)i))->PointForceTo(points[i]);
    }
    for(size_t i = 0; i < points.size(); i++) Lock(hr.entity(1 + (int)i));
    Regenerate();
    return hr.entity(0);
}

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    Regenerate();
    return hr;
}

// A circle about a center, of a radius, drawn as with the mouse: square to the
// screen, which in a workplane is the workplane. Its center is entity(1).
static hRequest AddCircle(Vector center, double radius) {
    hRequest hr = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(center);
    SK.GetEntity(hr.entity(32))->NormalForceTo(
        Quaternion::From(SS.GW.projRight, SS.GW.projUp));
    SK.GetEntity(hr.entity(64))->DistanceForceTo(radius);
    Regenerate();
    return hr;
}

// An arc about a center, anticlockwise from its start to its finish.
static hRequest AddArc(Vector center, Vector start, Vector finish) {
    hRequest hr = SS.GW.AddRequest(Request::Type::ARC_OF_CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(center);
    SK.GetEntity(hr.entity(2))->PointForceTo(start);
    SK.GetEntity(hr.entity(3))->PointForceTo(finish);
    Regenerate();
    return hr;
}

// Held to a size.
static void HoldDiameter(hEntity circle, double diameter) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = Constraint::Type::DIAMETER;
    c.entityA = circle;
    c.valA = diameter;
    Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
}

// Held on a line, anywhere along it.
static void HoldOnLine(hEntity point, hEntity line) {
    Constraint::Constrain(Constraint::Type::PT_ON_LINE, point, Entity::NO_ENTITY, line);
}

// The two made tangent, as from the menu, with the two selected in this order;
// a circle or an arc, and a spline, either first.
static hConstraint MakeTangent(hEntity first, hEntity second) {
    StubUndoMenus();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(first);
    SS.GW.MakeSelected(second);
    Constraint::MenuConstrain(Command::PARALLEL);
    SS.GW.ClearSelection();
    Regenerate();
    hConstraint made = {};
    for(Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::CUBIC_CIRCLE_TANGENT &&
           (c.entityB == first || c.entityB == second)) made = c.h;
    }
    return made;
}

// Where along the spline the constraint has the two touch.
static double T(hConstraint hc) {
    return SK.GetParam(SK.GetConstraint(hc)->ParamAt(0))->val;
}

static Entity *Circle(hConstraint hc) {
    return SK.GetEntity(SK.GetConstraint(hc)->entityB);
}

static Vector Center(hConstraint hc) {
    return PointAt(Circle(hc)->point[0]);
}

// Where the spline is there.
static Vector Contact(hConstraint hc) {
    return SK.GetEntity(SK.GetConstraint(hc)->entityA)->CubicAtNum(T(hc));
}

// Whether the circle touches the spline where the constraint has them touch:
// in the circle's plane, the spline is as far from the center as the radius
// there, and goes square to the radius; and in 3d, it's in that plane there,
// and goes along it.
static bool Touches(hConstraint hc) {
    Constraint *c = SK.GetConstraint(hc);
    Entity *cubic = SK.GetEntity(c->entityA), *circle = Circle(hc);
    Vector n = SK.GetEntity(circle->normal)->NormalN();
    Vector out = Contact(hc).Minus(Center(hc)),
           along = cubic->CubicAtNum(T(hc), 1).WithMagnitude(1);
    Vector outIn = out.Minus(n.ScaledBy(out.Dot(n))),
           alongIn = along.Minus(n.ScaledBy(along.Dot(n)));
    if(fabs(outIn.Magnitude() - circle->CircleGetRadiusNum()) > 1e-6) return false;
    if(fabs(alongIn.Dot(outIn.WithMagnitude(1))) > 1e-6) return false;
    if(c->workplane == Entity::FREE_IN_3D) {
        if(fabs(out.Dot(n)) > 1e-6 || fabs(along.Dot(n)) > 1e-6) return false;
    }
    return true;
}

// Which side of the spline, in the workplane, the circle is on where they
// touch: to the left of the way the spline goes, or the right.
static double Side(hConstraint hc) {
    Constraint *c = SK.GetConstraint(hc);
    Vector along = SK.GetEntity(c->entityA)->CubicAtNum(T(hc), 1);
    return along.Cross(Center(hc).Minus(Contact(hc))).z;
}

// A spline that rises over a bump and comes down again, of one segment.
static hEntity AddBump() {
    return AddCubic({ { 0, 0, 0 }, { 10, 20, 0 }, { 30, 20, 0 }, { 40, 0, 0 } });
}

// And of three, that goes over a bump, then nearly flat, then into a dip.
static hEntity AddBumpAndDip() {
    return AddCubic({ { 0, 0, 0 }, { 10, 8, 0 }, { 20, 0, 0 },
                      { 40, 0, 0 }, { 50, -8, 0 }, { 60, 0, 0 } });
}

// A circle drawn just over the bump, made tangent to it from the menu, comes
// down onto it, and is held to it in only one way, so that it can still roll
// along it, and grow or shrink.
TEST_CASE(circle_from_menu) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddBump();
    hRequest circle = AddCircle(Vector::From(21, 21, 0), 5);
    CHECK_TRUE(Solved());
    int dof = G()->solved.dof;
    CHECK_TRUE(dof == 3);

    hConstraint hc = MakeTangent(circle.entity(0), cubic);
    CHECK_TRUE(hc.v != 0);
    Constraint *c = SK.GetConstraint(hc);
    // The spline first, the circle second, whichever was selected first.
    CHECK_TRUE(c->entityA == cubic && c->entityB == circle.entity(0));
    CHECK_TRUE(c->workplane == SS.GW.ActiveWorkplane());
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == dof - 1);
    CHECK_TRUE(Touches(hc));
    // Where it was over the spline, and still over it.
    CHECK_TRUE(T(hc) > 0.45 && T(hc) < 0.6);
    CHECK_TRUE(Center(hc).y > Contact(hc).y);
}

// Likewise an arc: here one drawn in the dip, just clear of its bottom, with
// the spline selected first.
TEST_CASE(arc_from_menu) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddBumpAndDip();
    hRequest arc = AddArc(Vector::From(51, 2, 0), Vector::From(46, 2, 0),
                          Vector::From(56, 2, 0));
    CHECK_TRUE(Solved());
    int dof = G()->solved.dof;
    CHECK_TRUE(dof == 5);

    hConstraint hc = MakeTangent(cubic, arc.entity(0));
    CHECK_TRUE(hc.v != 0);
    Constraint *c = SK.GetConstraint(hc);
    CHECK_TRUE(c->entityA == cubic && c->entityB == arc.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == dof - 1);
    CHECK_TRUE(Touches(hc));
    CHECK_TRUE(T(hc) > 2 && T(hc) < 3);
    CHECK_TRUE(Center(hc).y > Contact(hc).y);
    // The arc's ends are still as far from its center as each other.
    Entity *e = SK.GetEntity(arc.entity(0));
    CHECK_EQ_EPS(PointAt(e->point[1]).Minus(Center(hc)).Magnitude(),
                 PointAt(e->point[2]).Minus(Center(hc)).Magnitude());
}

// An arc touches it anywhere on its circle, as a point on an arc is on its
// circle: here the top half of a circle over the dip, which touches it at
// the bottom of the circle, where the arc isn't.
TEST_CASE(arc_touches_on_its_circle) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddBumpAndDip();
    hRequest arc = AddArc(Vector::From(51, 2, 0), Vector::From(56, 2, 0),
                          Vector::From(46, 2, 0));
    hConstraint hc = MakeTangent(arc.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hc));
    CHECK_TRUE(T(hc) > 2 && T(hc) < 3);
    // Below the center, where the arc's ends are level with it, and the arc
    // goes over the top between them.
    Entity *e = SK.GetEntity(arc.entity(0));
    double below = Center(hc).y - Contact(hc).y;
    CHECK_TRUE(below > 2.9);
    CHECK_TRUE(fabs(PointAt(e->point[1]).y - Center(hc).y) < 1);
    CHECK_TRUE(fabs(PointAt(e->point[2]).y - Center(hc).y) < 1);
}

// An arc that ends where the spline does is made tangent to it there, at the
// ends, as before.
TEST_CASE(arc_at_the_end) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddBump();
    hRequest arc = AddArc(Vector::From(50, 0, 0), Vector::From(60, 0, 0),
                          Vector::From(40, 0, 0));
    StubUndoMenus();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arc.entity(0));
    SS.GW.MakeSelected(cubic);
    Constraint::MenuConstrain(Command::PARALLEL);
    int curveCurve = 0, anywhere = 0;
    for(Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::CURVE_CURVE_TANGENT) curveCurve++;
        if(c.type == Constraint::Type::CUBIC_CIRCLE_TANGENT) anywhere++;
    }
    CHECK_TRUE(curveCurve == 1 && anywhere == 0);
}

// With its center held, a circle grows or shrinks until it touches the
// spline where the spline is nearest the center: from over the spline or
// under it, and clear of it or crossing it, as drawn.
TEST_CASE(starts_where_nearest) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddBump();
    std::vector<hConstraint> made;
    std::vector<double> drawn;
    for(double y : { 21.0, 9.0 }) {
        for(double radius : { 4.0, 7.0 }) {
            hRequest circle = AddCircle(Vector::From(17, y, 0), radius);
            Lock(circle.entity(1));
            made.push_back(MakeTangent(circle.entity(0), cubic));
            drawn.push_back(radius);
        }
    }
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    for(size_t i = 0; i < made.size(); i++) {
        hConstraint hc = made[i];
        CHECK_TRUE(Touches(hc));
        double nearest = SK.GetEntity(cubic)->CubicNearestT(Center(hc));
        CHECK_EQ_EPS(T(hc), nearest);
        CHECK_EQ_EPS(Circle(hc)->CircleGetRadiusNum(),
                     SK.GetEntity(cubic)->CubicAtNum(nearest).Minus(Center(hc)).Magnitude());
        // And it starts from there, as drawn: for one that crosses the
        // spline, from between where the spline goes into it and comes out.
        SK.GetEntity(Circle(hc)->distance)->DistanceForceTo(drawn[i]);
        SK.GetConstraint(hc)->SeedParams();
        CHECK_EQ_EPS(T(hc), nearest);
    }
    // On the side of it that each was drawn on.
    CHECK_TRUE(Side(made[0]) > 0 && Side(made[1]) > 0);
    CHECK_TRUE(Side(made[2]) < 0 && Side(made[3]) < 0);
}

// Inside a closed spline, and outside it, likewise.
TEST_CASE(inside_and_outside_a_closed_spline) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddCubic({ { 20, 0, 0 }, { 0, 20, 0 }, { -20, 0, 0 }, { 0, -20, 0 } },
                             /*periodic=*/true);
    std::vector<hConstraint> made;
    for(Vector center : { Vector::From(-6, 4, 0), Vector::From(3, -26, 0) }) {
        hRequest circle = AddCircle(center, 11);
        Lock(circle.entity(1));
        made.push_back(MakeTangent(cubic, circle.entity(0)));
    }
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    int n = SK.GetEntity(cubic)->CubicSegments();
    for(hConstraint hc : made) {
        CHECK_TRUE(Touches(hc));
        double nearest = SK.GetEntity(cubic)->CubicNearestT(Center(hc));
        CHECK_EQ_EPS(T(hc), nearest);
        CHECK_TRUE(T(hc) >= 0 && T(hc) < n);
    }
    // The spline goes round anticlockwise, so inside is to its left.
    CHECK_TRUE(Side(made[0]) > 0);
    CHECK_TRUE(Side(made[1]) < 0);
}

// Already touching, it doesn't move: where along the spline starts just
// where it touches.
TEST_CASE(starts_where_it_touches) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddBump();
    Entity *e = SK.GetEntity(cubic);
    Vector on = e->CubicAtNum(0.3), along = e->CubicAtNum(0.3, 1);
    Vector center = on.Plus(Vector::From(-along.y, along.x, 0).WithMagnitude(6));
    hRequest circle = AddCircle(center, 6);
    hConstraint hc = MakeTangent(circle.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(T(hc), 0.3);
    CHECK_TRUE(Near(Center(hc), center));
    CHECK_EQ_EPS(Circle(hc)->CircleGetRadiusNum(), 6);
}

// From anywhere along the spline, starting again finds where they touch.
TEST_CASE(seeds_from_anywhere) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddBumpAndDip();
    hRequest circle = AddCircle(Vector::From(31, 3, 0), 3);
    hConstraint hc = MakeTangent(circle.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hc));
    double t = T(hc);
    CHECK_TRUE(t > 1 && t < 2);
    for(double from : { 0.0, 0.7, 2.9, -3.0, 7.5 }) {
        SK.GetParam(SK.GetConstraint(hc)->ParamAt(0))->val = from;
        SK.GetConstraint(hc)->SeedParams();
        CHECK_EQ_EPS(T(hc), t);
    }
}

// A circle of a fixed size on the spline of three segments, with its center
// held to an upright line, which is held at its ends; moving those moves the
// circle along.
struct Rolling {
    hRequest    circle;
    hRequest    line;
    hConstraint tangent;
};

static Rolling AddRolling(hEntity cubic, Vector center, double radius) {
    Rolling r;
    r.circle = AddCircle(center, radius);
    r.line = AddLine(Vector::From(center.x, -30, 0), Vector::From(center.x, 30, 0));
    Lock(r.line.entity(1));
    Lock(r.line.entity(2));
    HoldOnLine(r.circle.entity(1), r.line.entity(0));
    HoldDiameter(r.circle.entity(0), 2 * radius);
    r.tangent = MakeTangent(r.circle.entity(0), cubic);
    return r;
}

static void MoveTo(const Rolling &r, double x) {
    SK.GetEntity(r.line.entity(1))->PointForceTo(Vector::From(x, -30, 0));
    SK.GetEntity(r.line.entity(2))->PointForceTo(Vector::From(x, 30, 0));
    Regenerate();
}

// Where it is, held as it should be: touching, on top, on the line, and on
// the spline itself, not on a segment carried on past its end.
static bool RollingAt(const Rolling &r, double x) {
    hConstraint hc = r.tangent;
    int k = SK.GetEntity(SK.GetConstraint(hc)->entityA)->CubicSegmentAt(T(hc));
    return Solved() && Touches(hc) && fabs(Center(hc).x - x) < 1e-6 &&
           Side(hc) > 0 && T(hc) >= k && T(hc) <= k + 1;
}

// Moved along in steps, the circle rolls over the bump and through the dip,
// going on from one segment to the next.
TEST_CASE(rolls_along_in_steps) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddBumpAndDip();
    Rolling r = AddRolling(cubic, Vector::From(5, 6.5, 0), 3);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(RollingAt(r, 5));

    double was = T(r.tangent);
    for(int step = 1; step <= 20; step++) {
        double x = 5 + 2.5 * step;
        MoveTo(r, x);
        CHECK_TRUE(RollingAt(r, x));
        // Each step on along the spline.
        CHECK_TRUE(T(r.tangent) > was);
        was = T(r.tangent);
    }
    CHECK_TRUE(was > 2);
}

// Moved all the way along in one step, from the first segment to the last,
// it's where the same circle is when it's rolled there by steps.
TEST_CASE(rolls_along_in_one_step) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddBumpAndDip();
    Rolling jumps = AddRolling(cubic, Vector::From(5, 6.5, 0), 3),
            rolls = AddRolling(cubic, Vector::From(5, 6.5, 0), 3);
    CHECK_TRUE(RollingAt(jumps, 5) && RollingAt(rolls, 5));
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(T(jumps.tangent) < 1);

    MoveTo(jumps, 55);
    CHECK_TRUE(RollingAt(jumps, 55));
    CHECK_TRUE(T(jumps.tangent) > 2);
    for(int step = 1; step <= 20; step++) {
        MoveTo(rolls, 5 + 2.5 * step);
        CHECK_TRUE(RollingAt(rolls, 5 + 2.5 * step));
    }
    CHECK_EQ_EPS(T(jumps.tangent), T(rolls.tangent));
    CHECK_TRUE(Near(Center(jumps.tangent), Center(rolls.tangent)));

    // And back again, in one step, it rolls back over on the same side.
    MoveTo(jumps, 5);
    CHECK_TRUE(RollingAt(jumps, 5));
    CHECK_TRUE(T(jumps.tangent) < 1);
}

// Inside a closed spline, of a fixed size, with its center held to a line
// from the middle that turns about it, the circle rolls round inside the
// spline, and on round past where it starts.
TEST_CASE(round_inside_a_closed_spline) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddCubic({ { 20, 0, 0 }, { 0, 20, 0 }, { -20, 0, 0 }, { 0, -20, 0 } },
                             /*periodic=*/true);
    int n = SK.GetEntity(cubic)->CubicSegments();
    CHECK_TRUE(n == 4);
    hRequest circle = AddCircle(Vector::From(14, 1, 0), 5);
    hRequest spoke = AddLine(Vector::From(0, 0, 0), Vector::From(30, 0, 0));
    Lock(spoke.entity(1));
    Lock(spoke.entity(2));
    HoldOnLine(circle.entity(1), spoke.entity(0));
    HoldDiameter(circle.entity(0), 10);
    hConstraint hc = MakeTangent(circle.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(Touches(hc));

    for(int step = 1; step <= 20; step++) {
        double degrees = step * 25, a = degrees * PI / 180;
        Vector toward = Vector::From(cos(a), sin(a), 0);
        SK.GetEntity(spoke.entity(2))->PointForceTo(toward.ScaledBy(30));
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(Touches(hc));
        // Inside, on the side of the middle that the line points to.
        CHECK_TRUE(Side(hc) > 0);
        CHECK_TRUE(Center(hc).Dot(toward) > 10);
        // Each segment a quarter of the way round, from the first point, and
        // counted from there again once round.
        CHECK_TRUE(T(hc) >= 0 && T(hc) < n);
        CHECK_TRUE(fabs(T(hc) - fmod(degrees / 90, n)) < 0.1);
    }
}

// In 3d, a circle drawn near a spline that isn't in a plane is turned to
// touch it, which holds it in three ways: the spline is in its plane where
// they touch, and goes along it there, as well as touching.
TEST_CASE(free_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    SS.GW.SetWorkplaneFreeIn3d();
    hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 20, 10 }, { 30, 20, -10 }, { 40, 0, 5 } });
    // Drawn with the view turned a little, and so square to that.
    double a = 20 * PI / 180;
    SS.GW.projRight = Vector::From(cos(a), 0, -sin(a));
    SS.GW.projUp    = Vector::From(0, 1, 0);
    hRequest circle = AddCircle(Vector::From(21, 21, 2), 5);
    CHECK_TRUE(Solved());
    int dof = G()->solved.dof;
    CHECK_TRUE(dof == 7);

    Vector drawn = SK.GetEntity(circle.entity(32))->NormalN();
    hConstraint hc = MakeTangent(circle.entity(0), cubic);
    CHECK_TRUE(hc.v != 0);
    CHECK_TRUE(SK.GetConstraint(hc)->workplane == Entity::FREE_IN_3D);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == dof - 3);
    CHECK_TRUE(Touches(hc));
    CHECK_TRUE(T(hc) > 0.4 && T(hc) < 0.65);
    CHECK_TRUE(Center(hc).y > Contact(hc).y);
    // Which it turned to do, by more than a few degrees.
    CHECK_TRUE(SK.GetEntity(circle.entity(32))->NormalN().Dot(drawn) < cos(5 * PI / 180));
}

// It's drawn as a T where they touch, out from the circle, so on the other
// side of the spline from it, whichever side that is.
TEST_CASE(drawn_out_from_the_circle) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddBump();
    for(double y : { 21.0, 9.0 }) {
        hRequest circle = AddCircle(Vector::From(17, y, 0), 5);
        hConstraint hc = MakeTangent(circle.entity(0), cubic);
        CHECK_TRUE(Solved());
        Camera camera = SS.GW.GetCamera();
        std::vector<Vector> refs;
        SK.GetConstraint(hc)->GetReferencePoints(camera, &refs);
        CHECK_TRUE(refs.size() == 1);
        Vector out = Contact(hc).Minus(Center(hc)).WithMagnitude(14 / camera.scale);
        CHECK_TRUE(Near(refs[0], Contact(hc).Plus(out)));
    }
}

// Saved, and loaded again, they touch where they did.
TEST_CASE(save_and_load) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddBumpAndDip();
    hRequest circle = AddCircle(Vector::From(49, 0, 0), 3);
    hConstraint hc = MakeTangent(circle.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hc));
    double t = T(hc), radius = Circle(hc)->CircleGetRadiusNum();
    Vector center = Center(hc);
    CHECK_TRUE(t > 2);

    Platform::Path path = helper->GetAssetPath(__FILE__, "save_and_load.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    Platform::RemoveFile(path);
    CHECK_TRUE(Solved());
    CHECK_TRUE(SK.GetConstraint(hc)->type == Constraint::Type::CUBIC_CIRCLE_TANGENT);
    CHECK_EQ_EPS(T(hc), t);
    CHECK_TRUE(Near(Center(hc), center));
    CHECK_EQ_EPS(Circle(hc)->CircleGetRadiusNum(), radius);
    CHECK_TRUE(Touches(hc));
}
