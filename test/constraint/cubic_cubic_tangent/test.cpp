#include "solvespace.h"

#include "harness.h"

// Two cubic splines tangent to each other anywhere along both, at places along
// each that the solver finds: in a workplane, or in 3d; from where one is put
// near the other, or a little into it, or across it; along splines of several
// segments, which the places go on from one to the next of; and round a closed
// one, past its start. Two that share an endpoint are tangent there, as before.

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

// A spline with these points, in order, free: for one that's not closed, its
// start, the handle after that, any that it goes through, the handle before
// its end, and its end; for one that is, those it goes through.
static hRequest AddFreeCubic(std::vector<Vector> points, bool periodic = false) {
    hRequest hr = SS.GW.AddRequest(periodic ? Request::Type::CUBIC_PERIODIC :
                                              Request::Type::CUBIC,
                                   /*rememberForUndo=*/false);
    SK.GetRequest(hr)->extraPoints = (int)points.size() - (periodic ? 3 : 4);
    Regenerate();
    for(size_t i = 0; i < points.size(); i++) {
        SK.GetEntity(hr.entity(1 + (int)i))->PointForceTo(points[i]);
    }
    Regenerate();
    return hr;
}

// And one held where it is.
static hEntity AddCubic(std::vector<Vector> points, bool periodic = false) {
    hRequest hr = AddFreeCubic(points, periodic);
    for(size_t i = 0; i < points.size(); i++) Lock(hr.entity(1 + (int)i));
    Regenerate();
    return hr.entity(0);
}

static hEntity AddPoint(Vector at) {
    hRequest hr = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(0))->PointForceTo(at);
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

// The two made tangent, as from the menu, with the two selected; the
// constraint, if that made one between them anywhere along both. Before it's
// solved for, with the places along each where they start from.
static hConstraint MakeTangentUnsolved(hEntity a, hEntity b) {
    StubUndoMenus();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(a);
    SS.GW.MakeSelected(b);
    Constraint::MenuConstrain(Command::PARALLEL);
    SS.GW.ClearSelection();
    hConstraint made = {};
    for(Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::CUBIC_CUBIC_TANGENT) made = c.h;
    }
    return made;
}

static hConstraint MakeTangent(hEntity a, hEntity b) {
    hConstraint made = MakeTangentUnsolved(a, b);
    Regenerate();
    return made;
}

// Where along each spline the constraint has them touch, and where each is
// there, or which way it goes.
static double TA(hConstraint hc) {
    return SK.GetParam(SK.GetConstraint(hc)->ParamAt(0))->val;
}

static double TB(hConstraint hc) {
    return SK.GetParam(SK.GetConstraint(hc)->ParamAt(1))->val;
}

static Vector OnA(hConstraint hc, int derivative = 0) {
    return SK.GetEntity(SK.GetConstraint(hc)->entityA)->CubicAtNum(TA(hc), derivative);
}

static Vector OnB(hConstraint hc, int derivative = 0) {
    return SK.GetEntity(SK.GetConstraint(hc)->entityB)->CubicAtNum(TB(hc), derivative);
}

// Whether they touch there: at the same place, and going the same way there,
// or opposite ways, to within the sine of the angle between them.
static bool Touching(hConstraint hc) {
    Vector da = OnA(hc, 1), db = OnB(hc, 1);
    double sine = da.Cross(db).Magnitude() / (da.Magnitude() * db.Magnitude());
    return Near(OnA(hc), OnB(hc)) && sine < 1e-6;
}

// Whether a place is on the spline itself, in the segment that it's in, and
// not on one carried on past an end of the spline.
static bool OnSpline(hEntity cubic, double t) {
    EntityBase *e = SK.GetEntity(cubic);
    int k = e->CubicSegmentAt(t);
    return t >= k && t <= k + 1 && k >= 0 && k < e->CubicSegments();
}

// Touching on each, in the segment that its place is in.
static bool TouchingOnBoth(hConstraint hc) {
    Constraint *c = SK.GetConstraint(hc);
    return Touching(hc) && OnSpline(c->entityA, TA(hc)) && OnSpline(c->entityB, TB(hc));
}

// A hill, which the other is put on or into.
static std::vector<Vector> Hill() {
    return { { 0, 0, 0 }, { 10, 20, 0 }, { 30, 20, 0 }, { 40, 0, 0 } };
}

TEST_CASE(made_from_menu) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity a = AddCubic(Hill());
    hEntity b = AddFreeCubic({ { 5, 28, 0 }, { 15, 16, 0 }, { 25, 16, 0 }, { 35, 28, 0 } })
                    .entity(0);
    hConstraint hc = MakeTangent(a, b);
    CHECK_TRUE(hc.v != 0);
    Constraint *c = SK.GetConstraint(hc);
    CHECK_TRUE(c->entityA == a);
    CHECK_TRUE(c->entityB == b);
    CHECK_TRUE(c->workplane == SS.GW.ActiveWorkplane());
    CHECK_TRUE(c->ParamCount() == 2);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touching(hc));
}

// Put above the hill, it comes down onto it, where it's nearest, and only
// along it is it held, in the workplane.
TEST_CASE(touches_in_workplane) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity a = AddCubic(Hill());
    hRequest b = AddFreeCubic({ { 5, 28, 0 }, { 15, 16, 0 }, { 25, 16, 0 }, { 35, 28, 0 } });
    CHECK_TRUE(Solved());
    int dof = G()->solved.dof;
    CHECK_TRUE(dof == 8);

    hConstraint hc = MakeTangent(a, b.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == dof - 1);
    CHECK_TRUE(Touching(hc));
    // At the top of the hill, each half way along, as both are symmetric.
    CHECK_EQ_EPS(TA(hc), 0.5);
    CHECK_EQ_EPS(TB(hc), 0.5);
    CHECK_TRUE(Near(OnA(hc), Vector::From(20, 15, 0)));
}

// How far the points of a spline are from where they were, at most.
static double Moved(hRequest hr, const std::vector<Vector> &was) {
    double most = 0;
    for(size_t i = 0; i < was.size(); i++) {
        most = max(most, PointAt(hr.entity(1 + (int)i)).Minus(was[i]).Magnitude());
    }
    return most;
}

// Put a little into the hill, so that it crosses it twice, it's pushed out
// where it's deepest in, between the two, not at either.
TEST_CASE(pushed_out_of_the_other) {
    for(double depth : { 0.5, 3.0 }) {
        CHECK_LOAD("workplane.slvs");
        Empty();
        hEntity a = AddCubic(Hill());
        // Its bottom, half way along, at 15 - depth; the hill's top is at 15.
        double y = (15 - depth - 7) / 0.75;
        std::vector<Vector> was = { { 5, 28, 0 }, { 15, y, 0 }, { 25, y, 0 }, { 35, 28, 0 } };
        hRequest b = AddFreeCubic(was);
        CHECK_TRUE(SK.GetEntity(b.entity(0))->CubicAtNum(0.5).y < 15);

        hConstraint hc = MakeTangent(a, b.entity(0));
        CHECK_TRUE(Solved());
        CHECK_TRUE(Touching(hc));
        CHECK_EQ_EPS(TA(hc), 0.5);
        CHECK_EQ_EPS(TB(hc), 0.5);
        // Out by about as far as it was in, and no farther.
        CHECK_TRUE(Moved(b, was) < 2 * depth);
    }
}

// Straight, and tilted, a little into the top of a gentle hill, so that it
// crosses it twice at small angles, on its left at x = 18.4 and near its top
// at x = 32.6, it touches it between the two, turning only a little.
TEST_CASE(tilted_a_little_into_the_other) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity a = AddCubic({ { 0, 0, 0 }, { 20, 10, 0 }, { 40, 10, 0 }, { 60, 0, 0 } });
    std::vector<Vector> was = { { 0, 5, 0 }, { 20, 6.5, 0 }, { 40, 8, 0 }, { 60, 9.5, 0 } };
    hRequest b = AddFreeCubic(was);
    hConstraint hc = MakeTangent(a, b.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(TouchingOnBoth(hc));
    CHECK_TRUE(OnA(hc).x > 18.4 && OnA(hc).x < 32.6);
    CHECK_TRUE(Moved(b, was) < 2);
}

// Coming down across the hill at a small angle, crossing it only once, to end
// inside it near its top, it touches it at about its end, where it's least
// far in; which may be a little past its end, on its last segment carried on.
TEST_CASE(crossing_once_near_its_end) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity a = AddCubic(Hill());
    std::vector<Vector> was = { { -10, 18, 0 }, { -1, 16.7, 0 }, { 9, 15.3, 0 }, { 18, 14, 0 } };
    hRequest b = AddFreeCubic(was);
    hConstraint hc = MakeTangent(a, b.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touching(hc));
    CHECK_TRUE(OnSpline(SK.GetConstraint(hc)->entityA, TA(hc)));
    CHECK_TRUE(TA(hc) > 0.4 && TA(hc) < 0.6);
    CHECK_TRUE(fabs(TB(hc) - 1) < 0.15);
    CHECK_TRUE(Moved(b, was) < 1.5);
}

// Where one comes near the other, going the same way, it touches it there,
// and not where it crosses it at a large angle, which would turn it most.
TEST_CASE(near_along_not_steeply_across) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity a = AddCubic({ { 0, 0, 0 }, { 25, 0, 0 }, { 50, 0, 0 }, { 75, 0, 0 } });
    // Up steeply across it near its start, then over and down, to run along
    // it, about four above it, near x = 40.
    std::vector<Vector> was = { { 5, -8, 0 }, { 12, 14, 0 }, { 35, -1, 0 }, { 60, 6, 0 } };
    hRequest b = AddFreeCubic(was);
    hConstraint hc = MakeTangentUnsolved(a, b.entity(0));
    CHECK_TRUE(hc.v != 0);
    // It starts from there, not from where they cross, near x = 8.
    CHECK_TRUE(OnA(hc).x > 35 && OnA(hc).x < 45);
    CHECK_TRUE(OnB(hc).y > 3 && OnB(hc).y < 5);

    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(TouchingOnBoth(hc));
    CHECK_TRUE(OnA(hc).x > 40 && OnA(hc).x < 50);
    CHECK_TRUE(TB(hc) > 0.7 && TB(hc) < 0.9);
    // Down by about as far as it was above, near there.
    CHECK_TRUE(Moved(b, was) < 6);
}

// In 3d, where neither is in a plane, they're held in three ways: together,
// which is two, since they meet anywhere along each, and going the same way,
// which is two more.
TEST_CASE(free_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    SS.GW.SetWorkplaneFreeIn3d();
    hEntity a = AddCubic({ { 0, 0, 0 }, { 10, 20, 10 }, { 30, 20, -10 }, { 40, 0, 5 } });
    // Near its middle, a few above it, going nearly the same way.
    std::vector<Vector> was = { { 0, 25, 8 }, { 12, 15, 5 }, { 28, 17, 0 }, { 40, 28, -3 } };
    hRequest b = AddFreeCubic(was);
    CHECK_TRUE(Solved());
    int dof = G()->solved.dof;
    CHECK_TRUE(dof == 12);
    double gap = SK.GetEntity(b.entity(0))->CubicAtNum(0.5).Minus(
                 SK.GetEntity(a)->CubicAtNum(0.5)).Magnitude();
    CHECK_TRUE(gap > 3 && gap < 5);

    hConstraint hc = MakeTangent(a, b.entity(0));
    CHECK_TRUE(hc.v != 0);
    Constraint *c = SK.GetConstraint(hc);
    CHECK_TRUE(c->workplane == Entity::FREE_IN_3D);
    CHECK_TRUE(c->ParamCount() == 3);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == dof - 3);
    CHECK_TRUE(Touching(hc));
    // The tangent of the first is that many times the second's.
    double r = SK.GetParam(c->ParamAt(2))->val;
    CHECK_TRUE(Near(OnA(hc, 1), OnB(hc, 1).ScaledBy(r)));
    CHECK_TRUE(TA(hc) > 0.3 && TA(hc) < 0.7);
    CHECK_TRUE(TB(hc) > 0.3 && TB(hc) < 0.7);
    CHECK_TRUE(Moved(b, was) < 2 * gap);
}

// A point on a circle about c, of radius r, so many degrees round.
static Vector OnCircle(Vector c, double r, double degrees) {
    double a = degrees * PI / 180;
    return c.Plus(Vector::From(r * cos(a), r * sin(a), 0));
}

// The points of a spline that goes along an arc about c, of radius r, from
// one angle to another, through as many points on it as make that many
// segments, with handles at its ends along the arc, as long as for one
// segment nearest it.
static std::vector<Vector> ArcPoints(Vector c, double r, double from, double to,
                                     int segments) {
    double step = (to - from) / segments,
           handle = 4.0 / 3 * tan(fabs(step) * PI / 180 / 4) * r;
    auto along = [&](double degrees) {
        double a = degrees * PI / 180, way = (step > 0) ? 1 : -1;
        return Vector::From(-sin(a) * way, cos(a) * way, 0).ScaledBy(handle);
    };
    std::vector<Vector> points;
    points.push_back(OnCircle(c, r, from));
    points.push_back(OnCircle(c, r, from).Plus(along(from)));
    for(int i = 1; i < segments; i++) points.push_back(OnCircle(c, r, from + i * step));
    points.push_back(OnCircle(c, r, to).Minus(along(to)));
    points.push_back(OnCircle(c, r, to));
    return points;
}

// The distance from one point to another along a line, held as it is.
static hConstraint HoldAlong(hEntity from, hEntity to, hEntity line) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = Constraint::Type::PROJ_PT_DISTANCE;
    c.ptA = from;
    c.ptB = to;
    c.entityA = line;
    hConstraint hc = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    SK.GetConstraint(hc)->ModifyToSatisfy();
    return hc;
}

// A spline that keeps its shape, and can only move up and down: each of its
// points held at how far across, and how far up, it is from its first; and
// that held at how far across it is from a locked point, which moves it
// across, as does moving that point. That distance, as a constraint.
struct Shape {
    hConstraint across;
    hEntity     from;
    // How far across the first point is from the locked one, by the
    // constraint's value, which is signed, by the way the line goes.
    double      sign;
};

static Shape KeepShape(hRequest spline, int points, Vector from) {
    hRequest across = AddLine(Vector::From(-60, -40, 0), Vector::From(60, -40, 0)),
             up     = AddLine(Vector::From(-60, -40, 0), Vector::From(-60, 40, 0));
    for(hRequest line : { across, up }) {
        Lock(line.entity(1));
        Lock(line.entity(2));
    }
    hEntity first = spline.entity(1);
    for(int i = 1; i < points; i++) {
        HoldAlong(first, spline.entity(1 + i), across.entity(0));
        HoldAlong(first, spline.entity(1 + i), up.entity(0));
    }
    Shape s = {};
    s.from = AddPoint(from);
    Lock(s.from);
    s.across = HoldAlong(s.from, first, across.entity(0));
    s.sign = SK.GetConstraint(s.across)->valA / (PointAt(first).x - from.x);
    Regenerate();
    return s;
}

// A hill of three segments, along an arc of radius 40 about the origin, from
// 150 degrees round to 30; and the bottom of a ball of radius 20, an arc of
// three, from 200 degrees to 340, that's put a little above it, at 120
// degrees, and can only move up and down, unless moved across. As the ball
// goes across the hill, from 120 degrees to 60, so does where they touch, on
// the hill, and on the ball from 300 degrees to 240; each of which is across
// all three segments of each.
struct HillAndBall {
    hEntity     hill;
    hRequest    ball;
    Shape       shape;
    hConstraint tangent;
};

static HillAndBall MakeHillAndBall() {
    HillAndBall hb = {};
    hb.hill = AddCubic(ArcPoints(Vector::From(0, 0, 0), 40, 150, 30, 3));
    hb.ball = AddFreeCubic(ArcPoints(OnCircle(Vector::From(0, 0, 0), 62, 120), 20, 200, 340, 3));
    hb.shape = KeepShape(hb.ball, 6, Vector::From(-50, -30, 0));
    hb.tangent = MakeTangent(hb.hill, hb.ball.entity(0));
    return hb;
}

// Where the ball's middle would be across, with its first point across by x.
static double BallMiddle(double x) {
    return x - 20 * cos(200 * PI / 180);
}

// Moved across, by the distance, in steps, then all the way back in one, and
// all the way across again in one, they touch all along, on each in all the
// segments of each.
TEST_CASE(goes_from_segment_to_segment) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    HillAndBall hb = MakeHillAndBall();
    CHECK_TRUE(hb.tangent.v != 0);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(TouchingOnBoth(hb.tangent));

    // From where the ball's middle is at 120 degrees round, to 60.
    double x0 = PointAt(hb.ball.entity(1)).x, x1 = x0 - 2 * BallMiddle(x0);
    std::set<int> onHill, onBall;
    EntityBase *hill = SK.GetEntity(hb.hill), *ball = SK.GetEntity(hb.ball.entity(0));
    const int STEPS = 15;
    for(int step = 0; step <= STEPS; step++) {
        double x = x0 + (x1 - x0) * step / STEPS;
        SK.GetConstraint(hb.shape.across)->valA = hb.shape.sign * (x - PointAt(hb.shape.from).x);
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(PointAt(hb.ball.entity(1)).x, x);
        CHECK_TRUE(TouchingOnBoth(hb.tangent));
        onHill.insert(hill->CubicSegmentAt(TA(hb.tangent)));
        onBall.insert(ball->CubicSegmentAt(TB(hb.tangent)));
    }
    CHECK_TRUE(onHill.size() == 3);
    CHECK_TRUE(onBall.size() == 3);
    CHECK_TRUE(hill->CubicSegmentAt(TA(hb.tangent)) == 2);
    CHECK_TRUE(ball->CubicSegmentAt(TB(hb.tangent)) == 0);

    for(double x : { x0, x1 }) {
        SK.GetConstraint(hb.shape.across)->valA = hb.shape.sign * (x - PointAt(hb.shape.from).x);
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(PointAt(hb.ball.entity(1)).x, x);
        CHECK_TRUE(TouchingOnBoth(hb.tangent));
    }
    CHECK_TRUE(hill->CubicSegmentAt(TA(hb.tangent)) == 2);
    CHECK_TRUE(ball->CubicSegmentAt(TB(hb.tangent)) == 0);
}

// The same, moving the locked point that the ball is held across from.
TEST_CASE(moved_by_a_locked_point) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    HillAndBall hb = MakeHillAndBall();
    CHECK_TRUE(Solved());
    Vector from = PointAt(hb.shape.from);
    double x0 = PointAt(hb.ball.entity(1)).x, across = -2 * BallMiddle(x0);
    EntityBase *hill = SK.GetEntity(hb.hill), *ball = SK.GetEntity(hb.ball.entity(0));
    std::set<int> onHill, onBall;
    const int STEPS = 12;
    for(int step = 1; step <= STEPS; step++) {
        double dx = across * step / STEPS;
        SK.GetEntity(hb.shape.from)->PointForceTo(from.Plus(Vector::From(dx, 0, 0)));
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(PointAt(hb.ball.entity(1)).x, x0 + dx);
        CHECK_TRUE(TouchingOnBoth(hb.tangent));
        onHill.insert(hill->CubicSegmentAt(TA(hb.tangent)));
        onBall.insert(ball->CubicSegmentAt(TB(hb.tangent)));
    }
    CHECK_TRUE(onHill.size() == 3);
    CHECK_TRUE(onBall.size() == 3);

    // And back in one step.
    SK.GetEntity(hb.shape.from)->PointForceTo(from);
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(PointAt(hb.ball.entity(1)).x, x0);
    CHECK_TRUE(TouchingOnBoth(hb.tangent));
    CHECK_TRUE(hill->CubicSegmentAt(TA(hb.tangent)) == 0);
    CHECK_TRUE(ball->CubicSegmentAt(TB(hb.tangent)) == 2);
}

// A whole ball, a closed spline through six points round it, from its
// bottom; moved across the hill, where they touch goes round the ball past
// its start, and is counted from there again.
TEST_CASE(round_a_closed_spline) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity hill = AddCubic(ArcPoints(Vector::From(0, 0, 0), 40, 150, 30, 3));
    Vector middle = OnCircle(Vector::From(0, 0, 0), 62, 120);
    std::vector<Vector> round;
    for(int i = 0; i < 6; i++) round.push_back(OnCircle(middle, 20, 270 + 60 * i));
    hRequest ball = AddFreeCubic(round, /*periodic=*/true);
    int n = SK.GetEntity(ball.entity(0))->CubicSegments();
    CHECK_TRUE(n == 6);
    Shape shape = KeepShape(ball, 6, Vector::From(-50, -30, 0));
    CHECK_TRUE(G()->solved.dof == 1);
    hConstraint hc = MakeTangent(ball.entity(0), hill);
    CHECK_TRUE(hc.v != 0);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(Touching(hc));
    // Just past its start, at 300 degrees round it.
    CHECK_TRUE(TA(hc) > 0 && TA(hc) < 1);

    double x0 = PointAt(ball.entity(1)).x, across = -2 * middle.x;
    bool before = false, after = false;
    const int STEPS = 15;
    for(int step = 1; step <= STEPS; step++) {
        double x = x0 + across * step / STEPS;
        SK.GetConstraint(shape.across)->valA = shape.sign * (x - PointAt(shape.from).x);
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(PointAt(ball.entity(1)).x, x);
        CHECK_TRUE(Touching(hc));
        CHECK_TRUE(TA(hc) >= 0 && TA(hc) < n);
        CHECK_TRUE(OnSpline(hill, TB(hc)));
        if(TA(hc) < 1) before = true;
        if(TA(hc) > n - 1) after = true;
    }
    CHECK_TRUE(before && after);
    // Just before its start, at 240 degrees round it.
    CHECK_TRUE(TA(hc) > n - 1);

    // And back in one step.
    SK.GetConstraint(shape.across)->valA = shape.sign * (x0 - PointAt(shape.from).x);
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touching(hc));
    CHECK_TRUE(TA(hc) > 0 && TA(hc) < 1);
}

// Saved, and loaded again, they touch where they did.
TEST_CASE(save_and_load) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    HillAndBall hb = MakeHillAndBall();
    double x0 = PointAt(hb.ball.entity(1)).x;
    SK.GetConstraint(hb.shape.across)->valA =
        hb.shape.sign * (x0 - 1.5 * BallMiddle(x0) - PointAt(hb.shape.from).x);
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(TouchingOnBoth(hb.tangent));
    double ta = TA(hb.tangent), tb = TB(hb.tangent);
    Vector at = OnA(hb.tangent);
    CHECK_TRUE(ta > 1 && tb < 2);

    Platform::Path path = helper->GetAssetPath(__FILE__, "save_and_load.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    Platform::RemoveFile(path);
    CHECK_TRUE(Solved());
    CHECK_TRUE(SK.GetConstraint(hb.tangent)->type == Constraint::Type::CUBIC_CUBIC_TANGENT);
    CHECK_EQ_EPS(TA(hb.tangent), ta);
    CHECK_EQ_EPS(TB(hb.tangent), tb);
    CHECK_TRUE(Near(OnA(hb.tangent), at));
    CHECK_TRUE(TouchingOnBoth(hb.tangent));
}

// Started again from anywhere, as after a solve that took a place far out of
// its segment, where they come nearest to touching is where they do touch.
TEST_CASE(seeded_from_anywhere) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    HillAndBall hb = MakeHillAndBall();
    CHECK_TRUE(Solved());
    double ta = TA(hb.tangent), tb = TB(hb.tangent);
    Constraint *c = SK.GetConstraint(hb.tangent);
    for(double from : { -5.0, 0.0, 1.5, 2.9, 7.0 }) {
        SK.GetParam(c->ParamAt(0))->val = from;
        SK.GetParam(c->ParamAt(1))->val = 3 - from;
        c->SeedParams();
        CHECK_EQ_EPS(TA(hb.tangent), ta);
        CHECK_EQ_EPS(TB(hb.tangent), tb);
    }
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(TouchingOnBoth(hb.tangent));
}

// Along splines of as many points as one can have, of nine segments and of
// seven, far from the origin: each point's weight in a segment far along from
// it is least, and they still touch, as nearly.
TEST_CASE(along_long_splines) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    Vector far = Vector::From(300, 200, 0);
    std::vector<Vector> wave, above;
    for(int i = 0; i <= 9; i++) {
        wave.push_back(far.Plus(Vector::From(10 * i, 6 * sin(i * 1.3), 0)));
    }
    wave.insert(wave.begin() + 1, far.Plus(Vector::From(4, 4, 0)));
    wave.insert(wave.end() - 1, far.Plus(Vector::From(86, 6 * sin(11.7) + 3, 0)));
    for(int i = 0; i <= 7; i++) {
        above.push_back(far.Plus(Vector::From(10 + 10 * i, 10 + 4 * cos(i * 1.1), 0)));
    }
    above.insert(above.begin() + 1, far.Plus(Vector::From(14, 16, 0)));
    above.insert(above.end() - 1, far.Plus(Vector::From(76, 16, 0)));
    hEntity a = AddCubic(wave);
    hRequest b = AddFreeCubic(above);
    CHECK_TRUE(SK.GetEntity(a)->CubicSegments() == 9);
    CHECK_TRUE(SK.GetEntity(b.entity(0))->CubicSegments() == 7);

    hConstraint hc = MakeTangent(a, b.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(TouchingOnBoth(hc));
}

// The points of a spline, turned about a point by so many degrees, and moved.
static std::vector<Vector> Placed(std::vector<Vector> points, Vector about, double degrees,
                                  Vector by) {
    double a = degrees * PI / 180;
    for(Vector &p : points) {
        Vector d = p.Minus(about);
        p = about.Plus(Vector::From(d.x * cos(a) - d.y * sin(a),
                                    d.x * sin(a) + d.y * cos(a), d.z)).Plus(by);
    }
    return points;
}

// From many places where it might be put roughly against the other: above it,
// or a little into it, turned either way, and to either side; and in 3d,
// above it or below it, and out of its plane. Each time they touch near there.
TEST_CASE(from_many_starts) {
    for(double gap : { -3.0, 0.5, 6.0 }) {
        for(double degrees : { -20.0, 0.0, 20.0 }) {
            for(double across : { -6.0, 0.0, 6.0 }) {
                CHECK_LOAD("workplane.slvs");
                Empty();
                hEntity a = AddCubic(Hill());
                // Its bottom is at 19, four above the top of the hill.
                std::vector<Vector> was = Placed(
                    { { 5, 28, 0 }, { 15, 16, 0 }, { 25, 16, 0 }, { 35, 28, 0 } },
                    Vector::From(20, 19, 0), degrees, Vector::From(across, gap - 4, 0));
                hRequest b = AddFreeCubic(was);
                hConstraint hc = MakeTangent(a, b.entity(0));
                CHECK_TRUE(Solved());
                CHECK_TRUE(TouchingOnBoth(hc));
                // Its handles move by a little more than it does, as each
                // takes it only part of the way with it.
                CHECK_TRUE(Moved(b, was) < 1.5 * fabs(gap) + 2);
            }
        }
    }
    for(double degrees : { -15.0, 15.0 }) {
        for(double up : { -6.0, 0.0 }) {
            for(double out : { -4.0, 4.0 }) {
                CHECK_LOAD("workplane.slvs");
                Empty();
                SS.GW.SetWorkplaneFreeIn3d();
                hEntity a = AddCubic({ { 0, 0, 0 }, { 10, 20, 10 }, { 30, 20, -10 },
                                       { 40, 0, 5 } });
                std::vector<Vector> was = Placed(
                    { { 0, 25, 8 }, { 12, 15, 5 }, { 28, 17, 0 }, { 40, 28, -3 } },
                    Vector::From(20, 18, 2.5), degrees, Vector::From(0, up, out));
                hRequest b = AddFreeCubic(was);
                double gap = SK.GetEntity(b.entity(0))->CubicAtNum(0.5).Minus(
                             SK.GetEntity(a)->CubicAtNum(0.5)).Magnitude();
                hConstraint hc = MakeTangent(a, b.entity(0));
                CHECK_TRUE(Solved());
                CHECK_TRUE(TouchingOnBoth(hc));
                CHECK_TRUE(Moved(b, was) < 1.5 * gap + 3);
            }
        }
    }
}

// Two that share an endpoint are still made tangent there, as before.
TEST_CASE(sharing_an_endpoint) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity a = AddCubic({ { 0, 0, 0 }, { 10, 10, 0 }, { 30, 10, 0 }, { 40, 0, 0 } });
    hEntity b = AddFreeCubic({ { 40, 0, 0 }, { 50, 5, 0 }, { 70, 5, 0 }, { 80, 0, 0 } })
                    .entity(0);
    CHECK_TRUE(MakeTangent(a, b).v == 0);
    int old = 0;
    for(Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::CURVE_CURVE_TANGENT) old++;
    }
    CHECK_TRUE(old == 1);
    CHECK_TRUE(Solved());
}
