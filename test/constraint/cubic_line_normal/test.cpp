#include "solvespace.h"

#include "harness.h"

// A line square to a cubic spline where it meets it, anywhere along it, at a
// place along the spline that the solver finds: in a workplane, or in 3d; on a
// spline of one segment, or of several, which the place goes on from one to
// the next of; and round a closed one, past its start.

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

// A constraint as the menus make one, in the active group and workplane.
static hConstraint Add(Constraint::Type type, hEntity ptA, hEntity ptB, hEntity entityA,
                       double value = 0) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = type;
    c.ptA = ptA;
    c.ptB = ptB;
    c.entityA = entityA;
    c.valA = value;
    return Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
}

// The line made square to the spline, as from the menu, with the two of them
// selected in this order.
static hConstraint MakeNormal(hEntity first, hEntity second) {
    StubUndoMenus();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(first);
    SS.GW.MakeSelected(second);
    Constraint::MenuConstrain(Command::PERPENDICULAR);
    SS.GW.ClearSelection();
    Regenerate();
    hConstraint made = {};
    for(Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::CUBIC_LINE_NORMAL &&
           (c.entityB == first || c.entityB == second)) {
            made = c.h;
        }
    }
    return made;
}

// A point put on the spline, as from the menu.
static hConstraint PutOn(hEntity point, hEntity cubic) {
    StubUndoMenus();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(point);
    SS.GW.MakeSelected(cubic);
    Constraint::MenuConstrain(Command::ON_ENTITY);
    SS.GW.ClearSelection();
    Regenerate();
    hConstraint made = {};
    for(Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::PT_ON_CUBIC && c.ptA == point) made = c.h;
    }
    return made;
}

// Where along the spline the constraint has the line meet it, and where the
// spline is there.
static double T(hConstraint hc) {
    return SK.GetParam(SK.GetConstraint(hc)->ParamAt(0))->val;
}

static Vector Meets(hConstraint hc) {
    Constraint *c = SK.GetConstraint(hc);
    return SK.GetEntity(c->entityA)->CubicAtNum(T(hc));
}

static double Length(hRequest line) {
    return PointAt(line.entity(2)).Minus(PointAt(line.entity(1))).Magnitude();
}

// Whether the line, taken as going on past its points, goes through the
// spline there, and is square to it there; in a workplane, as projected into
// it.
static bool IsNormal(hConstraint hc) {
    Constraint *c = SK.GetConstraint(hc);
    Entity *cubic = SK.GetEntity(c->entityA), *line = SK.GetEntity(c->entityB);
    Vector a = PointAt(line->point[0]), b = PointAt(line->point[1]),
           on = Meets(hc), along = cubic->CubicAtNum(T(hc), 1);
    if(c->workplane != Entity::FREE_IN_3D) {
        a = a.ProjectInto(c->workplane);
        b = b.ProjectInto(c->workplane);
        on = on.ProjectInto(c->workplane);
        along = along.ProjectVectorInto(c->workplane);
    }
    Vector d = b.Minus(a);
    double off = on.DistanceToLine(a, d),
           cosine = along.Dot(d) / (along.Magnitude() * d.Magnitude());
    return off < 1e-6 && fabs(cosine) < 1e-6;
}

// On the spline itself, not on a segment carried on past its end.
static bool InItsSegment(hConstraint hc) {
    Constraint *c = SK.GetConstraint(hc);
    int k = SK.GetEntity(c->entityA)->CubicSegmentAt(T(hc));
    return T(hc) >= k && T(hc) <= k + 1;
}

// The spline's place nearest a point.
static Vector Nearest(hEntity cubic, Vector p) {
    Entity *e = SK.GetEntity(cubic);
    return e->CubicAtNum(e->CubicNearestT(p));
}

// A spline of one segment, an arch from (0, 0) to (40, 0), fifteen high.
static hEntity AddArch() {
    return AddCubic({ { 0, 0, 0 }, { 10, 20, 0 }, { 30, 20, 0 }, { 40, 0, 0 } });
}

// And one of three, a gentle wave from (0, 0) to (60, 0), through (20, 0) and
// (40, 0); bent little enough that the place on it nearest a point up to ten
// from it moves smoothly as the point does.
static hEntity AddWave() {
    return AddCubic({ { 0, 0, 0 }, { 10, 4, 0 }, { 20, 0, 0 },
                      { 40, 0, 0 }, { 50, -4, 0 }, { 60, 0, 0 } });
}

// A closed one through four points round (0, 0), twenty from it.
static hEntity AddLoop() {
    return AddCubic({ { 20, 0, 0 }, { 0, 20, 0 }, { -20, 0, 0 }, { 0, -20, 0 } },
                    /*periodic=*/true);
}

TEST_CASE(made_from_the_menu) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddArch();
    hRequest one = AddLine(Vector::From(14, 30, 0), Vector::From(16, 15, 0)),
             two = AddLine(Vector::From(28, 14, 0), Vector::From(36, 24, 0));

    // Whichever is selected first, the spline is entityA and the line
    // entityB.
    hConstraint first = MakeNormal(one.entity(0), cubic),
                second = MakeNormal(cubic, two.entity(0));
    CHECK_TRUE(first.v != 0);
    CHECK_TRUE(second.v != 0);
    CHECK_TRUE(first.v != second.v);
    for(hConstraint hc : { first, second }) {
        Constraint *c = SK.GetConstraint(hc);
        CHECK_TRUE(c->entityA == cubic);
        CHECK_TRUE(c->workplane == SS.GW.ActiveWorkplane());
        CHECK_TRUE(c->ParamCount() == 1);
    }
    CHECK_TRUE(SK.GetConstraint(first)->entityB == one.entity(0));
    CHECK_TRUE(SK.GetConstraint(second)->entityB == two.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(IsNormal(first));
    CHECK_TRUE(IsNormal(second));
}

// Drawn roughly square to the spline, from a point toward it, the line is made
// square to it where it meets it, near where it was drawn to; which holds the
// line in one way, in the workplane.
TEST_CASE(square_where_it_meets) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddArch();
    hRequest line = AddLine(Vector::From(4, 24, 0), Vector::From(10, 12, 0));
    CHECK_TRUE(Solved());
    int dof = G()->solved.dof;

    hConstraint hc = MakeNormal(line.entity(0), cubic);
    CHECK_TRUE(hc.v != 0);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == dof - 1);
    CHECK_TRUE(IsNormal(hc));
    CHECK_TRUE(Meets(hc).Minus(Vector::From(10, 12, 0)).Magnitude() < 1.5);
    // Turned toward square, not shrunk.
    CHECK_TRUE(Length(line) > 0.9 * sqrt(36.0 + 144.0));
}

// Drawn square to it already, nothing moves: where along the spline starts
// from where the line meets it.
TEST_CASE(already_square) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddArch();
    Entity *e = SK.GetEntity(cubic);
    Vector on = e->CubicAtNum(0.3), along = e->CubicAtNum(0.3, 1);
    Vector out = Vector::From(-along.y, along.x, 0).WithMagnitude(1);
    Vector a = on.Plus(out.ScaledBy(3)), b = on.Plus(out.ScaledBy(25));
    hRequest line = AddLine(a, b);
    hConstraint hc = MakeNormal(cubic, line.entity(0));
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(T(hc), 0.3);
    CHECK_TRUE(Near(PointAt(line.entity(1)), a));
    CHECK_TRUE(Near(PointAt(line.entity(2)), b));
    CHECK_TRUE(IsNormal(hc));
}

// Of the places where a line crosses a spline, the one it starts from is the
// one nearest the line as it's drawn: past its end toward the spline, or
// between its points, or at one of them.
TEST_CASE(meets_it_where_drawn) {
    // From the middle of a closed spline outward, short of it.
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddLoop();
    hRequest line = AddLine(Vector::From(0, 0, 0), Vector::From(12, 2, 0));
    hConstraint hc = MakeNormal(line.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(IsNormal(hc));
    CHECK_TRUE(Meets(hc).x > 15);

    // From outside it, inward, short of its near side.
    CHECK_LOAD("workplane.slvs");
    Empty();
    cubic = AddLoop();
    line = AddLine(Vector::From(-3, 35, 0), Vector::From(-1, 26, 0));
    hc = MakeNormal(line.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(IsNormal(hc));
    CHECK_TRUE(Meets(hc).y > 15);

    // Across a spline, between the line's points.
    CHECK_LOAD("workplane.slvs");
    Empty();
    cubic = AddArch();
    line = AddLine(Vector::From(26, 26, 0), Vector::From(30, 2, 0));
    hc = MakeNormal(cubic, line.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(IsNormal(hc));
    CHECK_TRUE(T(hc) > 0.6 && T(hc) < 0.8);

    // From a point on it, out from it, not quite square to it.
    CHECK_LOAD("workplane.slvs");
    Empty();
    cubic = AddArch();
    Entity *e = SK.GetEntity(cubic);
    Vector on = e->CubicAtNum(0.7), along = e->CubicAtNum(0.7, 1);
    Vector out = Vector::From(-along.y, along.x, 0).WithMagnitude(15)
                     .RotatedAbout(Vector::From(0, 0, 1), 20 * PI / 180);
    line = AddLine(on, on.Plus(out));
    hc = MakeNormal(line.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(IsNormal(hc));
    CHECK_TRUE(fabs(T(hc) - 0.7) < 0.1);
}

// In 3d, to a spline that isn't in a plane, which holds the line in two ways:
// to meet the spline, and to be square to it there; and where along the line
// it meets it is solved for too. Saved, and loaded again, both are where they
// were.
TEST_CASE(free_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    SS.GW.SetWorkplaneFreeIn3d();
    hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 20, 10 }, { 30, 20, -10 }, { 40, 0, 5 } });
    Entity *e = SK.GetEntity(cubic);
    Vector on = e->CubicAtNum(0.4), along = e->CubicAtNum(0.4, 1);
    // Out from it, roughly square to it, passing near it.
    Vector out = Vector::From(0, 0, 1).Cross(along).WithMagnitude(1);
    Vector skew = along.WithMagnitude(0.2).Plus(Vector::From(0, 0, 0.1));
    Vector miss = Vector::From(0.5, -0.5, 0.5);
    hRequest line = AddLine(on.Plus(out.Plus(skew).ScaledBy(20)).Plus(miss),
                            on.Plus(out.ScaledBy(2)).Plus(miss));
    CHECK_TRUE(Solved());
    int dof = G()->solved.dof;

    hConstraint hc = MakeNormal(line.entity(0), cubic);
    CHECK_TRUE(hc.v != 0);
    Constraint *c = SK.GetConstraint(hc);
    CHECK_TRUE(c->workplane == Entity::FREE_IN_3D);
    CHECK_TRUE(c->ParamCount() == 2);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == dof - 2);
    CHECK_TRUE(IsNormal(hc));
    CHECK_TRUE(fabs(T(hc) - 0.4) < 0.1);
    // At s along the line, from its first point to its second.
    auto S = [&]() { return SK.GetParam(SK.GetConstraint(hc)->ParamAt(1))->val; };
    Vector a = PointAt(line.entity(1)), b = PointAt(line.entity(2));
    CHECK_TRUE(Near(Meets(hc), a.Plus(b.Minus(a).ScaledBy(S()))));

    double t = T(hc), s = S();
    Platform::Path path = helper->GetAssetPath(__FILE__, "free_in_3d.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    Platform::RemoveFile(path);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(T(hc), t);
    CHECK_EQ_EPS(S(), s);
    CHECK_TRUE(Near(PointAt(line.entity(1)), a));
    CHECK_TRUE(Near(PointAt(line.entity(2)), b));
}

// In a workplane, to a spline that isn't in it: square to the spline as it's
// projected into the workplane, where it meets the line there.
TEST_CASE(projected_into_the_workplane) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity wrkpl = SS.GW.ActiveWorkplane();
    SS.GW.SetWorkplaneFreeIn3d();
    hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 20, 10 }, { 30, 20, -10 }, { 40, 0, 5 } });
    G()->activeWorkplane = wrkpl;
    hRequest line = AddLine(Vector::From(14, 30, 0), Vector::From(16, 17, 0));
    CHECK_TRUE(Solved());
    int dof = G()->solved.dof;

    hConstraint hc = MakeNormal(line.entity(0), cubic);
    CHECK_TRUE(SK.GetConstraint(hc)->workplane == wrkpl);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == dof - 1);
    CHECK_TRUE(IsNormal(hc));
    // Not square to it in 3d, where it rises out of the workplane.
    Vector along = SK.GetEntity(cubic)->CubicAtNum(T(hc), 1);
    CHECK_TRUE(fabs(along.z) > 1);
}

// Started again from wherever its parameters are, as after a solve that took
// the place far out of its segment, they go back to where the line meets the
// spline, all of them.
TEST_CASE(starts_again_from_anywhere) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddWave();
    hRequest line = AddLine(Vector::From(28, 10, 0), Vector::From(29, 1, 0));
    Lock(line.entity(1));
    PutOn(line.entity(2), cubic);
    hConstraint hc = MakeNormal(cubic, line.entity(0));
    CHECK_TRUE(Solved());
    double t = T(hc);
    for(double from : { 0.2, 2.9, -1.0, 7.0 }) {
        SK.GetParam(SK.GetConstraint(hc)->ParamAt(0))->val = from;
        SK.GetConstraint(hc)->SeedParams();
        CHECK_EQ_EPS(T(hc), t);
    }

    CHECK_LOAD("workplane.slvs");
    Empty();
    SS.GW.SetWorkplaneFreeIn3d();
    cubic = AddCubic({ { 0, 0, 0 }, { 10, 20, 10 }, { 30, 20, -10 }, { 40, 0, 5 } });
    line = AddLine(Vector::From(10, 30, 12), Vector::From(14, 18, 6));
    hc = MakeNormal(line.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(IsNormal(hc));
    t = T(hc);
    double s = SK.GetParam(SK.GetConstraint(hc)->ParamAt(1))->val;
    SK.GetParam(SK.GetConstraint(hc)->ParamAt(0))->val = 0.95;
    SK.GetParam(SK.GetConstraint(hc)->ParamAt(1))->val = -4;
    SK.GetConstraint(hc)->SeedParams();
    CHECK_EQ_EPS(T(hc), t);
    CHECK_EQ_EPS(SK.GetParam(SK.GetConstraint(hc)->ParamAt(1))->val, s);
}

// Along a spline of three segments, a line of a set length from a point that's
// moved along beside it, square to the spline where it meets it, which is
// where the spline is nearest the point: moved a little at a time, and then
// far, in one solve.
TEST_CASE(goes_from_segment_to_segment) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddWave();
    CHECK_TRUE(SK.GetEntity(cubic)->CubicSegments() == 3);
    hRequest line = AddLine(Vector::From(5, 8, 0), Vector::From(6, 3, 0));
    hEntity from = line.entity(1);
    Lock(from);
    Add(Constraint::Type::PT_PT_DISTANCE, from, line.entity(2), Entity::NO_ENTITY, 5);
    hConstraint hc = MakeNormal(line.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(IsNormal(hc));
    CHECK_TRUE(Near(Meets(hc), Nearest(cubic, PointAt(from))));
    CHECK_TRUE(T(hc) < 1);

    for(double x = 10; x <= 50; x += 5) {
        SK.GetEntity(from)->PointForceTo(Vector::From(x, 8, 0));
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(IsNormal(hc));
        CHECK_TRUE(Near(Meets(hc), Nearest(cubic, PointAt(from))));
        CHECK_TRUE(InItsSegment(hc));
    }
    CHECK_TRUE(T(hc) > 2);

    // Across two segments, and back, and across one.
    for(double x : { 8.0, 52.0, 5.0, 30.0, 50.0 }) {
        SK.GetEntity(from)->PointForceTo(Vector::From(x, 8, 0));
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(IsNormal(hc));
        CHECK_TRUE(Near(Meets(hc), Nearest(cubic, PointAt(from))));
        CHECK_TRUE(InItsSegment(hc));
    }
}

// Likewise from a point on a guide, set by its distance from a line across the
// spline at its start, with the line's other end on the spline: changed a
// little at a time, and then far, in one solve.
TEST_CASE(driven_by_a_dimension) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddWave();
    hRequest guide = AddLine(Vector::From(-10, 9, 0), Vector::From(70, 9, 0)),
             across = AddLine(Vector::From(0, -10, 0), Vector::From(0, 20, 0));
    for(hRequest r : { guide, across }) {
        Lock(r.entity(1));
        Lock(r.entity(2));
    }
    hRequest line = AddLine(Vector::From(5, 9, 0), Vector::From(6, 2, 0));
    hEntity from = line.entity(1), foot = line.entity(2);
    Add(Constraint::Type::PT_ON_LINE, from, Entity::NO_ENTITY, guide.entity(0));
    hConstraint x = Add(Constraint::Type::PT_LINE_DISTANCE, from, Entity::NO_ENTITY,
                        across.entity(0));
    SK.GetConstraint(x)->ModifyToSatisfy();
    // Which is signed, in a workplane, by the side of the line it's on.
    double sign = SK.GetConstraint(x)->valA / PointAt(from).x;
    PutOn(foot, cubic);
    hConstraint hc = MakeNormal(cubic, line.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(IsNormal(hc));

    std::vector<double> steps;
    for(double to = 10; to <= 50; to += 5) steps.push_back(to);
    for(double to : { 28.0, 6.0, 30.0 }) steps.push_back(to);
    for(double to : steps) {
        SK.GetConstraint(x)->valA = sign * to;
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(PointAt(from).x, to);
        CHECK_TRUE(IsNormal(hc));
        CHECK_TRUE(Near(PointAt(foot), Nearest(cubic, PointAt(from))));
        CHECK_TRUE(Near(PointAt(foot), Meets(hc)));
        CHECK_TRUE(InItsSegment(hc));
    }
}

// From a point that's dragged along beside the spline, a little at a time,
// with the line's other end left free: which goes on along with it, turned to
// stay square to the spline, and not shrunk to nothing.
TEST_CASE(free_end_follows) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddWave();
    hRequest line = AddLine(Vector::From(5, 8, 0), Vector::From(6, 3, 0));
    hEntity from = line.entity(1);
    Lock(from);
    hConstraint hc = MakeNormal(line.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 1);
    double was = Length(line);
    std::vector<double> steps;
    for(double x = 7; x <= 51; x += 2) steps.push_back(x);
    for(double x = 49; x >= 5; x -= 2) steps.push_back(x);
    for(double x : steps) {
        SK.GetEntity(from)->PointForceTo(Vector::From(x, 8, 0));
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(IsNormal(hc));
        CHECK_TRUE(Near(Meets(hc), Nearest(cubic, PointAt(from))));
        CHECK_TRUE(Length(line) > was / 2 && Length(line) < was * 2);
    }
}

// The shortest distance from a point to a spline: a line from the point,
// square to the spline, with its other end on the spline, which is then where
// the spline is nearest the point; as it's moved, too.
TEST_CASE(shortest_distance_from_a_point) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddWave();
    hRequest line = AddLine(Vector::From(28, 10, 0), Vector::From(31, 2, 0));
    hEntity from = line.entity(1), foot = line.entity(2);
    Lock(from);
    hConstraint on = PutOn(foot, cubic);
    CHECK_TRUE(on.v != 0);
    hConstraint hc = MakeNormal(cubic, line.entity(0));
    CHECK_TRUE(hc.v != 0);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(IsNormal(hc));
    CHECK_TRUE(Near(PointAt(foot), Nearest(cubic, PointAt(from))));
    CHECK_TRUE(Near(PointAt(foot), Meets(hc)));

    for(Vector to : { Vector::From(35, 8, 0), Vector::From(42, 6, 0),
                      Vector::From(22, 9, 0), Vector::From(8, 10, 0),
                      Vector::From(14, -7, 0), Vector::From(33, -9, 0) }) {
        SK.GetEntity(from)->PointForceTo(to);
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(IsNormal(hc));
        CHECK_TRUE(Near(PointAt(foot), Nearest(cubic, to)));
        CHECK_TRUE(Near(PointAt(foot), Meets(hc)));
    }
}

// Round a closed spline, from a point that goes round it, past its start;
// where along it is counted from its start again.
TEST_CASE(round_a_closed_spline) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddLoop();
    int n = SK.GetEntity(cubic)->CubicSegments();
    CHECK_TRUE(n == 4);
    hRequest line = AddLine(Vector::From(35, 2, 0), Vector::From(24, 1, 0));
    hEntity from = line.entity(1);
    Lock(from);
    hConstraint hc = MakeNormal(line.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(IsNormal(hc));

    for(int step = 1; step <= 20; step++) {
        double degrees = step * 25, a = degrees * PI / 180;
        SK.GetEntity(from)->PointForceTo(Vector::From(35 * cos(a), 35 * sin(a), 0));
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(IsNormal(hc));
        // On the side of the spline that the point is.
        CHECK_TRUE(Meets(hc).Dot(Vector::From(cos(a), sin(a), 0)) > 0);
        // Each segment a quarter of the way round, from the first point, and
        // counted from there again once round.
        CHECK_TRUE(T(hc) >= 0 && T(hc) < n);
        CHECK_TRUE(fabs(T(hc) - fmod(degrees / 90, n)) < 0.1);
    }
}

// Saved, and loaded again, the place along the spline is where it was.
TEST_CASE(save_and_load) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddWave();
    hRequest line = AddLine(Vector::From(46, 9, 0), Vector::From(47, -2, 0));
    hConstraint hc = MakeNormal(line.entity(0), cubic);
    CHECK_TRUE(Solved());
    double t = T(hc);
    Vector a = PointAt(line.entity(1)), b = PointAt(line.entity(2));
    CHECK_TRUE(t > 2);

    Platform::Path path = helper->GetAssetPath(__FILE__, "save_and_load.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    Platform::RemoveFile(path);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(T(hc), t);
    CHECK_TRUE(Near(PointAt(line.entity(1)), a));
    CHECK_TRUE(Near(PointAt(line.entity(2)), b));
    CHECK_TRUE(IsNormal(hc));
}

// Drawn as a square corner where the line meets the spline, between the spline
// and the line; which is where it's picked, too.
TEST_CASE(drawn_where_it_meets) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddArch();
    hRequest line = AddLine(Vector::From(4, 24, 0), Vector::From(10, 12, 0));
    hConstraint hc = MakeNormal(line.entity(0), cubic);
    CHECK_TRUE(Solved());

    Camera camera = SS.GW.GetCamera();
    std::vector<Vector> refs;
    SK.GetConstraint(hc)->GetReferencePoints(camera, &refs);
    CHECK_TRUE(refs.size() == 1);
    Vector corner = refs[0].Minus(Meets(hc));
    Vector along = SK.GetEntity(cubic)->CubicAtNum(T(hc), 1).WithMagnitude(1),
           toward = PointAt(line.entity(1)).Minus(Meets(hc)).WithMagnitude(1);
    // As far along the spline as along the line, toward the far end of it.
    CHECK_EQ_EPS(corner.Dot(along) * camera.scale, 12);
    CHECK_EQ_EPS(corner.Dot(toward) * camera.scale, 12);
}
