#include "solvespace.h"

#include "harness.h"

// A point on a cubic spline anywhere along it, at a place along the spline
// that the solver finds: in a workplane, or in 3d; on a spline of one segment,
// or of several, which the place goes on from one to the next of; and round a
// closed one, past its start.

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

// The point put on the spline, as from the menu, with the two selected.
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

// Where along the spline the constraint has the point, and where the spline
// is there.
static double T(hConstraint hc) {
    return SK.GetParam(SK.GetConstraint(hc)->ParamAt(0))->val;
}

static Vector OnCubic(hConstraint hc) {
    Constraint *c = SK.GetConstraint(hc);
    return SK.GetEntity(c->entityA)->CubicAtNum(T(hc));
}

TEST_CASE(on_one_segment) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 20, 0 }, { 30, 20, 0 }, { 40, 0, 0 } });
    hEntity p = AddPoint(Vector::From(21, 18, 0));
    CHECK_TRUE(Solved());
    int dof = G()->solved.dof;

    hConstraint hc = PutOn(p, cubic);
    CHECK_TRUE(hc.v != 0);
    CHECK_TRUE(Solved());
    // Only along it, in the workplane.
    CHECK_TRUE(G()->solved.dof == dof - 1);
    CHECK_TRUE(Near(PointAt(p), OnCubic(hc)));
    CHECK_TRUE(T(hc) > 0.4 && T(hc) < 0.6);
}

// Put on the spline where it already is, it doesn't move: where along the
// spline starts from where it's nearest.
TEST_CASE(starts_where_nearest) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 20, 0 }, { 30, 20, 0 }, { 40, 0, 0 } });
    Vector on = SK.GetEntity(cubic)->CubicAtNum(0.3);
    hEntity p = AddPoint(on);
    hConstraint hc = PutOn(p, cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(p), on));
    CHECK_EQ_EPS(T(hc), 0.3);
}

// Along a spline of three segments: moved far, in one solve, the place goes
// on from the segment that it was in to the one that it's in now.
TEST_CASE(goes_from_segment_to_segment) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 8, 0 }, { 20, 0, 0 },
                               { 40, 0, 0 }, { 50, -8, 0 }, { 60, 0, 0 } });
    CHECK_TRUE(SK.GetEntity(cubic)->CubicSegments() == 3);
    hEntity p = AddPoint(Vector::From(5, 2, 0));
    hConstraint hc = PutOn(p, cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(T(hc) < 1);

    // Its distance from a fixed line across the spline at its start.
    hRequest across = AddLine(Vector::From(0, -10, 0), Vector::From(0, 10, 0));
    Lock(across.entity(1));
    Lock(across.entity(2));
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = Constraint::Type::PT_LINE_DISTANCE;
    c.ptA = p;
    c.entityA = across.entity(0);
    hConstraint x = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    SK.GetConstraint(x)->ModifyToSatisfy();
    // Which is signed, in a workplane, by the side of the line it's on.
    double sign = SK.GetConstraint(x)->valA / PointAt(p).x;
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);

    for(double to : { 55.0, 30.0, 12.0, 50.0, 3.0 }) {
        SK.GetConstraint(x)->valA = sign * to;
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(PointAt(p).x, to);
        CHECK_TRUE(Near(PointAt(p), OnCubic(hc)));
        // On the spline itself, not on a segment carried on past its end.
        int k = SK.GetEntity(cubic)->CubicSegmentAt(T(hc));
        CHECK_TRUE(T(hc) >= k && T(hc) <= k + 1);
    }
}

// Just where two segments meet, which is where either of them would put it.
TEST_CASE(where_segments_meet) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 8, 0 }, { 20, 0, 0 },
                               { 40, 0, 0 }, { 50, -8, 0 }, { 60, 0, 0 } });
    hEntity p = AddPoint(Vector::From(19, 1, 0));
    hConstraint hc = PutOn(p, cubic);
    hRequest across = AddLine(Vector::From(0, -10, 0), Vector::From(0, 10, 0));
    Lock(across.entity(1));
    Lock(across.entity(2));
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = Constraint::Type::PT_LINE_DISTANCE;
    c.ptA = p;
    c.entityA = across.entity(0);
    hConstraint x = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    SK.GetConstraint(x)->ModifyToSatisfy();
    double sign = SK.GetConstraint(x)->valA / PointAt(p).x;

    for(double to : { 20.0, 20 + 1e-9, 20 - 1e-9, 40.0, 40 - 1e-12, 20.0 }) {
        SK.GetConstraint(x)->valA = sign * to;
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(Near(PointAt(p), Vector::From(to, 0, 0)));
        CHECK_TRUE(Near(PointAt(p), OnCubic(hc)));
    }
}

// Round a closed spline, past its start, where along it is counted from its
// start again.
TEST_CASE(round_a_closed_spline) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddCubic({ { 20, 0, 0 }, { 0, 20, 0 }, { -20, 0, 0 }, { 0, -20, 0 } },
                             /*periodic=*/true);
    int n = SK.GetEntity(cubic)->CubicSegments();
    CHECK_TRUE(n == 4);
    hEntity p = AddPoint(Vector::From(19, 3, 0));
    hConstraint hc = PutOn(p, cubic);
    CHECK_TRUE(Solved());

    // On a line from the middle, which turns about it, held at its ends.
    hRequest spoke = AddLine(Vector::From(0, 0, 0), Vector::From(30, 0, 0));
    Lock(spoke.entity(1));
    Lock(spoke.entity(2));
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = Constraint::Type::PT_ON_LINE;
    c.ptA = p;
    c.entityA = spoke.entity(0);
    Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    Regenerate();
    CHECK_TRUE(Solved());

    for(int step = 1; step <= 20; step++) {
        double degrees = step * 25, a = degrees * PI / 180;
        SK.GetEntity(spoke.entity(2))->PointForceTo(Vector::From(30 * cos(a), 30 * sin(a), 0));
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(Near(PointAt(p), OnCubic(hc)));
        // On the side of the middle that the line points to.
        CHECK_TRUE(PointAt(p).Dot(Vector::From(cos(a), sin(a), 0)) > 0);
        // Each segment a quarter of the way round, from the first point, and
        // counted from there again once round.
        CHECK_TRUE(T(hc) >= 0 && T(hc) < n);
        CHECK_TRUE(fabs(T(hc) - fmod(degrees / 90, n)) < 0.1);
    }
}

// In 3d, on a spline that isn't in a plane, which holds the point in two
// ways, not one.
TEST_CASE(free_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    SS.GW.SetWorkplaneFreeIn3d();
    hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 20, 10 }, { 30, 20, -10 }, { 40, 0, 5 } });
    hEntity p = AddPoint(Vector::From(20, 18, 3));
    CHECK_TRUE(Solved());
    int dof = G()->solved.dof;

    hConstraint hc = PutOn(p, cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(SK.GetConstraint(hc)->workplane == Entity::FREE_IN_3D);
    CHECK_TRUE(G()->solved.dof == dof - 2);
    CHECK_TRUE(Near(PointAt(p), OnCubic(hc)));
}

// Saved, and loaded again, the place along the spline is where it was.
TEST_CASE(save_and_load) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 8, 0 }, { 20, 0, 0 },
                               { 40, 0, 0 }, { 50, -8, 0 }, { 60, 0, 0 } });
    hEntity p = AddPoint(Vector::From(45, -3, 0));
    hConstraint hc = PutOn(p, cubic);
    CHECK_TRUE(Solved());
    double t = T(hc);
    Vector at = PointAt(p);
    CHECK_TRUE(t > 2);

    Platform::Path path = helper->GetAssetPath(__FILE__, "save_and_load.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    Platform::RemoveFile(path);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(T(hc), t);
    CHECK_TRUE(Near(PointAt(p), at));
}

// Each of a constraint's parameters is its own, and tells which constraint
// it's of; those of a constraint that has only one are as they always were.
TEST_CASE(parameter_handles) {
    for(uint32_t v : { 1u, 2u, 3u, 1000u, 0x3ffffffu }) {
        hConstraint hc = { v }, next = { v + 1 };
        CHECK_TRUE(hc.param(0).v == (v | 0x40000000));
        for(int i = 0; i < 9; i++) {
            CHECK_TRUE(ConstraintOfParam(hc.param(i)).v == v);
            for(int j = 0; j < 9; j++) {
                CHECK_TRUE(hc.param(i).v != next.param(j).v);
            }
        }
    }
    CHECK_TRUE(ConstraintOfParam(hRequest{ 5 }.param(0)).v == 0);
}
