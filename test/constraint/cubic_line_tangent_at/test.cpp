#include "solvespace.h"

#include "harness.h"

// A line tangent to a cubic spline anywhere along it, where it touches it, at
// a place along the spline that the solver finds; the line goes on past its
// ends, as for the other constraints on lines. In a workplane, or in 3d; on a
// spline of one segment, or of several, which the place goes on from one to
// the next of, as the line turns; round a closed one, past its start; and
// from a line drawn near where it's to touch, even across the spline.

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

// A spline with these points, in order, held where they are unless it's to be
// left free: for one that's not closed, its start, the handle after that, any
// that it goes through, the handle before its end, and its end; for one that
// is, those it goes through.
static hEntity AddCubic(std::vector<Vector> points, bool periodic = false,
                        bool locked = true) {
    hRequest hr = SS.GW.AddRequest(periodic ? Request::Type::CUBIC_PERIODIC :
                                              Request::Type::CUBIC,
                                   /*rememberForUndo=*/false);
    SK.GetRequest(hr)->extraPoints = (int)points.size() - (periodic ? 3 : 4);
    Regenerate();
    for(size_t i = 0; i < points.size(); i++) {
        SK.GetEntity(hr.entity(1 + (int)i))->PointForceTo(points[i]);
    }
    if(locked) {
        for(size_t i = 0; i < points.size(); i++) Lock(hr.entity(1 + (int)i));
    }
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

static Vector Polar(double r, double degrees) {
    return Vector::From(r * cos(degrees * PI / 180), r * sin(degrees * PI / 180), 0);
}

// Where along a circle about the origin, in degrees.
static double Bearing(Vector p) {
    return atan2(p.y, p.x) * 180 / PI;
}

// A spline of four segments, through points on a circle about the origin of
// radius 50, over its top from 150 degrees round to 30, with handles along the
// circle at its ends: so it turns as it goes from running up at 60 degrees to
// running down at 60, by about 30 in each segment. And, to be out of a plane,
// rising so much from its start to its end, if it's to; or to be out of the
// workplane, turned so many degrees about the x axis.
static hEntity AddArch(double rise = 0, double turn = 0) {
    double handle = (4.0 / 3) * tan(PI / 24) * 50,
           c = cos(turn * PI / 180), s = sin(turn * PI / 180);
    auto on = [&](double degrees) {
        return Polar(50, degrees).Plus(Vector::From(0, 0, rise * (150 - degrees) / 120));
    };
    Vector startAlong  = Polar(handle, 60).Plus(Vector::From(0, 0, rise / 12)),
           finishAlong = Polar(handle, -60).Plus(Vector::From(0, 0, rise / 12));
    std::vector<Vector> points = { on(150), on(150).Plus(startAlong), on(120), on(90),
                                   on(60), on(30).Minus(finishAlong), on(30) };
    for(Vector &p : points) p = Vector::From(p.x, p.y * c - p.z * s, p.y * s + p.z * c);
    return AddCubic(points);
}

// The line made tangent to the spline, as from the menu, with the two
// selected in this order.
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
        if(c.type == Constraint::Type::CUBIC_LINE_TANGENT_AT) made = c.h;
    }
    return made;
}

// A constraint as if from the menu, but without the selection: with its value
// what's measured now, if it has one.
static hConstraint Add(Constraint::Type type, hEntity ptA, hEntity ptB,
                       hEntity entityA, hEntity entityB) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = type;
    c.ptA = ptA;
    c.ptB = ptB;
    c.entityA = entityA;
    c.entityB = entityB;
    hConstraint hc = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    if(SK.GetConstraint(hc)->HasLabel()) SK.GetConstraint(hc)->ModifyToSatisfy();
    Regenerate();
    return hc;
}

// A line of the length it is.
static hConstraint Length(hRequest line) {
    return Add(Constraint::Type::PT_PT_DISTANCE, line.entity(1), line.entity(2),
               Entity::NO_ENTITY, Entity::NO_ENTITY);
}

// Where along the spline the line touches it, as the constraint has it; and
// in which segment, and where the spline is there.
static double T(hConstraint hc) {
    return SK.GetParam(SK.GetConstraint(hc)->ParamAt(0))->val;
}

static int Segment(hConstraint hc) {
    return SK.GetEntity(SK.GetConstraint(hc)->entityA)->CubicSegmentAt(T(hc));
}

static Vector Contact(hConstraint hc) {
    return SK.GetEntity(SK.GetConstraint(hc)->entityA)->CubicAtNum(T(hc));
}

// Whether the line touches the spline where the constraint says, as seen in
// its workplane if it has one: the spline's point there on the line, taken as
// going on past its ends, and the spline's tangent there along the line, each
// as near as can be told.
static bool Touches(hConstraint hc) {
    Constraint *c = SK.GetConstraint(hc);
    Entity *cubic = SK.GetEntity(c->entityA), *line = SK.GetEntity(c->entityB);
    Vector a = PointAt(line->point[0]), b = PointAt(line->point[1]),
           p = cubic->CubicAtNum(T(hc)), along = cubic->CubicAtNum(T(hc), 1);
    if(c->workplane != Entity::FREE_IN_3D) {
        a = a.ProjectInto(c->workplane);
        b = b.ProjectInto(c->workplane);
        p = p.ProjectInto(c->workplane);
        along = along.ProjectVectorInto(c->workplane);
    }
    Vector dn = b.Minus(a).WithMagnitude(1);
    double off = p.Minus(a).Cross(dn).Magnitude(),
           across = along.Cross(dn).Magnitude() / along.Magnitude();
    return off < 1e-6 && across < 1e-6;
}

// Made from the menu, as parallel, with a line and a spline that share no end:
// tangent anywhere along it.
TEST_CASE(made_from_the_menu) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 20, 0 }, { 30, 20, 0 }, { 40, 0, 0 } });
    hRequest line = AddLine(Vector::From(5, 16, 0), Vector::From(35, 16, 0));

    // The spline first, whichever is selected first.
    for(bool lineFirst : { false, true }) {
        hConstraint hc = lineFirst ? MakeTangent(line.entity(0), cubic) :
                                     MakeTangent(cubic, line.entity(0));
        CHECK_TRUE(hc.v != 0);
        Constraint *c = SK.GetConstraint(hc);
        CHECK_TRUE(c->entityA == cubic);
        CHECK_TRUE(c->entityB == line.entity(0));
        CHECK_TRUE(c->workplane == SS.GW.ActiveWorkplane());
        CHECK_TRUE(Solved());
        CHECK_TRUE(Touches(hc));
        // At the top, half way along, where it runs level.
        CHECK_EQ_EPS(T(hc), 0.5);
        CHECK_TRUE(Near(Contact(hc), Vector::From(20, 15, 0)));

        SK.constraint.RemoveById(hc);
        SK.GetEntity(line.entity(1))->PointForceTo(Vector::From(5, 16, 0));
        SK.GetEntity(line.entity(2))->PointForceTo(Vector::From(35, 16, 0));
        Regenerate();
    }
}

// Drawn near the spline, and nearly along it there, the line moves only a
// little, to touch it between its ends, near where the spline runs as the
// line was drawn.
TEST_CASE(touches_where_drawn) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddArch();
    // Near 70 degrees round the arch, where it runs down at 20 degrees; a
    // little out from it, and a little steeper, as it runs at 66.
    Vector at = Polar(52, 70), along = Polar(1, -24);
    Vector a = at.Minus(along.ScaledBy(15)), b = at.Plus(along.ScaledBy(15));
    hRequest line = AddLine(a, b);
    hConstraint hc = MakeTangent(cubic, line.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hc));
    CHECK_TRUE(Segment(hc) == 2);
    CHECK_TRUE(fabs(Bearing(Contact(hc)) - 66) < 5);
    Vector na = PointAt(line.entity(1)), nb = PointAt(line.entity(2));
    double where = Contact(hc).Minus(na).Dot(nb.Minus(na)) / nb.Minus(na).MagSquared();
    CHECK_TRUE(where > 0 && where < 1);
    CHECK_TRUE(na.Minus(a).Magnitude() < 3);
    CHECK_TRUE(nb.Minus(b).Magnitude() < 3);
}

// Drawn where it already touches, it doesn't move.
TEST_CASE(starts_where_it_touches) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddArch();
    Vector at = SK.GetEntity(cubic)->CubicAtNum(1.3),
           along = SK.GetEntity(cubic)->CubicAtNum(1.3, 1).WithMagnitude(1);
    Vector a = at.Minus(along.ScaledBy(10)), b = at.Plus(along.ScaledBy(25));
    hRequest line = AddLine(a, b);
    hConstraint hc = MakeTangent(cubic, line.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hc));
    CHECK_EQ_EPS(T(hc), 1.3);
    CHECK_TRUE(Near(PointAt(line.entity(1)), a));
    CHECK_TRUE(Near(PointAt(line.entity(2)), b));
}

// Drawn across the spline near where it's to touch it, cutting off a little
// of it, the line touches it between where it crossed it, not where it did.
TEST_CASE(drawn_across_the_spline) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddArch();
    // Level, just below the top, so across the arch about 10 either side.
    hRequest level = AddLine(Vector::From(-25, 49, 0), Vector::From(25, 49, 0));
    hConstraint hc = MakeTangent(level.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hc));
    CHECK_TRUE(fabs(Contact(hc).x) < 1);
    CHECK_TRUE(fabs(T(hc) - 2) < 0.05);

    // And at a slant, across the arch near where it runs at that slant, drawn
    // the other way to it, from its right.
    Vector at = Polar(49, 115), along = Polar(1, 25);
    hRequest slant = AddLine(at.Plus(along.ScaledBy(30)), at.Minus(along.ScaledBy(30)));
    hConstraint hs = MakeTangent(cubic, slant.entity(0));
    CHECK_TRUE(hs.v != hc.v);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hs));
    CHECK_TRUE(Segment(hs) == 1);
    CHECK_TRUE(fabs(Bearing(Contact(hs)) - 115) < 5);
}

// Of the places along a wavy spline where it runs the way the line does, the
// line touches the one it's drawn near: the lower crest, not the higher one
// that the line, going on past its ends, crosses; or the trough between.
TEST_CASE(touches_the_crest_it_is_drawn_near) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddCubic({ { 0, 0, 0 }, { 5, 10, 0 }, { 15, 12, 0 }, { 30, 2, 0 },
                               { 45, 7, 0 }, { 55, 5, 0 }, { 60, 0, 0 } });
    CHECK_TRUE(SK.GetEntity(cubic)->CubicSegments() == 4);
    hRequest low = AddLine(Vector::From(36, 8.5, 0), Vector::From(54, 8.5, 0));
    hConstraint hl = MakeTangent(low.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hl));
    CHECK_TRUE(Contact(hl).x > 35 && Contact(hl).x < 55);
    CHECK_TRUE(fabs(Contact(hl).y - 8.5) < 2);

    hRequest high = AddLine(Vector::From(5, 13.5, 0), Vector::From(25, 13.5, 0));
    hConstraint hh = MakeTangent(high.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hh));
    CHECK_TRUE(Touches(hl));
    CHECK_TRUE(Contact(hh).x > 5 && Contact(hh).x < 25);
    CHECK_TRUE(fabs(Contact(hh).y - 13.5) < 2);

    // And drawn level across the side of the higher crest, below it, the line
    // touches that near its top, turned only a little; not on its side,
    // turned to run down it.
    hRequest side = AddLine(Vector::From(10, 8.5, 0), Vector::From(30, 8.5, 0));
    hConstraint hs = MakeTangent(side.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hs));
    CHECK_TRUE(Contact(hs).y > 12);
    Vector d = PointAt(side.entity(2)).Minus(PointAt(side.entity(1)));
    CHECK_TRUE(fabs(d.y) < 0.3 * fabs(d.x));
}

// Made in a workplane, with a spline that isn't in it, the line touches the
// spline as it's seen in the workplane, though not in 3d.
TEST_CASE(projected_into_the_workplane) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity wrkpl = SS.GW.ActiveWorkplane();
    SS.GW.SetWorkplaneFreeIn3d();
    hEntity cubic = AddArch(/*rise=*/0, /*turn=*/60);
    SK.GetGroup(SS.GW.activeGroup)->activeWorkplane = wrkpl;
    // Along the arch as seen in the workplane, a little out from it, where
    // its tangent there runs quite another way in 3d.
    Entity *e = SK.GetEntity(cubic);
    Vector at = e->CubicAtNum(3.4).ProjectInto(wrkpl),
           along = e->CubicAtNum(3.4, 1).ProjectVectorInto(wrkpl).WithMagnitude(1),
           out = along.Cross(Vector::From(0, 0, -1));
    CHECK_TRUE(e->CubicAtNum(3.4, 1).WithMagnitude(1).Dot(along) < 0.9);
    hRequest line = AddLine(at.Plus(out).Minus(along.ScaledBy(15)),
                            at.Plus(out).Plus(along.ScaledBy(15)));
    hConstraint hc = MakeTangent(cubic, line.entity(0));
    CHECK_TRUE(SK.GetConstraint(hc)->workplane == wrkpl);
    CHECK_TRUE(SK.GetConstraint(hc)->ParamCount() == 1);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 3);
    CHECK_TRUE(Touches(hc));
    CHECK_TRUE(fabs(T(hc) - 3.4) < 0.01);
    CHECK_TRUE(fabs(Contact(hc).z) > 10);
    // And started again from elsewhere, it's found where it was, from the
    // arch as seen in the workplane.
    double t = T(hc);
    SK.GetParam(SK.GetConstraint(hc)->ParamAt(0))->val = 0.5;
    SK.GetConstraint(hc)->SeedParams();
    CHECK_EQ_EPS(T(hc), t);
}

// In a workplane, the line touching the spline takes it one way to move,
// along it; whether the spline is held or not.
TEST_CASE(dof_in_a_workplane) {
    for(bool locked : { true, false }) {
        CHECK_LOAD("workplane.slvs");
        Empty();
        hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 20, 0 }, { 30, 20, 0 }, { 40, 0, 0 } },
                                 /*periodic=*/false, locked);
        hRequest line = AddLine(Vector::From(0, 17, 0), Vector::From(30, 14, 0));
        CHECK_TRUE(Solved());
        int dof = G()->solved.dof;
        CHECK_TRUE(dof == (locked ? 4 : 12));

        hConstraint hc = MakeTangent(cubic, line.entity(0));
        CHECK_TRUE(Solved());
        CHECK_TRUE(G()->solved.dof == dof - 1);
        CHECK_TRUE(Touches(hc));
    }
}

// In 3d, on a spline that isn't in a plane, the line touching it takes it
// three ways to move: of the four of a line going on past its ends, all but
// where along the spline it touches.
TEST_CASE(free_in_3d) {
    for(bool locked : { true, false }) {
        CHECK_LOAD("workplane.slvs");
        Empty();
        SS.GW.SetWorkplaneFreeIn3d();
        hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 20, 10 }, { 30, 20, -10 }, { 40, 0, 5 } },
                                 /*periodic=*/false, locked);
        // Near where the spline is half way along, nearly along it there.
        Vector at = SK.GetEntity(cubic)->CubicAtNum(0.5),
               along = SK.GetEntity(cubic)->CubicAtNum(0.5, 1).WithMagnitude(1);
        Vector off = Vector::From(0.4, -0.6, 0.5), turn = Vector::From(0, 0.05, 0.05);
        hRequest line = AddLine(at.Plus(off).Minus(along.ScaledBy(12)),
                                at.Plus(off).Plus(along.Plus(turn).ScaledBy(12)));
        CHECK_TRUE(Solved());
        int dof = G()->solved.dof;
        CHECK_TRUE(dof == (locked ? 6 : 18));

        hConstraint hc = MakeTangent(line.entity(0), cubic);
        CHECK_TRUE(Solved());
        CHECK_TRUE(SK.GetConstraint(hc)->workplane == Entity::FREE_IN_3D);
        CHECK_TRUE(SK.GetConstraint(hc)->ParamCount() == 3);
        CHECK_TRUE(G()->solved.dof == dof - 3);
        CHECK_TRUE(Touches(hc));
        CHECK_TRUE(fabs(T(hc) - 0.5) < 0.1);
    }
}

// A line of a given length, turned about one end, held, as that's moved round
// the arch, rolls along it, from segment to segment, as it's moved a little
// at a time, or all at once.
TEST_CASE(rolls_as_its_end_moves) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddArch();
    // From 100 out from the middle of the circle, a line tangent to it is
    // so 60 degrees round from there; this one goes on past where it touches.
    Vector pivot = Polar(100, -25), touch = Polar(50, 35);
    hRequest line = AddLine(touch.Plus(touch.Minus(pivot).ScaledBy(0.3)), pivot);
    Lock(line.entity(2));
    Length(line);
    hConstraint hc = MakeTangent(cubic, line.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(Touches(hc));
    CHECK_TRUE(Segment(hc) == 3);

    // Each segment it touches in, one bit each.
    int visited = 0;
    for(double degrees = -15; degrees <= 85; degrees += 10) {
        SK.GetEntity(line.entity(2))->PointForceTo(Polar(100, degrees));
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(Touches(hc));
        CHECK_TRUE(fabs(Bearing(Contact(hc)) - (degrees + 60)) < 2);
        visited |= 1 << Segment(hc);
    }
    CHECK_TRUE(visited == 0xf);
    CHECK_TRUE(Segment(hc) == 0);

    // And back again, all at once.
    SK.GetEntity(line.entity(2))->PointForceTo(Polar(100, -25));
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hc));
    CHECK_TRUE(Segment(hc) == 3);
    CHECK_TRUE(fabs(Bearing(Contact(hc)) - 35) < 2);
}

// At an angle to a line held upright, the line touches the arch where the arch
// runs at that angle; and as the angle is changed, a little at a time or all
// at once, it rolls along it, from segment to segment.
TEST_CASE(rolls_as_its_angle_changes) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddArch();
    hRequest upright = AddLine(Vector::From(0, -80, 0), Vector::From(0, -60, 0));
    Lock(upright.entity(1));
    Lock(upright.entity(2));
    // Near where the arch runs up at 50 degrees, at 140 round it.
    Vector at = Polar(51, 140), along = Polar(1, 50);
    hRequest line = AddLine(at.Minus(along.ScaledBy(20)), at.Plus(along.ScaledBy(20)));
    hConstraint hc = MakeTangent(cubic, line.entity(0));
    hConstraint angle = Add(Constraint::Type::ANGLE, Entity::NO_ENTITY, Entity::NO_ENTITY,
                            line.entity(0), upright.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 2);
    CHECK_TRUE(Touches(hc));
    CHECK_TRUE(Segment(hc) == 0);
    double from = SK.GetConstraint(angle)->valA;

    // Where the arch is tangent to the line, as seen by how the line runs.
    auto expected = [&]() {
        Entity *ln = SK.GetEntity(line.entity(0));
        Vector d = PointAt(ln->point[1]).Minus(PointAt(ln->point[0]));
        double degrees = atan2(d.y, d.x) * 180 / PI;
        // Round the arch, square to the line, on the outside.
        double normal = degrees + 90;
        while(normal > 180) normal -= 180;
        while(normal < 0) normal += 180;
        return normal;
    };

    // Each segment it touches in, one bit each.
    int visited = 0;
    for(int step = 1; step <= 10; step++) {
        SK.GetConstraint(angle)->valA = from + step * 10;
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(Touches(hc));
        CHECK_TRUE(fabs(Bearing(Contact(hc)) - expected()) < 2);
        visited |= 1 << Segment(hc);
    }
    CHECK_TRUE(visited == 0xf);
    CHECK_TRUE(Segment(hc) == 3);

    // And back again, to where the first step had it, all at once: past
    // where each segment meets the next.
    SK.GetConstraint(angle)->valA = from + 10;
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hc));
    CHECK_TRUE(Segment(hc) == 0);
    CHECK_TRUE(fabs(Bearing(Contact(hc)) - 130) < 2);
}

// Likewise in 3d, on an arch that rises as it goes, so isn't in a plane.
TEST_CASE(rolls_as_its_angle_changes_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    SS.GW.SetWorkplaneFreeIn3d();
    hEntity cubic = AddArch(/*rise=*/20);
    hRequest upright = AddLine(Vector::From(0, -80, 0), Vector::From(0, -60, 0));
    Lock(upright.entity(1));
    Lock(upright.entity(2));
    // Near where it's a third of the way along its first segment, a little
    // off it, and turned a little from along it.
    Vector at = SK.GetEntity(cubic)->CubicAtNum(0.3),
           along = SK.GetEntity(cubic)->CubicAtNum(0.3, 1).WithMagnitude(1);
    Vector off = Vector::From(-0.5, 0.8, 0.3), turn = Vector::From(0.03, 0, -0.04);
    hRequest line = AddLine(at.Plus(off).Minus(along.ScaledBy(20)),
                            at.Plus(off).Plus(along.Plus(turn).ScaledBy(20)));
    hConstraint hc = MakeTangent(cubic, line.entity(0));
    hConstraint angle = Add(Constraint::Type::ANGLE, Entity::NO_ENTITY, Entity::NO_ENTITY,
                            line.entity(0), upright.entity(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 2);
    CHECK_TRUE(Touches(hc));
    CHECK_TRUE(Segment(hc) == 0);
    double from = SK.GetConstraint(angle)->valA, first = 0;

    // Each segment it touches in, one bit each.
    int visited = 0;
    for(int step = 1; step <= 10; step++) {
        SK.GetConstraint(angle)->valA = from + step * 10;
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(Touches(hc));
        visited |= 1 << Segment(hc);
        if(step == 1) first = T(hc);
    }
    CHECK_TRUE(visited == 0xf);
    CHECK_TRUE(Segment(hc) == 3);

    // And back again, to where the first step had it, all at once.
    SK.GetConstraint(angle)->valA = from + 10;
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(Touches(hc));
    CHECK_TRUE(Segment(hc) == 0);
    CHECK_EQ_EPS(T(hc), first);
}

// Round a closed spline, as a line of a given length is turned about an end
// held away from it, it rolls on round past where the spline starts, where
// along it counted from its start again.
TEST_CASE(rolls_round_a_closed_spline) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hEntity cubic = AddCubic({ { 20, 0, 0 }, { 0, 20, 0 }, { -20, 0, 0 }, { 0, -20, 0 } },
                             /*periodic=*/true);
    int n = SK.GetEntity(cubic)->CubicSegments();
    CHECK_TRUE(n == 4);
    // From 40 out from the middle, a line tangent to the circle through the
    // spline's points is so 60 degrees round from there; this one is drawn
    // near that, and goes on past where it touches.
    hRequest line = AddLine(Polar(25, 70), Polar(40, 0));
    Lock(line.entity(2));
    Length(line);
    hConstraint hc = MakeTangent(line.entity(0), cubic);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(Touches(hc));

    for(int step = 1; step <= 20; step++) {
        double degrees = step * 25;
        SK.GetEntity(line.entity(2))->PointForceTo(Polar(40, degrees));
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(Touches(hc));
        CHECK_TRUE(T(hc) >= 0 && T(hc) < n);
        double expected = fmod(degrees + 60, 360), bearing = Bearing(Contact(hc));
        if(bearing < 0) bearing += 360;
        double miss = fabs(bearing - expected);
        CHECK_TRUE(min(miss, 360 - miss) < 8);
    }
}

// Started again from wherever its parameters are, as after a solve that took
// the place far out of its segment, it finds where the line touches the
// spline again; and in 3d, each of its other parameters too.
TEST_CASE(seeded_from_anywhere) {
    for(bool in3d : { false, true }) {
        CHECK_LOAD("workplane.slvs");
        Empty();
        if(in3d) SS.GW.SetWorkplaneFreeIn3d();
        hEntity cubic = AddArch(in3d ? 20 : 0);
        Vector at = SK.GetEntity(cubic)->CubicAtNum(2.6),
               along = SK.GetEntity(cubic)->CubicAtNum(2.6, 1).WithMagnitude(1);
        hRequest line = AddLine(at.Minus(along.ScaledBy(10)), at.Plus(along.ScaledBy(20)));
        hConstraint hc = MakeTangent(cubic, line.entity(0));
        CHECK_TRUE(Solved());
        CHECK_TRUE(Touches(hc));
        CHECK_EQ_EPS(T(hc), 2.6);
        Constraint *c = SK.GetConstraint(hc);
        CHECK_TRUE(c->ParamCount() == (in3d ? 3 : 1));
        std::vector<double> was;
        for(int i = 0; i < c->ParamCount(); i++) was.push_back(SK.GetParam(c->ParamAt(i))->val);

        for(double t : { 0.1, 1.5, 3.9, -2.0, 7.0 }) {
            for(int i = 0; i < c->ParamCount(); i++) {
                SK.GetParam(c->ParamAt(i))->val = (i == 0) ? t : -5;
            }
            c->SeedParams();
            for(int i = 0; i < c->ParamCount(); i++) {
                CHECK_EQ_EPS(SK.GetParam(c->ParamAt(i))->val, was[i]);
            }
        }
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(Touches(hc));
        CHECK_EQ_EPS(T(hc), 2.6);
    }
}

// Saved, and loaded again, the line touches the spline where it did; in a
// workplane, and in 3d, with its other parameters too.
TEST_CASE(save_and_load) {
    for(bool in3d : { false, true }) {
        CHECK_LOAD("workplane.slvs");
        Empty();
        if(in3d) SS.GW.SetWorkplaneFreeIn3d();
        hEntity cubic = AddArch();
        Vector at = Polar(52, 75), along = Polar(1, -12);
        if(in3d) at.z = 0.5;
        hRequest line = AddLine(at.Minus(along.ScaledBy(10)), at.Plus(along.ScaledBy(20)));
        hConstraint hc = MakeTangent(cubic, line.entity(0));
        CHECK_TRUE(Solved());
        CHECK_TRUE(Touches(hc));
        Constraint *c = SK.GetConstraint(hc);
        std::vector<double> was;
        for(int i = 0; i < c->ParamCount(); i++) was.push_back(SK.GetParam(c->ParamAt(i))->val);
        CHECK_TRUE(was.size() == (in3d ? 3u : 1u));
        Vector a = PointAt(line.entity(1)), b = PointAt(line.entity(2));

        Platform::Path path = helper->GetAssetPath(__FILE__, "save_and_load.slvs", "out");
        CHECK_TRUE(SS.SaveToFile(path));
        CHECK_TRUE(SS.LoadFromFile(path));
        SS.AfterNewFile();
        Platform::RemoveFile(path);
        CHECK_TRUE(Solved());
        c = SK.GetConstraint(hc);
        CHECK_TRUE(c->type == Constraint::Type::CUBIC_LINE_TANGENT_AT);
        for(int i = 0; i < c->ParamCount(); i++) {
            CHECK_EQ_EPS(SK.GetParam(c->ParamAt(i))->val, was[i]);
        }
        CHECK_TRUE(Near(PointAt(line.entity(1)), a));
        CHECK_TRUE(Near(PointAt(line.entity(2)), b));
        CHECK_TRUE(Touches(hc));
    }
}

// A line from an end of the spline is tangent to it there, as before, not
// anywhere along it.
TEST_CASE(from_an_end_is_tangent_there) {
    for(bool atFinish : { false, true }) {
        CHECK_LOAD("workplane.slvs");
        Empty();
        hEntity cubic = AddCubic({ { 0, 0, 0 }, { 10, 20, 0 }, { 30, 20, 0 }, { 40, 0, 0 } });
        Vector end = atFinish ? Vector::From(40, 0, 0) : Vector::From(0, 0, 0);
        hRequest line = AddLine(end.Plus(Vector::From(atFinish ? 10 : -10, -15, 0)), end);
        StubUndoMenus();
        SS.GW.ClearSelection();
        SS.GW.MakeSelected(line.entity(0));
        SS.GW.MakeSelected(cubic);
        Constraint::MenuConstrain(Command::PARALLEL);
        SS.GW.ClearSelection();
        Regenerate();
        int made = 0;
        for(Constraint &c : SK.constraint) {
            CHECK_TRUE(c.type != Constraint::Type::CUBIC_LINE_TANGENT_AT);
            if(c.type != Constraint::Type::CUBIC_LINE_TANGENT) continue;
            made++;
            CHECK_TRUE(c.entityA == cubic);
            CHECK_TRUE(c.entityB == line.entity(0));
            CHECK_TRUE(c.other == atFinish);
        }
        CHECK_TRUE(made == 1);
        CHECK_TRUE(Solved());
    }
}
