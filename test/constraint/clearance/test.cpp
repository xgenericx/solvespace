#include "solvespace.h"

#include "harness.h"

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

static void Regenerate() {
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static void Empty() {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    Regenerate();
}

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

static hRequest AddCircle(Vector center, double radius) {
    hRequest hr = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(center);
    SK.GetEntity(hr.entity(32))->NormalForceTo(Quaternion::From(SS.GW.projRight, SS.GW.projUp));
    SK.GetEntity(hr.entity(64))->DistanceForceTo(radius);
    return hr;
}

static double Clearance(hEntity a, hEntity b, Vector *pa = NULL, Vector *pb = NULL) {
    return ConstraintBase::ClearanceBetween(a, b, pa, pb);
}

static bool Near(Vector a, Vector b) {
    return a.Minus(b).Magnitude() < 1e-6;
}

// Between points, as far apart as they are; between a point and a line, to
// the nearest place on the line, or its end, past it; between circles, what's
// left between their edges; and nothing where things cross.
TEST_CASE(measured) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hRequest p = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(p.entity(0))->PointForceTo(Vector::From(3, 4, 0));
    hRequest q = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(q.entity(0))->PointForceTo(Vector::From(0, 0, 0));
    hRequest line = AddLine(Vector::From(-5, -2, 0), Vector::From(5, -2, 0));
    hRequest c1 = AddCircle(Vector::From(20, 0, 0), 3);
    hRequest c2 = AddCircle(Vector::From(30, 0, 0), 2);
    hRequest across = AddLine(Vector::From(-5, -5, 0), Vector::From(5, 5, 0));
    Regenerate();

    CHECK_EQ_EPS(Clearance(p.entity(0), q.entity(0)), 5);
    Vector on, at;
    CHECK_EQ_EPS(Clearance(p.entity(0), line.entity(0), &at, &on), 6);
    CHECK_TRUE(Near(on, Vector::From(3, -2, 0)));
    CHECK_TRUE(Near(at, Vector::From(3, 4, 0)));
    // Past its end, to the end.
    SK.GetEntity(p.entity(0))->PointForceTo(Vector::From(9, 1, 0));
    Regenerate();
    CHECK_EQ_EPS(Clearance(p.entity(0), line.entity(0)), 5);
    // Between circles, edge to edge.
    CHECK_EQ_EPS(Clearance(c1.entity(0), c2.entity(0), &at, &on), 5);
    CHECK_TRUE(Near(at, Vector::From(23, 0, 0)));
    CHECK_TRUE(Near(on, Vector::From(28, 0, 0)));
    // A point inside a circle, to its edge.
    SK.GetEntity(p.entity(0))->PointForceTo(Vector::From(21, 0, 0));
    Regenerate();
    CHECK_EQ_EPS(Clearance(p.entity(0), c1.entity(0)), 2);
    // Crossing, nothing.
    CHECK_TRUE(Clearance(line.entity(0), across.entity(0)) < 1e-6);
    // A workplane isn't a point or a curve.
    CHECK_FALSE(std::isfinite(Clearance(p.entity(0), SS.GW.ActiveWorkplane())));
}

// Made from what's selected, as a reference, which it always is; drawn with
// its value, which follows as things move; and saved.
TEST_CASE(made_measuring_and_saved) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hRequest c1 = AddCircle(Vector::From(0, 0, 0), 3);
    hRequest line = AddLine(Vector::From(-10, 8, 0), Vector::From(10, 8, 0));
    Regenerate();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(c1.entity(0));
    SS.GW.MakeSelected(line.entity(0));
    Constraint::MenuConstrain(Command::CLEARANCE);
    hConstraint made = {};
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::CLEARANCE) made = c.h;
    }
    CHECK_TRUE(made.v != 0);
    Constraint *c = SK.GetConstraint(made);
    CHECK_TRUE(c->reference);
    CHECK_TRUE(c->HasLabel());
    CHECK_EQ_EPS(c->valA, 5);
    CHECK_FALSE(c->CanBePosed());
    // As the line moves away, it follows.
    SK.GetEntity(line.entity(1))->PointForceTo(Vector::From(-10, 10, 0));
    SK.GetEntity(line.entity(2))->PointForceTo(Vector::From(10, 10, 0));
    Regenerate();
    CHECK_EQ_EPS(SK.GetConstraint(made)->valA, 7);
    CHECK_EQ_EPS(SK.GetConstraint(made)->MeasuredValue(), 7);
    // A least it should be, which it's below, shows it.
    SS.SetConstraintLimit(made, Constraint::LIMIT_MIN, "8");
    CHECK_FALSE(SK.GetConstraint(made)->LimitsAllow(SK.GetConstraint(made)->MeasuredValue()));

    Platform::Path path = helper->GetAssetPath(__FILE__, "clearance.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    c = SK.constraint.FindByIdNoOops(made);
    CHECK_TRUE(c && c->type == Constraint::Type::CLEARANCE && c->reference);
    CHECK_EQ_EPS(c->valA, 7);
}
