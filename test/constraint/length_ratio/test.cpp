#include "solvespace.h"

#include "harness.h"

TEST_CASE(normal_roundtrip) {
    CHECK_LOAD("normal.slvs");
    CHECK_RENDER("normal.png");
    CHECK_SAVE("normal.slvs");
}

TEST_CASE(normal_migrate_from_v20) {
    CHECK_LOAD("normal_v20.slvs");
    CHECK_SAVE("normal.slvs");
}

TEST_CASE(normal_migrate_from_v22) {
    CHECK_LOAD("normal_v22.slvs");
    CHECK_SAVE("normal.slvs");
}

TEST_CASE(reference_roundtrip) {
    CHECK_LOAD("reference.slvs");
    CHECK_RENDER("reference.png");
    CHECK_SAVE("reference.slvs");
}

TEST_CASE(reference_migrate_from_v20) {
    CHECK_LOAD("reference_v20.slvs");
    CHECK_SAVE("reference.slvs");
}

TEST_CASE(reference_migrate_from_v22) {
    CHECK_LOAD("reference_v22.slvs");
    CHECK_SAVE("reference.slvs");
}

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

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

static hRequest AddArc(Vector center, Vector start, Vector finish) {
    hRequest hr = SS.GW.AddRequest(Request::Type::ARC_OF_CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(center);
    SK.GetEntity(hr.entity(2))->PointForceTo(start);
    SK.GetEntity(hr.entity(3))->PointForceTo(finish);
    return hr;
}

static double LineLength(hEntity he) {
    Entity *e = SK.GetEntity(he);
    return SK.GetEntity(e->point[0])->PointGetNum().Minus(
           SK.GetEntity(e->point[1])->PointGetNum()).Magnitude();
}

static double ArcLength(hEntity he) {
    Entity *e = SK.GetEntity(he);
    double thetas, thetaf, dtheta;
    e->ArcGetAngles(&thetas, &thetaf, &dtheta);
    return e->CircleGetRadiusNum() * dtheta;
}

static double Length(hEntity he) {
    return SK.GetEntity(he)->type == Entity::Type::LINE_SEGMENT ? LineLength(he) : ArcLength(he);
}

static bool IsRatio(const Constraint &c) {
    return c.type == Constraint::Type::LENGTH_RATIO ||
           c.type == Constraint::Type::ARC_ARC_LEN_RATIO ||
           c.type == Constraint::Type::ARC_LINE_LEN_RATIO;
}

// Selecting more than two lines and arcs locks the ratio of every one of them
// to a single reference element, so the whole set scales together.
TEST_CASE(many_elements) {
    CHECK_LOAD("normal.slvs");

    // Start from the fixture's two lines with nothing relating them.
    std::vector<hConstraint> existing;
    for(const Constraint &c : SK.constraint) {
        if(IsRatio(c)) existing.push_back(c.h);
    }
    for(hConstraint hc : existing) SK.constraint.RemoveById(hc);

    hEntity lineA = hRequest{ 4 }.entity(0), lineB = hRequest{ 5 }.entity(0);
    hEntity lineC = AddLine(Vector::From(0, 20, 0), Vector::From(30, 20, 0)).entity(0);
    hEntity arcA  = AddArc(Vector::From(50, 0, 0), Vector::From(60, 0, 0),
                           Vector::From(50, 10, 0)).entity(0);
    hEntity arcB  = AddArc(Vector::From(50, 30, 0), Vector::From(70, 30, 0),
                           Vector::From(30, 30, 0)).entity(0);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    // A line first: the reference must still be the first selected arc, so
    // that every ratio, including arc / line, reads as reference / other.
    StubUndoMenus();
    SS.GW.ClearSelection();
    for(hEntity he : { lineA, arcA, lineB, lineC, arcB }) SS.GW.MakeSelected(he);
    Constraint::MenuConstrain(Command::RATIO);

    std::vector<Constraint> made;
    for(const Constraint &c : SK.constraint) {
        if(IsRatio(c)) made.push_back(c);
    }
    CHECK_TRUE(made.size() == 4);

    for(const Constraint &c : made) {
        hEntity other;
        if(c.type == Constraint::Type::ARC_LINE_LEN_RATIO) {
            CHECK_TRUE(c.entityB == arcA);
            other = c.entityA;
            CHECK_TRUE(SK.GetEntity(other)->type == Entity::Type::LINE_SEGMENT);
        } else {
            CHECK_TRUE(c.type == Constraint::Type::ARC_ARC_LEN_RATIO);
            CHECK_TRUE(c.entityA == arcA);
            other = c.entityB;
            CHECK_TRUE(other == arcB);
            // Arc-arc labels are drawn at the reference arc's center, so this
            // one must be moved off it to its own arc.
            CHECK_TRUE(c.disp.offset.Magnitude() > LENGTH_EPS);
        }
        CHECK_EQ_EPS(c.valA, Length(arcA) / Length(other));
    }

    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());
}

// With only arcs selected, the first one selected is the reference.
TEST_CASE(many_arcs) {
    CHECK_LOAD("normal.slvs");

    hEntity arcA = AddArc(Vector::From(50, 0, 0), Vector::From(60, 0, 0),
                          Vector::From(50, 10, 0)).entity(0);
    hEntity arcB = AddArc(Vector::From(50, 30, 0), Vector::From(70, 30, 0),
                          Vector::From(30, 30, 0)).entity(0);
    hEntity arcC = AddArc(Vector::From(90, 0, 0), Vector::From(95, 0, 0),
                          Vector::From(85, 0, 0)).entity(0);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    StubUndoMenus();
    SS.GW.ClearSelection();
    for(hEntity he : { arcA, arcB, arcC }) SS.GW.MakeSelected(he);
    Constraint::MenuConstrain(Command::RATIO);

    size_t count = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.type != Constraint::Type::ARC_ARC_LEN_RATIO) continue;
        count++;
        CHECK_TRUE(c.entityA == arcA);
        CHECK_EQ_EPS(c.valA, ArcLength(arcA) / ArcLength(c.entityB));
        CHECK_TRUE(c.disp.offset.Magnitude() > LENGTH_EPS);
    }
    CHECK_TRUE(count == 2);
}

// A line can be dragged down to nearly nothing and out the other side, and
// the other keeps to the ratio all the way. (Only a length of exactly zero,
// which has no direction, can't be solved.)
TEST_CASE(line_through_zero_length) {
    CHECK_LOAD("normal.slvs");
    hEntity lineA = hRequest{ 4 }.entity(0), lineB = hRequest{ 5 }.entity(0);
    hEntity endB = hRequest{ 5 }.entity(2);
    double ratio = 0;
    for(const Constraint &c : SK.constraint) {
        if(IsRatio(c)) ratio = c.valA;
    }
    CHECK_EQ_EPS(ratio, 0.5);

    // Dragged as by the mouse, which marks the point as being dragged.
    SS.GW.pending.point = endB;
    for(double y : { 10.0, 6.0, 5.2, 5.02, 4.98, 4.8, 3.0, 0.0 }) {
        SK.GetEntity(endB)->PointForceTo(Vector::From(5, y, 0));
        SS.MarkGroupDirty(SS.GW.activeGroup);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());
        CHECK_EQ_EPS(LineLength(lineA), ratio * LineLength(lineB));
    }
    SS.GW.pending.point = {};
}

// Toggling a dimension between driving and reference from the text window
// must leave the group already solved, because the text window is redrawn
// as soon as the link's handler returns.
TEST_CASE(toggle_reference_from_text_window) {
    CHECK_LOAD("normal.slvs");
    StubUndoMenus();

    hConstraint hc = {};
    for(const Constraint &c : SK.constraint) {
        if(IsRatio(c)) hc = c.h;
    }
    CHECK_TRUE(hc.v != 0);
    Group *g = SK.GetGroup(SS.GW.activeGroup);
    int dof = g->solved.dof;

    TextWindow::ScreenToggleConstraintReference(0, hc.v);
    CHECK_TRUE(SK.GetConstraint(hc)->reference);
    CHECK_TRUE(g->solved.dof == dof + 1);

    TextWindow::ScreenToggleConstraintReference(0, hc.v);
    CHECK_FALSE(SK.GetConstraint(hc)->reference);
    CHECK_TRUE(g->solved.dof == dof);
}
