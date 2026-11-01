#include "solvespace.h"

#include "harness.h"

// An arm drawn without dimensions, dimensioned as a chain from its base, so
// that it can be posed.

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

static Vector PointAt(hEntity he) {
    return SK.GetEntity(he)->PointGetNum();
}

static bool Near(Vector a, Vector b) {
    return a.Minus(b).Magnitude() < 1e-5;
}

static Group *G() {
    return SK.GetGroup(SS.GW.activeGroup);
}

static bool Solved() {
    return G()->IsSolvedOkay();
}

static Constraint *Get(hConstraint hc) {
    return SK.GetConstraint(hc);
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

static void SetValue(hConstraint hc, double value) {
    Get(hc)->ApplyEditedValue(ssprintf("%.17g", value));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

// An arm drawn without dimensions, from its base at b: links of these lengths,
// each turned by these degrees from the last, each line drawn from the base
// outward, or, if back, from its far end in, and each joined to the last by a
// coincident constraint. Without the fixture's two lines, so that the arm is
// all there is.
static std::vector<hRequest> DrawArm(Vector b, std::vector<double> lengths,
                                     std::vector<double> degrees, std::vector<bool> back) {
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    std::vector<hRequest> links;
    double heading = 0;
    Vector at = b;
    hEntity last = {};
    for(size_t i = 0; i < lengths.size(); i++) {
        heading += degrees[i] * PI / 180;
        Vector next = at.Plus(Vector::From(cos(heading), sin(heading), 0).ScaledBy(lengths[i]));
        hRequest hr = back[i] ? AddLine(next, at) : AddLine(at, next);
        hEntity start = hr.entity(back[i] ? 2 : 1);
        if(last.v) Constraint::ConstrainCoincident(last, start);
        last = hr.entity(back[i] ? 1 : 2);
        links.push_back(hr);
        at = next;
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return links;
}

static std::vector<Constraint *> OfType(Constraint::Type type) {
    std::vector<Constraint *> found;
    for(Constraint &c : SK.constraint) {
        if(c.group == SS.GW.activeGroup && c.type == type) found.push_back(&c);
    }
    return found;
}

// Each line drawn either way, the joint angles measured from straight on,
// forward, the first from the workplane's across; the base where it is, as
// signed distances from the origin; and it ends fully determined, nothing
// moved, and posed by its joints.
TEST_CASE(dimensioned_as_chain) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    std::vector<hRequest> l = DrawArm(Vector::From(5, -3, 0), { 10, 8, 4 }, { 30, 45, -120 },
                                      { false, true, false });
    Vector tip = PointAt(l[2].entity(2));
    CHECK_TRUE(SS.DimensionAsChain(l[0].entity(1)));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(Near(PointAt(l[2].entity(2)), tip));

    std::vector<double> lengths, angles, base;
    for(Constraint *c : OfType(Constraint::Type::PT_PT_DISTANCE)) lengths.push_back(c->valA);
    for(Constraint *c : OfType(Constraint::Type::ANGLE)) {
        CHECK_TRUE(c->IsJointAngle());
        angles.push_back(c->valA);
    }
    for(Constraint *c : OfType(Constraint::Type::PROJ_PT_DISTANCE)) {
        CHECK_TRUE(c->ShowsSign());
        base.push_back(c->valA);
    }
    CHECK_TRUE(lengths.size() == 3);
    CHECK_TRUE(angles.size() == 3);
    CHECK_TRUE(base.size() == 2);
    const double wantLength[] = { 10, 8, 4 }, wantAngle[] = { 30, 45, -120 };
    for(size_t i = 0; i < 3; i++) {
        CHECK_TRUE(fabs(lengths[i] - wantLength[i]) < 1e-6);
        CHECK_TRUE(fabs(angles[i] - wantAngle[i]) < 1e-6);
    }
    CHECK_TRUE(fabs(base[0] - 5) < 1e-6);
    CHECK_TRUE(fabs(base[1] + 3) < 1e-6);
    // The first joint angle drawn at the base, from the workplane's across.
    CHECK_RENDER("render.png");

    // Posed by its joints: changing one moves the arm, and they define each
    // pose.
    hConstraint elbow = OfType(Constraint::Type::ANGLE)[1]->h;
    SS.TeachPose(SS.GW.activeGroup, 0);
    SetValue(elbow, -20);
    CHECK_TRUE(Solved());
    CHECK_FALSE(Near(PointAt(l[2].entity(2)), tip));
    SS.TeachPose(SS.GW.activeGroup, 1);
    for(Constraint *c : OfType(Constraint::Type::ANGLE)) CHECK_TRUE(c->DefinesPose(1));
}

// Undone as one step.
TEST_CASE(dimensioned_as_chain_undone) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    std::vector<hRequest> l = DrawArm(Vector::From(5, -3, 0), { 10, 8 }, { 30, 45 },
                                      { false, false });
    int before = SK.constraint.n;
    CHECK_TRUE(SS.DimensionAsChain(l[0].entity(1)));
    CHECK_TRUE(SK.constraint.n == before + 6);
    SS.UndoUndo();
    CHECK_TRUE(SK.constraint.n == before);
}

// What's there already stays: a base at the origin needs nothing for where it
// is, a length already set isn't set again, and a plain angle at a joint is
// made a joint angle, rather than another added.
TEST_CASE(dimensioned_as_chain_keeps_what_is_there) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    std::vector<hRequest> l = DrawArm(Vector::From(0, 0, 0), { 10, 8 }, { 60, -90 },
                                      { false, false });
    Constraint::ConstrainCoincident(l[0].entity(1),
                                    SK.GetEntity(SS.GW.ActiveWorkplane())->point[0]);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, l[0].entity(1), l[0].entity(2), {}, {}, 10);
    hConstraint plain = AddConstraint(Constraint::Type::ANGLE, {}, {}, l[0].entity(0),
                                      l[1].entity(0), 0);
    Get(plain)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    CHECK_TRUE(SS.DimensionAsChain(l[0].entity(1)));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(SS.TestRankForGroup(SS.GW.activeGroup) == SolveResult::OKAY);
    CHECK_TRUE(OfType(Constraint::Type::PROJ_PT_DISTANCE).size() == 0);
    CHECK_TRUE(OfType(Constraint::Type::PT_PT_DISTANCE).size() == 2);
    CHECK_TRUE(OfType(Constraint::Type::ANGLE).size() == 2);
    CHECK_TRUE(Get(plain)->IsJointAngle());
    CHECK_TRUE(fabs(Get(plain)->valA + 90) < 1e-6);
}

// Three links made equal in length, one of them dimensioned, and the first
// horizontal, as the line tool makes one drawn so: dimensioned as a chain
// from either end, the other lengths, and the first joint angle, aren't
// added, being redundant; so that one left out after another, the one after
// has the same handle, and its joint angle's parameter must be new. Fully
// determined, and posed by its joints.
TEST_CASE(dimensioned_as_chain_of_equal_links) {
    for(bool fromTip : { true, false }) {
        CHECK_LOAD("workplane.slvs");
        StubUndoMenus();
        std::vector<hRequest> l = DrawArm(Vector::From(0, 0, 0), { 10, 10, 10 },
                                          { 0, 40, 30 }, { false, false, false });
        Constraint::Constrain(Constraint::Type::HORIZONTAL, {}, {}, l[0].entity(0));
        Constraint::Constrain(Constraint::Type::EQUAL_LENGTH_LINES, {}, {},
                              l[0].entity(0), l[1].entity(0));
        Constraint::Constrain(Constraint::Type::EQUAL_LENGTH_LINES, {}, {},
                              l[1].entity(0), l[2].entity(0));
        AddConstraint(Constraint::Type::PT_PT_DISTANCE, l[0].entity(1), l[0].entity(2), {}, {},
                      10);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        CHECK_TRUE(SS.DimensionAsChain(fromTip ? l[2].entity(2) : l[0].entity(1)));
        CHECK_TRUE(Solved());
        CHECK_TRUE(G()->solved.dof == 0);
        CHECK_TRUE(OfType(Constraint::Type::PT_PT_DISTANCE).size() == 1);
        CHECK_TRUE(OfType(Constraint::Type::ANGLE).size() == 2);
        // Each joint angle's parameter its own, and none left of those left out.
        for(const Param &p : SK.param) {
            if((p.h.v & 0xC0000000) != 0x40000000) continue;
            bool owned = false;
            for(Constraint *c : OfType(Constraint::Type::ANGLE)) owned = owned || c->valP == p.h;
            CHECK_TRUE(owned);
        }
        hConstraint joint = OfType(Constraint::Type::ANGLE)[1]->h;
        Vector tip = PointAt(l[fromTip ? 0 : 2].entity(fromTip ? 1 : 2));
        SetValue(joint, Get(joint)->valA + 10);
        CHECK_TRUE(Solved());
        CHECK_FALSE(Near(PointAt(l[fromTip ? 0 : 2].entity(fromTip ? 1 : 2)), tip));
    }
}

// A base that slides on a fixed line is placed along it, measured from its
// second point, and its first joint is measured from it too.
TEST_CASE(dimensioned_as_chain_on_a_rail) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    std::vector<hRequest> l = DrawArm(Vector::From(4, 2, 0), { 10, 8 }, { 90, -45 },
                                      { false, false });
    hRequest rail = AddLine(Vector::From(20, 2, 0), Vector::From(-20, 2, 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, rail.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::Constrain(Constraint::Type::PT_ON_LINE, l[0].entity(1), Entity::NO_ENTITY,
                          rail.entity(0), Entity::NO_ENTITY);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    // Where the solve, with the arm free, left it.
    Vector base = PointAt(l[0].entity(1)), up = PointAt(l[0].entity(2)).Minus(base);

    CHECK_TRUE(SS.DimensionAsChain(l[0].entity(1)));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    std::vector<Constraint *> along = OfType(Constraint::Type::PROJ_PT_DISTANCE);
    CHECK_TRUE(along.size() == 1);
    CHECK_TRUE(along[0]->entityA == rail.entity(0));
    // From the rail's second point, at -20, towards its first.
    CHECK_TRUE(fabs(along[0]->valA - (base.x + 20)) < 1e-6);
    CHECK_TRUE(OfType(Constraint::Type::PT_LINE_DISTANCE).size() == 0);
    Constraint *shoulder = OfType(Constraint::Type::ANGLE)[0];
    CHECK_TRUE(shoulder->entityA == rail.entity(0));
    CHECK_TRUE(fabs(shoulder->valA - atan2(up.y, up.x) * 180 / PI) < 1e-6);
    CHECK_TRUE(fabs(shoulder->valA - 90) < 1);
}

// Several links off the base, each its own chain, each from the reference.
TEST_CASE(dimensioned_as_chain_branches) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    std::vector<hRequest> l = DrawArm(Vector::From(1, 1, 0), { 10, 8 }, { 30, 45 },
                                      { false, false });
    hRequest other = AddLine(Vector::From(1, 1, 0), Vector::From(1, -9, 0));
    Constraint::ConstrainCoincident(l[0].entity(1), other.entity(1));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    CHECK_TRUE(SS.DimensionAsChain(other.entity(1)));
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    int fromReference = 0;
    for(Constraint *c : OfType(Constraint::Type::ANGLE)) {
        if(SK.GetEntity(c->entityA)->type != Entity::Type::LINE_SEGMENT) fromReference++;
    }
    CHECK_TRUE(fromReference == 2);
}

// A loop, or a curve in the chain, is refused, with nothing added.
TEST_CASE(dimensioned_as_chain_refuses_loops_and_curves) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    std::vector<hRequest> l = DrawArm(Vector::From(0, 0, 0), { 10, 10 }, { 0, 120 },
                                      { false, false });
    hRequest closing = AddLine(PointAt(l[1].entity(2)), PointAt(l[0].entity(1)));
    Constraint::ConstrainCoincident(l[1].entity(2), closing.entity(1));
    Constraint::ConstrainCoincident(closing.entity(2), l[0].entity(1));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    int before = SK.constraint.n;
    CHECK_FALSE(SS.DimensionAsChain(l[0].entity(1)));
    CHECK_TRUE(SK.constraint.n == before);

    CHECK_LOAD("workplane.slvs");
    l = DrawArm(Vector::From(0, 0, 0), { 10 }, { 0 }, { false });
    hRequest arc = SS.GW.AddRequest(Request::Type::ARC_OF_CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(arc.entity(1))->PointForceTo(Vector::From(10, 5, 0));
    SK.GetEntity(arc.entity(2))->PointForceTo(Vector::From(10, 0, 0));
    SK.GetEntity(arc.entity(3))->PointForceTo(Vector::From(15, 5, 0));
    Constraint::ConstrainCoincident(l[0].entity(2), arc.entity(2));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    before = SK.constraint.n;
    CHECK_FALSE(SS.DimensionAsChain(l[0].entity(1)));
    CHECK_TRUE(SK.constraint.n == before);
}
