#include <chrono>
#include "solvespace.h"

#include "harness.h"

// The headless build has no menus, but making a group records undo state,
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

static hRequest AddLine(Vector a, Vector b, bool construction = false) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    SK.GetRequest(hr)->construction = construction;
    return hr;
}

// The face a side of an extrusion should be: of the first line of the
// sketch, of all of them, that it was extruded from, either way round.
static hEntity FaceLookingAtAll(Group *g, SSurface *ss, Vector ttop) {
    for(Entity &e : SK.entity) {
        if(e.group != g->opA || e.type != Entity::Type::LINE_SEGMENT) continue;
        Vector a = SK.GetEntity(e.point[0])->PointGetNum().Plus(ttop),
               b = SK.GetEntity(e.point[1])->PointGetNum().Plus(ttop);
        if((a.Equals(ss->ctrl[0][0]) && b.Equals(ss->ctrl[1][0])) ||
           (b.Equals(ss->ctrl[0][0]) && a.Equals(ss->ctrl[1][0])) ||
           (a.Equals(ss->ctrl[0][1]) && b.Equals(ss->ctrl[1][1])) ||
           (b.Equals(ss->ctrl[0][1]) && a.Equals(ss->ctrl[1][1]))) {
            return g->Remap(e.h, Group::REMAP_LINE_TO_FACE);
        }
    }
    return Entity::NO_ENTITY;
}

// Squares, side by side, extruded; with construction lines along some of
// their sides, made before the squares or after. Each side of the solid is
// the face of the first line it was extruded from. With EXTRUDE_TIMING_SQUARES
// that many squares each way, and how long making the solid takes.
TEST_CASE(sides_are_faces_of_their_lines) {
    const char *many = getenv("EXTRUDE_TIMING_SQUARES");
    const int n = many ? atoi(many) : 6;
    CHECK_LOAD("../../analysis/dxf_import/workplane.slvs");
    StubUndoMenus();
    // Without the fixture's two lines, which aren't a loop.
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    auto corner = [](int x, int y) { return Vector::From(x * 10.0, y * 10.0, 0); };
    auto square = [&](int x, int y, bool construction) {
        Vector p0 = corner(x, y).Plus(Vector::From(1, 1, 0)),
               p1 = corner(x, y).Plus(Vector::From(9, 1, 0)),
               p2 = corner(x, y).Plus(Vector::From(9, 9, 0)),
               p3 = corner(x, y).Plus(Vector::From(1, 9, 0));
        if(construction) {
            AddLine(p1, p0, true);
            AddLine(p2, p3, true);
        } else {
            AddLine(p0, p1);
            AddLine(p1, p2);
            AddLine(p2, p3);
            AddLine(p3, p0);
        }
    };
    for(int x = 0; x < n; x++) square(x, 0, /*construction=*/true);
    for(int x = 0; x < n; x++) {
        for(int y = 0; y < n; y++) square(x, y, /*construction=*/false);
    }
    for(int y = 0; y < n; y++) square(n - 1, y, /*construction=*/true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    // An extrusion of it, as the menu makes one.
    Group e = {};
    e.visible = true;
    e.color = RGBi(100, 100, 100);
    e.scale = 1;
    e.type = Group::Type::EXTRUDE;
    e.opA = SS.GW.activeGroup;
    e.predef.entityB = SS.GW.ActiveWorkplane();
    e.subtype = Group::Subtype::ONE_SIDED;
    e.order = SK.GetGroup(SS.GW.activeGroup)->order + 1;
    SK.group.AddAndAssignId(&e);
    hGroup hg = e.h;
    SK.GetGroup(hg)->clean = false;
    SS.GW.activeGroup = hg;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SK.GetGroup(hg)->Activate();
    SS.MarkGroupDirty(hg);
    auto t = std::chrono::steady_clock::now();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    double ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t).count();
    Group *g = SK.GetGroup(hg);
    if(many) fprintf(stderr, "%d squares extruded in %.0f ms\n", n * n, ms);
    Vector ttop = Vector::From(SK.GetParam(hg.param(0))->val, SK.GetParam(hg.param(1))->val,
                               SK.GetParam(hg.param(2))->val).ScaledBy(2);
    hEntity top = g->Remap(Entity::NO_ENTITY, Group::REMAP_TOP),
            bottom = g->Remap(Entity::NO_ENTITY, Group::REMAP_BOTTOM);
    int sides = 0, wrong = 0;
    for(SSurface &ss : g->thisShell.surface) {
        if(ss.face == top.v || ss.face == bottom.v) continue;
        if(ss.degm != 1 || ss.degn != 1) continue;
        sides++;
        if(ss.face != FaceLookingAtAll(g, &ss, ttop).v) wrong++;
    }
    CHECK_TRUE(sides == 4 * n * n && wrong == 0);
}
