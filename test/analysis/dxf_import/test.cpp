#include <chrono>
#include "solvespace.h"

#include "harness.h"

// The headless build has no menus, but importing records undo state, which
// updates the Undo and Redo menu items.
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

// A grid of squares, a millimetre each way, as a DXF: so many lines whose ends
// meet that, constrained to each other, they're more than a group can solve.
static std::string GridDxf(int n) {
    std::string s = "0\nSECTION\n2\nENTITIES\n";
    auto line = [&](double x0, double y0, double x1, double y1) {
        s += ssprintf("0\nLINE\n8\n0\n10\n%g\n20\n%g\n30\n0\n11\n%g\n21\n%g\n31\n0\n",
                      x0, y0, x1, y1);
    };
    for(int i = 0; i <= n; i++) {
        for(int j = 0; j < n; j++) {
            line(j, i, j + 1, i);
            line(i, j, i, j + 1);
        }
    }
    s += "0\nENDSEC\n0\nEOF\n";
    return s;
}

static int RequestsIn(hGroup hg) {
    int n = 0;
    for(const Request &r : SK.request) n += (r.group == hg);
    return n;
}

static int ConstraintsIn(hGroup hg) {
    int n = 0;
    for(const Constraint &c : SK.constraint) n += (c.group == hg);
    return n;
}

static double MsSince(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t)
        .count();
}

// Imported to edit, into the active group, its ends constrained to meet and
// its lines horizontal or vertical: more than a group can solve. As a fixed
// drawing instead: in a sketch of its own, after, nothing constrained, never
// solved, just where it was drawn; and the group before solved as it was.
TEST_CASE(fixed_drawing) {
    const int N = 25;
    Platform::Path path = helper->GetAssetPath(__FILE__, "grid.dxf", "out");
    CHECK_TRUE(WriteFile(path, GridDxf(N)));
    const int lines = 2 * N * (N + 1);

    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    hGroup sketch = SS.GW.activeGroup;
    ImportDxf(path, /*fixed=*/false);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetGroup(sketch)->solved.how == SolveResult::TOO_MANY_UNKNOWNS);

    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    int groups = SK.groupOrder.n, requestsBefore = RequestsIn(sketch);
    auto started = std::chrono::steady_clock::now();
    ImportDxf(path, /*fixed=*/true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    double took = MsSince(started);
    hGroup hg = SS.GW.activeGroup;
    Group *g = SK.GetGroup(hg);
    CHECK_TRUE(hg != sketch && g->fixedDrawing && SK.groupOrder.n == groups + 1);
    CHECK_TRUE(g->order == SK.GetGroup(sketch)->order + 1);
    CHECK_TRUE(g->name == path.FileStem());
    CHECK_TRUE(RequestsIn(hg) == lines && RequestsIn(sketch) == requestsBefore);
    CHECK_TRUE(ConstraintsIn(hg) == 0);
    CHECK_TRUE(g->IsSolvedOkay() && SK.GetGroup(sketch)->IsSolvedOkay());
    // In the workplane, just where they were drawn.
    for(const Request &r : SK.request) {
        if(r.group != hg) continue;
        CHECK_TRUE(r.workplane == SK.GetGroup(sketch)->activeWorkplane && !r.construction);
        Vector a = SK.GetEntity(r.h.entity(1))->PointGetNum(),
               b = SK.GetEntity(r.h.entity(2))->PointGetNum();
        CHECK_TRUE(fabs(a.x - floor(a.x + 0.5)) < 1e-9 && fabs(b.y - floor(b.y + 0.5)) < 1e-9);
        CHECK_TRUE(fabs(a.Minus(b).Magnitude() - 1) < 1e-9);
    }
    fprintf(stderr, "%d lines imported as a fixed drawing and solved in %.0f ms\n", lines, took);

    // Shown with the group before it active too, to draw against; which a
    // sketch after the active group isn't.
    SS.GW.activeGroup = sketch;
    CHECK_TRUE(SK.GetGroup(hg)->IsVisible());
    SK.GetGroup(hg)->fixedDrawing = 0;
    CHECK_FALSE(SK.GetGroup(hg)->IsVisible());
    SK.GetGroup(hg)->fixedDrawing = 1;
    SS.GW.activeGroup = hg;

    // Saved so, and loaded.
    Platform::Path saved = helper->GetAssetPath(__FILE__, "fixed.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(saved));
    CHECK_TRUE(SS.LoadFromFile(saved));
    SS.AfterNewFile();
    RemoveFile(saved);
    RemoveFile(path);
    CHECK_TRUE(SK.GetGroup(hg)->fixedDrawing && SK.GetGroup(hg)->IsSolvedOkay());
}

// Read just the once, checking as it goes whether it's 3d; and one that is,
// found so only once it's read, isn't left half in the workplane, but all of
// it in 3d, as construction, as when that was checked first.
TEST_CASE(dxf_in_3d_read_again) {
    std::string dxf = GridDxf(2);
    dxf.insert(dxf.find("0\nENDSEC"), "0\nLINE\n8\n0\n10\n0\n20\n0\n30\n5\n11\n1\n21\n0\n31\n5\n");
    Platform::Path path = helper->GetAssetPath(__FILE__, "lifted.dxf", "out");
    CHECK_TRUE(WriteFile(path, dxf));
    for(bool fixed : { false, true }) {
        CHECK_LOAD("workplane.slvs");
        StubUndoMenus();
        hGroup sketch = SS.GW.activeGroup;
        int before = RequestsIn(sketch);
        ImportDxf(path, fixed);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        hGroup hg = SS.GW.activeGroup;
        CHECK_TRUE((hg != sketch) == fixed);
        CHECK_TRUE(RequestsIn(hg) == (fixed ? 0 : before) + 2 * 2 * 3 + 1);
        bool lifted = false;
        for(const Request &r : SK.request) {
            if(r.group != hg || r.type != Request::Type::LINE_SEGMENT) continue;
            if(SK.GetRequest(r.h)->h.v <= 5) continue;
            CHECK_TRUE(r.construction && r.workplane == Entity::FREE_IN_3D);
            lifted = lifted || fabs(SK.GetEntity(r.h.entity(1))->PointGetNum().z - 5) < 1e-9;
        }
        CHECK_TRUE(lifted);
    }
    RemoveFile(path);
}

// The sketch group of the fixture, which is active as it's loaded.
static hGroup sketch0() {
    for(hGroup h : SK.groupOrder) {
        Group *g = SK.GetGroup(h);
        if(g->type == Group::Type::DRAWING_WORKPLANE) return h;
    }
    return {};
}

// The user's own drawing, if given, as a fixed drawing, timed.
TEST_CASE(fixed_drawing_given) {
    const char *file = getenv("IMPORT_DXF");
    if(!file) return;
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    auto started = std::chrono::steady_clock::now();
    ImportDxf(Platform::Path::From(file), /*fixed=*/true);
    double imported = MsSince(started);
    started = std::chrono::steady_clock::now();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    double generated = MsSince(started);
    hGroup hg = SS.GW.activeGroup;
    fprintf(stderr, "%d requests, %d constraints; imported in %.0f ms, generated in %.0f ms; "
                    "solved %d\n", RequestsIn(hg), ConstraintsIn(hg), imported, generated,
            (int)SK.GetGroup(hg)->IsSolvedOkay());
    CHECK_TRUE(SK.GetGroup(hg)->IsSolvedOkay());
    // What a change in the group before costs, with it there: with that the
    // active group, and with this.
    for(hGroup active : { sketch0(), hg }) {
        SS.GW.activeGroup = active;
        double worst = 0, total = 0;
        for(int i = 0; i < 5; i++) {
            SS.MarkGroupDirty(sketch0());
            auto t = std::chrono::steady_clock::now();
            SS.GenerateAll();
            double ms = MsSince(t);
            worst = max(worst, ms);
            total += ms;
        }
        fprintf(stderr, "a change before it, with %s active: %.0f ms on average, %.0f at most\n",
                (active == hg) ? "it" : "the group before", total / 5, worst);
    }
}
