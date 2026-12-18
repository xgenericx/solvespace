#include <chrono>
#include "solvespace.h"

#include "harness.h"

// How long the solves and regenerations that a drag does take, on sketches
// bigger than a test's usual: with SOLVE_TIMING set, as many times as that
// says, each said, and what they leave, to be compared before and after a
// change that should leave it the same. Without it, just a few, for the checks.

namespace {

class NullMenuItem : public Platform::MenuItem {
public:
    void SetAccelerator(Platform::KeyboardEvent accel) override {}
    void SetIndicator(Indicator type) override {}
    void SetEnabled(bool enabled) override {}
    void SetActive(bool active) override {}
};

void StubUndoMenus() {
    if(!SS.GW.undoMenuItem) SS.GW.undoMenuItem = std::make_shared<NullMenuItem>();
    if(!SS.GW.redoMenuItem) SS.GW.redoMenuItem = std::make_shared<NullMenuItem>();
}

hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

int Repeats(int usual) {
    const char *many = getenv("SOLVE_TIMING");
    return many ? atoi(many) : usual;
}

bool Timing() {
    return getenv("SOLVE_TIMING") != NULL;
}

// Every parameter's value, to the bit.
uint64_t ParamPrint() {
    uint64_t key = 1469598103934665603ULL;
    for(const Param &p : SK.param) {
        uint64_t bits;
        memcpy(&bits, &p.val, sizeof(bits));
        key = (key ^ bits) * 1099511628211ULL;
        key = (key ^ p.h.v) * 1099511628211ULL;
    }
    return key;
}

// Every triangle of a mesh, its normals, colour and face, in order; and every
// outline: to the bit.
uint64_t DisplayPrint(Group *g) {
    uint64_t key = 1469598103934665603ULL;
    auto mix = [&](double d) {
        uint64_t bits;
        memcpy(&bits, &d, sizeof(bits));
        key = (key ^ bits) * 1099511628211ULL;
    };
    for(const STriangle &t : g->displayMesh.l) {
        for(const Vector &v : { t.a, t.b, t.c, t.an, t.bn, t.cn }) {
            mix(v.x); mix(v.y); mix(v.z);
        }
        mix((double)t.meta.face);
        mix((double)t.meta.color.ToPackedInt());
    }
    mix((double)g->displayMesh.isTransparent);
    for(const SOutline &o : g->displayOutlines.l) {
        for(const Vector &v : { o.a, o.b, o.nl, o.nr }) {
            mix(v.x); mix(v.y); mix(v.z);
        }
        mix((double)o.tag);
    }
    mix((double)g->displayMesh.l.n);
    mix((double)g->displayOutlines.l.n);
    return key;
}

// What a group adding no solid after g shows: a copy of what g shows, its
// transparent triangles put last again, as they're kept.
uint64_t CopiedPrint(Group *g) {
    Group copy = {};
    copy.displayMesh.MakeFromCopyOf(&g->displayMesh);
    copy.displayOutlines.MakeFromCopyOf(&g->displayOutlines);
    copy.displayMesh.PrecomputeTransparency();
    uint64_t print = DisplayPrint(&copy);
    copy.displayMesh.Clear();
    copy.displayOutlines.Clear();
    return print;
}

// Every surface of a shell, and its trims, to the bit.
uint64_t ShellPrint(SShell *s) {
    uint64_t key = 1469598103934665603ULL;
    auto mix = [&](double d) {
        uint64_t bits;
        memcpy(&bits, &d, sizeof(bits));
        key = (key ^ bits) * 1099511628211ULL;
    };
    for(SSurface &ss : s->surface) {
        mix((double)ss.h.v);
        for(int i = 0; i <= ss.degm; i++) {
            for(int j = 0; j <= ss.degn; j++) {
                mix(ss.ctrl[i][j].x); mix(ss.ctrl[i][j].y); mix(ss.ctrl[i][j].z);
            }
        }
        for(STrimBy &stb : ss.trim) {
            mix((double)stb.curve.v);
            mix(stb.start.x); mix(stb.start.y); mix(stb.start.z);
            mix(stb.finish.x); mix(stb.finish.y); mix(stb.finish.z);
        }
    }
    for(SCurve &sc : s->curve) {
        mix((double)sc.h.v);
        for(SCurvePt &pt : sc.pts) {
            mix(pt.p.x); mix(pt.p.y); mix(pt.p.z);
        }
    }
    return key;
}

double MsSince(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t)
        .count();
}

}

// An arm of many links, dimensioned as a chain from its base, so fully
// determined by hundreds of constraints; and solved again and again as a drag
// would, each time with a joint angle changed.
TEST_CASE(solve_long_chain) {
    CHECK_LOAD("../../analysis/dxf_import/workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    const int LINKS = 100;
    Vector at = Vector::From(0, 0, 0);
    double heading = 0;
    hEntity last = {}, base = {};
    for(int i = 0; i < LINKS; i++) {
        heading += ((i % 3) - 1) * 0.3 + 0.05;
        Vector next = at.Plus(Vector::From(cos(heading), sin(heading), 0).ScaledBy(5 + i % 4));
        hRequest hr = AddLine(at, next);
        if(last.v) Constraint::ConstrainCoincident(last, hr.entity(1));
        if(!base.v) base = hr.entity(1);
        last = hr.entity(2);
        at = next;
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.DimensionAsChain(base));
    Group *g = SK.GetGroup(SS.GW.activeGroup);
    CHECK_TRUE(g->IsSolvedOkay());
    CHECK_TRUE(g->solved.dof == 0);
    std::vector<hConstraint> angles;
    for(Constraint &c : SK.constraint) {
        if(c.group == g->h && c.type == Constraint::Type::ANGLE) angles.push_back(c.h);
    }
    CHECK_TRUE(angles.size() == LINKS);
    int n = Repeats(5);
    auto t = std::chrono::steady_clock::now();
    for(int k = 0; k < n; k++) {
        Constraint *c = SK.GetConstraint(angles[(k * 7) % angles.size()]);
        c->valA += (k % 2) ? -0.5 : 0.5;
        SS.MarkGroupDirty(c->group);
        SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
        CHECK_TRUE(SK.GetGroup(c->group)->IsSolvedOkay());
    }
    double ms = MsSince(t);
    if(Timing()) {
        fprintf(stderr, "solve_long_chain: %zu constraints, %d solves, %.3f ms each, "
                "params %016llx\n", (size_t)SK.constraint.n, n, ms / n,
                (unsigned long long)ParamPrint());
    }
}

// The page that a selection has, rebuilt as it is each time the sketch changes
// while it's selected: of one line in a long chain with hundreds of
// constraints on it, and of the links of a short stretch of it selected, for
// whose shape's freedoms are found too.
TEST_CASE(selection_page) {
    CHECK_LOAD("../../analysis/dxf_import/workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    const int LINKS = 100;
    Vector at = Vector::From(0, 0, 0);
    double heading = 0;
    hEntity last = {}, base = {};
    std::vector<hRequest> links;
    for(int i = 0; i < LINKS; i++) {
        heading += ((i % 3) - 1) * 0.3 + 0.05;
        Vector next = at.Plus(Vector::From(cos(heading), sin(heading), 0).ScaledBy(5 + i % 4));
        hRequest hr = AddLine(at, next);
        links.push_back(hr);
        if(last.v) Constraint::ConstrainCoincident(last, hr.entity(1));
        if(!base.v) base = hr.entity(1);
        last = hr.entity(2);
        at = next;
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.DimensionAsChain(base));
    SS.TW.canvas = std::make_shared<CairoPixmapRenderer>();
    int n = Repeats(5);
    for(int shape : { 1, 10, 40, 98 }) {
        SS.GW.ClearSelection();
        std::vector<hEntity> chosen;
        for(int i = 0; i < shape; i++) {
            hEntity he = links[1 + i].entity(0);
            SS.GW.MakeSelected(he);
            chosen.push_back(he);
        }
        auto t = std::chrono::steady_clock::now();
        for(int k = 0; k < n; k++) SS.TW.Show();
        double show = MsSince(t) / n;
        t = std::chrono::steady_clock::now();
        int freedoms = 0;
        for(int k = 0; k < n; k++) {
            std::vector<hEntity> es = chosen;
            freedoms = SS.ShapeFreedoms(es);
        }
        double shapeMs = MsSince(t) / n;
        if(Timing()) {
            fprintf(stderr, "selection_page: %d lines selected of %d, %zu constraints: page "
                    "%.3f ms, of which its shape's freedoms (%d) %.3f ms\n", shape, LINKS,
                    (size_t)SK.constraint.n, show, freedoms, shapeMs);
        }
    }
    SS.GW.ClearSelection();
    SS.TW.canvas = nullptr;
}

// A solid of many faces, and after it a sketch with a line in it, as drawn on
// the solid; regenerated as a drag in the sketch does, from the sketch on.
TEST_CASE(sketch_after_solid) {
    CHECK_LOAD("../../analysis/dxf_import/workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    const int SQUARES = Timing() ? 16 : 4;
    for(int x = 0; x < SQUARES; x++) {
        for(int y = 0; y < SQUARES; y++) {
            Vector o = Vector::From(x * 10.0, y * 10.0, 0);
            Vector p0 = o.Plus(Vector::From(1, 1, 0)), p1 = o.Plus(Vector::From(9, 1, 0)),
                   p2 = o.Plus(Vector::From(9, 9, 0)), p3 = o.Plus(Vector::From(1, 9, 0));
            AddLine(p0, p1);
            AddLine(p1, p2);
            AddLine(p2, p3);
            AddLine(p3, p0);
        }
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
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
    hGroup he = e.h;
    SK.GetGroup(he)->clean = false;
    SS.GW.activeGroup = he;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SK.GetGroup(he)->Activate();

    Group s = {};
    s.visible = true;
    s.color = RGBi(100, 100, 100);
    s.scale = 1;
    s.type = Group::Type::DRAWING_3D;
    s.order = SK.GetGroup(he)->order + 1;
    SK.group.AddAndAssignId(&s);
    hGroup hs = s.h;
    SK.GetGroup(hs)->clean = false;
    SS.GW.activeGroup = hs;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SK.GetGroup(hs)->Activate();
    hRequest line = AddLine(Vector::From(0, 0, 20), Vector::From(10, 0, 20));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Group *gs = SK.GetGroup(hs);
    CHECK_TRUE(gs->IsSolvedOkay());
    CHECK_TRUE(gs->runningShell.surface.n == SK.GetGroup(he)->runningShell.surface.n);
    CHECK_TRUE(SK.GetGroup(he)->runningShell.surface.n >= 6 * SQUARES * SQUARES);

    int n = Repeats(3);
    hParam px = SK.GetEntity(line.entity(2))->param[0];
    auto t = std::chrono::steady_clock::now();
    for(int k = 0; k < n; k++) {
        SK.GetParam(px)->val = 10 + (k % 5);
        SS.MarkGroupDirty(hs);
        SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    }
    double ms = MsSince(t);
    gs = SK.GetGroup(hs);
    CHECK_TRUE(gs->IsSolvedOkay());
    CHECK_TRUE(gs->runningShell.surface.n == SK.GetGroup(he)->runningShell.surface.n);
    CHECK_TRUE(ShellPrint(&gs->runningShell) == ShellPrint(&SK.GetGroup(he)->runningShell));
    if(Timing()) {
        fprintf(stderr, "sketch_after_solid: %d surfaces, %d regenerations, %.3f ms each, "
                "shell %016llx\n", gs->runningShell.surface.n, n, ms / n,
                (unsigned long long)ShellPrint(&gs->runningShell));
    }

    // And with what's shown of it made, as it's drawn after each.
    SK.GetGroup(he)->GenerateDisplayItems();
    t = std::chrono::steady_clock::now();
    for(int k = 0; k < n; k++) {
        SK.GetParam(px)->val = 10 + (k % 5);
        SS.MarkGroupDirty(hs);
        SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
        SK.GetGroup(hs)->GenerateDisplayItems();
    }
    ms = MsSince(t);
    gs = SK.GetGroup(hs);
    CHECK_TRUE(gs->displayMesh.l.n > 0);
    CHECK_TRUE(DisplayPrint(gs) == CopiedPrint(SK.GetGroup(he)));
    if(Timing()) {
        fprintf(stderr, "sketch_after_solid shown: %d triangles, %d outlines, %.3f ms each, "
                "shown %016llx\n", gs->displayMesh.l.n, gs->displayOutlines.l.n, ms / n,
                (unsigned long long)DisplayPrint(gs));
    }

    // And the solid changed, the sketch has it as it is now, not as it was.
    uint64_t was = ShellPrint(&gs->runningShell);
    SK.GetParam(he.param(2))->val += 3;
    SS.MarkGroupDirty(he);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    gs = SK.GetGroup(hs);
    CHECK_TRUE(ShellPrint(&gs->runningShell) != was);
    CHECK_TRUE(ShellPrint(&gs->runningShell) == ShellPrint(&SK.GetGroup(he)->runningShell));
    uint64_t shownWas = DisplayPrint(gs);
    gs->GenerateDisplayItems();
    CHECK_TRUE(DisplayPrint(gs) != shownWas);
    CHECK_TRUE(DisplayPrint(gs) == CopiedPrint(SK.GetGroup(he)));
    // And without the edges shown, then with them again.
    bool edgesWere = SS.GW.showEdges, outlinesWere = SS.GW.showOutlines;
    SS.GW.showEdges = SS.GW.showOutlines = false;
    SS.MarkGroupDirty(hs);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    gs = SK.GetGroup(hs);
    gs->GenerateDisplayItems();
    CHECK_TRUE(gs->displayOutlines.l.n == 0);
    SS.GW.showEdges = true;
    SS.MarkGroupDirty(he);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    gs = SK.GetGroup(hs);
    gs->GenerateDisplayItems();
    CHECK_TRUE(gs->displayOutlines.l.n > 0);
    CHECK_TRUE(DisplayPrint(gs) == CopiedPrint(SK.GetGroup(he)));
    // Or no longer there, the extrusion suppressed; and there again after
    // that's undone.
    SS.UndoRemember();
    SK.GetGroup(he)->suppress = true;
    SS.MarkGroupDirty(he);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    CHECK_TRUE(SK.GetGroup(hs)->runningShell.surface.n == 0);
    SK.GetGroup(hs)->GenerateDisplayItems();
    CHECK_TRUE(SK.GetGroup(hs)->displayMesh.l.n == 0);
    SS.UndoUndo();
    gs = SK.GetGroup(hs);
    CHECK_TRUE(gs->runningShell.surface.n > 0);
    CHECK_TRUE(gs->runningShell.surface.n == SK.GetGroup(he)->runningShell.surface.n);
    CHECK_TRUE(ShellPrint(&gs->runningShell) == ShellPrint(&SK.GetGroup(he)->runningShell));
    gs->GenerateDisplayItems();
    CHECK_TRUE(gs->displayMesh.l.n > 0);
    CHECK_TRUE(DisplayPrint(gs) == CopiedPrint(SK.GetGroup(he)));
    SS.GW.showEdges = edgesWere;
    SS.GW.showOutlines = outlinesWere;
}

// A chain of links free in 3d, each its length, and at an angle to the one
// before: the equations of angles in 3d, which are big, with square roots and
// quotients, and many parameters each. Solved again and again as a drag
// would, each time with a length changed.
TEST_CASE(solve_3d_chain) {
    CHECK_LOAD("../../analysis/dxf_import/workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Group s = {};
    s.visible = true;
    s.color = RGBi(100, 100, 100);
    s.scale = 1;
    s.type = Group::Type::DRAWING_3D;
    s.order = SK.GetGroup(SS.GW.activeGroup)->order + 1;
    SK.group.AddAndAssignId(&s);
    hGroup hs = s.h;
    SK.GetGroup(hs)->clean = false;
    SS.GW.activeGroup = hs;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SK.GetGroup(hs)->Activate();
    const int LINKS = 40;
    Vector at = Vector::From(0, 0, 0);
    hRequest prev = {};
    std::vector<hConstraint> lengths;
    for(int i = 0; i < LINKS; i++) {
        double t = i * 0.7;
        Vector next = at.Plus(Vector::From(cos(t), sin(t), 0.3 + 0.2 * sin(2 * t)).ScaledBy(5));
        hRequest hr = AddLine(at, next);
        lengths.push_back(Constraint::Constrain(Constraint::Type::PT_PT_DISTANCE,
                                                hr.entity(1), hr.entity(2), Entity::NO_ENTITY));
        SK.GetConstraint(lengths.back())->valA = next.Minus(at).Magnitude();
        if(prev.v) {
            Constraint::ConstrainCoincident(prev.entity(2), hr.entity(1));
            hConstraint ha = Constraint::Constrain(Constraint::Type::ANGLE, Entity::NO_ENTITY,
                                                   Entity::NO_ENTITY, prev.entity(0),
                                                   hr.entity(0));
            SK.GetConstraint(ha)->ModifyToSatisfy();
        }
        prev = hr;
        at = next;
    }
    // Its derivatives, as written out, the same.
    System::checkPartials = true;
    System::partialsChecked = 0;
    System::partialsDiffered = 0;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    System::checkPartials = false;
    CHECK_TRUE(System::partialsChecked > 300);
    CHECK_TRUE(System::partialsDiffered == 0);
    Group *g = SK.GetGroup(hs);
    CHECK_TRUE(g->IsSolvedOkay());
    int n = Repeats(5);
    auto t = std::chrono::steady_clock::now();
    for(int k = 0; k < n; k++) {
        Constraint *c = SK.GetConstraint(lengths[(k * 7) % lengths.size()]);
        c->valA += (k % 2) ? -0.25 : 0.25;
        SS.MarkGroupDirty(hs);
        SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
        CHECK_TRUE(SK.GetGroup(hs)->IsSolvedOkay());
    }
    double ms = MsSince(t);
    if(Timing()) {
        fprintf(stderr, "solve_3d_chain: %zu constraints, dof %d, %d solves, %.3f ms each, "
                "params %016llx\n", (size_t)SK.constraint.n, SK.GetGroup(hs)->solved.dof, n,
                ms / n, (unsigned long long)ParamPrint());
    }
}

// Every equation's derivatives, as written without writing out again what
// doesn't depend on the parameter, the same, node for node, as each written
// out and folded: of every sketch the tests have, solved.
TEST_CASE(partials_as_written_out) {
    // The tests' own folder, and every sketch in it, or in one in it.
    std::vector<Platform::Path> files, dirs = {
        helper->GetAssetPath(__FILE__, "../../any").Parent().Expand() };
    while(!dirs.empty()) {
        Platform::Path dir = dirs.back();
        dirs.pop_back();
        std::vector<Platform::Path> entries;
        if(!Platform::ListDirectory(dir, &entries)) continue;
        for(const Platform::Path &e : entries) {
            if(e.HasExtension("slvs")) {
                files.push_back(e);
            } else if(e.Extension().empty()) {
                dirs.push_back(e);
            }
        }
    }
    std::sort(files.begin(), files.end(), [](const Platform::Path &a, const Platform::Path &b) {
        return a.raw < b.raw;
    });
    CHECK_TRUE(files.size() > 100);
    StubUndoMenus();
    System::checkPartials = true;
    System::partialsChecked = 0;
    System::partialsDiffered = 0;
    int loaded = 0;
    for(const Platform::Path &path : files) {
        // Not what the tests write, nor one with no groups to solve.
        if(path.FileName().find(".out") != std::string::npos) continue;
        if(!SS.LoadFromFile(path) || SK.group.IsEmpty()) continue;
        SS.AfterNewFile();
        // And again with what's free found, which writes them again for
        // each parameter.
        SS.GenerateAll(SolveSpaceUI::Generate::ALL, /*andFindFree=*/true);
        loaded++;
    }
    System::checkPartials = false;
    if(Timing()) {
        fprintf(stderr, "partials_as_written_out: %d sketches, %ld derivatives, %ld differed\n",
                loaded, System::partialsChecked, System::partialsDiffered);
    }
    CHECK_TRUE(loaded > 100);
    CHECK_TRUE(System::partialsChecked > 2000);
    CHECK_TRUE(System::partialsDiffered == 0);
}
