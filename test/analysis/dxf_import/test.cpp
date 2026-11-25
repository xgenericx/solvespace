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

// The sketch group of the fixture, which is active as it's loaded.
static hGroup SketchGroup() {
    for(hGroup h : SK.groupOrder) {
        Group *g = SK.GetGroup(h);
        if(g->type == Group::Type::DRAWING_WORKPLANE) return h;
    }
    return {};
}

// The point of the drawing that was at p where it was drawn.
static hEntity DrawnAt(hGroup hg, Vector p) {
    for(const Entity &e : SK.entity) {
        if(e.group == hg && e.type == Entity::Type::POINT_N_ROT_TRANS &&
           e.numPoint.Equals(p)) {
            return e.h;
        }
    }
    return Entity::NO_ENTITY;
}

static Vector At(hEntity he) {
    return SK.GetEntity(he)->PointGetNum();
}

// Imported to edit, into the active group, its ends constrained to meet and
// its lines horizontal or vertical: more than a group can solve. As a rigid
// drawing instead: linked into a group of its own, just before, as a part is,
// all of it placed by that group's position and rotation, held in the plane
// it was drawn in, where it was drawn; and the sketch as it was.
TEST_CASE(rigid_drawing) {
    const int N = 25;
    Platform::Path path = helper->GetAssetPath(__FILE__, "grid.dxf", "out");
    CHECK_TRUE(WriteFile(path, GridDxf(N)));
    const int lines = 2 * N * (N + 1);

    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    hGroup sketch = SketchGroup();
    ImportDxf(path, /*rigid=*/false);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetGroup(sketch)->solved.how == SolveResult::TOO_MANY_UNKNOWNS);

    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    int groups = SK.groupOrder.n, requests = RequestsIn(sketch),
        constraints = ConstraintsIn(sketch), order = SK.GetGroup(sketch)->order;
    auto started = std::chrono::steady_clock::now();
    ImportDxf(path, /*rigid=*/true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    double took = MsSince(started);
    hGroup hg = SS.GW.activeGroup;
    Group *g = SK.GetGroup(hg);
    CHECK_TRUE(hg != sketch && g->type == Group::Type::LINKED && g->fixedDrawing);
    CHECK_TRUE(SK.groupOrder.n == groups + 1);
    CHECK_TRUE(g->order == order && SK.GetGroup(sketch)->order == order + 1);
    CHECK_TRUE(RequestsIn(sketch) == requests && ConstraintsIn(sketch) == constraints);
    CHECK_TRUE(FileExists(g->linkFile));
    CHECK_TRUE(g->linkFile.FileStem() == path.FileStem() + " (rigid drawing)");
    // Every line, and its points; and held in the plane by its three own.
    int segments = 0;
    for(const Entity &e : SK.entity) {
        segments += (e.group == hg && e.type == Entity::Type::LINE_SEGMENT);
    }
    CHECK_TRUE(segments == lines);
    CHECK_TRUE(ConstraintsIn(hg) == 3);
    CHECK_TRUE(g->IsSolvedOkay() && g->solved.dof == 3);
    CHECK_TRUE(SK.GetGroup(sketch)->IsSolvedOkay());
    hEntity origin = g->DrawingDatum(0);
    CHECK_TRUE(origin.v != 0 && At(origin).Equals(Vector::From(0, 0, 0)));
    hEntity p21 = DrawnAt(hg, Vector::From(2, 1, 0));
    CHECK_TRUE(p21.v != 0 && At(p21).Equals(Vector::From(2, 1, 0)));
    fprintf(stderr, "%d lines imported as a rigid drawing in %.0f ms\n", lines, took);

    // Moved, as a whole: along, and turned, in its plane.
    double a = 30 * PI / 180;
    SK.GetParam(hg.param(0))->val = 3;
    SK.GetParam(hg.param(1))->val = 4;
    SK.GetParam(hg.param(3))->val = cos(a / 2);
    SK.GetParam(hg.param(6))->val = sin(a / 2);
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetGroup(hg)->IsSolvedOkay());
    Vector turned = Vector::From(2 * cos(a) - sin(a) + 3, 2 * sin(a) + cos(a) + 4, 0);
    CHECK_TRUE(At(p21).Equals(turned));

    // Constrained to what's before: its origin to the origin, in the plane,
    // leaving it to turn about it.
    Constraint c = {};
    c.group = hg;
    c.workplane = Request::HREQUEST_REFERENCE_XY.entity(0);
    c.type = Constraint::Type::POINTS_COINCIDENT;
    c.ptA = origin;
    c.ptB = Request::HREQUEST_REFERENCE_XY.entity(1);
    Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetGroup(hg)->IsSolvedOkay() && SK.GetGroup(hg)->solved.dof == 1);
    CHECK_TRUE(At(origin).Equals(Vector::From(0, 0, 0)));
    double r = sqrt(5.0);
    CHECK_TRUE(fabs(At(p21).Magnitude() - r) < 1e-6 && fabs(At(p21).z) < 1e-9);

    // And what's after constrained to it: a point of the sketch onto it.
    SS.GW.activeGroup = sketch;
    hEntity free = Entity::NO_ENTITY;
    for(const Request &rq : SK.request) {
        if(rq.group == sketch && rq.type == Request::Type::LINE_SEGMENT) free = rq.h.entity(1);
    }
    CHECK_TRUE(free.v != 0);
    c = {};
    c.group = sketch;
    c.workplane = SK.GetGroup(sketch)->activeWorkplane;
    c.type = Constraint::Type::POINTS_COINCIDENT;
    c.ptA = free;
    c.ptB = p21;
    Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    SS.MarkGroupDirty(sketch);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetGroup(sketch)->IsSolvedOkay());
    CHECK_TRUE(At(free).Equals(At(p21)));

    // Saved so, and loaded, linking the drawing's own file again.
    Vector was = At(p21);
    Platform::Path linked = SK.GetGroup(hg)->linkFile;
    Platform::Path saved = helper->GetAssetPath(__FILE__, "rigid.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(saved));
    CHECK_TRUE(SS.LoadFromFile(saved));
    SS.AfterNewFile();
    g = SK.GetGroup(hg);
    CHECK_TRUE(g->type == Group::Type::LINKED && g->fixedDrawing && g->IsSolvedOkay());
    CHECK_TRUE(At(p21).Equals(was));
    RemoveFile(saved);
    RemoveFile(linked);
    RemoveFile(path);
}

// A rigid drawing's line given a style of its own: drawn in it, through undo
// and saving and loading; and with that style deleted, in its own again, the
// style not made again for it.
TEST_CASE(rigid_drawing_line_styled) {
    Platform::Path path = helper->GetAssetPath(__FILE__, "styled.dxf", "out");
    CHECK_TRUE(WriteFile(path, GridDxf(2)));
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    ImportDxf(path, /*rigid=*/true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hGroup hg = SS.GW.activeGroup;
    hEntity line = {}, other = {};
    for(const Entity &e : SK.entity) {
        if(e.group != hg || e.type != Entity::Type::LINE_SEGMENT) continue;
        (line.v ? other : line) = e.h;
    }
    CHECK_TRUE(line.v && other.v);
    hStyle own = Style::ForEntity(line);

    uint32_t hs = Style::CreateCustomStyle(/*rememberForUndo=*/false);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(line);
    Style::AssignSelectionToStyle(hs);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Style::ForEntity(line).v == hs);
    CHECK_TRUE(Style::ForEntity(other).v == own.v);
    SS.UndoUndo();
    CHECK_TRUE(Style::ForEntity(line).v == own.v);
    SS.UndoRedo();
    CHECK_TRUE(Style::ForEntity(line).v == hs);

    Platform::Path linked = SK.GetGroup(hg)->linkFile;
    Platform::Path saved = helper->GetAssetPath(__FILE__, "styled.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(saved));
    CHECK_TRUE(SS.LoadFromFile(saved));
    SS.AfterNewFile();
    CHECK_TRUE(Style::ForEntity(line).v == hs);

    TextWindow::ScreenDeleteStyle(0, hs);
    CHECK_TRUE(Style::ForEntity(line).v == own.v);
    CHECK_TRUE(SK.style.FindByIdNoOops(hStyle{ hs }) == NULL);
    RemoveFile(saved);
    RemoveFile(linked);
    RemoveFile(path);
}

// A drawing of more lines than a sketch can have requests for, imported as a
// rigid drawing: put by as it's read, with each point made once, however many
// lines meet there; and of more entities than one group's handles hold, so
// linked into a group with two groups' worth of them, a group made after it
// given a handle past both. What's far into it is named, constrained to, and
// kept through undo and redo, and saved and loaded. It aborted on a handle
// that wasn't unique, past 32,767 lines.
TEST_CASE(rigid_drawing_past_a_group_of_handles) {
    const int N = 148;
    Platform::Path path = helper->GetAssetPath(__FILE__, "large.dxf", "out");
    CHECK_TRUE(WriteFile(path, GridDxf(N)));
    const int lines = 2 * N * (N + 1), points = (N + 1) * (N + 1);

    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    hGroup sketch = SketchGroup();
    int requests = RequestsIn(sketch);
    ImportDxf(path, /*rigid=*/true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hGroup hg = SS.GW.activeGroup;
    Group *g = SK.GetGroup(hg);
    CHECK_TRUE(hg != sketch && g->type == Group::Type::LINKED && g->fixedDrawing);
    CHECK_TRUE(RequestsIn(sketch) == requests && SK.request.MaximumId() < 0x4000);
    CHECK_TRUE(g->IsSolvedOkay() && g->solved.dof == 3);
    int segments = 0, pts = 0, all = 0;
    for(const Entity &e : SK.entity) {
        if(e.group != hg) continue;
        all++;
        segments += (e.type == Entity::Type::LINE_SEGMENT);
        pts += e.IsPoint();
    }
    CHECK_TRUE(segments == lines && pts == points + 3);
    CHECK_TRUE(all > 0xffff && g->EntityBlocks() == 2);
    // Listed together, and gone through as the group's, all of them.
    int start, end, through = 0;
    SS.GW.ListedAt(hg, &start, &end);
    CHECK_TRUE(end - start == all);
    SK.ForEachEntityOf(hg, [&](Entity &e) { through++; });
    CHECK_TRUE(through == all);
    // The last point drawn, in the second group's worth of handles.
    hEntity far = DrawnAt(hg, Vector::From(N, N, 0));
    CHECK_TRUE(far.v >= hg.entity(0x10000).v);
    CHECK_TRUE(SK.GetEntity(far)->DescriptionString() == g->DescriptionString());

    // A group after it, past its handles; and a point of the sketch
    // constrained onto that far one.
    Group ng = {};
    ng.type = Group::Type::DRAWING_3D;
    ng.visible = true;
    ng.order = SK.GetGroup(sketch)->order + 1;
    SK.AddGroupAndAssignId(&ng);
    CHECK_TRUE(ng.h.v == hg.v + 2);
    SS.GW.activeGroup = sketch;
    hEntity free = Entity::NO_ENTITY;
    for(const Request &rq : SK.request) {
        if(rq.group == sketch && rq.type == Request::Type::LINE_SEGMENT) free = rq.h.entity(1);
    }
    CHECK_TRUE(free.v != 0);
    Constraint c = {};
    c.group = sketch;
    c.workplane = SK.GetGroup(sketch)->activeWorkplane;
    c.type = Constraint::Type::POINTS_COINCIDENT;
    c.ptA = free;
    c.ptB = far;
    Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    SS.MarkGroupDirty(sketch);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetGroup(sketch)->IsSolvedOkay());
    CHECK_TRUE(At(free).Equals(Vector::From(N, N, 0)));

    // Undone, the drawing's gone; redone, it's back as it was.
    SS.UndoUndo();
    CHECK_TRUE(SK.group.FindByIdNoOops(hg) == nullptr);
    SS.UndoRedo();
    CHECK_TRUE(SK.GetGroup(hg)->EntityBlocks() == 2);
    CHECK_TRUE(At(far).Equals(Vector::From(N, N, 0)) && At(free).Equals(At(far)));

    // Saved, and loaded.
    Platform::Path linked = SK.GetGroup(hg)->linkFile;
    Platform::Path saved = helper->GetAssetPath(__FILE__, "large.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(saved));
    SS.ForgetLinkedLoads();
    CHECK_TRUE(SS.LoadFromFile(saved));
    SS.AfterNewFile();
    g = SK.GetGroup(hg);
    CHECK_TRUE(g->IsSolvedOkay() && g->EntityBlocks() == 2);
    CHECK_TRUE(SK.GetGroup(sketch)->IsSolvedOkay() && At(free).Equals(At(far)));
    CHECK_TRUE(At(far).Equals(Vector::From(N, N, 0)));
    RemoveFile(saved);
    RemoveFile(linked);
    RemoveFile(path);
}

// Imported to edit, a drawing of more than a sketch can have requests for is
// refused, and the sketch left as it was; it aborted on a handle that wasn't
// unique, past 32,767 lines.
TEST_CASE(too_large_to_edit) {
    const int N = 91;
    Platform::Path path = helper->GetAssetPath(__FILE__, "too-large.dxf", "out");
    CHECK_TRUE(WriteFile(path, GridDxf(N)));

    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    hGroup sketch = SketchGroup();
    int groups = SK.group.n, requests = SK.request.n, constraints = SK.constraint.n;
    ImportDxf(path, /*rigid=*/false);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.group.n == groups && SK.request.n == requests);
    CHECK_TRUE(SK.constraint.n == constraints);
    CHECK_TRUE(SK.GetGroup(sketch)->IsSolvedOkay());
    RemoveFile(path);
}

// A cubic spline of fewer than four control points, and an insert of a block
// the file doesn't have, as some DWGs have, passed over, and the rest
// imported, to edit or as a rigid drawing; the first was read past its end,
// the second aborted.
TEST_CASE(dxf_with_what_cant_be_read) {
    Platform::Path path = helper->GetAssetPath(__FILE__, "unreadable.dxf", "out");
    CHECK_TRUE(WriteFile(path, "0\nSECTION\n2\nENTITIES\n"
                               "0\nSPLINE\n8\n0\n71\n3\n73\n2\n"
                               "10\n0\n20\n0\n30\n0\n10\n1\n20\n1\n30\n0\n"
                               "0\nINSERT\n8\n0\n2\nNOT-THERE\n10\n0\n20\n0\n30\n0\n"
                               "0\nLINE\n8\n0\n10\n0\n20\n0\n30\n0\n11\n5\n21\n0\n31\n0\n"
                               "0\nENDSEC\n0\nEOF\n"));
    for(bool rigid : { false, true }) {
        CHECK_LOAD("workplane.slvs");
        StubUndoMenus();
        hGroup sketch = SketchGroup();
        auto count = [](hGroup hg, Entity::Type type) {
            int n = 0;
            for(const Entity &e : SK.entity) n += (e.group == hg && e.type == type);
            return n;
        };
        int before = count(sketch, Entity::Type::LINE_SEGMENT);
        ImportDxf(path, rigid);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        hGroup hg = rigid ? SS.GW.activeGroup : sketch;
        CHECK_TRUE(count(hg, Entity::Type::LINE_SEGMENT) == (rigid ? 1 : before + 1));
        CHECK_TRUE(count(hg, Entity::Type::CUBIC) == 0);
        if(rigid) RemoveFile(SK.GetGroup(hg)->linkFile);
    }
    RemoveFile(path);
}

// A rigid drawing's lines in the styles of their layers, as imported to edit;
// they were all in the default style.
TEST_CASE(rigid_drawing_styled) {
    Platform::Path path = helper->GetAssetPath(__FILE__, "styled.dxf", "out");
    CHECK_TRUE(WriteFile(path, "0\nSECTION\n2\nENTITIES\n"
                               "0\nLINE\n8\n0\n62\n1\n10\n0\n20\n0\n30\n0\n11\n5\n21\n0\n31\n0\n"
                               "0\nLINE\n8\n0\n10\n0\n20\n1\n30\n0\n11\n5\n21\n1\n31\n0\n"
                               "0\nENDSEC\n0\nEOF\n"));
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    ImportDxf(path, /*rigid=*/true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hGroup hg = SS.GW.activeGroup;
    int red = 0, plain = 0;
    for(const Entity &e : SK.entity) {
        if(e.group != hg || e.type != Entity::Type::LINE_SEGMENT) continue;
        if(e.style.v >= Style::FIRST_CUSTOM && Style::Color(e.style).Equals(RGBi(255, 0, 0))) {
            red++;
        } else {
            plain++;
        }
    }
    CHECK_TRUE(red == 1 && plain == 1);
    RemoveFile(SK.GetGroup(hg)->linkFile);
    RemoveFile(path);
}

// As the sketch after it is solved again, at each frame of a drag or a move,
// the drawing's entities are kept as they are, with the curves they're drawn
// with, and the box round them, rather than made again; and are the same as
// made again. Moved, or its file loaded again, they're made again.
TEST_CASE(rigid_drawing_kept_while_moving_over) {
    const int N = 10;
    Platform::Path path = helper->GetAssetPath(__FILE__, "kept.dxf", "out");
    CHECK_TRUE(WriteFile(path, GridDxf(N)));
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    hGroup sketch = SketchGroup();
    ImportDxf(path, /*rigid=*/true);
    hGroup hg = SS.GW.activeGroup;
    SS.GW.activeGroup = sketch;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Group *g = SK.GetGroup(hg);
    CHECK_TRUE(g->type == Group::Type::LINKED && !g->entitiesKept);
    hEntity p21 = DrawnAt(hg, Vector::From(2, 1, 0));
    CHECK_TRUE(p21.v != 0);
    hEntity line = Entity::NO_ENTITY;
    int count = 0;
    for(const Entity &e : SK.entity) {
        if(e.group != hg) continue;
        count++;
        if(e.type == Entity::Type::LINE_SEGMENT) line = e.h;
    }
    double tol = SS.chordTolCalculated;
    auto curvesOf = [&]() { return SK.GetEntity(line)->beziers.l.n; };
    SK.GetEntity(line)->GetOrGenerateBezierCurves();
    CHECK_TRUE(curvesOf() > 0);

    // The sketch solved again: the drawing's kept, curves and all.
    SS.MarkGroupDirty(sketch);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    g = SK.GetGroup(hg);
    CHECK_TRUE(g->entitiesKept && g->boxKnown);
    CHECK_TRUE(SK.GetGroup(sketch)->IsSolvedOkay());
    CHECK_TRUE(curvesOf() > 0);
    CHECK_TRUE(EXACT(SS.chordTolCalculated == tol));
    int kept = 0;
    for(const Entity &e : SK.entity) kept += (e.group == hg);
    CHECK_TRUE(kept == count);
    CHECK_TRUE(At(p21).Equals(Vector::From(2, 1, 0)));
    uint64_t look = SS.GW.SteadyLook();
    SS.MarkGroupDirty(sketch);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    CHECK_TRUE(SS.GW.SteadyLook() == look);
    // Hidden, it looks otherwise, and is drawn again.
    g->visible = false;
    CHECK_TRUE(SS.GW.SteadyLook() != look);
    g->visible = true;

    // And the same as made again, every one where it was.
    std::vector<std::pair<uint32_t, Vector>> was;
    for(Entity &e : SK.entity) {
        if(e.group == hg && e.IsPoint()) was.push_back({ e.h.v, e.PointGetNum() });
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(!SK.GetGroup(hg)->entitiesKept && curvesOf() == 0);
    bool same = true;
    for(auto &w : was) {
        Entity *e = SK.entity.FindByIdNoOops(hEntity{ w.first });
        same = same && e && e->PointGetNum().Equals(w.second);
    }
    CHECK_TRUE(same && !was.empty());
    CHECK_TRUE(EXACT(SS.chordTolCalculated == tol));

    // Moved, it's made again, where it's moved to; though not marked dirty.
    SS.MarkGroupDirty(sketch);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    CHECK_TRUE(SK.GetGroup(hg)->entitiesKept);
    // (Made again as the box is found, and kept after that.)
    SK.GetEntity(line)->GetOrGenerateBezierCurves();
    CHECK_TRUE(curvesOf() > 0);
    SK.GetParam(hg.param(0))->val = 3;
    SS.MarkGroupDirty(sketch);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    CHECK_TRUE(curvesOf() == 0);
    CHECK_TRUE(SK.GetGroup(hg)->madeFrom == SK.GetGroup(hg)->LinkedStamp());
    CHECK_TRUE(At(p21).Equals(Vector::From(5, 1, 0)));
    SS.MarkGroupDirty(sketch);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    CHECK_TRUE(SK.GetGroup(hg)->entitiesKept);
    CHECK_TRUE(At(p21).Equals(Vector::From(5, 1, 0)));

    // Its file loaded again, as it was, it's the same load, and kept.
    SK.GetEntity(line)->GetOrGenerateBezierCurves();
    CHECK_TRUE(curvesOf() > 0);
    uint32_t loaded = SK.GetGroup(hg)->impLoaded;
    CHECK_TRUE(SS.ReloadAllLinked(SS.saveFile));
    CHECK_TRUE(SK.GetGroup(hg)->impLoaded == loaded);
    SS.MarkGroupDirty(sketch);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    CHECK_TRUE(SK.GetGroup(hg)->entitiesKept && curvesOf() > 0);

    // Written since, though to no difference, made again.
    std::string data;
    CHECK_TRUE(ReadFile(SK.GetGroup(hg)->linkFile, &data));
    CHECK_TRUE(WriteFile(SK.GetGroup(hg)->linkFile, data + "\n"));
    CHECK_TRUE(SS.ReloadAllLinked(SS.saveFile));
    CHECK_TRUE(SK.GetGroup(hg)->impLoaded != loaded);
    SS.MarkGroupDirty(sketch);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    CHECK_TRUE(curvesOf() == 0);
    kept = 0;
    for(const Entity &e : SK.entity) kept += (e.group == hg);
    CHECK_TRUE(kept == count);
    RemoveFile(SK.GetGroup(hg)->linkFile);
    RemoveFile(path);
}

// A drawing kept, set up to hover over: the grid, with a circle and an arc
// over it; linked as a rigid drawing just before the sketch, which is solved
// again so that the drawing's entities are kept; viewed square on, the
// drawing across the middle of the view.
static void KeptDrawingToHover(Test::Helper *helper, Platform::Path path, hGroup *drawing) {
    std::string dxf = GridDxf(10);
    dxf.erase(dxf.find("0\nENDSEC"));
    dxf += "0\nCIRCLE\n8\n0\n10\n5\n20\n5\n30\n0\n40\n2.5\n";
    dxf += "0\nARC\n8\n0\n10\n3\n20\n7\n30\n0\n40\n1.5\n50\n30\n51\n200\n";
    dxf += "0\nENDSEC\n0\nEOF\n";
    CHECK_TRUE(WriteFile(path, dxf));
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    hGroup sketch = SketchGroup();
    ImportDxf(path, /*rigid=*/true);
    hGroup hg = SS.GW.activeGroup;
    *drawing = hg;
    SS.GW.activeGroup = sketch;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.MarkGroupDirty(sketch);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    CHECK_TRUE(SK.GetGroup(hg)->entitiesKept && SK.IsKept(hg));
    SS.GW.offset    = Vector::From(-5, -5, 0);
    SS.GW.projRight = Vector::From(1, 0, 0);
    SS.GW.projUp    = Vector::From(0, 1, 0);
    SS.GW.scale     = 20;
}

// Hovered all over the view: what's hovered, and all that could have been,
// in order, as near and as deep, the same whether every entity is tried or
// only those whose boxes on the screen are near enough the mouse; and how
// often it's the drawing's, and of those a point, or a curve.
static void HoverAllOver(Test::Helper *helper, hGroup drawing,
                         int *hovers, int *points, int *curves) {
    *hovers = *points = *curves = 0;
    bool same = true;
    for(double x = -150; x <= 150; x += 2.5) {
        for(double y = -105; y <= 105; y += 2.5) {
            Point2d mp = Point2d::From(x, y);
            SS.GW.pickWithoutCulling = true;
            SS.GW.HitTestMakeSelection(mp);
            std::vector<GraphicsWindow::Hover> every(SS.GW.hoverList.begin(),
                                                     SS.GW.hoverList.end());
            GraphicsWindow::Selection all = SS.GW.hover;
            SS.GW.pickWithoutCulling = false;
            SS.GW.HitTestMakeSelection(mp);
            same = same && SS.GW.hover.Equals(&all) &&
                   SS.GW.hoverList.n == (int)every.size();
            for(int i = 0; same && i < SS.GW.hoverList.n; i++) {
                GraphicsWindow::Hover &a = SS.GW.hoverList[i], &b = every[i];
                same = a.selection.Equals(&b.selection) && a.zIndex == b.zIndex &&
                       EXACT(a.distance == b.distance) && EXACT(a.depth == b.depth);
            }
            Entity *e = SK.entity.FindByIdNoOops(SS.GW.hover.entity);
            if(e != NULL && e->group == drawing) {
                *hovers += 1;
                *points += e->IsPoint();
                *curves += (e->type == Entity::Type::LINE_SEGMENT ||
                            e->type == Entity::Type::CIRCLE ||
                            e->type == Entity::Type::ARC_OF_CIRCLE);
            }
        }
    }
    SS.GW.hover = {};
    CHECK_TRUE(same);
}

// Hovering over a large drawing tries only what's near the mouse; and picks
// just what it would have trying everything: points before lines, the active
// group's before others', nothing hidden. So too zoomed, turned, seen in
// perspective, its lines drawn wider, the group hidden, or moved since its
// entities were made.
TEST_CASE(kept_drawing_hovered_as_if_all_tried) {
    Platform::Path path = helper->GetAssetPath(__FILE__, "hovered.dxf", "out");
    hGroup hg;
    KeptDrawingToHover(helper, path, &hg);
    int count = 0;
    for(const Entity &e : SK.entity) count += (e.group == hg);

    int hovers, points, curves;
    HoverAllOver(helper, hg, &hovers, &points, &curves);
    CHECK_TRUE(hovers > 0 && points > 0 && curves > 0);
    // The drawing's boxes were found, all of its entities', and kept.
    CHECK_TRUE(SS.GW.pickBoxes.count(hg.v) == 1);
    CHECK_TRUE((int)SS.GW.pickBoxes[hg.v].box.size() == count);
    uint32_t view = SS.GW.cached.view;
    HoverAllOver(helper, hg, &hovers, &points, &curves);
    CHECK_TRUE(SS.GW.cached.view == view && SS.GW.pickBoxes[hg.v].view == view);

    // Zoomed in, so that much of it's out of the view.
    SS.GW.scale = 90;
    HoverAllOver(helper, hg, &hovers, &points, &curves);
    CHECK_TRUE(hovers > 0 && SS.GW.cached.view != view);
    SS.GW.scale = 20;

    // Turned, and in perspective.
    SS.GW.projRight = Vector::From(1, 0.3, 0.2).WithMagnitude(1);
    SS.GW.projUp    = Vector::From(-0.2, 1, 0.4);
    SS.GW.NormalizeProjectionVectors();
    SS.usePerspectiveProj = true;
    double tangent = SS.cameraTangent;
    SS.cameraTangent = 0.01;
    HoverAllOver(helper, hg, &hovers, &points, &curves);
    CHECK_TRUE(hovers > 0);
    SS.usePerspectiveProj = false;
    SS.cameraTangent = tangent;
    SS.GW.projRight = Vector::From(1, 0, 0);
    SS.GW.projUp    = Vector::From(0, 1, 0);

    // The lines of an inactive group drawn wide, so that they're picked
    // further from them.
    Style *s = Style::Get({ Style::INACTIVE_GRP });
    double width = s->width;
    s->width = 30;
    int narrower = hovers;
    HoverAllOver(helper, hg, &hovers, &points, &curves);
    CHECK_TRUE(hovers > narrower);
    s->width = width;

    // Hidden, nothing of it's hovered.
    SK.GetGroup(hg)->visible = false;
    HoverAllOver(helper, hg, &hovers, &points, &curves);
    CHECK_TRUE(hovers == 0);
    SK.GetGroup(hg)->visible = true;

    // Moved, as by a drag, its entities not made again yet: its points are
    // tried where they are now, not where their boxes were found.
    SK.GetParam(hg.param(0))->val = 2;
    HoverAllOver(helper, hg, &hovers, &points, &curves);
    CHECK_TRUE(hovers > 0);
    SK.GetParam(hg.param(0))->val = 0;

    RemoveFile(SK.GetGroup(hg)->linkFile);
    RemoveFile(path);
}

// A batch that counts how many times it's drawn into, and what of entities.
class CountedBatch : public BatchCanvas {
public:
    int finalized = 0;
    int edges     = 0;
    int points    = 0;

    void Clear() override {
        Canvas::Clear();
        edges = points = 0;
    }
    void DrawLine(const Vector &a, const Vector &b, hStroke hcs) override {}
    void DrawEdges(const SEdgeList &el, hStroke hcs) override { edges += el.l.n; }
    bool DrawBeziers(const SBezierList &bl, hStroke hcs) override { return false; }
    void DrawOutlines(const SOutlineList &ol, hStroke hcs, DrawOutlinesAs drawAs) override {}
    void DrawVectorText(const std::string &text, double height,
                        const Vector &o, const Vector &u, const Vector &v,
                        hStroke hcs) override {}
    void DrawQuad(const Vector &a, const Vector &b, const Vector &c, const Vector &d,
                  hFill hcf) override {}
    void DrawPoint(const Vector &o, hStroke hcs) override { points++; }
    void DrawPolygon(const SPolygon &p, hFill hcf) override {}
    void DrawMesh(const SMesh &m, hFill hcfFront, hFill hcfBack) override {}
    void DrawFaces(const SMesh &m, const std::vector<uint32_t> &faces, hFill hcf) override {}
    void DrawPixmap(std::shared_ptr<const Pixmap> pm,
                    const Vector &o, const Vector &u, const Vector &v,
                    const Point2d &ta, const Point2d &tb, hFill hcf) override {}
    void InvalidatePixmap(std::shared_ptr<const Pixmap> pm) override {}
    void Finalize() override { finalized++; }
    void Draw() override {}
};

static void DrawWithBatches() {
    Camera camera = {};
    camera.pixelRatio = 1;
    camera.width = 300;
    camera.height = 300;
    camera.projUp = SS.GW.projUp;
    camera.projRight = SS.GW.projRight;
    camera.offset = SS.GW.offset;
    camera.scale = SS.GW.scale;
    CairoPixmapRenderer canvas;
    canvas.SetLighting(SS.GW.GetLighting());
    canvas.SetCamera(camera);
    canvas.Init();
    canvas.StartFrame();
    SS.GW.Draw(&canvas);
    canvas.FlushFrame();
    canvas.FinishFrame();
    canvas.Clear();
}

// The drawing's batch is drawn again only as how it looks changes: not as a
// selection's cleared, or anything else is drawn again, but as a style it's
// drawn in, or how it's shown, changes. And as it is, with the rest drawn
// by themselves.
TEST_CASE(kept_drawing_batch_drawn_again_as_it_looks_otherwise) {
    Platform::Path path = helper->GetAssetPath(__FILE__, "batched.dxf", "out");
    hGroup hg;
    KeptDrawingToHover(helper, path, &hg);
    auto steady = std::make_shared<CountedBatch>();
    auto rest = std::make_shared<CountedBatch>();
    SS.GW.steadyCanvas = steady;
    SS.GW.persistentCanvas = rest;
    SS.GW.steadyDrawnAs = 0;
    SS.GW.persistentDirty = true;

    DrawWithBatches();
    CHECK_TRUE(steady->finalized == 1 && rest->finalized == 1);
    int edges = steady->edges, points = steady->points;
    CHECK_TRUE(edges > 0 && points > 0);
    // Of the drawing's lines, none but in the drawing's batch.
    int lines = 0;
    for(const Entity &e : SK.entity) {
        lines += (e.group == hg && e.type == Entity::Type::LINE_SEGMENT);
    }
    CHECK_TRUE(lines == 220 && edges >= lines);
    CHECK_TRUE(rest->edges < lines);
    // A style lazily made as it's first drawn in, drawn again the once.
    DrawWithBatches();
    int finalized = steady->finalized;

    // Esc, a line of the drawing selected: the rest drawn again; the
    // drawing not.
    for(const Entity &e : SK.entity) {
        if(e.group == hg && e.type == Entity::Type::LINE_SEGMENT) {
            SS.GW.MakeSelected(e.h);
            break;
        }
    }
    SS.GW.MenuEdit(Command::UNSELECT_ALL);
    CHECK_TRUE(SS.GW.selection.IsEmpty());
    CHECK_TRUE(SS.GW.persistentDirty);
    DrawWithBatches();
    CHECK_TRUE(steady->finalized == finalized && rest->finalized > 1);
    CHECK_TRUE(steady->edges == edges);
    // Nor when the mesh is shown otherwise, which marks it all dirty.
    SS.GW.showMesh = !SS.GW.showMesh;
    SS.GW.persistentDirty = true;
    DrawWithBatches();
    CHECK_TRUE(steady->finalized == finalized);
    SS.GW.showMesh = !SS.GW.showMesh;
    // Nor after the sketch is solved again.
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    DrawWithBatches();
    CHECK_TRUE(steady->finalized == finalized);

    // A style's colour changed: drawn again; and changed back, again.
    Style *s = Style::Get({ Style::INACTIVE_GRP });
    RgbaColor color = s->color;
    s->color = RGBi(10, 200, 30);
    DrawWithBatches();
    CHECK_TRUE(steady->finalized == finalized + 1 && steady->edges == edges);
    s->color = color;
    DrawWithBatches();
    CHECK_TRUE(steady->finalized == finalized + 2);
    // And its points hidden: drawn again, without them.
    SS.GW.showPoints = !SS.GW.showPoints;
    DrawWithBatches();
    CHECK_TRUE(steady->finalized == finalized + 3);
    CHECK_TRUE(steady->points == 0 && steady->edges == edges);
    SS.GW.showPoints = !SS.GW.showPoints;

    SS.GW.steadyCanvas = NULL;
    SS.GW.persistentCanvas = NULL;
    RemoveFile(SK.GetGroup(hg)->linkFile);
    RemoveFile(path);
}

// Where the drawing's points are, by handle.
static std::map<uint32_t, Vector> PointsOf(hGroup hg) {
    std::map<uint32_t, Vector> points;
    for(Entity &e : SK.entity) {
        if(e.group == hg && e.IsPoint()) points[e.h.v] = e.PointGetNum();
    }
    return points;
}

static bool SamePoints(const std::map<uint32_t, Vector> &a,
                       const std::map<uint32_t, Vector> &b) {
    if(a.size() != b.size()) return false;
    for(auto &it : a) {
        auto jt = b.find(it.first);
        if(jt == b.end() || !jt->second.Equals(it.second)) return false;
    }
    return true;
}

// Undo, of a change to the sketch drawn over a drawing, loads the drawing's
// file again only if it's been written since, to something else: the same,
// it's the same load, and everything is as it was; else what's there now.
TEST_CASE(rigid_drawing_through_undo) {
    Platform::Path path = helper->GetAssetPath(__FILE__, "undone.dxf", "out");
    CHECK_TRUE(WriteFile(path, GridDxf(6)));
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    hGroup sketch = SketchGroup();
    ImportDxf(path, /*rigid=*/true);
    hGroup hg = SS.GW.activeGroup;
    SS.GW.activeGroup = sketch;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Group *g = SK.GetGroup(hg);
    Platform::Path linked = g->linkFile;
    uint32_t loaded = g->impLoaded;
    int imported = g->impEntity.n;
    size_t mapped = g->remap.size();
    std::map<uint32_t, Vector> points = PointsOf(hg);
    CHECK_TRUE(!points.empty());
    int requests = RequestsIn(sketch);

    // A line drawn in the sketch, and undone, and done again.
    SS.UndoRemember();
    SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(RequestsIn(sketch) == requests + 1);
    // What the drawing's group maps since isn't in what's remembered.
    SK.GetGroup(hg)->Remap(hEntity{ 0x7fff0001 }, 3);
    CHECK_TRUE(SK.GetGroup(hg)->remap.size() == mapped + 1);
    SS.UndoUndo();
    g = SK.GetGroup(hg);
    CHECK_TRUE(RequestsIn(sketch) == requests);
    CHECK_TRUE(g->impLoaded == loaded && g->impEntity.n == imported);
    CHECK_TRUE(g->remap.size() == mapped && g->IsSolvedOkay());
    CHECK_TRUE(SamePoints(PointsOf(hg), points));
    CHECK_TRUE(SK.GetGroup(sketch)->IsSolvedOkay());
    SS.UndoRedo();
    CHECK_TRUE(RequestsIn(sketch) == requests + 1);
    CHECK_TRUE(SK.GetGroup(hg)->impLoaded == loaded);
    CHECK_TRUE(SamePoints(PointsOf(hg), points));
    // And kept after, as the sketch is solved again.
    SS.MarkGroupDirty(sketch);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    CHECK_TRUE(SK.GetGroup(hg)->entitiesKept);

    // The file written since, the same length, a point of it elsewhere: what's
    // there now is loaded.
    std::string data;
    CHECK_TRUE(ReadFile(linked, &data));
    size_t at = data.find("Entity.actPoint.x=2.");
    CHECK_TRUE(at != std::string::npos);
    data[at + strlen("Entity.actPoint.x=")] = '9';
    CHECK_TRUE(WriteFile(linked, data));
    SS.UndoUndo();
    g = SK.GetGroup(hg);
    CHECK_TRUE(RequestsIn(sketch) == requests);
    CHECK_TRUE(g->impLoaded != loaded && g->impEntity.n == imported);
    std::map<uint32_t, Vector> moved = PointsOf(hg);
    CHECK_TRUE(moved.size() == points.size() && !SamePoints(moved, points));
    loaded = g->impLoaded;

    // And with a line fewer, one fewer.
    std::vector<Entity> fewer;
    bool dropped = false;
    for(const Entity &e : g->impEntity) {
        if(!dropped && e.type == Entity::Type::LINE_SEGMENT) {
            dropped = true;
            continue;
        }
        fewer.push_back(e);
    }
    CHECK_TRUE(SS.SaveEntitiesToFile(linked, fewer));
    SS.UndoRedo();
    g = SK.GetGroup(hg);
    CHECK_TRUE(RequestsIn(sketch) == requests + 1);
    CHECK_TRUE(g->impLoaded != loaded && g->impEntity.n == imported - 1);
    RemoveFile(linked);
    RemoveFile(path);
}

// A line drawn in the drawing's own group, and then the sketch after it made
// active: the drawing is kept as it was, but the line made again, just the
// once, where it was drawn; and so as each frame of a change after it is.
TEST_CASE(line_drawn_in_rigid_drawing) {
    Platform::Path path = helper->GetAssetPath(__FILE__, "drawn-in.dxf", "out");
    CHECK_TRUE(WriteFile(path, GridDxf(4)));
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    hGroup sketch = SketchGroup();
    ImportDxf(path, /*rigid=*/true);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(hg != sketch);
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    CHECK_TRUE(SK.GetRequest(hr)->group == hg);
    Vector ends[2] = { Vector::From(1, 7, 0), Vector::From(3, 8, 0) };
    for(int i = 0; i < 2; i++) SK.GetEntity(hr.entity(1 + i))->PointForceTo(ends[i]);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetGroup(hg)->IsSolvedOkay());

    SS.GW.activeGroup = sketch;
    SK.GetGroup(sketch)->Activate();
    SS.GenerateAll();
    for(int frame = 0; frame < 3; frame++) {
        SS.MarkGroupDirty(sketch);
        SS.GenerateAll();
        CHECK_TRUE(SK.GetGroup(hg)->entitiesKept);
        int made = 0;
        for(const Entity &e : SK.entity) made += (e.h.isFromRequest() && e.h.request() == hr);
        CHECK_TRUE(made == 3);
        for(int i = 0; i < 2; i++) CHECK_TRUE(At(hr.entity(1 + i)).Equals(ends[i]));
    }
    RemoveFile(SK.GetGroup(hg)->linkFile);
    RemoveFile(path);
}

// Read just the once, checking as it goes whether it's 3d; and one that is,
// found so only once it's read, isn't left half in the workplane, but all of
// it in 3d, as construction, as when that was checked first. And as a rigid
// drawing, free in 3d, as a part is.
TEST_CASE(dxf_in_3d_read_again) {
    std::string dxf = GridDxf(2);
    dxf.insert(dxf.find("0\nENDSEC"), "0\nLINE\n8\n0\n10\n0\n20\n0\n30\n5\n11\n1\n21\n0\n31\n5\n");
    Platform::Path path = helper->GetAssetPath(__FILE__, "lifted.dxf", "out");
    CHECK_TRUE(WriteFile(path, dxf));
    const int lines = 2 * 2 * 3 + 1;

    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    hGroup sketch = SS.GW.activeGroup;
    int before = RequestsIn(sketch);
    ImportDxf(path, /*rigid=*/false);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.GW.activeGroup == sketch && RequestsIn(sketch) == before + lines);
    bool lifted = false;
    for(const Request &r : SK.request) {
        if(r.group != sketch || r.type != Request::Type::LINE_SEGMENT) continue;
        if(r.h.v <= 5) continue;
        CHECK_TRUE(r.construction && r.workplane == Entity::FREE_IN_3D);
        lifted = lifted || fabs(At(r.h.entity(1)).z - 5) < 1e-9;
    }
    CHECK_TRUE(lifted);

    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    ImportDxf(path, /*rigid=*/true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hGroup hg = SS.GW.activeGroup;
    Group *g = SK.GetGroup(hg);
    CHECK_TRUE(g->type == Group::Type::LINKED && ConstraintsIn(hg) == 0);
    CHECK_TRUE(g->IsSolvedOkay() && g->solved.dof == 6);
    CHECK_TRUE(DrawnAt(hg, Vector::From(1, 0, 5)).v != 0);
    RemoveFile(g->linkFile);
    RemoveFile(path);
}

// A point kept apart from what it's part of in the user's drawing, if given,
// dragged toward it: how long each step of the drag takes.
TEST_CASE(overlap_with_drawing_given) {
    const char *file = getenv("IMPORT_DXF");
    if(!file) return;
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    hGroup sketch = SketchGroup();
    ImportDxf(Platform::Path::From(file), /*rigid=*/true);
    hGroup hg = SS.GW.activeGroup;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    // A line of the drawing near the middle of it, and a point near it.
    BBox box = SK.CalculateEntityBBox(/*includeInvisibles=*/true);
    Vector mid = box.minp.Plus(box.maxp).ScaledBy(0.5);
    hEntity near = {};
    double best = VERY_POSITIVE;
    for(const Entity &e : SK.entity) {
        if(e.group != hg || e.type != Entity::Type::LINE_SEGMENT) continue;
        double d = SK.GetEntity(e.point[0])->PointGetNum().Minus(mid).Magnitude();
        if(d < best) {
            best = d;
            near = e.h;
        }
    }
    CHECK_TRUE(near.v != 0);
    SS.GW.activeGroup = sketch;
    SK.GetGroup(sketch)->Activate();
    Vector at = SK.GetEntity(SK.GetEntity(near)->point[0])->PointGetNum();
    hRequest hr = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    hEntity p = hr.entity(0);
    SK.GetEntity(p)->PointForceTo(at.Plus(Vector::From(200, 200, 0)));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Constraint c = {};
    c.group = sketch;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = Constraint::Type::OVERLAP_APART;
    c.entityA = p;
    c.entityB = near;
    c.valA = 5;
    hConstraint hc = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    fprintf(stderr, "against: %s\n", SS.OverlapSideName(*SK.GetConstraint(hc), true).c_str());
    SS.GW.pending.point = p;
    Vector from = SK.GetEntity(p)->PointGetNum();
    double worst = 0, total = 0;
    for(int i = 1; i <= 20; i++) {
        SK.GetEntity(p)->PointForceTo(from.Plus(at.Minus(from).ScaledBy(i / 20.0)));
        SS.MarkGroupDirty(sketch);
        auto t = std::chrono::steady_clock::now();
        SS.GenerateAll();
        double ms = MsSince(t);
        worst = max(worst, ms);
        total += ms;
    }
    SS.GW.pending.point = {};
    SS.MarkGroupDirty(sketch);
    SS.GenerateAll();
    fprintf(stderr, "a drag step, held apart from the drawing: %.0f ms on average, %.0f at "
                    "most; broken %d\n", total / 20, worst,
            (int)SK.GetConstraint(hc)->overlapBroken);
    RemoveFile(SK.GetGroup(hg)->linkFile);
}

// The user's own drawing, if given, a DXF or a DWG, as a rigid drawing, timed;
// and saved, and opened again.
TEST_CASE(rigid_drawing_given) {
    const char *file = getenv("IMPORT_DXF");
    if(!file) return;
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    auto started = std::chrono::steady_clock::now();
    Platform::Path given = Platform::Path::From(file);
    if(given.HasExtension("dwg")) {
        ImportDwg(given, /*rigid=*/true);
    } else {
        ImportDxf(given, /*rigid=*/true);
    }
    double imported = MsSince(started);
    started = std::chrono::steady_clock::now();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    double generated = MsSince(started);
    hGroup hg = SS.GW.activeGroup;
    Group *g = SK.GetGroup(hg);
    int entities = 0;
    for(const Entity &e : SK.entity) entities += (e.group == hg);
    fprintf(stderr, "%d entities, %d constraints, %d dof; imported in %.0f ms, generated in "
                    "%.0f ms; solved %d\n", entities, ConstraintsIn(hg), g->solved.dof, imported,
            generated, (int)g->IsSolvedOkay());
    // Held in the plane, or, a drawing in 3d, free in it.
    CHECK_TRUE(g->type == Group::Type::LINKED && g->IsSolvedOkay() &&
               (g->solved.dof == 3 || (ConstraintsIn(hg) == 0 && g->solved.dof == 6)));
    // What a change costs, with it there: in the sketch after it, with that
    // active; and in it, with it active.
    for(hGroup active : { SketchGroup(), hg }) {
        SS.GW.activeGroup = active;
        double worst = 0, total = 0;
        for(int i = 0; i < 5; i++) {
            SS.MarkGroupDirty(active);
            auto t = std::chrono::steady_clock::now();
            SS.GenerateAll();
            double ms = MsSince(t);
            worst = max(worst, ms);
            total += ms;
        }
        fprintf(stderr, "a change in %s: %.0f ms on average, %.0f at most\n",
                (active == hg) ? "it" : "the sketch after", total / 5, worst);
    }
    // Saved, and opened again, the drawing's file read afresh.
    Platform::Path drawing = SK.GetGroup(hg)->linkFile;
    Platform::Path saved = helper->GetAssetPath(__FILE__, "given.slvs", "out");
    started = std::chrono::steady_clock::now();
    CHECK_TRUE(SS.SaveToFile(saved));
    double saving = MsSince(started);
    SS.ForgetLinkedLoads();
    started = std::chrono::steady_clock::now();
    CHECK_TRUE(SS.LoadFromFile(saved));
    SS.AfterNewFile();
    double opening = MsSince(started);
    std::string sketchData, drawingData;
    ReadFile(saved, &sketchData);
    ReadFile(drawing, &drawingData);
    fprintf(stderr, "saved in %.0f ms, %.1f MB, with the drawing's file %.1f MB; opened again in "
                    "%.0f ms\n", saving, sketchData.size() / 1e6, drawingData.size() / 1e6,
            opening);
    CHECK_TRUE(SK.GetGroup(hg)->IsSolvedOkay());
    RemoveFile(saved);
    RemoveFile(drawing);
}

// A rigid drawing duplicated, of two groups' worth of handles: a group just
// after it, linked to the same file, its entities each its own, numbered as
// the drawing's are, from its own handle, where the drawing's are; a line
// styled in the drawing styled in the copy. Undone, gone.
TEST_CASE(rigid_drawing_duplicated) {
    const int N = 148;
    Platform::Path path = helper->GetAssetPath(__FILE__, "duplicated.dxf", "out");
    CHECK_TRUE(WriteFile(path, GridDxf(N)));
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    ImportDxf(path, /*rigid=*/true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SK.GetGroup(hg)->EntityBlocks() == 2);
    hEntity far = DrawnAt(hg, Vector::From(N, N, 0)), line = {};
    for(const Entity &e : SK.entity) {
        if(e.group == hg && e.type == Entity::Type::LINE_SEGMENT) line = e.h;
    }
    uint32_t hs = Style::CreateCustomStyle(/*rememberForUndo=*/false);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(line);
    Style::AssignSelectionToStyle(hs);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    int groups = SK.group.n, entities = 0;
    for(const Entity &e : SK.entity) entities += (e.group == hg);

    hGroup dup = SS.DuplicateGroup(hg, "_2");
    CHECK_TRUE(dup.v != 0 && SS.GW.activeGroup == dup);
    Group *g = SK.GetGroup(dup);
    CHECK_TRUE(g->type == Group::Type::LINKED && g->fixedDrawing && g->EntityBlocks() == 2);
    CHECK_TRUE(g->IsSolvedOkay() && g->solved.dof == 3);
    int copied = 0;
    for(const Entity &e : SK.entity) copied += (e.group == dup);
    CHECK_TRUE(copied == entities);
    uint32_t by = (dup.v - hg.v) << 16;
    hEntity farCopy = { far.v + by }, lineCopy = { line.v + by };
    CHECK_TRUE(SK.GetEntity(farCopy)->group == dup);
    CHECK_TRUE(At(farCopy).Equals(At(far)));
    CHECK_TRUE(Style::ForEntity(lineCopy).v == hs);

    SS.UndoUndo();
    CHECK_TRUE(SK.group.n == groups && !SK.group.FindByIdNoOops(dup));
    CHECK_TRUE(Style::ForEntity(line).v == hs);
    RemoveFile(SK.GetGroup(hg)->linkFile);
    RemoveFile(path);
}
