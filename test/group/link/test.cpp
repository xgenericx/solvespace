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

// Each group's entities, found by their handles, are just those going through
// all of them finds, in the same order: of a linked group, and of a group
// extruded and one translated, from requests of their own and not.
TEST_CASE(entities_of_each_group) {
    for(const char *file : { "normal.slvs", "../translate_asy/normal.slvs" }) {
        CHECK_LOAD(file);
        for(const Group &g : SK.group) {
            std::vector<uint32_t> all, of;
            for(const Entity &e : SK.entity) {
                if(e.group == g.h) all.push_back(e.h.v);
            }
            SK.ForEachEntityOf(g.h, [&](const Entity &e) { of.push_back(e.h.v); });
            CHECK_TRUE(of == all);
            CHECK_TRUE(g.type != Group::Type::LINKED || !of.empty());
        }
    }
}

// A copy of a group, as an undo state has, shares its map of entities until
// either maps something more, or is cleared; and then neither sees it.
TEST_CASE(remap_copied_on_write) {
    CHECK_LOAD("normal.slvs");
    Group *g = NULL;
    for(Group &gi : SK.group) {
        if(gi.type == Group::Type::LINKED) g = &gi;
    }
    CHECK_TRUE(g != NULL);
    size_t mapped = g->remap.size();
    CHECK_TRUE(mapped > 0);
    EntityKey first = g->remap.begin()->first;
    hEntity was = g->Remap(first.input, first.copyNumber);

    Group copy(*g);
    CHECK_TRUE(copy.remap.SharedWith(g->remap));
    CHECK_TRUE(copy.Remap(first.input, first.copyNumber) == was);
    CHECK_TRUE(copy.remap.SharedWith(g->remap));
    hEntity more = copy.Remap(hEntity{ 0x7fff0001 }, 3);
    CHECK_TRUE(!copy.remap.SharedWith(g->remap));
    CHECK_TRUE(copy.remap.size() == mapped + 1 && g->remap.size() == mapped);
    CHECK_TRUE(g->remap.find({ hEntity{ 0x7fff0001 }, 3 }) == g->remap.end());
    CHECK_TRUE(copy.Remap(first.input, first.copyNumber) == was);
    // The original, mapping the same, maps it to the same, on its own.
    CHECK_TRUE(g->Remap(hEntity{ 0x7fff0001 }, 3) == more);
    CHECK_TRUE(g->remap.size() == mapped + 1 && copy.remap.size() == mapped + 1);

    Group other(*g);
    other.remap.clear();
    CHECK_TRUE(other.remap.size() == 0 && other.remap.begin() == other.remap.end());
    CHECK_TRUE(g->remap.size() == mapped + 1);
    copy.remap.clear();
}

// Where every point is, by handle.
static std::map<uint32_t, Vector> Points() {
    std::map<uint32_t, Vector> points;
    for(Entity &e : SK.entity) {
        if(e.IsPoint()) points[e.h.v] = e.PointGetNum();
    }
    return points;
}

// An autosave is saved without the entities, the mesh, and the shell, which
// loading makes again rather than reads; and, with nothing waiting to be made,
// without making everything again first. Loaded, it's the sketch as saved.
static void CheckAutosave(Test::Helper *helper, const char *fixture, bool solid) {
    CHECK_TRUE(SS.LoadFromFile(helper->GetAssetPath(__FILE__, fixture)));
    SS.AfterNewFile();
    // As it is once what's waiting has been made, as it would be by now.
    SS.Refresh();
    Platform::Path saved = helper->GetAssetPath(__FILE__, "autosaved.slvs", "out");
    Platform::Path autosaved = saved.WithExtension(SolveSpaceUI::BACKUP_EXT);
    Entity *line = NULL;
    for(Entity &e : SK.entity) {
        if(e.type == Entity::Type::LINE_SEGMENT) line = &e;
    }
    CHECK_TRUE(line != NULL);
    line->GetOrGenerateBezierCurves();
    CHECK_TRUE(line->beziers.l.n > 0);

    SS.saveFile = saved;
    SS.unsaved = true;
    SS.Autosave();
    // Not made again, the curves of an entity still there.
    CHECK_TRUE(line->beziers.l.n > 0);
    std::string data;
    CHECK_TRUE(ReadFile(autosaved, &data));
    CHECK_TRUE(data.find("AddGroup") != std::string::npos);
    CHECK_TRUE(data.find("AddRequest") != std::string::npos);
    CHECK_TRUE(data.find("AddEntity") == std::string::npos);
    CHECK_TRUE(data.find("Triangle ") == std::string::npos);
    CHECK_TRUE(data.find("Surface ") == std::string::npos);

    // Saved for real, it has them all.
    CHECK_TRUE(SS.SaveToFile(saved));
    std::string full;
    CHECK_TRUE(ReadFile(saved, &full));
    CHECK_TRUE(full.find("AddEntity") != std::string::npos);
    Group *last = SK.GetGroup(*SK.groupOrder.Last());
    int triangles = last->runningMesh.l.n, surfaces = last->runningShell.surface.n;
    CHECK_TRUE((triangles + surfaces > 0) == solid);
    CHECK_TRUE((full.find("Surface ") != std::string::npos) == solid);
    int groups = SK.group.n, requests = SK.request.n, constraints = SK.constraint.n,
        params = SK.param.n, entities = SK.entity.n;
    std::map<uint32_t, Vector> points = Points();

    auto same = [&]() {
        Group *l = SK.GetGroup(*SK.groupOrder.Last());
        std::map<uint32_t, Vector> now = Points();
        bool at = now.size() == points.size();
        for(auto &it : points) {
            auto jt = now.find(it.first);
            at = at && jt != now.end() && jt->second.Equals(it.second);
        }
        return at && SK.group.n == groups && SK.request.n == requests &&
               SK.constraint.n == constraints && SK.param.n == params &&
               SK.entity.n == entities && l->runningMesh.l.n == triangles &&
               l->runningShell.surface.n == surfaces;
    };
    CHECK_TRUE(SS.LoadFromFile(autosaved));
    SS.AfterNewFile();
    CHECK_TRUE(same());
    CHECK_TRUE(SS.LoadFromFile(saved));
    SS.AfterNewFile();
    CHECK_TRUE(same());

    // With a group waiting to be solved again, it's made again first.
    hGroup hg = *SK.groupOrder.Last();
    SS.MarkGroupDirty(hg);
    CHECK_TRUE(!SK.GetGroup(hg)->clean);
    SS.saveFile = saved;
    SS.unsaved = true;
    SS.Autosave();
    CHECK_TRUE(SK.GetGroup(hg)->clean);
    CHECK_TRUE(SS.LoadFromFile(autosaved));
    SS.AfterNewFile();
    CHECK_TRUE(same());

    SS.saveFile.Clear();
    SS.unsaved = false;
    RemoveFile(autosaved);
    RemoveFile(saved);
}

TEST_CASE(autosave_loads_as_saved) {
    CheckAutosave(helper, "normal.slvs", /*solid=*/false);
    CheckAutosave(helper, "../../constraint/pt_face_distance/normal.slvs", /*solid=*/true);
}

#if defined(WIN32)
// Opened by a path with slashes, as Windows takes it, what it links is found
// beside it, as by the same path with backslashes: not where the program was
// started, nor nowhere.
TEST_CASE(linked_beside_a_file_named_with_slashes_win32) {
    Platform::Path fixture = helper->GetAssetPath(__FILE__, "normal.slvs");
    std::string slashed = fixture.raw;
    for(char &c : slashed) {
        if(c == '\\') c = '/';
    }
    CHECK_TRUE(SS.LoadFromFile(Platform::Path::From(slashed)));
    SS.AfterNewFile();
    Platform::Path part = fixture.Parent().Join("rect_v20.slvs").Expand();
    int linked = 0;
    for(const Group &g : SK.group) {
        if(g.type != Group::Type::LINKED) continue;
        linked++;
        CHECK_EQ_STR(g.linkFile.raw, part.raw);
        CHECK_FALSE(g.impEntity.IsEmpty());
    }
    CHECK_TRUE(linked == 1);
}
#endif
