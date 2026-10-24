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
