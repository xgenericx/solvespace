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
