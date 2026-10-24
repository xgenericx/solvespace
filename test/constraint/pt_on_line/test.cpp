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

TEST_CASE(left_free_in_3d_roundtrip) {
    CHECK_LOAD("left_free_in_3d.slvs");
    CHECK_RENDER("left_free_in_3d.png");
    CHECK_SAVE("left_free_in_3d.slvs");
}

TEST_CASE(right_free_in_3d_roundtrip) {
    CHECK_LOAD("right_free_in_3d.slvs");
    CHECK_RENDER("right_free_in_3d.png");
    CHECK_SAVE("right_free_in_3d.slvs");
}

TEST_CASE(free_in_3d_migrate_from_v20) {
    CHECK_LOAD("free_in_3d_v20.slvs");
    CHECK_SAVE("left_free_in_3d.slvs");
}

TEST_CASE(free_in_3d_migrate_from_v22) {
    CHECK_LOAD("free_in_3d_v22.slvs");
    CHECK_SAVE("left_free_in_3d.slvs");
}

// Loading makes the sketch, to put where they belong the parameters of
// constraints saved without them, only for a file that has such: one from
// before them, not one saved since; which is the same, made after either.
TEST_CASE(made_on_loading_only_to_upgrade) {
    CHECK_TRUE(SS.LoadFromFile(helper->GetAssetPath(__FILE__, "normal_v20.slvs")));
    CHECK_TRUE(SK.entity.n > 0);
    SS.AfterNewFile();
    CHECK_SAVE("normal.slvs");
    CHECK_TRUE(SS.LoadFromFile(helper->GetAssetPath(__FILE__, "normal.slvs")));
    CHECK_TRUE(SK.entity.n == 0);
    SS.AfterNewFile();
    CHECK_TRUE(SK.entity.n > 0);
    CHECK_SAVE("normal.slvs");
}
