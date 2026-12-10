#include "solvespace.h"

#include "harness.h"

// The bridge: the menu the right button opens, and what's scheduled done
// headless. The fixture is two points 10 mm apart, c:1, in a workplane:
// e:40000 at (-5, 5) and e:50000 at (5, 5); and the other, an arm in pose
// mode, between four poses.

#include "../bridge/bridgetest.h"

TEST_CASE(the_menu_over_a_point_and_over_nothing) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    std::string answer = SS.bridge.Answer("1 context-menu 5 5 0");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(Has(answer, "{\"label\": \"Snap to Grid\", \"enabled\": true, \"checked\": false}"));
    CHECK_TRUE(Has(answer, "{\"label\": \"Delete\""));
    CHECK_TRUE(Has(answer, "{\"label\": null}"));
    CHECK_TRUE(Has(answer, "\"chosen\": null"));
    CHECK_FALSE(Has(answer, "Select All\""));
    // What's under it selected, as the right button does.
    CHECK_TRUE(SS.GW.selection.n == 1);
    CHECK_TRUE(SS.GW.IsSelected(hEntity{ 0x50000 }));
    CHECK_FALSE(SS.GW.context.active);
    // And nothing moved by it.
    CHECK_EQ_EPS(Apart(), 10);
    CHECK_EQ_EPS(PointAt(0x50000).Minus(Vector::From(5, 5, 0)).Magnitude(), 0);

    SS.bridge.Answer("2 clear-selection");
    answer = SS.bridge.Answer("3 context-menu 40 -40 0");
    CHECK_TRUE(Has(answer, "\"items\": [{\"label\": \"Select All\""));
    CHECK_FALSE(Has(answer, "\"Delete\""));
    // And off the window, put in reach first, with the view put back.
    Vector offset = SS.GW.offset;
    answer = SS.bridge.Answer("4 context-menu -5 5000 0");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_EQ_EPS(SS.GW.offset.Minus(offset).Magnitude(), 0);
    CHECK_TRUE(Has(SS.bridge.Answer("5 context-menu 1 2"), "context-menu <x> <y> <z>"));
}

TEST_CASE(an_item_chosen_from_the_menu) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    hRequest line = DrawLine("0 -10 0", "20 -10 0");
    CHECK_TRUE(line.v != 0);
    // An item that isn't there: said, with those that are, and none chosen.
    std::string answer = SS.bridge.Answer("5 context-menu 10 -10 0 choose Frobnicate");
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_TRUE(Has(answer, "there's no item 'Frobnicate' on the menu; it has: "));
    CHECK_TRUE(Has(answer, "Toggle Construction"));
    CHECK_FALSE(SK.GetRequest(line)->construction);
    // A submenu's items, in it.
    SS.bridge.Answer("6 clear-selection");
    answer = SS.bridge.Answer("7 context-menu 10 -10 0");
    CHECK_TRUE(Has(answer, "{\"label\": \"Assign to Style\", \"enabled\": true, "
                           "\"checked\": false, \"items\": ["));
    CHECK_TRUE(Has(answer, "{\"label\": \"No Style\""));
    // And one that is, done, as if clicked.
    SS.bridge.Answer("8 clear-selection");
    answer = SS.bridge.Answer("9 context-menu 10 -10 0 choose \"Toggle Construction\"");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(Has(answer, "\"chosen\": \"Toggle Construction\""));
    CHECK_TRUE(SK.GetRequest(line)->construction);
    // As one step to undo.
    StubUndoMenus();
    SS.bridge.Answer("10 undo");
    CHECK_FALSE(SK.GetRequest(line)->construction);
    CHECK_FALSE(Platform::dialogsForTool.active);
}

namespace {
// For as long as this lasts, a SolveSpace with no window, as solvespace-cli
// serve is, its timers served.
class Served {
public:
    Served() {
        SS.bridge.headless = true;
        Platform::ServeTimers(true);
    }
    ~Served() {
        Platform::ServeTimers(false);
        SS.bridge.headless = false;
        SS.posePlay.playing = false;
        SS.posePlay.speed = 0;
        SS.poseWalk.sliceSteps = 0;
    }
};
}

TEST_CASE(what_is_scheduled_done_headless) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    Windows windows;
    // Not served, as in the tests, nothing armed is kept.
    SS.ScheduleShowTW();
    CHECK_TRUE(Platform::MillisecondsTillNextTimer() == -1);
    CHECK_TRUE(Has(SS.bridge.Answer("1 settle"), "only for a SolveSpace with no window"));
    Served served;
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SK.GetGroup(hg)->PoseModeActive());
    CHECK_TRUE(Has(SS.bridge.Answer("2 settle x"), "settle [<ms>]"));

    // A walk along the moves, a slice at a time, as with a window, finished.
    SS.ForgetPoseWalkCache();
    SS.poseWalk.sliceSteps = 3;
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalkAfterDrawing();
    CHECK_TRUE(SS.poseWalk.dirty && SS.poseWalk.inProgress);
    std::string answer = SS.bridge.Answer("3 settle");
    CHECK_TRUE(Has(answer, "\"settled\": true"));
    CHECK_FALSE(SS.poseWalk.dirty || SS.poseWalk.inProgress);
    CHECK_TRUE(Platform::MillisecondsTillNextTimer() == -1);

    // The moves played, to the last pose, twenty times as fast as they're
    // timed, frame by frame.
    SS.posePlay.speed = 20;
    double s = SK.GetGroup(hg)->poseS;
    CHECK_TRUE(s < 3);
    answer = SS.bridge.Answer("4 click motion [play]");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(SS.posePlay.playing);
    // Not for long enough, then for as long as it takes.
    answer = SS.bridge.Answer("5 settle 20");
    CHECK_TRUE(Has(answer, "\"settled\": false"));
    CHECK_TRUE(SS.posePlay.playing);
    CHECK_TRUE(SK.GetGroup(hg)->poseS > s && SK.GetGroup(hg)->poseS < 3);
    answer = SS.bridge.Answer("6 settle 5000");
    CHECK_TRUE(Has(answer, "\"settled\": true"));
    CHECK_FALSE(SS.posePlay.playing);
    CHECK_EQ_EPS(SK.GetGroup(hg)->poseS, 3);
}
