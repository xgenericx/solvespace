#include "solvespace.h"

#include "harness.h"
// Of the bridge's tests' own fixture too, which this one's isn't.
#pragma GCC diagnostic ignored "-Wunused-function"
#include "../bridge/bridgetest.h"

// The motion window's actions, done at once by name, against the same done
// by clicking the window's links and typing into its boxes. The fixture is
// the arm of group/poses' blend_demo: g:2, in pose mode at A, four poses, A
// to B and C to D by its joints, c:7 and c:8, B to C by its tip, e:60002,
// placed by c:b and c:c; each move's time typed, as an S-curve, blended at B
// and C.

// The windows as solvespace-cli serve has them; and after, the motion
// window on its first tab, as the tests that don't say which expect it.
class MotionWindows : public Windows {
public:
    ~MotionWindows() {
        SS.MW.tab = MotionWindow::TAB_TIMING;
        SS.MW.scrollPos = 0;
    }
};

// The sketch, as it would be saved, as a fingerprint.
static std::string Print() {
    std::string answer = SS.bridge.Answer("0 fingerprint");
    size_t at = answer.find("\"hash\": \"");
    return (at == std::string::npos) ? std::string() : answer.substr(at + 9, 16);
}

static Group *G() {
    return SK.GetGroup(hGroup{ 2 });
}

// Of a fresh copy of the fixture, the clicks and what's typed, as the user
// would; then of another, the action; the sketch the same after each, and
// after what's done to both first.
struct ByHand {
    std::vector<std::string> clicks;
    std::string              typed;
    std::string              act;
    std::vector<std::string> first;
};

static void SameEitherWay(Test::Helper *helper, const ByHand &how,
                          std::string *byHand = NULL, std::string *byAct = NULL) {
    std::string hand, act;
    {
        CHECK_LOAD("blend_demo.slvs");
        MotionWindows windows;
        for(const std::string &done : how.first) SS.bridge.Answer("0 " + done);
        for(const std::string &click : how.clicks) {
            CHECK_TRUE(Has(SS.bridge.Answer("1 " + click), "\"ok\": true"));
        }
        if(!how.typed.empty()) {
            CHECK_TRUE(Has(SS.bridge.Answer("2 type motion " + how.typed), "\"ok\": true"));
        }
        hand = Print();
    }
    {
        CHECK_LOAD("blend_demo.slvs");
        MotionWindows windows;
        for(const std::string &done : how.first) SS.bridge.Answer("0 " + done);
        std::string answer = SS.bridge.Answer("3 act " + how.act);
        CHECK_TRUE(Has(answer, "\"ok\": true"));
        act = Print();
    }
    CHECK_FALSE(hand.empty());
    CHECK_EQ_STR(act, hand);
    if(byHand) *byHand = hand;
    if(byAct) *byAct = act;
}

static std::string Quoted(const std::string &path) {
    std::string quoted = "\"";
    for(char ch : path) {
        if(ch == '"' || ch == '\\') quoted += '\\';
        quoted += ch;
    }
    return quoted + "\"";
}

// Each move's time, how long it speeds up for, its shape, the blend at a pose,
// and the limits and peaks of what drives it, as typed into the timing tab.
TEST_CASE(timing_as_typed_into_the_window) {
    InEnglish();
    std::string before;
    {
        CHECK_LOAD("blend_demo.slvs");
        before = Print();
    }
    const ByHand all[] = {
        { { "click motion \"2 s\" 1" }, "\"2.5, 0.5\"", "move-time g:2 B 2.5, 0.5" },
        { { "click motion \"3 s\" 1" }, "auto", "move-time g:2 C auto" },
        { { "click motion \"0.5 s\" 1" }, "0.8", "move-ramp g:2 B 0.8" },
        { { "click motion S-curve 2" }, "cycloidal", "move-shape g:2 C cycloidal" },
        { { "click motion S-curve 3" }, "0.5", "move-shape g:2 D 0.5" },
        { { "click motion 1 1" }, "0.5", "blend g:2 B 0.5" },
        { { "click motion 1 2" }, "stop", "blend g:2 C stop" },
        { { "click motion none 1" }, "50", "dimension-limit c:7 speed 50" },
        { { "click motion none 2" }, "100", "dimension-limit c:7 accel 100" },
        { { "click motion none 5" }, "20", "dimension-limit c:b speed 20" },
        // In the move, as blended at B, which it goes on through.
        { { "click motion 22.1°/s 1" }, "25", "dimension-peak c:7 B speed 25" },
        { { "click motion 50.7°/s² 1" }, "60", "dimension-peak c:8 B accel 60" },
        { { "click motion none 9" }, "20", "point-limit e:60002 speed 20" },
        { { "click motion \"7.4 mm/s\" 1" }, "8", "point-peak e:60002 B speed 8" },
        { { "click motion \"0.000 s\" 1" }, "3", "go-to-time g:2 3" },
        { { "click motion \"[step >]\"" }, "", "step-pose g:2 forward" },
    };
    for(const ByHand &how : all) {
        std::string after;
        SameEitherWay(helper, how, &after);
        // Each changed something.
        CHECK_TRUE(after != before);
    }
}

// What isn't in the sketch, as typed: how fast the moves play, how near
// singular counts, how often the moves are sampled for a controller.
TEST_CASE(settings_as_typed_into_the_window) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    double below = SS.poseWalk.singularBelow, every = SS.exportEvery;
    {
        MotionWindows windows;
        SS.bridge.Answer("1 click motion [change] 1");
        CHECK_TRUE(Has(SS.bridge.Answer("2 type motion 2.5"), "\"ok\": true"));
        CHECK_EQ_EPS(SS.posePlay.speed, 2.5);
        std::string answer = SS.bridge.Answer("3 act play-speed 4");
        CHECK_TRUE(Has(answer, "\"window\": \"motion\""));
        CHECK_TRUE(Has(answer, "speed 4x"));
        CHECK_EQ_EPS(SS.posePlay.speed, 4);

        SS.bridge.Answer("4 click motion [checks]");
        SS.bridge.Answer("5 click motion 0.1 1");
        CHECK_TRUE(Has(SS.bridge.Answer("6 type motion 0.2"), "near singular below 0.2"));
        CHECK_EQ_EPS(SS.poseWalk.singularBelow, 0.2);
        CHECK_TRUE(Has(SS.bridge.Answer("7 act near-singular-below 0.3"),
                       "near singular below 0.3"));
        CHECK_EQ_EPS(SS.poseWalk.singularBelow, 0.3);
        CHECK_TRUE(Has(SS.bridge.Answer("8 act near-singular-below never"),
                       "near singular below never"));

        SS.bridge.Answer("9 click motion [output]");
        SS.bridge.Answer("10 click motion \"0.01 s\" 1");
        CHECK_TRUE(Has(SS.bridge.Answer("11 type motion 0.02"), "every 0.02 s"));
        CHECK_TRUE(Has(SS.bridge.Answer("12 act export-every 0.05"), "every 0.05 s"));
        CHECK_EQ_EPS(SS.exportEvery, 0.05);
    }
    SS.posePlay.speed = 0;
    SS.poseWalk.singularBelow = below;
    SS.exportEvery = every;
}

// A design variable's value, as typed on the design tab.
TEST_CASE(design_value_as_typed_into_the_window) {
    InEnglish();
    SameEitherWay(helper, { { "click motion [change]" }, "11", "design-value c:5 11",
                    { "select c:5", "click motion [design]", "click motion \"[mark selected]\"" } });
    // Only of a design variable.
    CHECK_LOAD("blend_demo.slvs");
    MotionWindows windows;
    CHECK_TRUE(Has(SS.bridge.Answer("1 act design-value c:6 9"), "isn't a design variable"));
}

// Motion sets, made, named, chosen and deleted, as by the links on the
// group's page.
TEST_CASE(motion_sets_as_by_their_links) {
    InEnglish();
    const char *page = "click property g002-sketch-in-plane";
    SameEitherWay(helper, { { page, "click property [new]" }, "", "new-motion-set g:2" });
    SameEitherWay(helper, { { page, "click property [copy]" }, "", "new-motion-set g:2 copy" });

    CHECK_LOAD("blend_demo.slvs");
    MotionWindows windows;
    std::string answer = SS.bridge.Answer("1 act new-motion-set g:2 copy");
    CHECK_TRUE(Has(answer, "\"h\": \"g:2\""));
    CHECK_TRUE(G()->MotionSetCount() == 2 && G()->activeMotionSet == 1);
    CHECK_TRUE(Has(SS.bridge.Answer("2 act rename-motion-set g:2 2 reach"), "\"ok\": true"));
    CHECK_EQ_STR(G()->MotionSetName(1), "reach");
    // Named as no other is.
    answer = SS.bridge.Answer("3 act rename-motion-set g:2 reach main");
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_TRUE(Has(answer, "Another motion set of this group is called"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 act switch-motion-set g:2 main"), "\"ok\": true"));
    CHECK_TRUE(G()->activeMotionSet == 0);
    CHECK_TRUE(Has(SS.bridge.Answer("5 act switch-motion-set g:2 elsewhere"),
                   "has no motion set elsewhere"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 act delete-motion-set g:2 reach"), "\"ok\": true"));
    CHECK_TRUE(G()->MotionSetCount() == 1);
    CHECK_TRUE(Has(SS.bridge.Answer("7 act delete-motion-set g:2 main"),
                   "the only motion set of a group can't be deleted"));
}

// A drive set of the dimensions given, as of those selected, by Motion > New
// Drive Set from Selected; and named and deleted.
TEST_CASE(drive_sets_as_from_the_menu) {
    InEnglish();
    SameEitherWay(helper, { { "select c:7 c:8", "command new-drive-set-from-selected" }, "",
                            "new-drive-set g:2 c:7 c:8" });
    CHECK_LOAD("blend_demo.slvs");
    MotionWindows windows;
    SS.bridge.Answer("1 act new-drive-set g:2 c:7 c:8");
    CHECK_TRUE(G()->driveSets.size() == 1);
    CHECK_TRUE(Has(SS.bridge.Answer("2 act rename-drive-set g:2 1 joints"), "\"ok\": true"));
    CHECK_EQ_STR(G()->DriveSetName(0), "joints");
    // The free set's name is its own.
    CHECK_TRUE(Has(SS.bridge.Answer("3 act rename-drive-set g:2 joints free"),
                   "The free set is called"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 act delete-drive-set g:2 joints"), "\"ok\": true"));
    CHECK_TRUE(G()->driveSets.empty());
}

// Why what's typed can't be, said as the box says it; and what's named
// wrongly, said too.
TEST_CASE(what_cant_be_done_says_why) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    MotionWindows windows;
    std::string said = "A move's time must be more than zero seconds";
    SS.bridge.Answer("1 click motion \"2 s\" 1");
    CHECK_TRUE(Has(SS.bridge.Answer("2 type motion 0"), said));
    std::string answer = SS.bridge.Answer("3 act move-time g:2 B 0");
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_TRUE(Has(answer, "\"messages\": [\"" + said));
    CHECK_EQ_EPS(G()->poseTime[1], 2);

    CHECK_TRUE(Has(SS.bridge.Answer("4 act dimension-limit c:7 speed -1"),
                   "A limit must be zero, for none, or more."));
    CHECK_TRUE(Has(SS.bridge.Answer("5 act play-speed 0"),
                   "The speed to play at must be more than zero."));
    CHECK_TRUE(Has(SS.bridge.Answer("6 act move-shape g:2 B wobbly"), "cam laws"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 act dimension-peak c:7 B speed 100"),
                   "the top speed of c007-joint-angle can be more than"));
    CHECK_TRUE(Has(SS.bridge.Answer("8 act move-time g:2 A 2"),
                   "a move is named by the pose it goes to"));
    CHECK_TRUE(Has(SS.bridge.Answer("9 act move-time g:2 Z 2"), "has no pose Z"));
    CHECK_TRUE(Has(SS.bridge.Answer("10 act blend g:2 D 0.5"), "a blend is at a pose"));
    CHECK_TRUE(Has(SS.bridge.Answer("11 act move-time g:9 B 2"), "there's no g:9"));
    CHECK_TRUE(Has(SS.bridge.Answer("12 act dimension-limit e:60002 speed 1"),
                   "isn't a constraint's"));
    CHECK_TRUE(Has(SS.bridge.Answer("13 act move-time g:2"),
                   "act move-time g:<group> <pose>"));
    CHECK_TRUE(Has(SS.bridge.Answer("14 act no-such-thing"), "there's no action"));
    CHECK_FALSE(Platform::dialogsForTool.active);
}

// Undone as the user's typing is, one step each.
TEST_CASE(undone_as_typed) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    MotionWindows windows;
    std::string was = Print();
    CHECK_TRUE(Has(SS.bridge.Answer("1 act move-time g:2 B 4"), "\"ok\": true"));
    CHECK_EQ_EPS(G()->poseTime[1], 4);
    CHECK_TRUE(Has(SS.bridge.Answer("2 act dimension-limit c:7 speed 30"), "\"ok\": true"));
    CHECK_EQ_EPS(SK.GetConstraint(hConstraint{ 7 })->maxSpeed, 30);
    SS.bridge.Answer("3 undo");
    CHECK_EQ_EPS(SK.GetConstraint(hConstraint{ 7 })->maxSpeed, 0);
    CHECK_EQ_EPS(G()->poseTime[1], 4);
    SS.bridge.Answer("4 undo");
    CHECK_EQ_EPS(G()->poseTime[1], 2);
    CHECK_EQ_STR(Print(), was);
}

// Played, stopped, and previewed, as from the menus.
TEST_CASE(played_and_previewed) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    MotionWindows windows;
    CHECK_TRUE(Has(SS.bridge.Answer("1 act play g:2 on"), "\"ok\": true"));
    CHECK_TRUE(SS.posePlay.playing && SS.posePlay.group.v == 2);
    // Already playing, still.
    CHECK_TRUE(Has(SS.bridge.Answer("2 act play g:2 on"), "\"ok\": true"));
    CHECK_TRUE(SS.posePlay.playing);
    CHECK_TRUE(Has(SS.bridge.Answer("3 act play g:2 off"), "\"ok\": true"));
    CHECK_FALSE(SS.posePlay.playing);

    // As with the point selected and Motion > Preview Pose Paths.
    SS.bridge.Answer("4 select e:60002 e:50000");
    CHECK_TRUE(Has(SS.bridge.Answer("5 command preview-pose-paths"), "\"ok\": true"));
    CHECK_TRUE(SS.posePreview.group.v == 2);
    std::vector<hEntity> byMenu = SS.posePreview.points;
    CHECK_TRUE(Has(SS.bridge.Answer("6 act preview-paths g:2 off"), "\"ok\": true"));
    CHECK_TRUE(SS.posePreview.group.v == 0);
    CHECK_TRUE(Has(SS.bridge.Answer("7 act preview-paths g:2 on e:60002 e:50000"),
                   "\"ok\": true"));
    CHECK_TRUE(SS.posePreview.group.v == 2);
    CHECK_TRUE(SS.posePreview.points == byMenu);
    SS.bridge.Answer("8 act preview-paths g:2 off");

    // Out of pose mode, neither.
    G()->poseMode = 0;
    CHECK_TRUE(Has(SS.bridge.Answer("9 act play g:2 on"), "Turn on pose mode"));
    CHECK_TRUE(Has(SS.bridge.Answer("10 act step-pose g:2 back"), "turn on pose mode"));
}

// The table and plots, written where they're asked to be, as the export's
// file dialog would have them.
TEST_CASE(exported_where_asked) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    MotionWindows windows;
    Platform::Path csv = helper->GetAssetPath(__FILE__, "trajectory.csv", "out"),
                   mine = helper->GetAssetPath(__FILE__, "direct.csv", "out");
    for(const Platform::Path &p : { csv, csv.WithExtension("svg") }) Platform::RemoveFile(p);
    std::string answer = SS.bridge.Answer("1 act export-trajectory g:2 " + Quoted(csv.raw));
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(Has(answer, "\"path\": "));
    CHECK_TRUE(SS.ExportPoseTrajectory(hGroup{ 2 }, mine, mine.WithExtension("svg")));
    std::string table, direct, plots;
    CHECK_TRUE(Platform::ReadFile(csv, &table));
    CHECK_TRUE(Platform::ReadFile(mine, &direct));
    CHECK_TRUE(Platform::ReadFile(csv.WithExtension("svg"), &plots));
    CHECK_TRUE(!table.empty() && table == direct);
    for(const Platform::Path &p : { csv, mine, csv.WithExtension("svg"), mine.WithExtension("svg") }) {
        Platform::RemoveFile(p);
    }
    CHECK_TRUE(Has(SS.bridge.Answer("2 act export-trajectory-as g:2 csv x.csv"),
                   "is ros, arduino, urscript or gcode"));
}

// Not over the sketch, nor over what's there, nor its plots over what's
// there, unless they're to be overwritten.
TEST_CASE(exported_not_over_what_is_there) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    MotionWindows windows;
    Platform::Path sketch = helper->GetAssetPath(__FILE__, "sketch.slvs", "out"),
                   csv = helper->GetAssetPath(__FILE__, "there.csv", "out"),
                   ros = helper->GetAssetPath(__FILE__, "there.json", "out");
    CHECK_TRUE(SS.SaveToFile(sketch));
    SS.saveFile = sketch;
    std::string was;
    CHECK_TRUE(Platform::ReadFile(sketch, &was));
    for(const char *overwrite : { "", " overwrite" }) {
        std::string answer =
            SS.bridge.Answer("1 act export-trajectory g:2 " + Quoted(sketch.raw) + overwrite);
        CHECK_TRUE(Has(answer, "which is the sketch, or what it links or shows"));
        answer = SS.bridge.Answer("2 act export-trajectory-as g:2 ros " + Quoted(sketch.raw) +
                                  overwrite);
        CHECK_TRUE(Has(answer, "which is the sketch, or what it links or shows"));
    }
    std::string is;
    CHECK_TRUE(Platform::ReadFile(sketch, &is) && is == was);
    // The plots beside the table, there already.
    Platform::RemoveFile(csv);
    CHECK_TRUE(Platform::WriteFile(csv.WithExtension("svg"), "plots\n"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 act export-trajectory g:2 " + Quoted(csv.raw)),
                   "which is there already, unless told to overwrite it"));
    CHECK_FALSE(Platform::PathExists(csv));
    CHECK_TRUE(Has(SS.bridge.Answer("4 act export-trajectory g:2 " + Quoted(csv.raw) +
                                    " overwrite"), "\"ok\": true"));
    Platform::RemoveFile(ros);
    CHECK_TRUE(Has(SS.bridge.Answer("5 act export-trajectory-as g:2 ros " + Quoted(ros.raw)),
                   "\"ok\": true"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 act export-trajectory-as g:2 ros " + Quoted(ros.raw)),
                   "which is there already"));
    SS.saveFile = {};
    for(const Platform::Path &p : { sketch, csv, csv.WithExtension("svg"), ros }) {
        Platform::RemoveFile(p);
    }
}

// What was found of the walk of a sketch open before, or of the moves before
// an undo, isn't taken for what's found of these: as a pose put together
// otherwise than it's taught, for which the export's refused.
TEST_CASE(what_was_found_of_another_walk_isnt_kept) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    StubUndoMenus();
    hGroup hg = { 2 };
    std::string why;
    CHECK_TRUE(SS.PoseMovesArriveAsDefined(hg, &why));
    // As if a sketch open before had found its second pose so.
    SS.poseWalk.assembledOtherwise.assign(G()->PoseCount(), 0);
    SS.poseWalk.assembledOtherwise[1] = 1;
    CHECK_LOAD("blend_demo.slvs");
    CHECK_TRUE(SS.PoseMovesArriveAsDefined(hg, &why));
    CHECK_EQ_STR(why, "");

    // And as if the moves, changed, had found it so; then undone.
    SS.UndoRemember();
    SK.GetConstraint(hConstraint{ 7 })->poseValue[3] += 0.1;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.PoseMovesArriveAsDefined(hg, &why);
    SS.poseWalk.assembledOtherwise.assign(G()->PoseCount(), 0);
    SS.poseWalk.assembledOtherwise[3] = 1;
    SS.UndoUndo();
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.poseWalk.dirty = true;
    CHECK_TRUE(SS.PoseMovesArriveAsDefined(hg, &why));
    CHECK_EQ_STR(why, "");
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
}

// The moves' boxes only of the active group's moves, in pose mode, as the
// motion window shows them; and of what it shows them for.
TEST_CASE(only_what_the_window_offers) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    MotionWindows windows;
    std::string print = Print();
    int steps = SS.undo.cnt;
    SS.GW.activeGroup = hGroup{ 1 };
    for(const char *act : { "go-to-time g:2 1", "play g:2 on", "move-time g:2 B 3",
                            "move-ramp g:2 B 0.4", "move-shape g:2 B cycloidal",
                            "blend g:2 B 0.5", "dimension-limit c:7 speed 5",
                            "dimension-peak c:7 B speed 25", "other-motion-sets g:2 on" }) {
        std::string answer = SS.bridge.Answer(std::string("1 act ") + act);
        CHECK_TRUE(Has(answer, "isn't the active group"));
    }
    SS.GW.activeGroup = hGroup{ 2 };
    G()->poseMode = 0;
    for(const char *act : { "go-to-time g:2 1", "move-time g:2 B 3", "blend g:2 B 0.5",
                            "dimension-limit c:7 speed 5", "point-limit e:60002 speed 5" }) {
        std::string answer = SS.bridge.Answer(std::string("2 act ") + act);
        CHECK_TRUE(Has(answer, "the moves are timed in pose mode"));
    }
    G()->poseMode = 1;
    CHECK_TRUE(Has(SS.bridge.Answer("3 act dimension-limit c:6 speed 5"),
                   "doesn't drive any of the moves"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 act point-limit e:50002 speed 5"),
                   "isn't placed by two or more"));
    CHECK_FALSE(G()->PointMotionOf(hEntity{ 0x50002 }));
    CHECK_TRUE(SS.undo.cnt == steps);
    CHECK_EQ_STR(Print(), print);
}

// A sweep refused leaves what was set for it as it was.
TEST_CASE(a_sweep_refused_changes_nothing) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    MotionWindows windows;
    SS.bridge.Answer("1 select c:5");
    SS.bridge.Answer("2 click motion [design]");
    SS.bridge.Answer("3 click motion \"[mark selected]\"");
    const auto &sw = SS.designSweep;
    hConstraint var = sw.var;
    double from = sw.from, to = sw.to;
    int count = sw.count;
    CHECK_TRUE(Has(SS.bridge.Answer("4 act sweep c:5 1 2 1"), "from 2 to 50 values"));
    CHECK_TRUE(sw.var == var && sw.from == from && sw.to == to && sw.count == count);
    CHECK_FALSE(sw.running);
    SS.ClearDesignSweep();
}

// Every action listed, by a name no other has, with what it takes.
TEST_CASE(actions_listed) {
    InEnglish();
    std::string answer = SS.bridge.Answer("1 actions");
    CHECK_TRUE(Has(answer, "{\"name\": \"move-time\", \"params\": \"g:<group> <pose> "));
    CHECK_TRUE(Has(answer, "{\"name\": \"switch-drive-set\""));
    std::vector<std::string> names;
    for(size_t at = answer.find("\"name\": \""); at != std::string::npos;
        at = answer.find("\"name\": \"", at + 1)) {
        size_t from = at + 9;
        names.push_back(answer.substr(from, answer.find('"', from) - from));
    }
    CHECK_TRUE(names.size() >= 30);
    std::sort(names.begin(), names.end());
    CHECK_TRUE(std::adjacent_find(names.begin(), names.end()) == names.end());
}

// A sweep of a design variable, its range and count as typed on the design
// tab, run, and one of its values applied.
TEST_CASE(swept_and_applied) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    MotionWindows windows;
    SS.bridge.Answer("1 select c:5");
    SS.bridge.Answer("2 click motion [design]");
    SS.bridge.Answer("3 click motion \"[mark selected]\"");
    CHECK_TRUE(Has(SS.bridge.Answer("4 act sweep c:6 9 11 3"),
                   "Only a design variable of the active group can be swept."));
    SS.bridge.Answer("5 act preview-paths g:2 on e:60002");
    CHECK_TRUE(Has(SS.bridge.Answer("6 act sweep c:5 9 11 1"), "from 2 to 50 values"));
    std::string answer = SS.bridge.Answer("7 act sweep c:5 9 11 3");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(Has(answer, "[stop]"));
    const auto &sw = SS.designSweep;
    CHECK_TRUE(sw.running && sw.var.v == 5 && sw.count == 3);
    CHECK_EQ_EPS(sw.from, 9);
    CHECK_EQ_EPS(sw.to, 11);
    while(SS.StepDesignSweep()) {}
    CHECK_TRUE(sw.runs.size() == 3);
    CHECK_TRUE(Has(SS.bridge.Answer("8 act apply-sweep 3"), "\"h\": \"c:5\""));
    CHECK_EQ_EPS(SK.GetConstraint(hConstraint{ 5 })->valA, 11);
    // As its link does.
    SS.bridge.Answer("9 click motion [apply] 1");
    CHECK_EQ_EPS(SK.GetConstraint(hConstraint{ 5 })->valA, 9);
    CHECK_TRUE(Has(SS.bridge.Answer("10 act apply-sweep 4"), "is a number from 1 to 3"));
    CHECK_TRUE(Has(SS.bridge.Answer("11 act stop-sweep"), "\"ok\": true"));
    SS.ClearDesignSweep();
}

// The paths previewed, as splines in a group of their own, as by the menu.
TEST_CASE(paths_as_splines_as_from_the_menu) {
    InEnglish();
    SameEitherWay(helper, { { "command paths-as-splines" }, "", "paths-as-splines g:2",
                            { "act preview-paths g:2 on e:60002" } });
    CHECK_LOAD("blend_demo.slvs");
    MotionWindows windows;
    SS.bridge.Answer("1 act preview-paths g:2 on e:60002");
    std::string answer = SS.bridge.Answer("2 act paths-as-splines g:2");
    // The group it's made in, after the arm's, the active one now.
    CHECK_TRUE(Has(answer, "\"kind\": \"group\""));
    CHECK_FALSE(Has(answer, "\"h\": \"g:2\""));
    CHECK_TRUE(SS.GW.activeGroup.v != 2);
}

// What's tracked for its uncertainty, as from the menu, and untracked as by
// its link; and how a dimension's ± is spread.
TEST_CASE(uncertainty_tracked_as_from_the_menu) {
    InEnglish();
    SameEitherWay(helper, { { "select e:60002", "command track-uncertainty-of-selected" }, "",
                            "track-uncertainty e:60002" });
    CHECK_LOAD("blend_demo.slvs");
    MotionWindows windows;
    SS.bridge.Answer("1 act track-uncertainty e:60002 e:50000");
    CHECK_TRUE(G()->uncTracked.size() == 2);
    // And shown, on its tab, as from the menu.
    CHECK_TRUE(SS.MW.tab == MotionWindow::TAB_UNCERTAINTY);
    // All of them tracked already, untracked.
    SS.bridge.Answer("2 act track-uncertainty e:60002 e:50000");
    CHECK_TRUE(G()->uncTracked.empty());
    SS.bridge.Answer("3 act track-uncertainty e:60002 e:50000");
    SS.bridge.Answer("4 click motion [uncertainty]");
    SS.bridge.Answer("5 click motion [untrack] 1");
    CHECK_TRUE(G()->uncTracked.size() == 1 && G()->uncTracked[0].v == 0x50000);
    CHECK_TRUE(Has(SS.bridge.Answer("6 act untrack-uncertainty g:2 1"), "\"ok\": true"));
    CHECK_TRUE(G()->uncTracked.empty());
    CHECK_TRUE(Has(SS.bridge.Answer("7 act track-uncertainty e:1"), "there's no e:1"));
    // Each once, however often it's given; and untracked so too.
    SS.bridge.Answer("71 act track-uncertainty e:60002 e:60002");
    CHECK_TRUE(G()->uncTracked.size() == 1);
    SS.bridge.Answer("72 act track-uncertainty e:60002 e:60002");
    CHECK_TRUE(G()->uncTracked.empty());

    CHECK_TRUE(Has(SS.bridge.Answer("8 act uncertainty-spread c:7 even"), "\"ok\": true"));
    CHECK_TRUE(SK.GetConstraint(hConstraint{ 7 })->uncUniform);
    SS.bridge.Answer("9 act uncertainty-spread c:7 even");
    CHECK_TRUE(SK.GetConstraint(hConstraint{ 7 })->uncUniform);
    SS.bridge.Answer("10 act uncertainty-spread c:7 normal");
    CHECK_FALSE(SK.GetConstraint(hConstraint{ 7 })->uncUniform);
}

// A pin at the pose the group is at, as from the menu.
TEST_CASE(pinned_as_from_the_menu) {
    InEnglish();
    SameEitherWay(helper, { { "select e:60002", "command toggle-pose-pin" }, "", "pin e:60002" });
    CHECK_LOAD("blend_demo.slvs");
    MotionWindows windows;
    SS.bridge.Answer("1 act pin e:60002");
    CHECK_TRUE(G()->posePins.size() == 1);
    CHECK_TRUE(G()->posePins[0].at.Equals(PointAt(0x60002)));
    // And again, none.
    SS.bridge.Answer("2 act pin e:60002");
    CHECK_TRUE(G()->posePins.empty());
    // Between the poses, there's none to pin at.
    SS.bridge.Answer("3 act go-to-time g:2 1");
    CHECK_TRUE(Has(SS.bridge.Answer("4 act pin e:60002"), "A pin is at a pose"));
}

// The poses mirrored across a line through the shoulder, as from the menu
// with the line selected; and only across a line.
TEST_CASE(mirrored_as_from_the_menu) {
    InEnglish();
    SameEitherWay(helper, { { "select e:70000", "command mirror-motion-set-across-selected-line" },
                            "", "mirror-motion-set g:2 e:70000" });
    CHECK_LOAD("blend_demo.slvs");
    MotionWindows windows;
    CHECK_TRUE(Has(SS.bridge.Answer("1 act mirror-motion-set g:2 e:60002"),
                   "isn't a line segment"));
}

// Set as it is already, a blend, or how long a move speeds up for, or S
// pressed on the plots where it is: nothing to undo. Changed, one step.
TEST_CASE(nothing_to_undo_set_as_it_is) {
    InEnglish();
    StubUndoMenus();
    CHECK_LOAD("blend_demo.slvs");
    MotionWindows windows;
    int undoWas = SS.undo.cnt;
    double blend = G()->poseBlend[1];
    CHECK_TRUE(Has(SS.bridge.Answer(ssprintf("1 act blend g:2 B %.17g", blend)), "\"ok\": true"));
    CHECK_TRUE(SS.undo.cnt == undoWas);
    CHECK_TRUE(Has(SS.bridge.Answer("2 act move-ramp g:2 B 0.4"), "\"ok\": true"));
    CHECK_TRUE(SS.undo.cnt == undoWas + 1);
    CHECK_TRUE(Has(SS.bridge.Answer("2 act move-ramp g:2 B 0.4"), "\"ok\": true"));
    CHECK_TRUE(SS.undo.cnt == undoWas + 1);
    SS.UndoUndo();
    CHECK_EQ_EPS(G()->poseS, 0);
    CHECK_TRUE(Has(SS.bridge.Answer("3 scrub 0"), "\"ok\": true"));
    CHECK_TRUE(SS.undo.cnt == undoWas);

    CHECK_TRUE(Has(SS.bridge.Answer(ssprintf("4 act blend g:2 B %.17g", blend / 2)),
                   "\"ok\": true"));
    CHECK_TRUE(SS.undo.cnt == undoWas + 1);
    CHECK_TRUE(Has(SS.bridge.Answer("5 scrub 0.5"), "\"ok\": true"));
    CHECK_TRUE(SS.undo.cnt == undoWas + 2);
    CHECK_TRUE(G()->poseS > 0);
}
