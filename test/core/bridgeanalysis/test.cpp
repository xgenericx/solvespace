#include "solvespace.h"
#include "bridge.h"

#include "harness.h"
// Of the bridge's tests' own fixture too, which this one's isn't.
#pragma GCC diagnostic ignored "-Wunused-function"
#include "../bridge/bridgetest.h"

// The motion window's analysis, sweeps, clearances and overlays, done at once
// by name, against the same done by clicking the window's links. The fixture
// is the arm of group/poses' blend_demo, g:2, in pose mode, four poses; with a
// post, e:80000, below its base, an obstacle; and after it a group of its
// own, g:3, a wall below that, which a sweep's measured against. It's opened
// at the wall's group, so the arm's is activated first.

// The windows as solvespace-cli serve has them, the arm's group active; and
// after, the motion window on its first tab, and what's only shown as it was.
class Demo : public Windows {
public:
    Demo() {
        // As the last left it, and as any test before left what outlasts a
        // sketch, as the window's choices do: the same each time.
        Reset();
        SS.bridge.Answer("0 activate g:2");
        SS.analysisVideo = false;
    }
    ~Demo() {
        Reset();
    }
    static void Reset() {
        SS.MW.tab = MotionWindow::TAB_TIMING;
        SS.MW.scrollPos = 0;
        SS.ClearDesignSweep();
        SS.designSweep.everySet = false;
        SS.ClearSweepGap();
        SS.sweepGap.everySet = false;
        SS.sweepGap.underMouse = false;
        SS.clearances.shown = false;
        SS.clearances.expanded.clear();
        SS.uncertainty.hidden = false;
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

static std::string Quoted(const std::string &path) {
    std::string quoted = "\"";
    for(char ch : path) {
        if(ch == '"' || ch == '\\') quoted += '\\';
        quoted += ch;
    }
    return quoted + "\"";
}

// Of a fresh copy of the fixture, what's done first, then the clicks, as the
// user would; then of another, the same first, then the action; and what's
// seen after each the same: the sketch, as saved, unless it's said what else.
static void SameEitherWay(Test::Helper *helper, const std::vector<std::string> &first,
                          const std::vector<std::string> &clicks, const std::string &how,
                          std::string (*seen)() = Print) {
    std::string hand, act;
    {
        CHECK_LOAD("analysis_demo.slvs");
        Demo demo;
        for(const std::string &done : first) {
            CHECK_TRUE(Has(SS.bridge.Answer("1 " + done), "\"ok\": true"));
        }
        for(const std::string &click : clicks) {
            CHECK_TRUE(Has(SS.bridge.Answer("2 " + click), "\"ok\": true"));
        }
        hand = seen();
    }
    {
        CHECK_LOAD("analysis_demo.slvs");
        Demo demo;
        for(const std::string &done : first) SS.bridge.Answer("1 " + done);
        std::string answer = SS.bridge.Answer("3 act " + how);
        CHECK_TRUE(Has(answer, "\"ok\": true"));
        act = seen();
    }
    CHECK_FALSE(hand.empty());
    CHECK_EQ_STR(act, hand);
}

// A folder, and what's in it, and in the folders in it, removed.
static void RemoveTree(const Platform::Path &dir) {
    std::vector<Platform::Path> there;
    if(Platform::ListDirectory(dir, &there)) {
        for(const Platform::Path &p : there) RemoveTree(p);
        Platform::RemoveEmptyDirectory(dir);
    } else {
        Platform::RemoveFile(dir);
    }
}

// Where an analysis is exported: a folder of its own, there empty.
static Platform::Path OutDir(Test::Helper *helper, const char *name) {
    Platform::Path dir = helper->GetAssetPath(__FILE__, "out").Join(name);
    RemoveTree(dir);
    Platform::MakeDirectory(helper->GetAssetPath(__FILE__, "out"));
    Platform::MakeDirectory(dir);
    return dir;
}

//-----------------------------------------------------------------------------
// The analysis
//-----------------------------------------------------------------------------

// A motion set left out of the analysis, as by its tick; and put back.
TEST_CASE(analysis_set_left_out_as_by_its_tick) {
    InEnglish();
    const char *two = "act new-motion-set g:2 copy";
    SameEitherWay(helper, { two, "click motion [output]" }, { "click motion id:analysis-set:0" },
                          "leave-out-of-analysis g:2 main on");
    SameEitherWay(helper, { two }, { "click motion [output]", "click motion id:analysis-set:1",
                                     "click motion id:analysis-set:1" },
                          "leave-out-of-analysis g:2 2 off");

    CHECK_LOAD("analysis_demo.slvs");
    Demo demo;
    std::string print = Print();
    // With only the one motion set, there's none to leave out.
    CHECK_TRUE(Has(SS.bridge.Answer("1 act leave-out-of-analysis g:2 main on"),
                   "with only the one motion set"));
    SS.bridge.Answer("2 " + std::string(two));
    print = Print();
    int steps = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("3 act leave-out-of-analysis g:2 1 on");
    CHECK_TRUE(Has(answer, "\"h\": \"g:2\""));
    CHECK_TRUE(G()->motionSets[0].leftOut && !G()->motionSets[1].leftOut);
    // Remembered once, and undone so.
    CHECK_TRUE(SS.undo.cnt == steps + 1);
    SS.bridge.Answer("4 undo");
    CHECK_FALSE(G()->motionSets[0].leftOut);
    CHECK_EQ_STR(Print(), print);
    // As it is already, nothing remembered.
    steps = SS.undo.cnt;
    CHECK_TRUE(Has(SS.bridge.Answer("4 act leave-out-of-analysis g:2 1 off"), "\"ok\": true"));
    CHECK_TRUE(SS.undo.cnt == steps);
    CHECK_TRUE(Has(SS.bridge.Answer("5 act leave-out-of-analysis g:2 elsewhere on"),
                   "has no motion set elsewhere"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 act leave-out-of-analysis g:2 1 maybe"),
                   "'maybe' is on or off"));
    // Only of the active group's moves, as the window shows them.
    SS.bridge.Answer("7 activate g:3");
    CHECK_TRUE(Has(SS.bridge.Answer("8 act leave-out-of-analysis g:2 1 on"),
                   "isn't the active group, whose analysis the motion window shows"));
    CHECK_FALSE(G()->motionSets[0].leftOut);
}

// The video of the moves, in the analysis or not, as by its tick: only what's
// shown, and not undone.
TEST_CASE(analysis_video_as_by_its_tick) {
    InEnglish();
    CHECK_LOAD("analysis_demo.slvs");
    Demo demo;
    int steps = SS.undo.cnt;
    SS.bridge.Answer("1 click motion [output]");
    SS.bridge.Answer("2 click motion id:analysis-video:0");
    CHECK_TRUE(SS.analysisVideo);
    std::string answer = SS.bridge.Answer("3 act analysis-video off");
    CHECK_TRUE(Has(answer, "\"window\": \"motion\""));
    CHECK_TRUE(Has(answer, "[ ] with a video of the moves"));
    CHECK_FALSE(SS.analysisVideo);
    CHECK_TRUE(Has(SS.bridge.Answer("4 act analysis-video on"), "[x] with a video"));
    CHECK_TRUE(SS.analysisVideo);
    CHECK_TRUE(SS.undo.cnt == steps);
    SS.analysisVideo = false;
}

// The page, and each set's folder beside it, as the export's dialog writes
// them, there; and not opened.
TEST_CASE(analysis_exported_where_asked) {
    InEnglish();
    Platform::Path byAct = OutDir(helper, "act").Join("analysis.html"),
                   byHand = OutDir(helper, "hand").Join("analysis.html");
    std::string acted, handed;
    {
        CHECK_LOAD("analysis_demo.slvs");
        Demo demo;
        std::string print = Print();
        std::string answer = SS.bridge.Answer("1 act export-analysis g:2 " + Quoted(byAct.raw));
        CHECK_TRUE(Has(answer, "\"ok\": true"));
        CHECK_TRUE(Has(answer, "\"path\": "));
        CHECK_TRUE(Has(answer, "\"group\": {\"h\": \"g:2\""));
        CHECK_EQ_STR(Print(), print);
        CHECK_TRUE(Platform::ReadFile(byAct, &acted));
        CHECK_TRUE(Platform::FileExists(byAct.Parent().Join("1 main").Join("pose A.png")));
        CHECK_FALSE(Platform::dialogsForTool.overwrite);
    }
    {
        CHECK_LOAD("analysis_demo.slvs");
        Demo demo;
        SS.bridge.Answer("1 click motion [output]");
        SS.bridge.Answer("2 answer-next file " + Quoted(byHand.raw));
        CHECK_TRUE(Has(SS.bridge.Answer("3 click motion id:export-analysis:2"), "\"ok\": true"));
        CHECK_TRUE(Platform::ReadFile(byHand, &handed));
    }
    CHECK_FALSE(acted.empty());
    CHECK_EQ_STR(acted, handed);
    RemoveTree(byAct.Parent());
    RemoveTree(byHand.Parent());
    Platform::RemoveEmptyDirectory(byHand.Parent().Parent());

    // Only of the active group's moves, in pose mode.
    CHECK_LOAD("analysis_demo.slvs");
    Demo demo;
    G()->poseMode = 0;
    CHECK_TRUE(Has(SS.bridge.Answer("4 act export-analysis g:2 " + Quoted(byAct.raw)),
                   "shows analysis in pose mode"));
    G()->poseMode = 1;
    CHECK_TRUE(Has(SS.bridge.Answer("5 act export-analysis g:3 " + Quoted(byAct.raw)),
                   "isn't the active group"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 act export-analysis g:2"),
                   "act export-analysis g:<group> <path> [overwrite]"));
    CHECK_FALSE(Platform::FileExists(byAct));
}

// Not over the sketch, nor over what's there; nor into a set's folder with
// anything in it, unless told to overwrite; and then not over what the sketch
// links or shows, in it.
TEST_CASE(analysis_not_over_what_is_there) {
    InEnglish();
    CHECK_LOAD("analysis_demo.slvs");
    Demo demo;
    Platform::Path dir = OutDir(helper, "there"), page = dir.Join("analysis.html"),
                   sketch = dir.Join("sketch.slvs"), set = dir.Join("1 main");
    CHECK_TRUE(SS.SaveToFile(sketch));
    SS.saveFile = sketch;
    std::string was;
    CHECK_TRUE(Platform::ReadFile(sketch, &was));
    for(const char *overwrite : { "", " overwrite" }) {
        std::string answer =
            SS.bridge.Answer("1 act export-analysis g:2 " + Quoted(sketch.raw) + overwrite);
        CHECK_TRUE(Has(answer, "which is the sketch, or what it links or shows"));
    }
    std::string is;
    CHECK_TRUE(Platform::ReadFile(sketch, &is) && is == was);
    CHECK_FALSE(Platform::PathExists(set));

    CHECK_TRUE(Has(SS.bridge.Answer("2 act export-analysis g:2 " + Quoted(page.raw)),
                   "\"ok\": true"));
    // The page, there already.
    CHECK_TRUE(Has(SS.bridge.Answer("3 act export-analysis g:2 " + Quoted(page.raw)),
                   "which is there already, unless told to overwrite it"));
    // The set's folder, with files in it.
    Platform::RemoveFile(page);
    std::string answer = SS.bridge.Answer("4 act export-analysis g:2 " + Quoted(page.raw));
    CHECK_TRUE(Has(answer, "no analysis exported: won't write into "));
    CHECK_TRUE(Has(answer, "1 main, which has files in it already, unless told to "
                           "overwrite them"));
    CHECK_FALSE(Platform::FileExists(page));
    // Told to, written; but not over what the sketch shows, in it.
    CHECK_TRUE(Has(SS.bridge.Answer("5 act export-analysis g:2 " + Quoted(page.raw) +
                                    " overwrite"), "\"ok\": true"));
    CHECK_TRUE(Platform::FileExists(page));
    Platform::Path kept = set.Join("kept.png");
    CHECK_TRUE(Platform::WriteFile(kept, "kept"));
    std::string link = G()->linkFile.raw;
    G()->linkFile = kept;
    CHECK_TRUE(Has(SS.bridge.Answer("6 act export-analysis g:2 " + Quoted(page.raw) +
                                    " overwrite"), "which is the sketch, or what it links or shows"));
    G()->linkFile = Platform::Path::From(link);
    CHECK_TRUE(Platform::ReadFile(kept, &is) && is == "kept");
    CHECK_FALSE(Platform::dialogsForTool.overwrite);
    SS.saveFile = {};
    RemoveTree(dir);
    Platform::RemoveEmptyDirectory(dir.Parent());
}

// A set's folder named as a file may be, whatever the set's called: a tab in
// its name, as a tool may give it, made a '_'.
TEST_CASE(analysis_folder_of_any_set_name) {
    InEnglish();
    CHECK_LOAD("analysis_demo.slvs");
    Demo demo;
    Platform::Path dir = OutDir(helper, "names"), page = dir.Join("analysis.html");
    SS.bridge.Answer("1 act new-motion-set g:2 copy");
    CHECK_TRUE(Has(SS.bridge.Answer("2 act rename-motion-set g:2 2 \"a\tb\""), "\"ok\": true"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 act export-analysis g:2 " + Quoted(page.raw)),
                   "\"ok\": true"));
    CHECK_TRUE(Platform::FileExists(dir.Join("2 a_b").Join("pose A.png")));
    RemoveTree(dir);
    Platform::RemoveEmptyDirectory(dir.Parent());
}

//-----------------------------------------------------------------------------
// Sweeps
//-----------------------------------------------------------------------------

// A design variable marked, the tip's path previewed, and a sweep of it run
// through.
static const std::vector<std::string> swept = {
    "select c:5", "click motion [design]", "click motion \"[mark selected]\"",
    "act preview-paths g:2 on e:60002", "act sweep c:5 9 11 3"
};

static std::string SweepSeen() {
    while(SS.StepDesignSweep()) {}
    SS.ScheduleShowMW();
    const auto &sw = SS.designSweep;
    int drawn = 0;
    for(const GraphicsWindow::Overlay &o : SS.GW.overlays) {
        if(o.name.compare(0, 9, "sweep of ") == 0) drawn++;
    }
    return ssprintf("runs %d, every set %d, overlay %d", (int)sw.runs.size(), sw.everySet,
                    drawn);
}

// The sweep's runs cleared, and every motion set swept, as by the links.
TEST_CASE(sweep_cleared_as_by_its_link) {
    InEnglish();
    std::vector<std::string> run = swept;
    {
        CHECK_LOAD("analysis_demo.slvs");
        Demo demo;
        for(const std::string &done : run) SS.bridge.Answer("1 " + done);
        CHECK_EQ_STR(SweepSeen(), "runs 3, every set 0, overlay 1");
        int steps = SS.undo.cnt;
        CHECK_TRUE(Has(SS.bridge.Answer("2 click motion id:sweep-clear.c:0"), "\"ok\": true"));
        CHECK_EQ_STR(SweepSeen(), "runs 0, every set 0, overlay 0");
        for(const std::string &done : run) SS.bridge.Answer("3 " + done);
        SweepSeen();
        std::string answer = SS.bridge.Answer("4 act clear-sweep");
        CHECK_TRUE(Has(answer, "\"window\": \"motion\""));
        CHECK_EQ_STR(SweepSeen(), "runs 0, every set 0, overlay 0");
        CHECK_TRUE(SS.undo.cnt == steps);
        // Nothing to clear.
        CHECK_TRUE(Has(SS.bridge.Answer("5 act clear-sweep"), "there's no sweep"));
        SS.bridge.Answer("6 act sweep c:5 9 11 3");
        CHECK_TRUE(Has(SS.bridge.Answer("7 act clear-sweep"), "the sweep is running"));
        // Of more than one motion set only.
        CHECK_TRUE(Has(SS.bridge.Answer("8 act sweep-every-set on"),
                       "has only the one motion set"));
    }
    // Of more than the one motion set, a design variable marked.
    run.insert(run.begin() + 3, "act new-motion-set g:2 copy");
    std::vector<std::string> marked(run.begin(), run.begin() + 4);
    SameEitherWay(helper, marked, { "click motion id:sweep-every-set:0" }, "sweep-every-set on",
                  SweepSeen);
    // What's swept is cleared, as it's changed.
    SameEitherWay(helper, run, { "click motion id:sweep-every-set:0" }, "sweep-every-set on",
                          SweepSeen);
}

static std::string GapSeen() {
    const auto &gap = SS.sweepGap;
    return ssprintf("found %d, other %x, least %.6f, mouse %d, every set %d, overlay %d",
                    gap.found, gap.other.v, gap.found ? gap.least : 0.0, gap.underMouse,
                    gap.everySet, SS.GW.FindOverlay("clearance between sweeps") != NULL);
}

// The clearance between the arm's sweep and the wall's, as by its links.
TEST_CASE(sweep_gap_as_by_its_links) {
    InEnglish();
    const char *checks = "click motion [checks]";
    SameEitherWay(helper, { checks }, { "click motion id:sweep-gap-find:0" }, "find-sweep-gap",
                          GapSeen);
    SameEitherWay(helper, { checks, "act find-sweep-gap" }, { "click motion id:sweep-gap-clear.c:0" },
                          "clear-sweep-gap", GapSeen);
    SameEitherWay(helper, { checks }, { "click motion id:sweep-gap-mouse:0" },
                          "sweep-gap-under-mouse on", GapSeen);
    SameEitherWay(helper, { checks, "act new-motion-set g:2 copy", "act find-sweep-gap" },
                          { "click motion id:sweep-gap-every-set:0" }, "sweep-gap-every-set on",
                          GapSeen);
    SameEitherWay(helper, { checks }, { "click motion id:sweep-gap-other:0" },
                          "sweep-gap-against g:3", GapSeen);

    CHECK_LOAD("analysis_demo.slvs");
    Demo demo;
    SS.bridge.Answer("0 click motion [checks]");
    int steps = SS.undo.cnt;
    std::string print = Print();
    CHECK_TRUE(Has(SS.bridge.Answer("1 act clear-sweep-gap"), "there's no clearance between "
                                                              "sweeps found to clear"));
    std::string answer = SS.bridge.Answer("2 act find-sweep-gap");
    CHECK_TRUE(Has(answer, "least gap"));
    CHECK_TRUE(SS.sweepGap.found && SS.sweepGap.other.v == 3);
    CHECK_TRUE(Has(SS.bridge.Answer("3 act sweep-gap-under-mouse on"), "[x] the gap under"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 act sweep-gap-under-mouse off"), "[ ] the gap under"));
    CHECK_FALSE(SS.sweepGap.underMouse);
    // Against another group with lines or curves only.
    for(const char *group : { "g:2", "g:1" }) {
        CHECK_TRUE(Has(SS.bridge.Answer(std::string("5 act sweep-gap-against ") + group),
                       "only against another group with lines or curves"));
    }
    CHECK_TRUE(Has(SS.bridge.Answer("6 act sweep-gap-against g:9"), "there's no g:9"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 act sweep-gap-every-set on"),
                   "neither group has more than the one motion set"));
    CHECK_TRUE(Has(SS.bridge.Answer("8 act clear-sweep-gap"), "\"ok\": true"));
    CHECK_FALSE(SS.sweepGap.found);
    // Nothing of it remembered.
    CHECK_TRUE(SS.undo.cnt == steps);
    CHECK_EQ_STR(Print(), print);
    // Only of the active group's moves, in pose mode.
    G()->poseMode = 0;
    CHECK_TRUE(Has(SS.bridge.Answer("9 act find-sweep-gap"),
                   "shows the clearance between sweeps in pose mode"));
    G()->poseMode = 1;
}

// Every motion set of each, with the other group the window shows, which is
// the first, before the window's been shown since the sketch was opened and
// none's been chosen: offered by the window, and so done, when only the other
// group has more than the one motion set; as it was refused, the action
// looking only at the group chosen, which was none.
TEST_CASE(sweep_gap_every_set_of_the_first_other) {
    InEnglish();
    CHECK_LOAD("analysis_demo.slvs");
    Demo demo;
    SS.sweepGap.other = {};
    Group *wall = SK.GetGroup(hGroup{ 3 });
    std::vector<Group::MotionSet> sets = wall->motionSets;
    wall->motionSets.resize(2);
    CHECK_TRUE(G()->MotionSetCount() == 1);
    std::string answer = SS.bridge.Answer("1 act sweep-gap-every-set on");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(SS.sweepGap.everySet);
    CHECK_TRUE(SS.sweepGap.other.v == 3);
    // As the window shows it, after: the link's there.
    SS.bridge.Answer("2 click motion [checks]");
    CHECK_TRUE(Has(SS.bridge.Answer("3 textwindow motion"), "every motion set of each"));
    SK.GetGroup(hGroup{ 3 })->motionSets = sets;
}

// Whether the design sweep's running, as state says: from when it's begun till
// its last run's made.
TEST_CASE(state_says_a_sweep_runs) {
    InEnglish();
    CHECK_LOAD("analysis_demo.slvs");
    Demo demo;
    for(const std::string &done : swept) SS.bridge.Answer("1 " + done);
    CHECK_TRUE(SS.designSweep.running);
    CHECK_TRUE(Has(SS.bridge.Answer("2 state"), "\"sweeping\": true"));
    while(SS.StepDesignSweep()) {}
    CHECK_FALSE(SS.designSweep.running);
    CHECK_TRUE(Has(SS.bridge.Answer("3 state"), "\"sweeping\": false"));
}

//-----------------------------------------------------------------------------
// Clearances
//-----------------------------------------------------------------------------

// A clearance between the post and the arm's tip, made and watched, as by the
// link with the two selected.
TEST_CASE(clearance_watched_as_by_its_link) {
    InEnglish();
    SameEitherWay(helper, { "click motion [checks]" },
                          { "select e:80000 e:60002", "click motion id:clearance-selected:0" },
                          "watch-clearance e:80000 e:60002");

    CHECK_LOAD("analysis_demo.slvs");
    Demo demo;
    std::string print = Print();
    int steps = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("1 act watch-clearance e:80000 e:60002");
    CHECK_TRUE(Has(answer, "\"kind\": \"constraint\""));
    CHECK_TRUE(Has(answer, "\"type\": \"clearance\""));
    int made = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::CLEARANCE && c.watched) made++;
    }
    CHECK_TRUE(made == 1);
    // One step, undone so.
    CHECK_TRUE(SS.undo.cnt == steps + 1);
    SS.bridge.Answer("2 undo");
    CHECK_EQ_STR(Print(), print);
    // As the command says why it can't be; and what was selected put back.
    SS.bridge.Answer("2 select e:60002");
    CHECK_TRUE(Has(SS.bridge.Answer("3 act watch-clearance e:80000"),
                   "Bad selection for clearance"));
    CHECK_TRUE(SS.GW.selection.n == 1 && SS.GW.selection[0].entity.v == 0x60002);
    CHECK_TRUE(Has(SS.bridge.Answer("4 act watch-clearance g:2 e:80000"),
                   "only entities and constraints can be selected"));
    CHECK_TRUE(SS.undo.cnt == steps);
    CHECK_EQ_STR(Print(), print);
}

static std::string SelectionSeen() {
    std::string answer = SS.bridge.Answer("0 selection");
    return answer.substr(0, answer.find("\"messages\""));
}

static std::string PoseSeen() {
    return ssprintf("S %.9f ", G()->poseS) + Print();
}

// A body near the post selected, the poses moved to where it comes nearest,
// and the gaps drawn, as by the links.
TEST_CASE(clearances_as_by_their_links) {
    InEnglish();
    const char *checks = "click motion [checks]";
    SameEitherWay(helper, { checks }, { "click motion id:clearance-open.x:80000",
                                        "click motion id:select-clearance-body:1" },
                          "select-clearance-body e:80000 1", SelectionSeen);
    SameEitherWay(helper, { checks }, { "click motion id:clearance-go:1" },
                          "go-to-least-clearance e:80000", PoseSeen);
    SameEitherWay(helper, { checks }, { "click motion id:clearance-go:1" },
                          "go-to-least-clearance e:80000 1", PoseSeen);
    SameEitherWay(helper, { checks }, { "click motion id:clearance-shown:0" },
                          "clearances-shown on",
                          []() { return std::string(SS.clearances.shown ? "shown" : "not"); });

    CHECK_LOAD("analysis_demo.slvs");
    Demo demo;
    SS.bridge.Answer("0 click motion [checks]");
    int steps = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("1 act select-clearance-body e:80000 1");
    CHECK_TRUE(Has(answer, "\"selected\": [{"));
    CHECK_TRUE(SS.GW.selection.n == 1 && SS.GW.selection[0].body);
    double s = G()->poseS;
    answer = SS.bridge.Answer("2 act go-to-least-clearance e:80000");
    CHECK_TRUE(Has(answer, "\"h\": \"g:2\""));
    CHECK_TRUE(G()->poseS != s);
    CHECK_TRUE(Has(SS.bridge.Answer("3 act clearances-shown on"), "[x] gaps in the sketch"));
    CHECK_TRUE(SS.clearances.shown);
    CHECK_TRUE(Has(SS.bridge.Answer("4 act clearances-shown off"), "[ ] gaps in the sketch"));
    // None of it remembered.
    CHECK_TRUE(SS.undo.cnt == steps);
    int bodies = (int)SS.ObstacleClearanceOf(hEntity{ 0x80000 })->bodies.size();
    CHECK_TRUE(Has(SS.bridge.Answer(ssprintf("5 act select-clearance-body e:80000 %d",
                                             bodies + 1)),
                   ssprintf("is a number from 1 to %d", bodies)));
    CHECK_TRUE(Has(SS.bridge.Answer("6 act select-clearance-body e:80000"),
                   "act select-clearance-body e:<obstacle> <n>"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 act go-to-least-clearance e:60002"),
                   "isn't of an obstacle"));
    SS.bridge.Answer("8 activate g:3");
    CHECK_TRUE(Has(SS.bridge.Answer("9 act go-to-least-clearance e:80000"),
                   "shows the clearances in pose mode"));
}

// The rule an obstacle keeps by itself isn't drawn, so has no page with an
// overlap rule's links: what it's of, and that it's a prod, are its
// obstacle's, made again as the sketch is. Refused, as nothing the user could
// do, and nothing remembered for it: made a prod again at once, an undo of
// nothing; what it's of, saved, as the user can't see.
TEST_CASE(an_obstacles_own_rule_not_set_as_an_overlap_rules) {
    CHECK_LOAD("analysis_demo.slvs");
    InEnglish();
    Demo demo;
    hConstraint rule = {};
    for(const Constraint &c : SK.constraint) {
        if(c.IsObstacleRule()) rule = c.h;
    }
    CHECK_TRUE(rule.v != 0);
    std::string h = ssprintf("c:%x", rule.v), print = Print();
    int steps = SS.undo.cnt;
    for(const std::string &act : { "set-overlap-reshapes " + h + " off",
                                   "set-overlap-side " + h + " second curve",
                                   "set-overlap-side " + h + " first body",
                                   "push-prod-clear " + h }) {
        CHECK_TRUE(Has(SS.bridge.Answer("1 act " + act), "is an obstacle's own rule"));
    }
    CHECK_TRUE(SS.undo.cnt == steps);
    CHECK_EQ_STR(Print(), print);
}

//-----------------------------------------------------------------------------
// What's shown: the uncertainty, and what the tools draw over the sketch
//-----------------------------------------------------------------------------

TEST_CASE(uncertainty_shown_as_by_its_tick) {
    InEnglish();
    auto hidden = []() { return std::string(SS.uncertainty.hidden ? "hidden" : "shown"); };
    SameEitherWay(helper, { "click motion [uncertainty]" }, { "click motion id:unc-hide:0" },
                          "uncertainty-shown off", hidden);
    CHECK_LOAD("analysis_demo.slvs");
    Demo demo;
    int steps = SS.undo.cnt;
    SS.bridge.Answer("1 act uncertainty-shown off");
    CHECK_TRUE(SS.uncertainty.hidden);
    SS.bridge.Answer("2 act uncertainty-shown on");
    CHECK_FALSE(SS.uncertainty.hidden);
    CHECK_TRUE(SS.undo.cnt == steps);
}

static std::string OverlaySeen() {
    GraphicsWindow::Overlay *o = SS.GW.FindOverlay("clearance between sweeps");
    return !o ? std::string("gone") : o->shown ? std::string("shown") : std::string("hidden");
}

// What's drawn over the sketch, by its name, hidden, shown and removed, as by
// its tick and its link.
TEST_CASE(overlays_as_by_their_links) {
    InEnglish();
    const char *found = "act find-sweep-gap";
    SameEitherWay(helper, { found }, { "click motion id:show-overlay:0" },
                          "overlay \"clearance between sweeps\" hidden", OverlaySeen);
    SameEitherWay(helper, { found }, { "click motion id:show-overlay:0",
                                       "click motion id:show-overlay:0" },
                          "overlay clearance between sweeps shown", OverlaySeen);
    SameEitherWay(helper, { found }, { "click motion id:remove-overlay:0" },
                          "remove-overlay clearance between sweeps", OverlaySeen);

    CHECK_LOAD("analysis_demo.slvs");
    Demo demo;
    SS.bridge.Answer(std::string("1 ") + found);
    int steps = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("2 act overlay \"clearance between sweeps\" hidden");
    CHECK_TRUE(Has(answer, "[ ] clearance between sweeps"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 act overlay nothing-like-it shown"),
                   "Nothing called 'nothing-like-it' is drawn over the sketch."));
    CHECK_TRUE(Has(SS.bridge.Answer("4 act overlay clearance between sweeps gone"),
                   "'gone' is shown or hidden"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 act remove-overlay clearance between sweeps"),
                   "\"ok\": true"));
    CHECK_EQ_STR(OverlaySeen(), "gone");
    CHECK_TRUE(Has(SS.bridge.Answer("6 act remove-overlay clearance between sweeps"),
                   "Nothing called"));
    CHECK_TRUE(SS.undo.cnt == steps);
}

// Each listed, with what it takes.
TEST_CASE(analysis_actions_listed) {
    InEnglish();
    std::string answer = SS.bridge.Answer("1 actions");
    for(const char *name : { "export-analysis", "leave-out-of-analysis", "analysis-video",
                             "uncertainty-shown", "clear-sweep", "sweep-every-set",
                             "sweep-gap-against", "find-sweep-gap", "sweep-gap-under-mouse",
                             "clear-sweep-gap", "sweep-gap-every-set", "watch-clearance",
                             "overlay", "remove-overlay", "select-clearance-body",
                             "go-to-least-clearance", "clearances-shown" }) {
        CHECK_TRUE(Has(answer, std::string("{\"name\": \"") + name + "\", \"params\": "));
    }
}
