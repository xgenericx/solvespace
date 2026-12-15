#include "solvespace.h"
#include "bridge.h"
#include "actions.h"

#include "harness.h"
// Of the bridge's tests' own fixture too, which this one's isn't.
#pragma GCC diagnostic ignored "-Wunused-function"
#include "../bridge/bridgetest.h"

// The poses' actions, done at once by name, against the same done by clicking
// the Property Browser's links. The fixture is the arm of group/poses'
// blend_demo: g:2, in pose mode at A, four poses, A to B and C to D by its
// joints, c:7 and c:8, B to C by its tip, e:60002, placed by c:b and c:c; its
// elbow e:50002, and its base line e:40000 from e:40001.

static std::string Print() {
    std::string answer = SS.bridge.Answer("0 fingerprint");
    size_t at = answer.find("\"hash\": \"");
    return (at == std::string::npos) ? std::string() : answer.substr(at + 9, 16);
}

static Group *G() {
    return SK.GetGroup(hGroup{ 2 });
}

// What isn't saved, and isn't of the sketch, as it was at the start: as
// another test, or the half before, may have left it.
static void Fresh() {
    SS.posePlay.loop = false;
    SS.poseEnvelope.shown = false;
    SS.poseEnvelope.perBody = false;
    SS.poseEnvelope.key = 0;
    SS.branchFlips = {};
    SS.ClearPosePreview();
}

// The sketch, as it would be saved, and what isn't: the poses ticked, how the
// moves play, what's shown of them, and what's selected.
static std::string State() {
    std::string s = Print() + " ticked ";
    for(int i : G()->TickedPoses()) s += Group::PoseName(i);
    s += ssprintf(" loop %d envelope %d %d preview %x every %d ", (int)SS.posePlay.loop,
                  (int)SS.poseEnvelope.shown, (int)SS.poseEnvelope.perBody,
                  SS.posePreview.group.v, (int)SS.branchFlips.everyPose);
    return s + SS.bridge.Answer("0 selection");
}

static bool Ok(const std::string &answer) {
    return Has(answer, "\"ok\": true");
}

// Of a fresh copy of the fixture, made ready, what's done first, then the
// links clicked, as the user would; then of another, the same first, then the
// action: the state the same after each, and as many steps to undo each.
// Of its own, as another test's ByHand is.
namespace {
struct ByHand {
    std::vector<std::string> first;
    std::vector<std::string> clicks;
    std::string              act;
};
}

static void SameEitherWay(Test::Helper *helper, const ByHand &how, int steps,
                          const std::function<void()> &ready = {},
                          std::string *byAct = NULL) {
    std::string hand, act;
    int handSteps, actSteps;
    {
        CHECK_LOAD("blend_demo.slvs");
        Fresh();
        Windows windows;
        if(ready) ready();
        for(const std::string &done : how.first) CHECK_TRUE(Ok(SS.bridge.Answer("0 " + done)));
        int was = SS.undo.cnt;
        for(const std::string &click : how.clicks) {
            std::string answer = SS.bridge.Answer("1 click property id:" + click);
            if(!Ok(answer)) fprintf(stderr, "%s\n", answer.c_str());
            CHECK_TRUE(Ok(answer));
        }
        handSteps = SS.undo.cnt - was;
        hand = State();
    }
    {
        CHECK_LOAD("blend_demo.slvs");
        Fresh();
        Windows windows;
        if(ready) ready();
        for(const std::string &done : how.first) CHECK_TRUE(Ok(SS.bridge.Answer("0 " + done)));
        int was = SS.undo.cnt;
        std::string answer = SS.bridge.Answer("2 act " + how.act);
        if(!Ok(answer)) fprintf(stderr, "%s\n", answer.c_str());
        CHECK_TRUE(Ok(answer));
        actSteps = SS.undo.cnt - was;
        act = State();
        if(byAct) *byAct = answer;
    }
    CHECK_EQ_STR(act, hand);
    CHECK_TRUE(handSteps == steps);
    CHECK_TRUE(actSteps == steps);
    Fresh();
}

// Done, then undone, the sketch as it was.
static void UndoneAsItWas(Test::Helper *helper, const std::string &act) {
    CHECK_LOAD("blend_demo.slvs");
    Fresh();
    Windows windows;
    StubUndoMenus();
    std::string was = Print();
    CHECK_TRUE(Ok(SS.bridge.Answer("1 act " + act)));
    CHECK_TRUE(Print() != was);
    CHECK_TRUE(Ok(SS.bridge.Answer("2 undo")));
    CHECK_EQ_STR(Print(), was);
}

TEST_CASE(poses_ticked_and_copied_to) {
    InEnglish();
    StubUndoMenus();
    // Ticked, and unticked, as what's selected is, not to be undone.
    SameEitherWay(helper, { {}, { "pose-tick.y:41" }, "tick-pose g:2 B on" }, 0);
    std::string answer;
    SameEitherWay(helper, { { "act tick-pose g:2 B on", "act tick-pose g:2 C on" },
                            { "pose-tick.y:41" }, "tick-pose g:2 B off" }, 0, {}, &answer);
    CHECK_TRUE(Has(answer, "{\"kind\": \"ticked\", \"group\": \"g:2\", \"poses\": [\"C\"]}"));
    SameEitherWay(helper, { { "act tick-pose g:2 B on", "act tick-pose g:2 C on" },
                            { "pose-untick-all.u:2" }, "untick-poses g:2" }, 0);
    // A copied to them, every value; one step to undo.
    SameEitherWay(helper, { { "act tick-pose g:2 B on", "act tick-pose g:2 C on" },
                            { "pose-copy-ticked.a:2" }, "copy-pose-to-ticked g:2 all" }, 1);

    std::string was, hand;
    {
        CHECK_LOAD("blend_demo.slvs");
        Fresh();
        Windows windows;
        was = Print();
        SS.bridge.Answer("1 act tick-pose g:2 C on");
        CHECK_TRUE(Ok(SS.bridge.Answer("2 act copy-pose-to-ticked g:2 all")));
        CHECK_TRUE(Print() != was);
        SS.bridge.Answer("3 undo");
        CHECK_EQ_STR(Print(), was);
    }
    // Where the tip is, as with it selected, which the link takes; called
    // here, as from the poses' page, and clicked from the selection's below.
    {
        CHECK_LOAD("blend_demo.slvs");
        Windows windows;
        SS.bridge.Answer("4 act tick-pose g:2 C on");
        SS.bridge.Answer("5 select e:60002");
        int steps = SS.undo.cnt;
        TextWindow::ScreenPoseCopyTicked('w', 2);
        CHECK_TRUE(SS.undo.cnt == steps + 1);
        hand = Print();
    }
    CHECK_LOAD("blend_demo.slvs");
    Windows windows;
    SS.bridge.Answer("6 act tick-pose g:2 C on");
    int steps = SS.undo.cnt;
    CHECK_TRUE(Ok(SS.bridge.Answer("7 act copy-pose-to-ticked g:2 e:60002")));
    CHECK_TRUE(SS.undo.cnt == steps + 1);
    CHECK_EQ_STR(Print(), hand);
    CHECK_TRUE(hand != was);
}

TEST_CASE(poses_not_ticked_nor_copied_so) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    StubUndoMenus();
    Fresh();
    Windows windows;
    std::string was = Print();
    CHECK_TRUE(Has(SS.bridge.Answer("1 act copy-pose-to-ticked g:2 all"),
                   "Tick the poses to copy pose A to."));
    SS.bridge.Answer("2 act tick-pose g:2 C on");
    CHECK_TRUE(Has(SS.bridge.Answer("3 act copy-pose-to-ticked g:2 e:60000 e:70000"),
                   "one point, and one line segment, at most"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 act copy-pose-to-ticked g:2 e:80020000"),
                   "is neither a point nor a line segment"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 act copy-pose-to-ticked g:2"),
                   "act copy-pose-to-ticked g:<group> all|e:<point> [e:<line>]"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 act tick-pose g:2 Q on"), "there's no pose Q of g:2"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 act tick-pose g:2 B maybe"), "'maybe' is on or off"));
    CHECK_EQ_STR(Print(), was);
    // Out of pose mode, the screen offers neither.
    G()->poseMode = 0;
    CHECK_TRUE(Has(SS.bridge.Answer("8 act tick-pose g:2 B on"), "g:2 isn't in pose mode"));
    CHECK_TRUE(Has(SS.bridge.Answer("9 act copy-pose-to-ticked g:2 all"),
                   "g:2 isn't in pose mode"));
}

// A pin at A, of the tip, let go of: by its link, and by naming it.
TEST_CASE(pins_let_go_of) {
    InEnglish();
    StubUndoMenus();
    SameEitherWay(helper, { { "act pin e:60002" }, { "pose-unpin.u:800" },
                            "unpin-pose g:2 A e:60002" }, 1);
    CHECK_LOAD("blend_demo.slvs");
    Fresh();
    Windows windows;
    std::string unpinned = Print();
    SS.bridge.Answer("1 act pin e:60002");
    CHECK_TRUE(G()->posePins.size() == 1);
    std::string pinned = Print();
    CHECK_TRUE(Has(SS.bridge.Answer("2 act unpin-pose g:2 B e:60002"),
                   "e:60002 isn't pinned at pose B of g:2"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 act unpin-pose g:2 A e:50002"), "isn't pinned"));
    CHECK_TRUE(Ok(SS.bridge.Answer("4 act unpin-pose g:2 A e:60002")));
    CHECK_TRUE(G()->posePins.empty());
    CHECK_EQ_STR(Print(), unpinned);
    SS.bridge.Answer("5 undo");
    CHECK_EQ_STR(Print(), pinned);
}

// Playing round again, and the envelope, and of each body: not saved, nor to
// be undone, as what's shown isn't.
TEST_CASE(loop_and_envelope_shown) {
    InEnglish();
    StubUndoMenus();
    std::string answer;
    SameEitherWay(helper, { {}, { "pose-loop:2" }, "play-loop on" }, 0, {}, &answer);
    CHECK_TRUE(Has(answer, "\"kind\": \"play\", \"playing\": false, \"group\": null, "
                           "\"loop\": true"));
    SameEitherWay(helper, { { "act play-loop on" }, { "pose-loop:2" }, "play-loop off" }, 0);
    // Shown with the preview, which it's of: the group's paths drawn, which
    // is kept with it, and saved, so a step to undo.
    SameEitherWay(helper, { {}, { "pose-envelope:2" }, "envelope g:2 on" }, 1, {}, &answer);
    CHECK_TRUE(Has(answer, "{\"kind\": \"envelope\", \"group\": \"g:2\", \"shown\": true, "
                           "\"perBody\": false, \"preview\": true}"));
    SameEitherWay(helper, { { "act envelope g:2 on" }, { "pose-envelope:2" }, "envelope g:2 off" },
                  0);
    SameEitherWay(helper, { {}, { "pose-envelope.b:2" }, "envelope-per-body g:2 on" }, 1);
    SameEitherWay(helper, { { "act envelope-per-body g:2 on" }, { "pose-envelope.b:2" },
                            "envelope-per-body g:2 off" }, 0);

    CHECK_LOAD("blend_demo.slvs");
    Windows windows;
    G()->poseMode = 0;
    CHECK_TRUE(Has(SS.bridge.Answer("1 act envelope g:2 on"), "g:2 isn't in pose mode"));
    CHECK_FALSE(SS.poseEnvelope.shown);
    CHECK_TRUE(Has(SS.bridge.Answer("2 act play-loop again"), "'again' is on or off"));
    Fresh();
}

// A group hidden by its box, what's selected let go of, as a tool's action
// does; played by its link, as a tool plays it, saying why not the same; and
// a pose gone to that's refused, before it's moved, no step to undo.
TEST_CASE(links_as_actions) {
    InEnglish();
    StubUndoMenus();
    CHECK_LOAD("blend_demo.slvs");
    Windows windows;
    Fresh();
    SS.bridge.Answer("1 select e:50002");
    CHECK_TRUE(SS.GW.selection.n == 1);
    SS.bridge.Answer("2 home");
    CHECK_TRUE(Ok(SS.bridge.Answer("3 click property id:toggle-group-shown:2")));
    CHECK_FALSE(G()->visible);
    CHECK_TRUE(SS.GW.selection.n == 0);
    SS.bridge.Answer("4 undo");
    CHECK_TRUE(G()->visible);

    G()->poseMode = 0;
    CHECK_TRUE(Has(SS.bridge.Answer("5 act play g:2 on"), "Turn on pose mode"));
    int undoWas = SS.undo.cnt;
    CHECK_FALSE(Act::GoToPose(hGroup{ 2 }, 1));
    CHECK_TRUE(SS.undo.cnt == undoWas);
    CHECK_TRUE(Has(SS.bridge.Answer("6 act step-pose g:2 forward"), "turn on pose mode"));
    CHECK_TRUE(SS.undo.cnt == undoWas);
    Fresh();
}

// The dimensions that move selected; and only those that drive the move, or
// that have aliases, shown, which is saved, and so undone.
TEST_CASE(dimensions_selected_and_shown) {
    InEnglish();
    StubUndoMenus();
    std::string answer;
    SameEitherWay(helper, { {}, { "pose-select-moving:2" }, "select-moving g:2" }, 0, {},
                  &answer);
    for(const char *moving : { "c:7", "c:8", "c:b", "c:c" }) {
        CHECK_TRUE(Has(answer, std::string("\"h\": \"") + moving + "\""));
    }
    SameEitherWay(helper, { {}, { "pose-hide-others.h:2" }, "set-pose-hide-others g:2 on" }, 1);
    SameEitherWay(helper, { { "act set-pose-hide-others g:2 on" }, { "pose-hide-others.h:2" },
                            "set-pose-hide-others g:2 off" }, 1);
    SameEitherWay(helper, { {}, { "hide-unaliased.a:2" }, "set-hide-unaliased g:2 on" }, 1);
    UndoneAsItWas(helper, "set-pose-hide-others g:2 on");
    UndoneAsItWas(helper, "set-hide-unaliased g:2 on");

    CHECK_LOAD("blend_demo.slvs");
    Windows windows;
    // As it is already, nothing to undo.
    int steps = SS.undo.cnt;
    CHECK_TRUE(Ok(SS.bridge.Answer("1 act set-hide-unaliased g:2 off")));
    CHECK_TRUE(SS.undo.cnt == steps);
    G()->poseMode = 0;
    CHECK_TRUE(Has(SS.bridge.Answer("2 act set-pose-hide-others g:2 on"),
                   "g:2 isn't in pose mode"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 act select-moving g:1"), "fewer than two poses"));
}

// The elbow followed in the motion window, as with it selected, its link
// on its page; and not what the motion window follows already.
TEST_CASE(point_followed) {
    InEnglish();
    StubUndoMenus();
    SameEitherWay(helper, { { "select e:50002" }, { "follow-point:50002" },
                            "follow-point e:50002 on" }, 1);
    SameEitherWay(helper, { { "act follow-point e:50002 on", "select e:50002" },
                            { "follow-point:50002" }, "follow-point e:50002 off" }, 1);
    UndoneAsItWas(helper, "follow-point e:50002 on");

    CHECK_LOAD("blend_demo.slvs");
    Windows windows;
    CHECK_TRUE(Has(SS.bridge.Answer("1 act follow-point e:60002 on"),
                   "is placed by the dimensions that drive the moves"));
    CHECK_TRUE(Has(SS.bridge.Answer("2 act follow-point e:50000 on"), "isn't a point"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 act follow-point e:10001 on"),
                   "isn't of the active group"));
    G()->poseMode = 0;
    CHECK_TRUE(Has(SS.bridge.Answer("4 act follow-point e:50002 on"), "isn't in pose mode"));
}

//-----------------------------------------------------------------------------
// Overlap rules, and prods
//-----------------------------------------------------------------------------

static hConstraint AddConstraint(Constraint::Type type, hEntity ptA, hEntity entityA,
                                 double value) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = type;
    c.ptA = ptA;
    c.entityA = entityA;
    c.valA = value;
    return Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
}

static void Fix(hEntity point) {
    AddConstraint(Constraint::Type::WHERE_DRAGGED, point, {}, 0);
}

static hRequest Line(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

// The rule last made.
static hConstraint LastRule() {
    hConstraint rule = {};
    for(const Constraint &c : SK.constraint) {
        if(c.IsOverlapRule()) rule = c.h;
    }
    return rule;
}

// A post, of radius 1, a little off the way the tip goes from A to B, which
// the tip's kept apart from, r:8's circle e:80000; and a box round all of
// it, of r:9 to r:c, that the tip's kept inside, by its first line e:90000.
static void Rules() {
    hRequest post = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(post.entity(1))->PointForceTo(Vector::From(6.3, 15, 0));
    SK.GetEntity(post.entity(64))->DistanceForceTo(1);
    AddConstraint(Constraint::Type::DIAMETER, {}, post.entity(0), 2);
    Fix(post.entity(1));
    Vector corner[4] = { Vector::From(-30, -30, 0), Vector::From(30, -30, 0),
                         Vector::From(30, 30, 0), Vector::From(-30, 30, 0) };
    hRequest side[4];
    for(int i = 0; i < 4; i++) side[i] = Line(corner[i], corner[(i + 1) % 4]);
    for(int i = 0; i < 4; i++) {
        Constraint::ConstrainCoincident(side[i].entity(2), side[(i + 1) % 4].entity(1));
        Fix(side[i].entity(1));
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.bridge.Answer(ssprintf("0 select e:60002 e:%x", post.entity(0).v));
    SS.bridge.Answer("0 command keep-apart");
    SS.bridge.Answer(ssprintf("0 select e:60002 e:%x", side[0].entity(0).v));
    SS.bridge.Answer("0 command keep-inside");
    SS.bridge.Answer("0 clear-selection");
}

static std::string Id(const char *link, hConstraint hc) {
    return ssprintf("%s:%x", link, hc.v);
}

TEST_CASE(overlap_rules_and_prods) {
    InEnglish();
    StubUndoMenus();
    hConstraint apart, inside;
    {
        CHECK_LOAD("blend_demo.slvs");
        Windows windows;
        Rules();
        inside = LastRule();
        apart = hConstraint{ inside.v - 1 };
        CHECK_TRUE(SK.GetConstraint(apart)->type == Constraint::Type::OVERLAP_APART);
        CHECK_TRUE(SK.GetConstraint(inside)->type == Constraint::Type::OVERLAP_INSIDE);
    }
    std::string a = ssprintf("c:%x", apart.v), select = "select " + a;
    // What each of its two is, by the checkboxes on its page.
    SameEitherWay(helper, { { select }, { Id("overlap-side.c", apart) },
                            "set-overlap-side " + a + " first body" }, 1, Rules);
    SameEitherWay(helper, { { select }, { Id("overlap-side.b", apart) },
                            "set-overlap-side " + a + " second curve" }, 1, Rules);
    SameEitherWay(helper, { { "act set-overlap-side " + a + " first curve", select },
                            { Id("overlap-side.a", apart) },
                            "set-overlap-side " + a + " first part" }, 1, Rules);
    // Made a prod, and pushed clear, as the poses' soft values let it be.
    SameEitherWay(helper, { { select }, { Id("overlap-reshapes", apart) },
                            "set-overlap-reshapes " + a + " on" }, 1, Rules);
    std::string answer;
    SameEitherWay(helper, { { "act set-overlap-reshapes " + a + " on", select },
                            { Id("overlap-push-clear", apart) }, "push-prod-clear " + a },
                  1, Rules, &answer);
    CHECK_TRUE(Has(answer, "\"h\": \"" + a + "\""));

    CHECK_LOAD("blend_demo.slvs");
    Fresh();
    Windows windows;
    Rules();
    std::string was = Print();
    CHECK_TRUE(Has(SS.bridge.Answer("1 act push-prod-clear " + a), "isn't a prod"));
    SS.bridge.Answer("2 act set-overlap-reshapes " + a + " on");
    std::string prod = Print();
    CHECK_TRUE(Ok(SS.bridge.Answer("3 act push-prod-clear " + a)));
    CHECK_TRUE(Print() != prod);
    SS.bridge.Answer("4 undo");
    CHECK_EQ_STR(Print(), prod);
    SS.bridge.Answer("5 undo");
    CHECK_EQ_STR(Print(), was);
    CHECK_TRUE(Has(SS.bridge.Answer("6 act set-overlap-reshapes c:7 on"),
                   "c:7 isn't an overlap rule"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 act set-overlap-side " + a + " third body"),
                   "'third' is first or second"));
    CHECK_TRUE(Has(SS.bridge.Answer("8 act set-overlap-side " + a + " first loop"),
                   "'loop' is part"));

    // Inside the box, which a line of it alone isn't, not being closed:
    // refused, by the link and by the action, with nothing to undo.
    std::string i = ssprintf("c:%x", inside.v);
    int steps = SS.undo.cnt;
    std::string said = "For the first to be inside the second, or not, the second must be "
                       "closed, to fill.";
    answer = SS.bridge.Answer("9 act set-overlap-side " + i + " second curve");
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_TRUE(Has(answer, said));
    CHECK_TRUE(SS.undo.cnt == steps);
    CHECK_FALSE(SK.GetConstraint(inside)->other2);
    SS.bridge.Answer("10 select " + i);
    CHECK_TRUE(Has(SS.bridge.Answer("11 click property id:" + Id("overlap-side.b", inside)),
                   said));
    CHECK_TRUE(SS.undo.cnt == steps);
    CHECK_FALSE(SK.GetConstraint(inside)->other2);
    CHECK_EQ_STR(Print(), was);
}

//-----------------------------------------------------------------------------
// Branch flips
//-----------------------------------------------------------------------------

// At C, moved to by the tip, the elbow can bend the other way about the base
// and the tip: one flip, found with the base selected.
static void Flippable() {
    SS.bridge.Answer("0 act go-to-pose g:2 C");
    SS.bridge.Answer("0 select e:40001");
    SS.bridge.Answer("0 command find-branch-flips-of-selected");
}

TEST_CASE(branch_flips_made) {
    InEnglish();
    StubUndoMenus();
    std::string answer;
    SameEitherWay(helper, { {}, { "branch-flips.x:0" }, "make-branch-flip 1" }, 1, Flippable,
                  &answer);
    CHECK_TRUE(Has(answer, "{\"kind\": \"branch-flips\", \"found\": true, \"everyPose\": false, "
                           "\"group\": \"g:2\", \"flips\": 1, \"arrangement\": 2, "
                           "\"flipped\": [true]}"));
    SameEitherWay(helper, { {}, { "branch-flips.n:0" }, "branch-arrangement next" }, 1,
                  Flippable);
    SameEitherWay(helper, { {}, { "branch-flips.p:0" }, "branch-arrangement previous" }, 1,
                  Flippable);
    // While C's edited, whether it's made in every pose, or just there.
    SameEitherWay(helper, { {}, { "branch-flips.e:0" }, "branch-flips-every-pose on" }, 0,
                  [] {
                      SS.bridge.Answer("0 act go-to-pose g:2 C");
                      SS.bridge.Answer("0 act edit-pose g:2 C");
                      SS.bridge.Answer("0 select e:40001");
                      SS.bridge.Answer("0 command find-branch-flips-of-selected");
                  });

    CHECK_LOAD("blend_demo.slvs");
    Fresh();
    Windows windows;
    std::string was = Print();
    CHECK_TRUE(Has(SS.bridge.Answer("1 act make-branch-flip 1"), "no branch flips are found"));
    CHECK_TRUE(Has(SS.bridge.Answer("2 act branch-arrangement next"),
                   "no branch flips are found"));
    Flippable();
    std::string at = Print();
    CHECK_TRUE(Has(SS.bridge.Answer("3 act make-branch-flip 2"), "'2' is a number from 1 to 1"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 act branch-arrangement sideways"),
                   "'sideways' is next or previous"));
    CHECK_TRUE(Ok(SS.bridge.Answer("5 act make-branch-flip 1")));
    CHECK_TRUE(Print() != at);
    SS.bridge.Answer("6 undo");
    CHECK_EQ_STR(Print(), at);
    CHECK_TRUE(at != was);
    Fresh();
}

// A flip that can't be made in every pose, as one isn't kept as it was
// taught: refused, with nothing to undo, and the sketch as it was.
TEST_CASE(branch_flip_refused_nothing_to_undo) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    StubUndoMenus();
    Fresh();
    Windows windows;
    Flippable();
    G()->poseConfig[G()->PoseRoot(3)].clear();
    std::string was = Print();
    int steps = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("1 act make-branch-flip 1");
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_TRUE(Has(answer, "isn't kept as it was taught yet"));
    CHECK_TRUE(SS.undo.cnt == steps);
    CHECK_TRUE(Has(SS.bridge.Answer("2 act branch-arrangement next"), "\"ok\": false"));
    CHECK_TRUE(SS.undo.cnt == steps);
    CHECK_EQ_STR(Print(), was);
    Fresh();
}

// What was found is of the sketch it was found in: opened again, or made
// new, none are found, for the page of what's selected or for a tool.
TEST_CASE(branch_flips_forgotten_with_the_sketch) {
    InEnglish();
    StubUndoMenus();
    {
        CHECK_LOAD("blend_demo.slvs");
        Fresh();
        Windows windows;
        Flippable();
        CHECK_TRUE(Has(SS.bridge.Answer("1 textwindow"), "(flip)"));
    }
    CHECK_LOAD("blend_demo.slvs");
    Windows windows;
    CHECK_FALSE(SS.branchFlips.found);
    std::string was = Print();
    CHECK_TRUE(Has(SS.bridge.Answer("2 act make-branch-flip 1"), "no branch flips are found"));
    SS.bridge.Answer("3 select e:40001");
    std::string shown = SS.bridge.Answer("4 textwindow");
    CHECK_TRUE(Has(shown, "(find the flips)"));
    CHECK_FALSE(Has(shown, "(flip)"));
    CHECK_EQ_STR(Print(), was);
    Flippable();
    CHECK_TRUE(SS.branchFlips.found);
    SS.NewFile();
    SS.AfterNewFile();
    CHECK_FALSE(SS.branchFlips.found);
    Fresh();
}

// The state that session answers, as it's given back.
static std::string SessionState(const std::string &answer) {
    size_t at = answer.find("\"state\": \"");
    if(at == std::string::npos) return "";
    at += 10;
    return answer.substr(at, answer.find('"', at) - at);
}

// What isn't saved, the poses ticked and the branch flips found: given, as
// session has them, to another SolveSpace with the same sketch, as a sandbox
// is given the live one's; and what acts on them, copying to the ticked
// poses and making a flip, done the same there. Given only one headless.
TEST_CASE(ticks_and_flips_given_by_session) {
    InEnglish();
    StubUndoMenus();
    bool headless = SS.bridge.headless;
    std::string state, done;
    {
        CHECK_LOAD("blend_demo.slvs");
        Fresh();
        Windows windows;
        SS.bridge.Answer("1 act tick-pose g:2 D on");
        Flippable();
        std::string answer = SS.bridge.Answer("2 session");
        CHECK_TRUE(Has(answer, "\"ticked\": {\"g:2\": [\"D\"]}"));
        CHECK_TRUE(Has(answer, "\"branchFlips\": {\"found\": true, \"everyPose\": false, "
                               "\"group\": \"g:2\", \"held\": [\"e:40001\"], \"flips\": 1}"));
        state = SessionState(answer);
        CHECK_TRUE(!state.empty());
        // Not given to the user's own.
        SS.bridge.headless = false;
        CHECK_TRUE(Has(SS.bridge.Answer("3 session set " + state),
                       "session set is for a headless SolveSpace"));
        SS.bridge.headless = headless;
        CHECK_TRUE(Ok(SS.bridge.Answer("4 act make-branch-flip 1")));
        CHECK_TRUE(Ok(SS.bridge.Answer("5 act copy-pose-to-ticked g:2 all")));
        done = Print();
        Fresh();
    }
    CHECK_LOAD("blend_demo.slvs");
    Fresh();
    Windows windows;
    SS.bridge.headless = true;
    SS.bridge.Answer("6 act go-to-pose g:2 C");
    std::string none = SS.bridge.Answer("7 session");
    CHECK_TRUE(Has(none, "\"ticked\": {}"));
    CHECK_TRUE(Has(none, "\"found\": false"));
    // What isn't a state is refused, changing nothing.
    for(const char *bad : { "1.1", "2.0.0.0", "1.0.0.1.2", "1.x" }) {
        CHECK_TRUE(Has(SS.bridge.Answer(std::string("8 session set ") + bad),
                       "that isn't a state that session gives"));
    }
    CHECK_TRUE(Has(SS.bridge.Answer("9 session set 1.1.9.1.0.0.0"), "there's no g:9 here"));
    CHECK_EQ_STR(SessionState(SS.bridge.Answer("10 session")), SessionState(none));
    std::string given = SS.bridge.Answer("11 session set " + state);
    CHECK_TRUE(Ok(given));
    CHECK_EQ_STR(SessionState(given), state);
    CHECK_TRUE(Ok(SS.bridge.Answer("12 act make-branch-flip 1")));
    CHECK_TRUE(Ok(SS.bridge.Answer("13 act copy-pose-to-ticked g:2 all")));
    CHECK_EQ_STR(Print(), done);
    SS.bridge.headless = headless;
    Fresh();
}

//-----------------------------------------------------------------------------
// Drive sets, and the drivers added from the poses
//-----------------------------------------------------------------------------

// The tip's set made of the shoulder and how far out the tip is, as with
// those selected and its link clicked, called here, as from the group's
// page, and clicked from the selection's below.
TEST_CASE(drive_set_dimensions_made_those) {
    InEnglish();
    StubUndoMenus();
    std::string hand, was;
    const char *sets[] = { "1 act new-drive-set g:2 c:7 c:8", "2 act new-drive-set g:2 c:b c:c" };
    {
        CHECK_LOAD("blend_demo.slvs");
        Windows windows;
        for(const char *set : sets) CHECK_TRUE(Ok(SS.bridge.Answer(set)));
        was = Print();
        SS.bridge.Answer("3 select c:7 c:c");
        int steps = SS.undo.cnt;
        TextWindow::ScreenDriveSet('m', TextWindow::PoseLink(hGroup{ 2 }, 2));
        CHECK_TRUE(SS.undo.cnt == steps + 1);
        hand = Print();
    }
    CHECK_TRUE(hand != was);
    CHECK_LOAD("blend_demo.slvs");
    Windows windows;
    for(const char *set : sets) SS.bridge.Answer(set);
    int steps = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("4 act set-drive-set-dimensions g:2 2 c:7 c:c");
    if(!Ok(answer)) fprintf(stderr, "%s\n", answer.c_str());
    CHECK_TRUE(Ok(answer));
    CHECK_TRUE(SS.undo.cnt == steps + 1);
    CHECK_EQ_STR(Print(), hand);
    std::vector<uint32_t> dims = { 0x7, 0xc };
    CHECK_TRUE(G()->driveSets[1].dims == dims);
    SS.bridge.Answer("5 undo");
    CHECK_EQ_STR(Print(), was);
    // Refused, as the link is, with nothing to undo: the joints' set made the
    // tip's, the tip's set's driving too.
    steps = SS.undo.cnt;
    answer = SS.bridge.Answer("6 act set-drive-set-dimensions g:2 1 c:b c:c");
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_TRUE(SS.undo.cnt == steps);
    CHECK_EQ_STR(Print(), was);
    CHECK_TRUE(Has(SS.bridge.Answer("7 act set-drive-set-dimensions g:2 3 c:b c:c"),
                   "has no drive set 3"));
    CHECK_TRUE(Has(SS.bridge.Answer("8 act set-drive-set-dimensions g:2 free c:b c:c"),
                   "has no drive set free"));
    CHECK_TRUE(Has(SS.bridge.Answer("9 act set-drive-set-dimensions g:2 1 e:60002"),
                   "isn't a constraint's"));
    CHECK_TRUE(Has(SS.bridge.Answer("10 act set-drive-set-dimensions g:2 1"),
                   "act set-drive-set-dimensions g:<group> <set> c:<dimension> ..."));
}

// With nothing left free, nothing's added, as the link says; and with the
// group dragged free of its joints, they're added, as by the link.
TEST_CASE(pose_drivers_added) {
    InEnglish();
    StubUndoMenus();
    {
        CHECK_LOAD("blend_demo.slvs");
        Windows windows;
        std::string answer = SS.bridge.Answer("1 act add-pose-drivers g:2");
        CHECK_TRUE(Ok(answer));
        CHECK_TRUE(Has(answer, "Nothing's left free, so there's nothing to add."));
        SS.GW.activeGroup = hGroup{ 1 };
        answer = SS.bridge.Answer("2 act add-pose-drivers g:2");
        CHECK_TRUE(Has(answer, "\"ok\": false"));
        CHECK_TRUE(Has(answer, "Dimensions to drive the moves are added in a workplane"));
        CHECK_TRUE(Has(SS.bridge.Answer("3 act add-pose-drivers g:9"), "there's no g:9"));
    }

    // The joints and the tip's dimensions deleted, the arm's left free, as
    // it was dragged into each pose, which the link then dimensions.
    SameEitherWay(helper, { {}, { "pose-add-drivers.d:2" }, "add-pose-drivers g:2" }, 1, [] {
        for(uint32_t v : { 7, 8, 0xb, 0xc }) SK.constraint.RemoveById(hConstraint{ v });
        SS.MarkGroupDirty(hGroup{ 2 });
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        SS.bridge.Answer("0 home");
    });
}

//-----------------------------------------------------------------------------
// What's done with the selection, from the page that's shown with it
//-----------------------------------------------------------------------------

// Where the tip is copied to the poses ticked, by the link on the page of
// what's selected, which is the page shown, with it selected; the same as the
// action.
TEST_CASE(copied_where_the_selected_is_by_its_page) {
    InEnglish();
    StubUndoMenus();
    SameEitherWay(helper, { { "act tick-pose g:2 C on", "select e:60002" },
                            { "pose-copy-ticked.w:2" }, "copy-pose-to-ticked g:2 e:60002" }, 1);
    // Not offered for what it can't be of: the tip and the elbow together.
    CHECK_LOAD("blend_demo.slvs");
    Windows windows;
    SS.bridge.Answer("1 act tick-pose g:2 C on");
    SS.bridge.Answer("2 select e:60002 e:50002");
    CHECK_TRUE(Has(SS.bridge.Answer("3 click property id:pose-copy-ticked.w:2"),
                   "\"ok\": false"));
    // Nor for a point that doesn't move with the poses, which it would refuse.
    SS.bridge.Answer("4 select e:10001");
    CHECK_TRUE(!Has(SS.bridge.Answer("5 textwindow"), "pose-copy-ticked.w:2"));
    // But for a line alone of the group, from where it starts.
    SS.bridge.Answer("6 select e:40000");
    CHECK_TRUE(Has(SS.bridge.Answer("7 textwindow"), "pose-copy-ticked.w:2"));
}

// A drive set's dimensions made those selected, and a new set made of them,
// by the links on the page of what's selected; the same as the actions.
TEST_CASE(drive_sets_from_the_selected_by_its_page) {
    InEnglish();
    StubUndoMenus();
    const char *sets[] = { "1 act new-drive-set g:2 c:7 c:8", "2 act new-drive-set g:2 c:b c:c" };
    std::string set, made;
    {
        CHECK_LOAD("blend_demo.slvs");
        Windows windows;
        for(const char *s : sets) CHECK_TRUE(Ok(SS.bridge.Answer(s)));
        CHECK_TRUE(Ok(SS.bridge.Answer("3 act set-drive-set-dimensions g:2 2 c:7 c:c")));
        set = Print();
        CHECK_TRUE(Ok(SS.bridge.Answer("4 act new-drive-set g:2 c:8 c:b")));
        made = Print();
    }
    CHECK_LOAD("blend_demo.slvs");
    Windows windows;
    for(const char *s : sets) SS.bridge.Answer(s);
    SS.bridge.Answer("3 select c:7 c:c");
    int steps = SS.undo.cnt;
    std::string answer = SS.bridge.Answer(
        ssprintf("4 click property id:drive-set.m:%x", TextWindow::PoseLink(hGroup{ 2 }, 2)));
    if(!Ok(answer)) fprintf(stderr, "%s\n", answer.c_str());
    CHECK_TRUE(Ok(answer));
    CHECK_TRUE(SS.undo.cnt == steps + 1);
    CHECK_EQ_STR(Print(), set);
    SS.bridge.Answer("5 select c:8 c:b");
    answer = SS.bridge.Answer(
        ssprintf("6 click property id:drive-set.n:%x", TextWindow::PoseLink(hGroup{ 2 }, 0)));
    if(!Ok(answer)) fprintf(stderr, "%s\n", answer.c_str());
    CHECK_TRUE(Ok(answer));
    CHECK_TRUE(SS.undo.cnt == steps + 2);
    CHECK_EQ_STR(Print(), made);
    // Not offered with no dimension selected, which they'd refuse: a
    // coincidence, which has no value to drive by, alone.
    SS.bridge.Answer("7 select c:3");
    std::string page = SS.bridge.Answer("8 textwindow");
    CHECK_TRUE(!Has(page, "[new from selected]") && !Has(page, "[set to selected]"));
}
