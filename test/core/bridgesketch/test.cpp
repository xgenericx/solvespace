#include "solvespace.h"
#include "bridge.h"
#include "actions.h"

#include "harness.h"
// Of the bridge's tests' own fixture too, which this one's isn't.
#pragma GCC diagnostic ignored "-Wunused-function"
#include "../bridge/bridgetest.h"

// The actions on groups, requests and constraints, done as the Property
// Browser's links do them: each done by clicking the link, on one load, and
// by the action, on another, and what each did the same; undone in one step;
// and what the screen wouldn't offer refused, saying why. two_points.slvs is
// two points 10 mm apart, c:1, in a workplane, in g:2.

using SolveSpace::ForTool::Fingerprint;
using SolveSpace::ForTool::Quote;

// The sketch's fingerprint, as the fingerprint verb answers it; or "", if it
// couldn't be made.
static std::string Print() {
    std::string hash;
    if(!Fingerprint(&hash)) return "";
    return hash;
}

static std::string Click(const std::string &id) {
    return SS.bridge.Answer("90 click property id:" + id);
}

namespace {
// For as long as this lasts, timers served, and settle run, as solvespace-cli
// serve has them, with no window.
class Served {
public:
    Served() : headless(SS.bridge.headless) {
        SS.bridge.headless = true;
        Platform::ServeTimers(true);
    }
    ~Served() {
        Platform::ServeTimers(false);
        SS.bridge.headless = headless;
    }
    bool headless;
};
}

static bool Ok(const std::string &answer) {
    return Has(answer, "\"ok\": true");
}

TEST_CASE(actions_listed) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string answer = SS.bridge.Answer("1 actions");
    for(const char *name : { "shake-freedoms", "show-groups", "delete-group",
                             "set-helix-pitch-fixed", "set-text-kerning", "set-text-font",
                             "set-show-as-radius", "delete-constraint", "set-following", "nudge",
                             "select-rigid-body", "step-dimension", "paste-transformed",
                             "image-fit" }) {
        CHECK_TRUE(Has(answer, std::string("{\"name\": \"") + name + "\""));
    }
    CHECK_TRUE(Has(SS.bridge.Answer("2 act show-groups"), "act show-groups all|unconstrained|none"));
}

TEST_CASE(groups_shown_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    CHECK_TRUE(Ok(Click("show-groups-special.h:0")));
    CHECK_FALSE(SK.GetGroup(hGroup{ 2 })->visible);
    std::string clicked = Print();

    CHECK_LOAD("two_points.slvs");
    Windows again;
    std::string answer = SS.bridge.Answer("1 act show-groups none");
    CHECK_TRUE(Has(answer, "\"shown\": []"));
    CHECK_TRUE(Has(answer, "\"hidden\": [\"g:1\", \"g:2\"]"));
    CHECK_EQ_STR(Print(), clicked);
    // Which are shown is saved, so it's undone, as one step.
    SS.bridge.Answer("2 undo");
    CHECK_TRUE(SK.GetGroup(hGroup{ 2 })->visible);
    // g:2 has freedoms left.
    SS.bridge.Answer("3 act show-groups none");
    SS.bridge.Answer("4 act show-groups unconstrained");
    CHECK_TRUE(SK.GetGroup(hGroup{ 2 })->visible);
    CHECK_TRUE(Has(SS.bridge.Answer("5 act show-groups some"), "act show-groups all|"));
    // Shown as they are already, nothing to undo.
    SS.bridge.Answer("6 act show-groups all");
    int undo = SS.undo.cnt;
    CHECK_TRUE(Ok(SS.bridge.Answer("7 act show-groups all")));
    CHECK_TRUE(SS.undo.cnt == undo);
}

TEST_CASE(freedoms_shaken_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    int dof = SK.GetGroup(hGroup{ 2 })->solved.dof;
    CHECK_TRUE(dof > 0);
    int undo = SS.undo.cnt;
    // Its freedoms, on its page, by how many there are.
    SS.bridge.Answer("1 click property g002-sketch-in-plane");
    CHECK_TRUE(Ok(Click("shake-freedoms:2")));
    CHECK_TRUE(SS.freedomShake.shaking);
    CHECK_TRUE((int)SS.freedomShake.freedoms.size() == dof);
    std::vector<std::string> clicked;
    for(const auto &f : SS.freedomShake.freedoms) clicked.push_back(f.moves);
    SS.StopShakingFreedoms();
    CHECK_EQ_EPS(Apart(), 10);

    CHECK_LOAD("two_points.slvs");
    Windows again;
    SS.bridge.Answer("1 activate g:2");
    std::string answer = SS.bridge.Answer("2 act shake-freedoms g:2");
    CHECK_TRUE(Has(answer, "\"kind\": \"freedoms\""));
    CHECK_TRUE(Has(answer, "\"group\": \"g:2\", \"driveSet\": null"));
    CHECK_TRUE(SS.freedomShake.shaking);
    CHECK_TRUE(SS.freedomShake.freedoms.size() == clicked.size());
    for(size_t i = 0; i < clicked.size(); i++) {
        CHECK_EQ_STR(SS.freedomShake.freedoms[i].moves, clicked[i]);
        CHECK_TRUE(Has(answer, Quote(clicked[i])));
    }
    // Run on, as its timer would, past its end: everything back as it was,
    // and nothing to undo.
    CHECK_FALSE(SS.ShakeFreedomsAt(1e6));
    CHECK_FALSE(SS.freedomShake.shaking);
    CHECK_EQ_EPS(Apart(), 10);
    CHECK_TRUE(SS.undo.cnt == undo);
    // What isn't offered.
    CHECK_TRUE(Has(SS.bridge.Answer("3 act shake-freedoms g:2 1"), "g:2 has no drive sets"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 act shake-freedoms g:1"), "references have no freedoms"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 act shake-freedoms g:99"), "there's no g:99"));
}

TEST_CASE(a_group_deleted_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.bridge.Answer("1 command step-translating");
    hGroup made = SS.GW.activeGroup;
    CHECK_TRUE(made.v != 2);
    SS.bridge.Answer("2 home");
    SS.bridge.Answer("3 click property " + SK.GetGroup(made)->DescriptionString());
    CHECK_TRUE(Ok(Click(ssprintf("delete-group:%x", made.v))));
    CHECK_TRUE(SK.group.FindByIdNoOops(made) == NULL);
    CHECK_TRUE(SS.GW.activeGroup.v == 2);
    std::string clicked = Print();

    CHECK_LOAD("two_points.slvs");
    Windows again;
    SS.bridge.Answer("4 command step-translating");
    CHECK_TRUE(SS.GW.activeGroup == made);
    std::string answer = SS.bridge.Answer(ssprintf("5 act delete-group g:%x", made.v));
    CHECK_TRUE(Has(answer, ssprintf("\"deleted\": \"g:%x\", \"active\": \"g:2\"", made.v)));
    CHECK_EQ_STR(Print(), clicked);
    SS.bridge.Answer("6 undo");
    CHECK_TRUE(SK.group.FindByIdNoOops(made) != NULL);
    CHECK_TRUE(Has(SS.bridge.Answer("7 act delete-group g:1"), "references can't be deleted"));
    CHECK_TRUE(SK.group.FindByIdNoOops(Group::HGROUP_REFERENCES) != NULL);
}

// A helix of a line, about itself.
static hGroup MakeHelix() {
    hRequest line = DrawLine("0 -10 0", "20 -10 0");
    SS.bridge.Answer(ssprintf("1 select e:%x", line.entity(0).v));
    SS.bridge.Answer("2 command helix");
    return SS.GW.activeGroup;
}

TEST_CASE(a_helix_pitch_fixed_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hGroup helix = MakeHelix();
    CHECK_TRUE(SK.GetGroup(helix)->type == Group::Type::HELIX);
    CHECK_TRUE(SK.GetGroup(helix)->valB == 0);
    SS.bridge.Answer("3 home");
    SS.bridge.Answer("4 click property " + SK.GetGroup(helix)->DescriptionString());
    CHECK_TRUE(Ok(Click("change-pitch-option.P:0")));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Group clicked = *SK.GetGroup(helix);
    CHECK_TRUE(clicked.valB != 0);

    CHECK_LOAD("two_points.slvs");
    Windows again;
    CHECK_TRUE(MakeHelix() == helix);
    std::string h = ssprintf("g:%x", helix.v);
    std::string answer = SS.bridge.Answer("5 act set-helix-pitch-fixed " + h + " on");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    Group *g = SK.GetGroup(helix);
    CHECK_EQ_EPS(g->valB, clicked.valB);
    // One more equation, solved again.
    CHECK_TRUE(g->solved.dof == clicked.solved.dof);
    // Remembered to undo, which the link didn't before.
    SS.bridge.Answer("6 undo");
    CHECK_TRUE(SK.GetGroup(helix)->valB == 0);
    CHECK_TRUE(Has(SS.bridge.Answer("7 act set-helix-pitch-fixed g:2 on"),
                   "doesn't offer a fixed pitch"));
}

// Text, drawn as the user would, with the tool and the mouse; its request.
static hRequest DrawText() {
    SS.bridge.Answer("1 command text-in-truetype-font");
    SS.bridge.Answer("2 mouse click 0 -10 0");
    SS.bridge.Answer("3 mouse click 20 -16 0");
    SS.bridge.Answer("4 key esc");
    hRequest text = {};
    for(Request &r : SK.request) {
        if(r.type == Request::Type::TTF_TEXT) text = r.h;
    }
    return text;
}

TEST_CASE(text_kerned_and_its_font_set_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hRequest text = DrawText();
    CHECK_TRUE(text.v != 0);
    SS.fonts.LoadAll();
    std::string was = SK.GetRequest(text)->font;
    int other = -1;
    for(int i = 0; i < SS.fonts.l.n && other < 0; i++) {
        if(SS.fonts.l[i].FontFileBaseName() != was) other = i;
    }
    CHECK_TRUE(other >= 0);
    std::string font = SS.fonts.l[other].FontFileBaseName();
    SS.bridge.Answer(ssprintf("5 select e:%x", text.entity(0).v));
    CHECK_TRUE(Ok(Click(ssprintf("toggle-ttf-kerning:%x", text.v))));
    CHECK_TRUE(Ok(Click(ssprintf("set-ttf-font:%x", other))));
    Request clicked = *SK.GetRequest(text);
    CHECK_TRUE(clicked.extraPoints != 0);
    CHECK_EQ_STR(clicked.font, font);
    std::string printed = Print();

    CHECK_LOAD("two_points.slvs");
    Windows again;
    CHECK_TRUE(DrawText() == text);
    std::string r = ssprintf("r:%x", text.v);
    CHECK_TRUE(Has(SS.bridge.Answer("6 act set-text-kerning " + r + " on"), "\"kind\": \"request\""));
    CHECK_TRUE(Ok(SS.bridge.Answer("7 act set-text-font " + r + " " + font)));
    CHECK_TRUE(SK.GetRequest(text)->extraPoints == clicked.extraPoints);
    CHECK_EQ_STR(SK.GetRequest(text)->font, font);
    CHECK_EQ_STR(Print(), printed);
    // Each a step.
    SS.bridge.Answer("8 undo");
    CHECK_EQ_STR(SK.GetRequest(text)->font, was);
    CHECK_TRUE(SK.GetRequest(text)->extraPoints != 0);
    // By its name, as its page lists it, too.
    CHECK_TRUE(Ok(SS.bridge.Answer("9 act set-text-font " + r + " " + SS.fonts.l[other].name)));
    CHECK_EQ_STR(SK.GetRequest(text)->font, font);
    // What isn't there, or isn't text.
    std::string answer = SS.bridge.Answer("10 act set-text-font " + r + " wobble.ttf");
    CHECK_TRUE(Has(answer, "there's no font wobble.ttf"));
    CHECK_TRUE(Has(answer, font));
    CHECK_TRUE(Has(SS.bridge.Answer("11 act set-text-kerning r:4 on"), "r:4 isn't text"));
    CHECK_TRUE(Has(SS.bridge.Answer("12 act set-text-kerning " + r + " maybe"), "is on or off"));
}

TEST_CASE(a_diameter_shown_as_a_radius_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    auto makeDiameter = []() {
        SS.bridge.Answer("1 command circle");
        SS.bridge.Answer("2 mouse click 0 -20 0");
        SS.bridge.Answer("3 mouse click 5 -20 0");
        SS.bridge.Answer("4 key esc");
        for(Request &r : SK.request) {
            if(r.type == Request::Type::CIRCLE) {
                SS.bridge.Answer(ssprintf("5 select e:%x", r.h.entity(0).v));
            }
        }
        SS.bridge.Answer("6 command distance-diameter");
        hConstraint dia = {};
        for(Constraint &c : SK.constraint) {
            if(c.type == Constraint::Type::DIAMETER) dia = c.h;
        }
        return dia;
    };
    hConstraint dia = makeDiameter();
    CHECK_TRUE(dia.v != 0);
    SS.bridge.Answer(ssprintf("7 select c:%x", dia.v));
    CHECK_TRUE(Ok(Click(ssprintf("constraint-show-as-radius:%x", dia.v))));
    CHECK_TRUE(SK.GetConstraint(dia)->other);
    std::string printed = Print();

    CHECK_LOAD("two_points.slvs");
    Windows again;
    CHECK_TRUE(makeDiameter() == dia);
    std::string answer = SS.bridge.Answer(ssprintf("8 act set-show-as-radius c:%x on", dia.v));
    CHECK_TRUE(Has(answer, "\"kind\": \"constraint\""));
    CHECK_TRUE(SK.GetConstraint(dia)->other);
    CHECK_EQ_STR(Print(), printed);
    SS.bridge.Answer("9 undo");
    CHECK_FALSE(SK.GetConstraint(dia)->other);
    CHECK_TRUE(Has(SS.bridge.Answer("10 act set-show-as-radius c:1 on"),
                   "c:1 can't be shown as a radius, not being a diameter"));
}

TEST_CASE(a_dimension_nudged_and_deleted_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.bridge.Answer("1 click property g002-sketch-in-plane");
    CHECK_TRUE(Ok(Click("nudge-constraint.+:1")));
    double nudged = Apart();
    CHECK_TRUE(nudged > 10 + 1e-6);
    CHECK_TRUE(Ok(Click("delete-constraint:1")));
    CHECK_TRUE(SK.constraint.FindByIdNoOops(hConstraint{ 1 }) == NULL);
    std::string printed = Print();

    CHECK_LOAD("two_points.slvs");
    Windows again;
    std::string answer = SS.bridge.Answer("2 act nudge c:1 +");
    CHECK_TRUE(Has(answer, "\"h\": \"c:1\""));
    CHECK_EQ_EPS(Apart(), nudged);
    CHECK_TRUE(Has(SS.bridge.Answer("3 act delete-constraint c:1"), "\"deleted\": \"c:1\""));
    CHECK_EQ_STR(Print(), printed);
    SS.bridge.Answer("4 undo");
    CHECK_TRUE(SK.constraint.FindByIdNoOops(hConstraint{ 1 }) != NULL);
    SS.bridge.Answer("5 undo");
    CHECK_EQ_EPS(Apart(), 10);
    // So many times, each its own step.
    double step = nudged - 10;
    SS.bridge.Answer("6 act nudge c:1 - 3");
    CHECK_EQ_EPS(Apart(), 10 - 3*step);
    SS.bridge.Answer("7 undo");
    CHECK_EQ_EPS(Apart(), 10 - 2*step);
    // Not below zero, nor where its spinners aren't offered.
    answer = SS.bridge.Answer("8 act nudge c:1 - 1000");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(Apart() > 0);
    CHECK_TRUE(Has(SS.bridge.Answer("9 act nudge c:1 - 1"), "can't be stepped down"));
    SS.bridge.Answer("10 act set-reference c:1 on");
    CHECK_TRUE(Has(SS.bridge.Answer("11 act nudge c:1 +"), "c:1 can't be stepped now"));
    CHECK_TRUE(Has(SS.bridge.Answer("12 act nudge c:1 up"), "act nudge c:<constraint> +|-"));
    CHECK_TRUE(Has(SS.bridge.Answer("13 act delete-constraint c:99"), "there's no c:99"));
}

TEST_CASE(a_dimension_stepped_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    Served served;
    SS.bridge.Answer("1 select c:1");
    SS.bridge.Answer("2 command step-dimension");
    CHECK_TRUE(SS.TW.shown.screen == TextWindow::Screen::STEP_DIMENSION);
    SS.bridge.Answer("3 edit step-dim-finish 20");
    SS.bridge.Answer("4 edit step-dim-steps 4");
    CHECK_TRUE(Ok(Click("step-dim-go:0")));
    CHECK_TRUE(Has(SS.bridge.Answer("5 settle"), "\"settled\": true"));
    CHECK_EQ_EPS(Apart(), 20);
    // Left on its page, done, rather than taken home.
    CHECK_TRUE(SS.TW.shown.screen == TextWindow::Screen::STEP_DIMENSION);
    std::string printed = Print();

    CHECK_LOAD("two_points.slvs");
    Windows again;
    std::string answer = SS.bridge.Answer("6 act step-dimension c:1 2*10 4");
    CHECK_TRUE(Has(answer, "\"kind\": \"stepping\", \"constraint\": \"c:1\", \"fromValA\": 10, "
                           "\"toValA\": 20, \"steps\": 4"));
    // On a timer, as the link's is.
    CHECK_EQ_EPS(Apart(), 10);
    SS.bridge.Answer("7 settle");
    CHECK_EQ_EPS(Apart(), 20);
    CHECK_EQ_STR(Print(), printed);
    SS.bridge.Answer("8 undo");
    CHECK_EQ_EPS(Apart(), 10);
    CHECK_TRUE(Has(SS.bridge.Answer("9 act step-dimension c:1 20 301"), "from 1 to 300"));
    SS.bridge.Answer("10 act set-reference c:1 on");
    CHECK_TRUE(Has(SS.bridge.Answer("11 act step-dimension c:1 20 4"),
                   "must not be a reference dimension"));
}

// A length typed less than nothing, or so much less, refused, as its spinner
// won't step it there, rather than taken as its opposite; and its spinner,
// at the least it steps to, saying why, as typing does. Nor is one that's
// measured set, which its box isn't opened for.
TEST_CASE(a_length_not_typed_or_stepped_past_zero) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    int undoWas = SS.undo.cnt;
    CHECK_TRUE(Has(SS.bridge.Answer("1 set c:1 -=15"), "can't be zero or negative"));
    CHECK_EQ_EPS(Apart(), 10);
    CHECK_TRUE(Has(SS.bridge.Answer("2 set c:1 -3"), "can't be zero or negative"));
    CHECK_EQ_EPS(Apart(), 10);
    CHECK_TRUE(Has(SS.bridge.Answer("3 set c:1 -=10"), "can't be zero or negative"));
    CHECK_EQ_EPS(Apart(), 10);
    CHECK_TRUE(SS.undo.cnt == undoWas);
    CHECK_TRUE(Ok(SS.bridge.Answer("4 set c:1 -=4")));
    CHECK_EQ_EPS(Apart(), 6);

    double least = SS.nudgeLength / 2;
    CHECK_TRUE(Ok(SS.bridge.Answer(ssprintf("5 set c:1 %.6g", least))));
    SS.bridge.Answer("6 click property g002-sketch-in-plane");
    CHECK_TRUE(Has(Click("nudge-constraint.-:1"), "can't be zero or negative"));
    CHECK_EQ_EPS(Apart(), least);
    // And as a tool steps it, stopped short, as it was.
    CHECK_TRUE(Has(SS.bridge.Answer("7 act nudge c:1 - 1"), "can't be stepped down"));

    SS.bridge.Answer("8 act set-reference c:1 on");
    CHECK_TRUE(Has(SS.bridge.Answer("9 set c:1 12"), "c:1 is a reference: it's measured, not set"));
    CHECK_EQ_EPS(Apart(), least);
}

// A diameter shown as a radius stepped as it's typed, as a radius: its start
// and finish on Step Dimension's page so, and the finish taken so, there and
// as a tool asks; and not to less than nothing.
TEST_CASE(a_diameter_shown_as_a_radius_stepped_as_typed) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.bridge.Answer("1 command circle");
    SS.bridge.Answer("2 mouse click 0 -20 0");
    SS.bridge.Answer("3 mouse click 5 -20 0");
    SS.bridge.Answer("4 key esc");
    for(Request &r : SK.request) {
        if(r.type == Request::Type::CIRCLE) {
            SS.bridge.Answer(ssprintf("5 select e:%x", r.h.entity(0).v));
        }
    }
    SS.bridge.Answer("6 command distance-diameter");
    hConstraint dia = {};
    for(Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::DIAMETER) dia = c.h;
    }
    CHECK_TRUE(dia.v != 0);
    CHECK_TRUE(Ok(SS.bridge.Answer(ssprintf("7 act set-show-as-radius c:%x on", dia.v))));
    CHECK_EQ_EPS(SK.GetConstraint(dia)->valA, 10);

    SS.bridge.Answer(ssprintf("8 select c:%x", dia.v));
    SS.bridge.Answer("9 command step-dimension");
    CHECK_TRUE(SS.TW.shown.screen == TextWindow::Screen::STEP_DIMENSION);
    CHECK_TRUE(Has(SS.bridge.Answer("10 textwindow"), "start    5"));
    SS.bridge.Answer("11 edit step-dim-finish 8");
    CHECK_EQ_EPS(SS.TW.stepDim.finish, 16);
    CHECK_TRUE(Has(SS.bridge.Answer("12 textwindow"), "finish   8"));
    CHECK_TRUE(Has(SS.bridge.Answer("13 edit step-dim-finish -8"), "can't be zero or negative"));
    CHECK_EQ_EPS(SS.TW.stepDim.finish, 16);
    SS.bridge.Answer("14 edit step-dim-steps 2");
    CHECK_TRUE(Ok(Click("step-dim-go:0")));
    for(int i = 0; i < 3; i++) SS.TW.stepDim.timer->onTimeout();
    CHECK_EQ_EPS(SK.GetConstraint(dia)->valA, 16);

    CHECK_TRUE(Has(SS.bridge.Answer(ssprintf("15 act step-dimension c:%x 4 2", dia.v)),
                   "\"toValA\": 8"));
    for(int i = 0; i < 3; i++) SS.TW.stepDim.timer->onTimeout();
    CHECK_EQ_EPS(SK.GetConstraint(dia)->valA, 8);
}

// What's being drawn, taken away by Esc, isn't then there to redo; what could
// be redone before it was begun can be again.
TEST_CASE(what_esc_takes_away_not_redone) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.bridge.Answer("1 set c:1 20");
    SS.bridge.Answer("2 undo");
    CHECK_EQ_EPS(Apart(), 10);
    int requests = SK.request.n;
    SS.bridge.Answer("3 command circle");
    SS.bridge.Answer("4 mouse click 0 -20 0");
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_NEW_RADIUS);
    CHECK_TRUE(SK.request.n == requests + 1);
    SS.bridge.Answer("5 key esc");
    CHECK_TRUE(SK.request.n == requests);
    SS.bridge.Answer("6 redo");
    CHECK_TRUE(SK.request.n == requests);
    CHECK_EQ_EPS(Apart(), 20);
}

TEST_CASE(pasted_transformed_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    // Whatever another test left on it put away.
    SS.clipboard.Clear();
    CHECK_TRUE(Has(SS.bridge.Answer("0 act paste-transformed"), "Clipboard is empty"));
    auto copyLine = []() {
        hRequest line = DrawLine("0 -10 0", "20 -10 0");
        SS.bridge.Answer(ssprintf("1 select e:%x", line.entity(0).v));
        SS.bridge.Answer("2 command copy");
    };
    copyLine();
    SS.bridge.Answer("3 command paste-transformed");
    CHECK_TRUE(SS.TW.shown.screen == TextWindow::Screen::PASTE_TRANSFORMED);
    SS.bridge.Answer("4 edit paste-times-repeated 3");
    SS.bridge.Answer("5 edit paste-angle 90");
    SS.bridge.Answer("6 select e:40000");
    CHECK_TRUE(Ok(Click("paste-transformed.o:0")));
    CHECK_TRUE(Ok(Click("paste-transformed.g:0")));
    int requests = SK.request.n;
    std::string printed = Print();

    CHECK_LOAD("two_points.slvs");
    Windows again;
    copyLine();
    int before = SK.request.n;
    std::string answer = SS.bridge.Answer("7 act paste-transformed times 3 angle 90 origin e:40000");
    CHECK_TRUE(Has(answer, "\"pasted\": [\"r:"));
    CHECK_TRUE(SK.request.n == requests);
    CHECK_TRUE(SK.request.n == before + 3);
    CHECK_EQ_STR(Print(), printed);
    SS.bridge.Answer("8 undo");
    CHECK_TRUE(SK.request.n == before);
    CHECK_TRUE(Has(SS.bridge.Answer("9 act paste-transformed times 0"), "at least one"));
    CHECK_TRUE(Has(SS.bridge.Answer("10 act paste-transformed scale 0"), "cannot be zero"));
    CHECK_TRUE(Has(SS.bridge.Answer("11 act paste-transformed origin c:1"), "isn't an entity's"));
    CHECK_TRUE(Has(SS.bridge.Answer("12 act paste-transformed wobble 3"), "act paste-transformed [times"));
    CHECK_TRUE(SK.request.n == before);
}

// Two links meeting at a joint, whose angle's a joint angle, as the joint
// angle's own tests make them.
static hConstraint MakeJointAngle(double degrees, Vector base) {
    Vector joint = base.Plus(Vector::From(10, 0, 0));
    double rad = degrees*PI/180;
    Vector tip = joint.Plus(Vector::From(10*cos(rad), 10*sin(rad), 0));
    hRequest ra = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    hRequest rb = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(ra.entity(1))->PointForceTo(base);
    SK.GetEntity(ra.entity(2))->PointForceTo(joint);
    SK.GetEntity(rb.entity(1))->PointForceTo(joint);
    SK.GetEntity(rb.entity(2))->PointForceTo(tip);
    Constraint::ConstrainCoincident(ra.entity(2), rb.entity(1));
    Constraint c = {};
    c.type = Constraint::Type::ANGLE;
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.entityA = ra.entity(0);
    c.entityB = rb.entity(0);
    c.ModifyToSatisfy();
    hConstraint angle = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(angle);
    Constraint::MenuConstrain(Command::JOINT_ANGLE);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return angle;
}

// One following the other, by a ratio.
static hConstraint MakeFollower() {
    hConstraint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    hConstraint b = MakeJointAngle(15, Vector::From(-25, -10, 0));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(a);
    SS.GW.MakeSelected(b);
    Constraint::MenuConstrain(Command::RATIO);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return b;
}

TEST_CASE(a_follower_paused_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hConstraint b = MakeFollower();
    CHECK_TRUE(SK.GetConstraint(b)->jointLeader.v != 0);
    SS.bridge.Answer("1 home");
    SS.bridge.Answer("2 click property g002-sketch-in-plane");
    CHECK_TRUE(Ok(Click(ssprintf("toggle-following:%x", b.v))));
    CHECK_TRUE(SK.GetConstraint(b)->jointPaused != 0);
    std::string printed = Print();

    CHECK_LOAD("two_points.slvs");
    Windows again;
    CHECK_TRUE(MakeFollower() == b);
    std::string h = ssprintf("c:%x", b.v);
    CHECK_TRUE(Ok(SS.bridge.Answer("3 act set-following " + h + " off")));
    CHECK_TRUE(SK.GetConstraint(b)->jointPaused != 0);
    CHECK_EQ_STR(Print(), printed);
    // As it is, nothing done, nor remembered.
    int undo = SS.undo.cnt;
    CHECK_TRUE(Ok(SS.bridge.Answer("4 act set-following " + h + " off")));
    CHECK_TRUE(SS.undo.cnt == undo);
    SS.bridge.Answer("5 undo");
    CHECK_TRUE(SK.GetConstraint(b)->jointPaused == 0);
    SS.bridge.Answer("6 act set-following " + h + " off");
    SS.bridge.Answer("7 act set-following " + h + " on");
    CHECK_TRUE(SK.GetConstraint(b)->jointPaused == 0);
    CHECK_TRUE(Has(SS.bridge.Answer("8 act set-following c:1 on"),
                   "c:1 can't follow, or be paused, following no joint angle"));
}

TEST_CASE(a_rigid_body_selected_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hRequest a = DrawLine("0 -10 0", "20 -10 0"), b = DrawLine("0 -20 0", "20 -25 0");
    SS.bridge.Answer(ssprintf("1 select e:%x e:%x", a.entity(0).v, b.entity(0).v));
    CHECK_TRUE(Ok(SS.bridge.Answer("2 command make-selected-rigid")));
    hConstraint rigid = {};
    for(Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::RIGID && c.ptA == c.entityA) rigid = c.h;
    }
    CHECK_TRUE(rigid.v != 0);
    int undo = SS.undo.cnt;
    SS.bridge.Answer(ssprintf("3 select c:%x", rigid.v));
    CHECK_TRUE(Ok(Click(ssprintf("select-rigid-body:%x", rigid.v))));
    std::string clicked = SS.bridge.Answer("4 selection");
    CHECK_TRUE(Has(clicked, ssprintf("e:%x", a.entity(0).v)));
    SS.bridge.Answer("5 clear-selection");
    std::string answer = SS.bridge.Answer(ssprintf("6 act select-rigid-body c:%x", rigid.v));
    CHECK_TRUE(Has(answer, "\"selected\": ["));
    std::string acted = SS.bridge.Answer("7 selection");
    CHECK_EQ_STR(acted.substr(acted.find("\"result\"")),
                 clicked.substr(clicked.find("\"result\"")));
    // Only the selection, which isn't undone.
    CHECK_TRUE(SS.undo.cnt == undo);
    CHECK_TRUE(Has(SS.bridge.Answer("8 act select-rigid-body c:1"), "c:1 can't select a "
                                                                     "rigid body"));
}

// An image, fitted as far as what's remembered of the fit: without its file
// loaded, so it isn't fitted again.
static hEntity MakeFittedImage() {
    hRequest hr = SS.GW.AddRequest(Request::Type::IMAGE, /*rememberForUndo=*/false);
    SK.GetRequest(hr)->file = Platform::Path::From("C:/bridge_sketch_test/none.png");
    SK.GetRequest(hr)->construction = true;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.imageFit = {};
    SS.imageFit.image = hr.entity(0);
    SS.imageFit.result.why = "nothing found";
    return hr.entity(0);
}

TEST_CASE(an_image_fit_locked_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.imageFit = {};
    CHECK_TRUE(Has(SS.bridge.Answer("1 act image-fit lock"), "no image has been fitted"));
    hEntity image = MakeFittedImage();
    SS.TW.GoToScreen(TextWindow::Screen::IMAGE_FIT);
    SS.TW.Show();
    CHECK_TRUE(Ok(Click("image-fit:0")));
    CHECK_TRUE(SS.FittedImageLocked());
    std::string printed = Print();

    CHECK_LOAD("two_points.slvs");
    Windows again;
    CHECK_TRUE(MakeFittedImage() == image);
    std::string answer = SS.bridge.Answer("2 act image-fit lock");
    CHECK_TRUE(Has(answer, ssprintf("\"kind\": \"image-fit\", \"image\": \"e:%x\"", image.v)));
    CHECK_TRUE(Has(answer, "\"locked\": true"));
    CHECK_EQ_STR(Print(), printed);
    SS.bridge.Answer("3 undo");
    CHECK_FALSE(SS.FittedImageLocked());
    // Picked by points, with the mouse, next.
    CHECK_TRUE(Has(SS.bridge.Answer("4 act image-fit pick"), "\"picking\": true"));
    SS.bridge.Answer("5 key esc");
    // Fitted again, it says why it can't be.
    CHECK_TRUE(Has(SS.bridge.Answer("6 act image-fit again"), "file isn't loaded"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 act image-fit rotates"), "act image-fit lock|unlock"));
    CHECK_TRUE(Has(SS.bridge.Answer("8 act image-fit wobble"), "act image-fit lock|unlock"));
    SS.imageFit = {};
}

// The fitted image is of the sketch it was fitted in: another loaded, with an
// image where it was, isn't it.
TEST_CASE(an_image_fit_forgotten_with_its_sketch) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hEntity image = MakeFittedImage();
    CHECK_LOAD("two_points.slvs");
    Windows again;
    hRequest hr = SS.GW.AddRequest(Request::Type::IMAGE, /*rememberForUndo=*/false);
    SK.GetRequest(hr)->file = Platform::Path::From("C:/bridge_sketch_test/none.png");
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(hr.entity(0) == image);
    CHECK_TRUE(Has(SS.bridge.Answer("1 act image-fit lock"), "no image has been fitted"));
    CHECK_FALSE(SS.FittedImageLocked());
    SS.imageFit = {};
}

// Both points moved together, from where the file has them, as a drag would
// leave them; remembered to undo.
static void MovePoints(double dx) {
    SS.UndoRemember();
    for(uint32_t v : { 0x40000u, 0x50000u }) {
        Entity *p = SK.GetEntity(hEntity{ v });
        p->PointForceTo(p->PointGetNum().Plus(Vector::From(dx, 0, 0)));
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static Vector First() {
    return SK.GetEntity(hEntity{ 0x40000 })->PointGetNum();
}

// A shake going on, undone, redone, or with the sketch loaded again, puts
// back where it began only in the sketch it began in.
TEST_CASE(a_shake_ended_by_an_undo_or_a_reload) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    Vector filed = First();
    SS.bridge.Answer("1 activate g:2");
    MovePoints(3);
    Vector moved = First();
    CHECK_FALSE(moved.Equals(filed));
    CHECK_TRUE(Ok(SS.bridge.Answer("2 act shake-freedoms g:2")));
    CHECK_TRUE(SS.ShakeFreedomsAt(0.1));
    SS.UndoUndo();
    CHECK_FALSE(SS.freedomShake.shaking);
    CHECK_TRUE(First().Equals(filed));
    SS.UndoRedo();
    CHECK_TRUE(First().Equals(moved));

    CHECK_TRUE(Ok(SS.bridge.Answer("3 act shake-freedoms g:2")));
    CHECK_TRUE(SS.ShakeFreedomsAt(0.1));
    CHECK_LOAD("two_points.slvs");
    Windows again;
    CHECK_FALSE(SS.freedomShake.shaking);
    CHECK_TRUE(First().Equals(filed));
}

// A dimension being stepped, with the sketch loaded again, isn't stepped on
// in what's loaded.
TEST_CASE(a_dimension_stepped_no_further_than_its_sketch) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    Served served;
    CHECK_TRUE(Ok(SS.bridge.Answer("1 act step-dimension c:1 20 4")));
    CHECK_LOAD("two_points.slvs");
    Windows again;
    SS.bridge.Answer("2 settle");
    CHECK_EQ_EPS(SK.GetConstraint(hConstraint{ 1 })->valA, 10);
    CHECK_EQ_EPS(Apart(), 10);
    // Nor to what isn't a number.
    CHECK_TRUE(Has(SS.bridge.Answer("3 act step-dimension c:1 1e999 4"), "isn't a number"));
}

// In a batch, as apply replays what a sandbox recorded, a dimension's steps
// are all done at once, as settle left them in the sandbox: so that what's
// done after it in the batch, and the batch's end, find it where they did.
TEST_CASE(a_dimension_stepped_at_once_in_a_batch) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    Served served;
    CHECK_TRUE(Ok(SS.bridge.Answer("1 act step-dimension c:1 20 4")));
    SS.bridge.Answer("2 settle");
    std::string settled = Print();

    CHECK_LOAD("two_points.slvs");
    Windows again;
    // Ended, whatever's found, so that no batch is left open.
    CHECK_TRUE(Ok(SS.bridge.Answer("3 batch-begin")));
    bool stepped = Ok(SS.bridge.Answer("4 act step-dimension c:1 20 4"));
    double at = SK.GetConstraint(hConstraint{ 1 })->valA, apart = Apart();
    bool nudge = Ok(SS.bridge.Answer("5 act nudge c:1 +"));
    double nudged = SK.GetConstraint(hConstraint{ 1 })->valA;
    CHECK_TRUE(Ok(SS.bridge.Answer("6 batch-end")));
    CHECK_TRUE(stepped);
    CHECK_EQ_EPS(at, 20);
    CHECK_EQ_EPS(apart, 20);
    CHECK_TRUE(nudge);
    CHECK_TRUE(nudged > 20);
    SS.bridge.Answer("7 settle");
    CHECK_EQ_EPS(SK.GetConstraint(hConstraint{ 1 })->valA, nudged);
    // One step to undo, as the batch is.
    SS.bridge.Answer("8 undo");
    CHECK_EQ_EPS(Apart(), 10);
    // As the sandbox's, step for step.
    CHECK_LOAD("two_points.slvs");
    Windows third;
    CHECK_TRUE(Ok(SS.bridge.Answer("9 batch-begin")));
    stepped = Ok(SS.bridge.Answer("10 act step-dimension c:1 20 4"));
    CHECK_TRUE(Ok(SS.bridge.Answer("11 batch-end")));
    CHECK_TRUE(stepped);
    CHECK_EQ_STR(Print(), settled);
}

// However large the numbers, an answer, at once: a turn of any size, as many
// turns as it is; and too many copies, however many, too many.
TEST_CASE(pasted_transformed_by_any_numbers) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.clipboard.Clear();
    hRequest a = DrawLine("0 -10 0", "20 -10 0"), b = DrawLine("0 -20 0", "20 -25 0");
    SS.bridge.Answer(ssprintf("1 select e:%x e:%x", a.entity(0).v, b.entity(0).v));
    SS.bridge.Answer("2 command copy");
    int before = SK.request.n;
    CHECK_TRUE(Ok(SS.bridge.Answer("3 act paste-transformed angle 1e300")));
    CHECK_TRUE(SK.request.n == before + 2);
    SS.bridge.Answer("4 undo");
    CHECK_TRUE(Has(SS.bridge.Answer("5 act paste-transformed times 1073741824"),
                   "Too many items"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 act paste-transformed times 1e300"), "Too many items"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 act paste-transformed scale 1e999"), "isn't a number"));
    CHECK_TRUE(Has(SS.bridge.Answer("8 act paste-transformed angle 1e999"), "isn't a number"));
    CHECK_TRUE(SK.request.n == before);
    // Nor by the edit box's, a turn of any size.
    SS.bridge.Answer("9 command paste-transformed");
    SS.bridge.Answer("10 edit paste-angle 1e300");
    CHECK_TRUE(fabs(SS.TW.shown.paste.theta) <= PI);
}

// A text request described with its font and whether it's kerned, as its page
// shows them; and nothing of fonts for what isn't text.
TEST_CASE(text_described_with_its_font) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hRequest text = DrawText();
    std::string r = ssprintf("r:%x", text.v);
    std::string font = SK.GetRequest(text)->font;
    std::string answer = SS.bridge.Answer("1 describe " + r);
    CHECK_TRUE(Has(answer, "\"font\": " + Quote(font) + ", \"kerning\": false"));
    answer = SS.bridge.Answer("2 act set-text-kerning " + r + " on");
    CHECK_TRUE(Has(answer, "\"kerning\": true"));
    hRequest line = DrawLine("0 -30 0", "20 -30 0");
    answer = SS.bridge.Answer(ssprintf("3 describe r:%x", line.v));
    CHECK_TRUE(Has(answer, "\"kind\": \"request\""));
    CHECK_FALSE(Has(answer, "\"font\""));
    CHECK_FALSE(Has(answer, "\"kerning\""));
}

// A whole body selected, as select-clearance-body selects it, by its stand-in,
// said to be the body; what's selected otherwise as it was.
TEST_CASE(a_body_selected_said_so) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.bridge.Answer("1 select e:40000");
    std::string plain = SS.bridge.Answer("2 selection");
    CHECK_TRUE(Has(plain, "\"h\": \"e:40000\""));
    CHECK_FALSE(Has(plain, "\"body\""));
    SS.GW.ClearSelection();
    GraphicsWindow::Selection sel = {};
    sel.entity = hEntity{ 0x40000 };
    sel.body = true;
    SS.GW.selection.Add(&sel);
    std::string body = SS.bridge.Answer("3 selection");
    size_t at = plain.find("{\"h\": \"e:40000\"");
    std::string item = plain.substr(at, plain.find('}', at) - at);
    CHECK_TRUE(Has(body, item + ", \"body\": true}"));
    SS.GW.ClearSelection();
}
