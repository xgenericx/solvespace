#include <fstream>
#include "solvespace.h"
#include "bridge.h"

#include "harness.h"
#include "../bridge/bridgetest.h"

// The bridge's actions, done at once, as the Property Browser's links and edit
// boxes do them; and edit, as an edit box would take what's typed. Each is
// done as the user would, by clicking the link and typing into the box it
// opens, and by the action, and what each did is the same. two_points.slvs
// is two points 10 mm apart, c:1, in a workplane, in g:2.

// Where the link that calls f with that link is, as click takes it, @row:col;
// or "" if it isn't shown.
static std::string LinkAt(TextGridWindow::LinkFunction *f, int link) {
    for(int r = 0; r < SS.TW.rows && r < TextGridWindow::MAX_ROWS; r++) {
        for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
            const auto &m = SS.TW.meta[r][c];
            if(m.f == f && m.link == link) return ssprintf("@%d:%d", r, c);
        }
    }
    return "";
}

static void Click(TextGridWindow::LinkFunction *f, int link) {
    SS.bridge.Answer("90 click property " + LinkAt(f, link));
}

TEST_CASE(every_meaning_named) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string answer = SS.bridge.Answer("1 actions");
    // Each of the edit boxes' meanings, as ui.h has them, but for none.
    Platform::Path ui = helper->GetAssetPath(__FILE__, "../../../src/ui.h");
    std::ifstream in(ui.raw);
    CHECK_TRUE(in.good());
    std::string line;
    bool inside = false;
    int found = 0;
    while(std::getline(in, line)) {
        if(line.find("enum class Edit : uint32_t {") != std::string::npos) {
            inside = true;
            continue;
        }
        if(!inside) continue;
        if(line.find("};") != std::string::npos) break;
        size_t at = line.find_first_not_of(" \t");
        if(at == std::string::npos || line.compare(at, 2, "//") == 0) continue;
        size_t end = line.find_first_of(" =", at);
        std::string name = line.substr(at, end - at);
        if(name == "NOTHING") continue;
        for(char &ch : name) ch = (ch == '_') ? '-' : (char)tolower((unsigned char)ch);
        if(!Has(answer, "\"name\": \"edit:" + name + "\"")) {
            CHECK_EQ_STR(name, "listed by actions");
        }
        found++;
    }
    CHECK_TRUE(found > 80);
    // And no more than those.
    int listed = 0;
    for(size_t at = answer.find("\"edit:"); at != std::string::npos;
        at = answer.find("\"edit:", at + 1)) {
        listed++;
    }
    CHECK_TRUE(listed == found);
}

TEST_CASE(actions_listed_once_each) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string answer = SS.bridge.Answer("1 actions");
    CHECK_TRUE(Has(answer, "{\"name\": \"rename-group\", \"params\": \"g:<group> <name>\""));
    CHECK_TRUE(Has(answer, "\"name\": \"set-limit\""));
    CHECK_TRUE(Has(answer, "\"name\": \"edit:ttf-text\", \"params\": \"[handles] [i <n>] "
                           "<value>\", \"about\": \"as the edit box for ttf-text takes it\""));
    CHECK_TRUE(Has(answer, "as the edit box for sweep-count takes it, in the motion window"));
    // No name twice, of the Property Browser's and the motion window's.
    std::set<std::string> names;
    size_t n = 0;
    for(const SolveSpace::ForTool::Actions *part :
        { &SolveSpace::ForTool::propertyActions, &SolveSpace::ForTool::motionActions }) {
        for(size_t i = 0; i < part->n; i++) {
            names.insert(part->action[i].name);
            n++;
        }
    }
    CHECK_TRUE(names.size() == n);
    CHECK_TRUE(SolveSpace::ForTool::propertyActions.n >= 30);
    CHECK_TRUE(Has(SS.bridge.Answer("2 act nonsense"), "there's no action nonsense"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 act rename-group"), "act rename-group g:<group> <name>"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 act rename-group g:99 x"), "there's no g:99"));
}

TEST_CASE(a_group_renamed_as_typed) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    // As the user does it.
    SS.bridge.Answer("1 click property g002-sketch-in-plane");
    SS.bridge.Answer("2 click property rename");
    SS.bridge.Answer("3 type property renamed");
    CHECK_EQ_STR(SK.GetGroup(hGroup{ 2 })->name, "renamed");
    // And by the action.
    CHECK_LOAD("two_points.slvs");
    Windows again;
    std::string answer = SS.bridge.Answer("4 act rename-group g:2 renamed");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(Has(answer, "\"name\": \"renamed\""));
    CHECK_EQ_STR(SK.GetGroup(hGroup{ 2 })->name, "renamed");
    // What the box says is wrong, said, and nothing done.
    answer = SS.bridge.Answer("5 act rename-group g:2 \"\"");
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_TRUE(Has(answer, "Group name cannot be empty"));
    CHECK_EQ_STR(SK.GetGroup(hGroup{ 2 })->name, "renamed");
    // And undone.
    SS.bridge.Answer("6 undo");
    CHECK_EQ_STR(SK.GetGroup(hGroup{ 2 })->name, "sketch-in-plane");
}

TEST_CASE(group_options_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.bridge.Answer("1 click property g002-sketch-in-plane");
    Click(&TextWindow::ScreenChangeGroupOption, 'r');
    Click(&TextWindow::ScreenChangeGroupOption, 'D');
    Click(&TextWindow::ScreenChangeGroupShow, 'S');
    Group clicked = *SK.GetGroup(hGroup{ 2 });
    CHECK_TRUE(clicked.relaxConstraints);
    CHECK_TRUE(clicked.suppressDofCalculation);

    CHECK_LOAD("two_points.slvs");
    Windows again;
    CHECK_TRUE(Has(SS.bridge.Answer("2 act set-group-option g:2 relax-constraints on"),
                   "\"ok\": true"));
    SS.bridge.Answer("3 act set-group-option g:2 suppress-dof on");
    // The first of the links for how its own are shown is of its points, as
    // the toolbar has them.
    SS.bridge.Answer("4 act set-group-show g:2 points toolbar");
    Group *g = SK.GetGroup(hGroup{ 2 });
    CHECK_TRUE(g->relaxConstraints == clicked.relaxConstraints);
    CHECK_TRUE(g->suppressDofCalculation == clicked.suppressDofCalculation);
    CHECK_TRUE(g->showPoints == clicked.showPoints);
    // Only what its page offers.
    std::string answer = SS.bridge.Answer("5 act set-group-option g:2 skewed on");
    CHECK_TRUE(Has(answer, "doesn't offer skewed"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 act set-group-option g:2 wobbly on"),
                   "act set-group-option g:<group> two-sided|"));
    SS.bridge.Answer("7 act set-group-option g:2 relax-constraints off");
    CHECK_FALSE(SK.GetGroup(hGroup{ 2 })->relaxConstraints);
    SS.bridge.Answer("8 undo");
    CHECK_TRUE(SK.GetGroup(hGroup{ 2 })->relaxConstraints);
}

TEST_CASE(a_repeat_as_typed) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    CHECK_TRUE(Has(SS.bridge.Answer("1 command step-translating"), "\"ok\": true"));
    hGroup made = SS.GW.activeGroup;
    CHECK_TRUE(SK.GetGroup(made)->type == Group::Type::TRANSLATE);
    std::string name = SK.GetGroup(made)->DescriptionString();
    SS.bridge.Answer("2 home");
    SS.bridge.Answer("3 click property " + name);
    Click(&TextWindow::ScreenChangeExprA, 'l');
    SS.bridge.Answer("4 type property 4");
    double typed = SK.GetGroup(made)->valA;
    CHECK_EQ_EPS(typed, 4);

    CHECK_LOAD("two_points.slvs");
    Windows again;
    SS.bridge.Answer("5 command step-translating");
    std::string h = ssprintf("g:%x", SS.GW.activeGroup.v);
    std::string answer = SS.bridge.Answer("6 act set-repeat " + h + " 2*2");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_EQ_EPS(SK.GetGroup(SS.GW.activeGroup)->valA, typed);
    answer = SS.bridge.Answer("7 act set-repeat " + h + " 0");
    CHECK_TRUE(Has(answer, "Can't repeat fewer than 1 time."));
    answer = SS.bridge.Answer("8 act set-repeat " + h + " 2+");
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_TRUE(Has(SS.bridge.Answer("9 act set-repeat g:2 3"), "doesn't offer repeating"));
    CHECK_EQ_EPS(SK.GetGroup(SS.GW.activeGroup)->valA, typed);
}

TEST_CASE(a_dimensions_page_as_clicked_and_typed) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.bridge.Answer("1 select c:1");
    Click(&TextWindow::ScreenChangeConstraintLimit, 'a');
    SS.bridge.Answer("2 type property 5");
    Click(&TextWindow::ScreenChangeConstraintLimit, 'c');
    SS.bridge.Answer("3 type property 2*10");
    Click(&TextWindow::ScreenConstraintToggleWatched, 'l');
    Click(&TextWindow::ScreenConstraintToggleReference, 'l');
    Constraint clicked = *SK.GetConstraint(hConstraint{ 1 });
    CHECK_TRUE(clicked.reference);
    CHECK_TRUE(clicked.limits == (Constraint::LIMIT_MIN | Constraint::LIMIT_MAX));

    CHECK_LOAD("two_points.slvs");
    Windows again;
    CHECK_TRUE(Has(SS.bridge.Answer("4 act set-limit c:1 least 5"), "\"ok\": true"));
    SS.bridge.Answer("5 act set-limit c:1 most 2*10");
    SS.bridge.Answer("6 act set-watched c:1 on");
    std::string answer = SS.bridge.Answer("7 act set-reference c:1 on");
    CHECK_TRUE(Has(answer, "\"reference\": true"));
    Constraint *c = SK.GetConstraint(hConstraint{ 1 });
    CHECK_TRUE(c->limits == clicked.limits);
    CHECK_EQ_EPS(c->limitMin, clicked.limitMin);
    CHECK_EQ_EPS(c->limitMax, clicked.limitMax);
    CHECK_TRUE(c->watched == clicked.watched);
    CHECK_TRUE(c->reference == clicked.reference);
    // What the box would say is wrong, said; and nothing changed.
    answer = SS.bridge.Answer("8 act set-limit c:1 least 30");
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_TRUE(Has(answer, "can't be more than the most"));
    CHECK_EQ_EPS(SK.GetConstraint(hConstraint{ 1 })->limitMin, 5);
    // And undone, a step at a time.
    SS.bridge.Answer("9 undo");
    CHECK_FALSE(SK.GetConstraint(hConstraint{ 1 })->reference);
    SS.bridge.Answer("10 act set-limit c:1 most none");
    CHECK_TRUE(SK.GetConstraint(hConstraint{ 1 })->limits == Constraint::LIMIT_MIN);
    // An alias, as its box takes it.
    CHECK_TRUE(Has(SS.bridge.Answer("11 act set-alias c:1 jt1"), "\"alias\": \"jt1\""));
    CHECK_TRUE(Has(SS.bridge.Answer("12 act set-alias c:1 1jt"), "\"ok\": false"));
    CHECK_TRUE(Has(SS.bridge.Answer("13 act set-alias c:1"), "\"alias\": \"\""));
}

TEST_CASE(poses_taught_and_gone_to) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    CHECK_TRUE(Has(SS.bridge.Answer("1 act set-pose-mode g:2 on"), "\"ok\": true"));
    CHECK_TRUE(SK.GetGroup(hGroup{ 2 })->poseMode);
    SS.bridge.Answer("2 act teach-pose g:2 next");
    SS.bridge.Answer("3 set c:1 20");
    SS.bridge.Answer("4 act teach-pose g:2 next");
    CHECK_TRUE(SK.GetGroup(hGroup{ 2 })->PoseCount() == 2);
    CHECK_TRUE(Has(SS.bridge.Answer("5 act set-pose-alias g:2 A home"), "\"ok\": true"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 act go-to-pose g:2 home"), "\"ok\": true"));
    CHECK_EQ_EPS(Apart(), 10);
    SS.bridge.Answer("7 act go-to-pose g:2 B");
    CHECK_EQ_EPS(Apart(), 20);
    CHECK_TRUE(Has(SS.bridge.Answer("8 act go-to-pose g:2 Q"), "there's no pose Q of g:2"));
    // The steps, as the box takes them, and as edit does.
    CHECK_TRUE(Has(SS.bridge.Answer("9 act set-pose-steps g:2 0"),
                   "must be from 1 to 1000"));
    SS.bridge.Answer("10 act set-pose-steps g:2 40");
    CHECK_TRUE(SK.GetGroup(hGroup{ 2 })->poseSteps == 40);
    SS.bridge.Answer("11 edit pose-steps g:2 30");
    CHECK_TRUE(SK.GetGroup(hGroup{ 2 })->poseSteps == 30);
    SS.bridge.Answer("12 undo");
    CHECK_TRUE(SK.GetGroup(hGroup{ 2 })->poseSteps == 40);
    SS.bridge.Answer("13 act lock-pose g:2 B on");
    CHECK_TRUE(SK.GetGroup(hGroup{ 2 })->PoseLocked(1));
}

TEST_CASE(a_style_as_typed) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hStyle hs = { Style::CONSTRUCTION };
    TextWindow::ScreenShowStyleInfo(0, hs.v);
    SS.TW.Show();
    Click(&TextWindow::ScreenChangeStyleMetric, 'w');
    SS.bridge.Answer("1 type property 3.5");
    Click(&TextWindow::ScreenChangeStyleName, 'l');
    SS.bridge.Answer("2 type property scaffold");
    double width = Style::Get(hs)->width;
    CHECK_EQ_EPS(width, 3.5);

    CHECK_LOAD("two_points.slvs");
    Windows again;
    std::string h = ssprintf("s:%x", hs.v);
    std::string answer = SS.bridge.Answer("3 act set-style-size " + h + " width 3.5");
    CHECK_TRUE(Has(answer, "\"kind\": \"style\""));
    CHECK_EQ_EPS(Style::Get(hs)->width, width);
    // Not renamed, nor given a fill colour, being one every sketch has, whose
    // page offers neither; and none made that isn't one of those.
    CHECK_TRUE(Has(SS.bridge.Answer("4 act rename-style " + h + " scaffold"),
                   "doesn't offer renaming it"));
    CHECK_EQ_STR(Style::Get(hs)->name, "#def-construction");
    CHECK_TRUE(Has(SS.bridge.Answer("4 act set-style-color " + h + " fill #ff8000"),
                   "doesn't offer a fill colour"));
    int styles = SK.style.n;
    CHECK_TRUE(Has(SS.bridge.Answer("4 act rename-style s:50 x"), "there's no s:50"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 edit style-width s:12 3"), "there's no s:12"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 edit style-name " + h + " x"), "neither its name"));
    CHECK_TRUE(SK.style.n == styles);
    SS.bridge.Answer("5 act set-style-color " + h + " line #ff8000");
    CHECK_TRUE(Style::Get(hs)->color.red == 255 && Style::Get(hs)->color.green == 128);
    CHECK_TRUE(Has(SS.bridge.Answer("6 act rename-style s:999 x"), "there's no s:999"));
    SS.bridge.Answer("7 undo");
    CHECK_TRUE(Style::Get(hs)->color.red != 255 || Style::Get(hs)->color.green != 128);
}

TEST_CASE(what_edit_takes) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    std::string answer = SS.bridge.Answer("1 edit group-name g:2 edited");
    CHECK_TRUE(Has(answer, "\"window\": \"property\""));
    CHECK_EQ_STR(SK.GetGroup(hGroup{ 2 })->name, "edited");
    SS.bridge.Answer("2 edit constraint-value c:1 25");
    CHECK_EQ_EPS(Apart(), 25);
    // What it needs, and no more.
    CHECK_TRUE(Has(SS.bridge.Answer("3 edit times-repeated 3"),
                   "edit times-repeated takes g:<group>, then the value"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 edit group-name g:2 c:1 x"),
                   "edit group-name takes g:<group>"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 edit nonsense 3"), "there's no meaning nonsense"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 edit chord-tolerance i 5 1"), "i 5 isn't one"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 edit bridge-port 9"), "left to the user"));
    CHECK_TRUE(Has(SS.bridge.Answer("8 edit grid-spacing abc"), "'abc' isn't a number"));
    // What the box says is wrong, said.
    answer = SS.bridge.Answer("9 edit group-name g:2 \"\"");
    CHECK_TRUE(Has(answer, "Group name cannot be empty"));
    // The motion window's, there.
    int count = SS.designSweep.count;
    answer = SS.bridge.Answer("10 edit sweep-count 7");
    CHECK_TRUE(Has(answer, "\"window\": \"motion\""));
    CHECK_TRUE(SS.designSweep.count == 7);
    CHECK_TRUE(Has(SS.bridge.Answer("11 edit sweep-count 99"), "from 2 to 50 values"));
    SS.designSweep.count = count;
    // And the configuration's, as act does them.
    double chord = SS.chordTol;
    SS.bridge.Answer("12 edit chord-tolerance i 0 0.25");
    CHECK_EQ_EPS(SS.chordTol, 0.25);
    CHECK_TRUE(Has(SS.bridge.Answer("13 act set-chord-tolerance 0.4"),
                   "\"chordTolerance\": 0.4"));
    CHECK_EQ_EPS(SS.chordTol, 0.4);
    SS.chordTol = chord;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}
