#include <sstream>
#include "solvespace.h"
#include "bridge.h"

#include "harness.h"
#include "../bridge/bridgetest.h"

using SolveSpace::ForTool::LinkId;

// The bridge's links, by what they do: each named from the function it
// calls, and what it's done to. The fixture is two points 10 mm apart, c:1,
// in a workplane, g:2.

// The ids in an answer, in order.
static std::vector<std::string> Ids(const std::string &answer) {
    std::vector<std::string> ids;
    const std::string key = "\"id\": \"";
    for(size_t i = answer.find(key); i != std::string::npos; i = answer.find(key, i)) {
        i += key.size();
        ids.push_back(answer.substr(i, answer.find('"', i) - i));
    }
    return ids;
}

static std::string Result(const std::string &answer) {
    return answer.substr(answer.find("\"result\""));
}

// The ids on the screens the fixture shows: the home screen, the group's,
// the dimension's, selected, and the motion window.
static std::vector<std::string> IdsShown() {
    std::vector<std::string> ids;
    for(const char *request : { "1 home", "2 click property id:select-group:2", "3 home",
                                "4 select c:1", "5 textwindow", "6 clear-selection",
                                "7 textwindow motion" }) {
        std::string answer = SS.bridge.Answer(request);
        if(Has(request, "select c:1") || Has(request, "clear-selection")) continue;
        for(const std::string &id : Ids(Result(answer))) ids.push_back(id);
    }
    return ids;
}

TEST_CASE(links_named_by_what_they_do) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    std::string home = SS.bridge.Answer("1 textwindow");
    CHECK_TRUE(Has(home, "\"text\": \"g002-sketch-in-plane\", \"n\": 1, "
                         "\"id\": \"select-group:2\""));
    CHECK_TRUE(Has(home, "\"text\": \"(o)\", \"n\": 1, \"id\": \"activate-group:2\""));
    // Those that the same function does differently told by its letter, but
    // for l, which most are told; or by what it is, if it's not a letter.
    CHECK_TRUE(Has(home, "\"text\": \"show all\", \"n\": 1, "
                         "\"id\": \"show-groups-special.s:0\""));
    CHECK_TRUE(Has(home, "\"id\": \"show-groups-special.c:0\""));
    CHECK_TRUE(Has(home, "\"text\": \"[+]\", \"n\": 1, \"id\": \"nudge-constraint.+:1\""));
    std::string group = SS.bridge.Answer("2 click property id:select-group:2");
    CHECK_TRUE(Has(group, "GROUP  g002-sketch-in-plane"));
    CHECK_TRUE(Has(group, "\"text\": \"rename\", \"n\": 1, \"id\": \"change-group-name:2\""));
    CHECK_TRUE(Has(group, "\"id\": \"change-group-option.r:0\""));
    // And the same, shown again, as it was.
    CHECK_TRUE(Ids(SS.bridge.Answer("3 home")) == Ids(Result(home)));
    // The motion window's too.
    std::string motion = SS.bridge.Answer("4 textwindow motion");
    CHECK_TRUE(Has(motion, "\"text\": \"[design]\", \"n\": 1, \"id\": \"tab.t:1\""));
    CHECK_TRUE(Has(motion, "\"id\": \"guide:0\""));
}

TEST_CASE(clicked_by_id_as_by_text) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    std::string byText = SS.bridge.Answer("1 click property g002-sketch-in-plane");
    SS.bridge.Answer("2 home");
    std::string byId = SS.bridge.Answer("3 click property id:select-group:2");
    CHECK_TRUE(Has(byId, "\"clicked\": {\"text\": \"g002-sketch-in-plane\", \"n\": 1, "
                         "\"id\": \"select-group:2\""));
    CHECK_EQ_STR(Result(byId), Result(byText));
    // Hovered, too.
    SS.bridge.Answer("4 home");
    std::string hovered = SS.bridge.Answer("5 hover property id:select-constraint:1");
    CHECK_TRUE(Has(hovered, "\"id\": \"select-constraint:1\""));
    CHECK_TRUE(Has(hovered, "\"h\": \"c:1\""));
    // One that isn't there, with those nearest it; and an id with more after it.
    CHECK_TRUE(Has(SS.bridge.Answer("6 click property id:select-group:9"),
                   "there's no link id:select-group:9 in the property window; "
                   "there's select-group:1, select-group:2"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 click property id:nudge-constrant.+:1"),
                   "nudge-constraint.-:1, nudge-constraint.+:1"));
    CHECK_TRUE(Has(SS.bridge.Answer("8 click property id:nothing:0"), "see textwindow"));
    CHECK_TRUE(Has(SS.bridge.Answer("9 click property id:select-group:2 2"),
                   "click <window> id:<id>"));
}

TEST_CASE(the_same_again_numbered) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    // The group's screen lists the dimension twice: with its value, and with
    // what's in the group.
    std::vector<std::string> ids = Ids(SS.bridge.Answer("1 click property id:select-group:2"));
    CHECK_TRUE(std::count(ids.begin(), ids.end(), "select-constraint:1") == 1);
    CHECK_TRUE(std::count(ids.begin(), ids.end(), "select-constraint:1#2") == 1);
    CHECK_TRUE(std::count(ids.begin(), ids.end(), "select-constraint:1#3") == 0);
    std::string answer = SS.bridge.Answer("2 click property id:select-constraint:1#2");
    CHECK_TRUE(Has(answer, "\"clicked\": {\"text\": \"c001-pt-pt-distance\", \"n\": 2, "
                           "\"id\": \"select-constraint:1#2\""));
}

TEST_CASE(ids_the_same_in_any_language) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    std::vector<std::string> english = IdsShown();
    CHECK_TRUE(english.size() > 50);
    for(const char *locale : { "de_DE", "zh_CN" }) {
        CHECK_TRUE(SetLocale(locale));
        CHECK_FALSE(std::string(C_("button", "&Yes")) == "&Yes");
        bool same = (IdsShown() == english);
        InEnglish();
        CHECK_TRUE(same);
    }
}

// Each link function declared in TextWindow and MotionWindow, read from ui.h
// itself, named in the table made from it as it was built.
TEST_CASE(every_link_function_named) {
    std::string ui;
    CHECK_TRUE(ReadFile(helper->GetAssetPath(__FILE__, "../../../src/ui.h"), &ui));
    std::vector<std::string> names = ForTool::LinkNames();
    std::set<std::string> table(names.begin(), names.end());
    CHECK_TRUE(table.size() == names.size());
    std::set<std::string> textNames;
    size_t declared = 0;
    std::string inClass;
    std::istringstream lines(ui);
    std::string line;
    while(std::getline(lines, line)) {
        if(line.compare(0, 17, "class TextWindow ") == 0)   inClass = "text";
        if(line.compare(0, 19, "class MotionWindow ") == 0) inClass = "motion";
        if(line.compare(0, 1, "}") == 0) inClass = "";
        size_t at = line.find("static void ");
        if(inClass.empty() || at == std::string::npos ||
           line.find("uint32_t") == std::string::npos) {
            continue;
        }
        declared++;
        // Named as it's called, without Screen, in lower case with dashes.
        std::string fn = line.substr(at + 12, line.find('(') - at - 12);
        if(fn.compare(0, 6, "Screen") == 0) fn.erase(0, 6);
        std::string name;
        for(size_t i = 0; i < fn.size(); i++) {
            bool upper = isupper((unsigned char)fn[i]);
            if(upper && i > 0 &&
               (!isupper((unsigned char)fn[i - 1]) ||
                (i + 1 < fn.size() && islower((unsigned char)fn[i + 1])))) {
                name += '-';
            }
            name += (char)tolower((unsigned char)fn[i]);
        }
        if(inClass == "text") {
            textNames.insert(name);
        } else if(textNames.count(name)) {
            name = "motion-" + name;
        }
        if(!table.count(name)) {
            helper->PrintFailure(__FILE__, __LINE__, "not named: " + name);
        }
        CHECK_TRUE(table.count(name) == 1);
    }
    CHECK_TRUE(declared > 200);
    CHECK_TRUE(declared == names.size());
    CHECK_TRUE(table.count("activate-group") == 1);
    CHECK_TRUE(table.count("change-use-si-prefixes") == 1);
    CHECK_TRUE(table.count("motion-change-obstacle-goal") == 1);
}

// The Property Browser shown again while the mouse is in it, or it's typed
// in: the mouse moved, pressed and the wheel turned there as by the user, by
// row and column.

// Where a link is: the first cell of it.
static bool CellOf(TextGridWindow *w, TextGridWindow::LinkFunction *f, int link,
                   uint32_t data, int *r, int *c) {
    for(*r = 0; *r < w->rows; (*r)++) {
        for(*c = 0; *c < TextGridWindow::MAX_COLS; (*c)++) {
            const auto &m = w->meta[*r][*c];
            if(m.f == f && m.link == link && m.data == data) return true;
        }
    }
    return false;
}

// The point in the window over a cell.
static double XOf(int c) {
    return TextGridWindow::LEFT_MARGIN + c * TextGridWindow::CHAR_WIDTH_ + 2;
}
static double YOf(TextGridWindow *w, int r) {
    return (w->top[r] - w->scrollPos) * (TextGridWindow::LINE_HEIGHT / 2) + 10;
}

// What's at a point, as the mouse would find it.
static TextGridWindow::CellLink LinkAtPoint(TextGridWindow *w, double x, double y) {
    int r, c;
    if(!w->RowColAt(x, y, &r, &c)) return {};
    return w->LinkAt(r, c);
}

static bool Shows(TextGridWindow *w, const std::string &s) {
    for(int r = 0; r < w->rows; r++) {
        std::string row;
        for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
            uint32_t ch = w->text[r][c];
            row += (ch < 128) ? (char)ch : '?';
        }
        if(row.find(s) != std::string::npos) return true;
    }
    return false;
}

static double ValueOf(uint32_t h) {
    return SK.GetConstraint(hConstraint{ h })->valA;
}

// Two more dimensions, c:2 and c:3, of lines, listed after c:1.
static void ThreeDimensions() {
    bool immediately = SS.immediatelyEditDimension;
    SS.immediatelyEditDimension = false;
    for(const char *from : { "0 -10 0", "0 -30 0" }) {
        std::string to = std::string("20 ") + (from[3] == '1' ? "-16 0" : "-36 0");
        hRequest line = DrawLine(from, to.c_str());
        SS.bridge.Answer(ssprintf("5 select e:%x", line.entity(0).v));
        SS.bridge.Answer("6 command distance-diameter");
        SS.bridge.Answer("7 clear-selection");
    }
    SS.immediatelyEditDimension = immediately;
    SS.bridge.Answer("8 home");
}

// The first dimension deleted, as if not by the user in the browser, and
// the browser shown again: those after it move up a row.
static void Deleted(uint32_t h) {
    SK.constraint.RemoveById(hConstraint{ h });
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll();
}
static void FirstDeleted() {
    Deleted(1);
    SS.TW.Show();
}

TEST_CASE(the_wheel_steps_only_the_dimension_it_was_over) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    ThreeDimensions();
    TextWindow *tw = &SS.TW;
    int r, c;
    CHECK_TRUE(CellOf(tw, &TextWindow::ScreenNudgeConstraint, '+', 2, &r, &c));
    double x = XOf(c), y = YOf(tw, r);
    tw->MouseEvent(false, false, x, y);
    double v2 = ValueOf(2), v3 = ValueOf(3);
    CHECK_TRUE(tw->NudgeByWheel(x, y, 1, false));
    CHECK_TRUE(ValueOf(2) > v2);
    v2 = ValueOf(2);
    // The rows moved up, the mouse still: c:3's spinner where c:2's was.
    FirstDeleted();
    TextGridWindow::CellLink under = LinkAtPoint(tw, x, y);
    CHECK_TRUE(under.f == &TextWindow::ScreenNudgeConstraint && under.data == 3);
    // Neither is stepped, till the mouse moves.
    CHECK_TRUE(tw->NudgeByWheel(x, y, 1, false));
    CHECK_EQ_EPS(ValueOf(2), v2);
    CHECK_EQ_EPS(ValueOf(3), v3);
    tw->MouseEvent(false, false, x, y);
    CHECK_TRUE(tw->NudgeByWheel(x, y, 1, false));
    CHECK_EQ_EPS(ValueOf(2), v2);
    CHECK_TRUE(ValueOf(3) > v3);
}

TEST_CASE(a_spinner_held_stops_when_it_moves_from_under_the_mouse) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    ThreeDimensions();
    TextWindow *tw = &SS.TW;
    int r, c;
    CHECK_TRUE(CellOf(tw, &TextWindow::ScreenNudgeConstraint, '+', 2, &r, &c));
    double x = XOf(c), y = YOf(tw, r);
    tw->MouseEvent(false, false, x, y);
    double v2 = ValueOf(2);
    tw->MouseEvent(true, true, x, y);
    CHECK_TRUE(ValueOf(2) > v2);
    CHECK_TRUE(tw->nudgeHeld.down);
    v2 = ValueOf(2);
    tw->RepeatNudge();
    CHECK_TRUE(ValueOf(2) > v2);
    CHECK_TRUE(tw->nudgeHeld.down);
    v2 = ValueOf(2);
    double v3 = ValueOf(3);
    FirstDeleted();
    tw->RepeatNudge();
    CHECK_FALSE(tw->nudgeHeld.down);
    CHECK_EQ_EPS(ValueOf(2), v2);
    CHECK_EQ_EPS(ValueOf(3), v3);
    // A tool's click on a spinner steps it once, not held, as nothing lets go.
    SS.bridge.Answer("1 click property id:nudge-constraint.+:3");
    CHECK_FALSE(tw->nudgeHeld.down);
}

TEST_CASE(a_click_is_on_the_link_that_was_under_the_mouse) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    ThreeDimensions();
    TextWindow *tw = &SS.TW;
    int r, c;
    CHECK_TRUE(CellOf(tw, &TextWindow::ScreenDeleteConstraint, 'l', 2, &r, &c));
    double x = XOf(c), y = YOf(tw, r);
    tw->MouseEvent(false, false, x, y);
    FirstDeleted();
    TextGridWindow::CellLink under = LinkAtPoint(tw, x, y);
    CHECK_TRUE(under.f == &TextWindow::ScreenDeleteConstraint && under.data == 3);
    // Pressed without moving: c:3's del is under it now, but it's not what
    // the user saw there, so nothing's deleted.
    tw->MouseEvent(true, true, x, y);
    CHECK_TRUE(SK.constraint.FindByIdNoOops(hConstraint{ 2 }) != NULL);
    CHECK_TRUE(SK.constraint.FindByIdNoOops(hConstraint{ 3 }) != NULL);
    // Pressed again, it's taken as aimed at what's there now.
    tw->MouseEvent(true, true, x, y);
    CHECK_TRUE(SK.constraint.FindByIdNoOops(hConstraint{ 2 }) != NULL);
    CHECK_TRUE(SK.constraint.FindByIdNoOops(hConstraint{ 3 }) == NULL);
}

TEST_CASE(shown_again_held_back_while_the_mouse_is_in_it) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    TextWindow *tw = &SS.TW;
    int r, c;
    CHECK_TRUE(CellOf(tw, &TextWindow::ScreenNudgeConstraint, '+', 1, &r, &c));
    double x = XOf(c), y = YOf(tw, r);
    tw->MouseEvent(false, false, x, y);
    // Only the text changed: shown, the mouse in it or not.
    Group *g = SK.GetGroup(SS.GW.activeGroup);
    std::string name = g->name;
    g->name = "sketch-in-plank";
    SS.ScheduleShowTW();
    SS.Refresh();
    CHECK_TRUE(Shows(tw, "g002-sketch-in-plank"));
    CHECK_FALSE(tw->user.heldBack);
    // Another page, as a solve failing goes to: held back.
    tw->shown.screen = TextWindow::Screen::CONFIGURATION;
    SS.ScheduleShowTW();
    SS.Refresh();
    CHECK_FALSE(Shows(tw, "chord tolerance"));
    CHECK_TRUE(tw->user.heldBack);
    CHECK_TRUE(SS.scheduledShowTW);
    CHECK_TRUE(LinkAtPoint(tw, x, y).f == &TextWindow::ScreenNudgeConstraint);
    // And shown, once the mouse leaves.
    tw->MouseLeave();
    SS.Refresh();
    CHECK_TRUE(Shows(tw, "chord tolerance"));
    CHECK_FALSE(tw->user.heldBack);
    CHECK_FALSE(SS.scheduledShowTW);
    // Or the mouse still in it, once it's been still a while.
    tw->MouseEvent(false, false, x, y);
    tw->shown.screen = TextWindow::Screen::LIST_OF_GROUPS;
    SS.ScheduleShowTW();
    SS.Refresh();
    CHECK_TRUE(tw->user.heldBack);
    CHECK_TRUE(Shows(tw, "chord tolerance"));
    tw->user.at -= TextGridWindow::HOLD_MS;
    SS.Refresh();
    CHECK_FALSE(Shows(tw, "chord tolerance"));
    CHECK_FALSE(tw->user.heldBack);
    // What the user does there is shown at once: a key pressed, as here.
    tw->MouseEvent(false, false, x, y);
    tw->shown.screen = TextWindow::Screen::CONFIGURATION;
    SS.ScheduleShowTW();
    tw->UserActed();
    SS.Refresh();
    CHECK_TRUE(Shows(tw, "chord tolerance"));
    CHECK_FALSE(tw->user.heldBack);
    // And a tool's request is answered with what's up to date.
    tw->MouseEvent(false, false, x, y);
    tw->shown.screen = TextWindow::Screen::LIST_OF_GROUPS;
    SS.ScheduleShowTW();
    SS.Refresh();
    CHECK_TRUE(tw->user.heldBack);
    CHECK_FALSE(Has(SS.bridge.Answer("1 textwindow"), "chord tolerance"));
    CHECK_FALSE(tw->user.heldBack);
    tw->MouseLeave();
    g->name = name;
}

TEST_CASE(a_click_with_a_redraw_held_back_shows_it_first) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    ThreeDimensions();
    TextWindow *tw = &SS.TW;
    int r, c;
    CHECK_TRUE(CellOf(tw, &TextWindow::ScreenDeleteConstraint, 'l', 2, &r, &c));
    double x = XOf(c), y = YOf(tw, r);
    tw->MouseEvent(false, false, x, y);
    // Deleted, and the rows to move up held back.
    Deleted(1);
    SS.ScheduleShowTW();
    SS.Refresh();
    CHECK_TRUE(tw->user.heldBack);
    CHECK_TRUE(LinkAtPoint(tw, x, y).data == 2);
    // The click shows them, and then isn't on c:3's del, which is there now.
    tw->MouseEvent(true, true, x, y);
    CHECK_FALSE(tw->user.heldBack);
    CHECK_TRUE(LinkAtPoint(tw, x, y).data == 3);
    CHECK_TRUE(SK.constraint.FindByIdNoOops(hConstraint{ 2 }) != NULL);
    CHECK_TRUE(SK.constraint.FindByIdNoOops(hConstraint{ 3 }) != NULL);
    tw->MouseLeave();
}

TEST_CASE(the_edit_box_kept_with_its_row) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    ThreeDimensions();
    TextWindow *tw = &SS.TW;
    int r, c;
    CHECK_TRUE(CellOf(tw, &TextWindow::ScreenEditConstraintValue, 'l', 2, &r, &c));
    double x = XOf(c), y = YOf(tw, r);
    tw->MouseEvent(false, false, x, y);
    tw->MouseEvent(true, true, x, y);
    CHECK_TRUE(tw->editControl.shown);
    CHECK_TRUE(tw->edit.meaning == TextWindow::Edit::CONSTRAINT_VALUE);
    CHECK_TRUE(tw->editControl.halfRow == tw->top[r]);
    // The mouse gone, to type; and then the rows above it moved up: still on
    // c:2's row.
    tw->MouseLeave();
    FirstDeleted();
    CHECK_TRUE(tw->editControl.shown);
    CHECK_TRUE(CellOf(tw, &TextWindow::ScreenEditConstraintValue, 'l', 2, &r, &c));
    CHECK_TRUE(tw->editControl.halfRow == tw->top[r]);
    CHECK_TRUE(Has(SS.bridge.Answer("1 textwindow"),
                   ssprintf("\"edit\": {\"row\": %d,", tw->top[r] / 2)));
    // Shown again, not by the user, while it's typed in: held back, if that
    // would move it, till it's closed.
    tw->shown.screen = TextWindow::Screen::CONFIGURATION;
    SS.ScheduleShowTW();
    SS.Refresh();
    CHECK_TRUE(tw->user.heldBack);
    CHECK_TRUE(tw->editControl.shown);
    tw->HideEditControl();
    SS.Refresh();
    CHECK_FALSE(tw->user.heldBack);
    // Opened again, its row gone: closed, as by Esc.
    tw->shown.screen = TextWindow::Screen::LIST_OF_GROUPS;
    tw->Show();
    CHECK_TRUE(CellOf(tw, &TextWindow::ScreenEditConstraintValue, 'l', 2, &r, &c));
    x = XOf(c);
    y = YOf(tw, r);
    tw->MouseEvent(false, false, x, y);
    tw->MouseEvent(true, true, x, y);
    CHECK_TRUE(tw->editControl.shown);
    tw->MouseLeave();
    Deleted(2);
    tw->Show();
    CHECK_FALSE(tw->editControl.shown);
}

TEST_CASE(the_motion_window_held_back_too) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    MotionWindow *mw = &SS.MW;
    mw->window = std::make_shared<NullWindow>();
    mw->Show();
    int r, c;
    CHECK_TRUE(CellOf(mw, &MotionWindow::ScreenTab, 't', 1, &r, &c));
    double x = XOf(c), y = YOf(mw, r);
    mw->MouseEvent(false, false, x, y);
    uint64_t layout = mw->LayoutPrint();
    mw->tab = MotionWindow::TAB_CHECKS;
    SS.ScheduleShowMW();
    SS.Refresh();
    bool changed = (mw->tab != MotionWindow::TAB_TIMING);
    CHECK_TRUE(changed);
    CHECK_TRUE(mw->user.heldBack);
    CHECK_TRUE(mw->LayoutPrint() == layout);
    mw->MouseLeave();
    SS.Refresh();
    CHECK_FALSE(mw->user.heldBack);
    CHECK_FALSE(mw->LayoutPrint() == layout);
    mw->tab = MotionWindow::TAB_TIMING;
    mw->window = nullptr;
}

static void NotNamed(int link, uint32_t v) {}

TEST_CASE(ids_of_any_link) {
    CHECK_EQ_STR(LinkId('l', 0x1f, &TextWindow::ScreenActivateGroup), "activate-group:1f");
    CHECK_EQ_STR(LinkId('S', 2, &TextWindow::ScreenActivateGroup), "activate-group.S:2");
    CHECK_EQ_STR(LinkId('+', 1, &TextWindow::ScreenActivateGroup), "activate-group.+:1");
    CHECK_EQ_STR(LinkId(3, 0, &TextWindow::ScreenActivateGroup), "activate-group.3:0");
    CHECK_EQ_STR(LinkId('3', 0, &TextWindow::ScreenActivateGroup), "activate-group.51:0");
    CHECK_EQ_STR(LinkId(':', 0, &MotionWindow::ScreenTab), "tab.58:0");
    // One the table doesn't have, as none's left out, but for a tool's sake.
    CHECK_EQ_STR(LinkId('l', 0x1f, &NotNamed), "link.l:1f");
}

// What a row of the Property Browser says when it's hovered over: one put on
// the blank row that's last, as a screen puts it on the row it's just printed.
static bool HasTip(TextWindow *tw, const std::string &text) {
    for(const TextWindow::Tip &tip : tw->tips) {
        if(tip.text == text) return true;
    }
    return false;
}

static NullWindow *TipsOf(TextWindow *tw) {
    return static_cast<NullWindow *>(tw->window.get());
}

TEST_CASE(a_browser_tip_is_read_by_tools_and_said_when_hovered) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    TextWindow *tw = &SS.TW;
    tw->Show();
    tw->tips.clear();
    CHECK_TRUE(Has(SS.bridge.Answer("1 tips property"), "\"result\": []"));
    int last = tw->rows - 1;
    tw->AddTip(4, 9, "the tip");
    CHECK_TRUE(Has(SS.bridge.Answer("2 tips property"),
                   ssprintf("{\"row\": %d, \"col0\": 4, \"col1\": 9, \"text\": \"the tip\"}",
                            last)));
    CHECK_TRUE(Has(SS.bridge.Answer("3 tips motion"), "\"result\": ["));
    // Over its cells, it's said, over the cells it's for.
    double x = XOf(5), y = YOf(tw, last);
    int r, c;
    CHECK_TRUE(tw->RowColAt(x, y, &r, &c));
    CHECK_TRUE(r == last && c == 5);
    tw->MouseEvent(false, false, x, y);
    NullWindow *w = TipsOf(tw);
    CHECK_EQ_STR(w->tooltip, "the tip");
    CHECK_EQ_EPS(w->tipX, TextGridWindow::LEFT_MARGIN + 4 * TextGridWindow::CHAR_WIDTH_);
    CHECK_EQ_EPS(w->tipY, (tw->top[last] - tw->scrollPos) * (TextGridWindow::LINE_HEIGHT / 2));
    CHECK_EQ_EPS(w->tipW, 5 * TextGridWindow::CHAR_WIDTH_);
    // Still over it, nothing's said again.
    w->tooltip = "marker";
    tw->MouseEvent(false, false, x + 1, y);
    CHECK_EQ_STR(w->tooltip, "marker");
    // Beside its cells, or with a button down, or the mouse gone, it's hidden.
    tw->MouseEvent(false, false, XOf(12), y);
    CHECK_EQ_STR(w->tooltip, "");
    w->tooltip = "marker";
    tw->MouseEvent(false, false, x, y);
    CHECK_EQ_STR(w->tooltip, "the tip");
    tw->MouseEvent(false, true, x + 1, y);
    CHECK_EQ_STR(w->tooltip, "");
    tw->MouseEvent(false, false, x, y);
    CHECK_EQ_STR(w->tooltip, "the tip");
    tw->MouseLeave();
    CHECK_EQ_STR(w->tooltip, "");
    CHECK_TRUE(tw->shownTip.empty());
    // An edit box opened, it's hidden, and not said while it's open.
    tw->MouseEvent(false, false, x, y);
    CHECK_EQ_STR(w->tooltip, "the tip");
    w->editorShown = true;
    tw->MouseEvent(false, false, x, y);
    CHECK_EQ_STR(w->tooltip, "");
    w->editorShown = false;
    tw->MouseLeave();
    // Shown again, only what the screen says is left.
    tw->Show();
    CHECK_FALSE(HasTip(tw, "the tip"));
}

TEST_CASE(browser_tips_kept_with_the_rows_held_back) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    TextWindow *tw = &SS.TW;
    int r, c;
    CHECK_TRUE(CellOf(tw, &TextWindow::ScreenNudgeConstraint, '+', 1, &r, &c));
    double x = XOf(c), y = YOf(tw, r);
    tw->AddTip(0, TextGridWindow::MAX_COLS, "kept");
    size_t n = tw->tips.size();
    tw->MouseEvent(false, false, x, y);
    // Another page, held back: the rows as they were, and the tip with them.
    tw->shown.screen = TextWindow::Screen::CONFIGURATION;
    SS.ScheduleShowTW();
    SS.Refresh();
    CHECK_TRUE(tw->user.heldBack);
    CHECK_TRUE(tw->tips.size() == n);
    CHECK_TRUE(tw->tips.back().text == "kept" && tw->tips.back().row == tw->rows - 1);
    // And replaced by the page's own, once it's shown.
    tw->MouseLeave();
    SS.Refresh();
    CHECK_FALSE(tw->user.heldBack);
    CHECK_FALSE(HasTip(tw, "kept"));
    tw->shown.screen = TextWindow::Screen::LIST_OF_GROUPS;
    tw->Show();
}
