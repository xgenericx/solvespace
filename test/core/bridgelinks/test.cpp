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
