#include "solvespace.h"
#include "bridge.h"

#include "harness.h"
// Of the bridge's tests' own fixture too, which this one's isn't.
#pragma GCC diagnostic ignored "-Wunused-function"
#include "../bridge/bridgetest.h"

using namespace SolveSpace::ForTool;

// Every link in the Property Browser and the motion window, and how a tool
// does what it does, by name: none left out, as a link's added, and none
// naming what isn't there, as an action's renamed. The fixture is two points
// 10 mm apart, c:1, in a workplane, in g:2.

static bool IsLink(const std::string &name) {
    for(const std::string &link : LinkNames()) {
        if(link == name) return true;
    }
    return false;
}

static bool IsVerb(const std::string &name) {
    for(const Verbs *part : { &seeVerbs, &changeVerbs, &windowsVerbs, &mouseVerbs, &viewVerbs,
                              &menuVerbs, &watchVerbs, &timersVerbs, &actionsVerbs }) {
        for(size_t i = 0; i < part->n; i++) {
            if(name == part->verb[i].name) return true;
        }
    }
    return false;
}

static bool IsCommand(const std::string &name) {
    bool found = false;
    GraphicsWindow::ForEachCommand([&](const char *, const char *label, Command) {
        if(CommandName(label) == name) found = true;
    });
    return found;
}

// Each of an operation's hows, with "; " between.
static std::vector<std::string> Hows(const Operation &o) {
    std::vector<std::string> hows;
    std::string how = o.how;
    for(size_t at = 0; at <= how.size();) {
        size_t end = how.find("; ", at);
        if(end == std::string::npos) end = how.size();
        hows.push_back(how.substr(at, end - at));
        at = end + 2;
    }
    return hows;
}

// What's wrong with how it says it's done, or "".
static std::string Wrong(const Operation &o, const std::string &whole) {
    std::string how = whole;
    if(how.compare(0, 5, "todo ") == 0) how = how.substr(5);
    std::string verb = how.substr(0, how.find(' ')),
                arg  = (how.find(' ') == std::string::npos) ? "" : how.substr(how.find(' ') + 1);
    bool todo = (how != whole);
    if(verb == "click" || verb == "user") {
        if(!arg.empty()) return "click and user are given nothing";
        if(o.note[0] == '\0') return "a click, or what's left to the user, says why";
        return "";
    }
    if(!IsVerb(verb)) return "there's no verb " + verb;
    if(verb == "act" && !todo && !ActionNamed(arg)) return "there's no action " + arg;
    if(verb == "act" && arg.empty()) return "act names its action";
    if(verb == "edit" && !IsMeaning(arg)) return "there's no meaning " + arg;
    if(verb == "config" && !todo && !IsSetting(arg)) return "there's no setting " + arg;
    if(verb == "command" && !IsCommand(arg)) return "there's no command " + arg;
    return "";
}

TEST_CASE(every_link_has_how_its_done) {
    for(const std::string &link : LinkNames()) {
        bool found = false;
        for(size_t i = 0; i < operationCount; i++) {
            if(link == operations[i].link) found = true;
        }
        if(!found) fprintf(stderr, "no operation for the link %s\n", link.c_str());
        CHECK_TRUE(found);
    }
}

TEST_CASE(each_says_what_is_there) {
    for(size_t i = 0; i < operationCount; i++) {
        const Operation &o = operations[i];
        if(!IsLink(o.link)) fprintf(stderr, "there's no link %s\n", o.link);
        CHECK_TRUE(IsLink(o.link));
        for(const std::string &how : Hows(o)) {
            std::string wrong = Wrong(o, how);
            if(!wrong.empty()) fprintf(stderr, "%s: %s: %s\n", o.link, how.c_str(), wrong.c_str());
            CHECK_TRUE(wrong.empty());
        }
    }
}

TEST_CASE(answered_whole_and_by_link) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string all = SS.bridge.Answer("1 operations");
    CHECK_TRUE(Has(all, "\"ok\": true"));
    CHECK_TRUE(Has(all, "{\"link\": \"pose-teach\", \"which\": \"\", \"how\": \"act teach-pose\""));
    CHECK_TRUE(Has(all, "\"commands\": "));
    CHECK_TRUE(Has(all, "{\"name\": \"mouse drag\""));
    // By a link's id, as textwindow has it: only what that link does.
    std::string one = SS.bridge.Answer("2 operations pose-next.t:2");
    CHECK_TRUE(Has(one, "\"how\": \"act teach-pose\""));
    CHECK_FALSE(Has(one, "edit-pose"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 operations activate-group:2"), "\"how\": \"activate\""));
    CHECK_TRUE(Has(SS.bridge.Answer("4 operations wobble:2"), "there's no link named wobble"));
}
