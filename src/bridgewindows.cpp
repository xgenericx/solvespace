//-----------------------------------------------------------------------------
// The bridge: the Property Browser and the motion window, clicked and typed into. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"

namespace SolveSpace {
namespace ForTool {

// The edit boxes that are open, in the windows and on the sketch, closed.
void CloseEditBoxes() {
    if(SS.TW.editControl.shown) SS.TW.HideEditControl();
    if(SS.MW.editControl.shown) SS.MW.HideEditControl();
    if(SS.GW.window && SS.GW.window->IsEditorVisible()) {
        SS.GW.window->HideEditor();
        SS.GW.Invalidate();
    }
}

// The Property Browser, or the motion window, by the name a tool gives it.
TextGridWindow *WindowNamed(const std::string &name) {
    if(name == "property") return &SS.TW;
    if(name == "motion")   return &SS.MW;
    return NULL;
}

// What's on a row, from a column to another, as it's read: its boxes and
// buttons as they'd be typed.
std::string TextOf(TextGridWindow *w, int r, int c0, int c1) {
    std::string text;
    for(int c = c0; c < c1; c++) {
        uint32_t ch = w->text[r][c];
        switch(ch) {
            case 0xE000: text += "[ ]"; break;
            case 0xE001: text += "[x]"; break;
            case 0xE002: text += "( )"; break;
            case 0xE003: text += "(o)"; break;
            default:     AppendUtf8(&text, (ch < ' ') ? ' ' : ch);
        }
    }
    return text;
}

std::string Trimmed(const std::string &s) {
    size_t a = s.find_first_not_of(' '), b = s.find_last_not_of(' ');
    return (a == std::string::npos) ? "" : s.substr(a, b - a + 1);
}

// A link, as it's shown: a run of the cells of a row that do the same; the
// nth with its text, and what it does, as LinkId names it, with #<n> after it
// for the nth that does the same, from the 2nd on.
struct Link {
    int         row, col, end, n;
    std::string text;
    std::string id;
};

std::vector<Link> LinksOf(TextGridWindow *w) {
    std::vector<Link> links;
    std::map<std::string, int> seen, done;
    for(int r = 0; r < w->rows && r < TextGridWindow::MAX_ROWS; r++) {
        int c = 0;
        while(c < TextGridWindow::MAX_COLS) {
            const auto &m = w->meta[r][c];
            if(!m.link || !m.f) {
                c++;
                continue;
            }
            int end = c + 1;
            while(end < TextGridWindow::MAX_COLS && w->meta[r][end].link == m.link &&
                  w->meta[r][end].f == m.f && w->meta[r][end].data == m.data) {
                end++;
            }
            std::string text = Trimmed(TextOf(w, r, c, end));
            if(!text.empty()) {
                std::string id = LinkId(m.link, m.data, m.f);
                int n = ++done[id];
                if(n > 1) id += ssprintf("#%d", n);
                links.push_back({ r, c, end, ++seen[text], text, id });
            }
            c = end;
        }
    }
    return links;
}

std::string Window(const std::string &name) {
    TextGridWindow *w = WindowNamed(name);
    std::vector<std::string> rows;
    for(int r = 0; r < w->rows && r < TextGridWindow::MAX_ROWS; r++) {
        std::string row = TextOf(w, r, 0, TextGridWindow::MAX_COLS);
        while(!row.empty() && row.back() == ' ') row.pop_back();
        rows.push_back(Quote(row));
    }
    while(!rows.empty() && rows.back() == "\"\"") rows.pop_back();
    std::vector<std::string> links;
    for(const Link &l : LinksOf(w)) {
        links.push_back(Object()
            .Add("row", Number(l.row)).Add("col", Number(l.col))
            .Add("text", Quote(l.text)).Add("n", Number(l.n))
            .Add("id", Quote(l.id))
            .Done());
    }
    std::string edit = "null";
    if(w->editControl.shown) {
        Object o;
        o.Add("row", Number(w->editControl.halfRow / 2))
         .Add("col", Number(w->editControl.col))
         .Add("value", Quote(w->editControl.value));
        // With a colour picker, the colour it's at.
        if(w->editControl.colorPicker.show) {
            RgbaColor rgb = w->editControl.colorPicker.rgb;
            o.Add("colour", Quote(ssprintf("#%02x%02x%02x", rgb.red, rgb.green, rgb.blue)));
        }
        edit = o.Done();
    }
    return Object()
        .Add("window", Quote(name))
        .Add("rows", Array(rows))
        .Add("links", Array(links))
        .Add("edit", edit)
        .Done();
}

bool WindowArg(const Args &args, size_t i, std::string *name, std::string *why) {
    *name = (i < args.size()) ? args[i] : "property";
    if(!WindowNamed(*name)) {
        *why = "the window is property or motion, not '" + *name + "'";
        return false;
    }
    // Hidden, it isn't shown again, so what it showed last may be gone.
    if(*name == "motion" && SS.MW.window && !SS.MW.window->IsVisible()) {
        *why = "the motion window is hidden; what it showed last may be gone";
        return false;
    }
    return true;
}

std::string WindowIfShown(const std::string &name) {
    if(name == "motion" && SS.MW.window && !SS.MW.window->IsVisible()) return "null";
    return Window(name);
}

// Shown again, as after the user's click in it.
void ShowAgain(TextGridWindow *w) {
    if(w == &SS.TW) {
        SS.TW.Show();
    } else {
        SS.MW.Show();
    }
    SS.GW.Invalidate();
    SS.Refresh();
}

bool VerbTextWindow(const Args &args, std::string *result, std::string *why) {
    std::string name;
    if(!WindowArg(args, 0, &name, why)) return false;
    *result = Window(name);
    return true;
}

// What a link's id says it does, without what to: activate-group, of
// activate-group:2.
static std::string IdName(const std::string &id) {
    return id.substr(0, id.find_first_of(".:#"));
}

// The ids of the links that are nearest one that isn't there: those that do
// the same, to something else; or else those named with the first word of
// its name.
static std::string NearIds(const std::vector<Link> &links, const std::string &id) {
    std::string name = IdName(id);
    std::string word = name.substr(0, name.find('-'));
    std::vector<std::string> near;
    for(bool same : { true, false }) {
        for(const Link &l : links) {
            std::string other = IdName(l.id);
            if(same ? (other == name)
                    : (!word.empty() && ("-" + other + "-").find("-" + word + "-") !=
                                            std::string::npos)) {
                near.push_back(l.id);
            }
        }
        if(!near.empty()) break;
    }
    std::string said;
    for(size_t i = 0; i < near.size() && i < 10; i++) said += (i ? ", " : "") + near[i];
    if(near.size() > 10) said += ssprintf(", and %d more", (int)near.size() - 10);
    return said;
}

// The link a tool means, in the window it names: <text> [<n>], id:<id>, or
// @<row>:<col>.
static bool LinkArg(const Args &args, const char *usage, std::string *name, Link *found,
                    std::string *why) {
    if(args.size() < 2 || !WindowArg(args, 0, name, why)) {
        if(why->empty()) *why = usage;
        return false;
    }
    std::vector<Link> links = LinksOf(WindowNamed(*name));
    int row, col;
    if(sscanf(args[1].c_str(), "@%d:%d", &row, &col) == 2) {
        for(const Link &l : links) {
            if(l.row == row && col >= l.col && col < l.end) {
                *found = l;
                return true;
            }
        }
        *why = ssprintf("there's no link at row %d, column %d", row, col);
        return false;
    }
    if(args[1].compare(0, 3, "id:") == 0) {
        std::string id = args[1].substr(3);
        if(args.size() > 2) {
            *why = usage;
            return false;
        }
        for(const Link &l : links) {
            if(l.id != id) continue;
            *found = l;
            return true;
        }
        std::string near = NearIds(links, id);
        *why = "there's no link id:" + id + " in the " + *name + " window; " +
               (near.empty() ? "see textwindow" : "there's " + near);
        return false;
    }
    int n = (args.size() > 2) ? atoi(args[2].c_str()) : 1;
    int count = 0;
    for(const Link &l : links) {
        if(l.text != args[1]) continue;
        count++;
        if(l.n == n) *found = l;
    }
    if(count == 0) {
        *why = "there's no link '" + args[1] + "' in the " + *name + " window; see textwindow";
        return false;
    }
    if(found->text != args[1]) {
        *why = ssprintf("there are %d links '%s', not %d", count, args[1].c_str(), n);
        return false;
    }
    return true;
}

bool VerbClick(const Args &args, std::string *result, std::string *why) {
    std::string name;
    Link clicked = {};
    if(!LinkArg(args, "click <window> <text> [<n>], click <window> id:<id>, or "
                "click <window> @<row>:<col>",
                &name, &clicked, why)) {
        return false;
    }
    TextGridWindow *w = WindowNamed(name);
    // Any edit box open closed first, as Esc would, rather than by this
    // click, as a click would; and the mouse over the link, where an edit
    // box it opens is put.
    CloseEditBoxes();
    w->hoveredRow = clicked.row;
    w->hoveredCol = clicked.col;
    const auto &m = w->meta[clicked.row][clicked.col];
    TextGridWindow::LinkFunction *f = m.f;
    int link = m.link;
    uint32_t data = m.data;
    // What changes the user's settings left to them, as config set leaves it.
    if(ChangesUsersSettings(LinkId(link, data, f)) && SettingsLeftToUser(why)) return false;
    // A style's units changed, by what it's drawn at, at the view's zoom:
    // the zoom said, for a sandbox's journal to do it at, whatever the zoom
    // where it's done again.
    const std::string units = "change-style-yes-no.";
    bool zoomed = clicked.id.compare(0, units.size(), units) == 0 &&
                  clicked.id.size() > units.size() &&
                  strchr("wWgG", clicked.id[units.size()]) != NULL;
    double scale = SS.GW.scale;
    f(link, data);
    ShowAgain(w);
    Object said;
    said.Add("text", Quote(clicked.text)).Add("n", Number(clicked.n))
        .Add("id", Quote(clicked.id))
        .Add("row", Number(clicked.row)).Add("col", Number(clicked.col));
    if(zoomed) said.Add("scale", ssprintf("%.17g", scale));
    *result = Object()
        .Add("clicked", said.Done())
        .Add("textwindow", Window(name))
        .Done();
    return true;
}

// A colour, as it's typed into a box with a colour picker: #rrggbb, or three
// numbers from 0 to 255, given as one argument or three; as what the box
// takes, three from 0 to 1, with commas, which is left as it is.
static bool ColourTyped(const Args &args, std::string *text, std::string *why) {
    std::string typed;
    for(size_t i = 1; i < args.size(); i++) typed += (i > 1 ? " " : "") + args[i];
    bool commas = (typed.find(',') != std::string::npos);
    if(commas && args.size() == 2) {
        *text = typed;
        return true;
    }
    double rgb[3];
    unsigned hex;
    char rest;
    bool isHex = typed.size() == 7 && typed[0] == '#' &&
                 typed.find_first_not_of("0123456789abcdefABCDEF", 1) == std::string::npos &&
                 sscanf(typed.c_str() + 1, "%x", &hex) == 1;
    if(isHex) {
        rgb[0] = (hex >> 16) & 0xff;
        rgb[1] = (hex >> 8) & 0xff;
        rgb[2] = hex & 0xff;
    } else if(commas ||
              sscanf(typed.c_str(), "%lf %lf %lf %c", &rgb[0], &rgb[1], &rgb[2], &rest) != 3 ||
              !(rgb[0] >= 0 && rgb[0] <= 255 && rgb[1] >= 0 && rgb[1] <= 255 &&
                rgb[2] >= 0 && rgb[2] <= 255)) {
        *why = "a colour is #rrggbb, or r g b, each from 0 to 255";
        return false;
    }
    *text = ssprintf("%.6f, %.6f, %.6f", rgb[0] / 255, rgb[1] / 255, rgb[2] / 255);
    return true;
}

bool VerbType(const Args &args, std::string *result, std::string *why) {
    // The box on the sketch, for a dimension's value.
    if(args.size() == 2 && args[0] == "sketch") {
        if(SketchEditing() == "null") {
            *why = "there's no edit box open on the sketch; one opens for a dimension "
                   "that's just been made, or that's double-clicked";
            return false;
        }
        hConstraint hc = SS.GW.constraintBeingEdited;
        SS.GW.EditControlDone(args[1]);
        SS.Refresh();
        std::string json;
        if(Constraint *c = SK.constraint.FindByIdNoOops(hc)) json = Describe(c);
        *result = Object()
            .Add("editing", SketchEditing())
            .Add("constraint", json.empty() ? "null" : json)
            .Done();
        return true;
    }
    std::string name;
    if(args.size() < 2 || !WindowArg(args, 0, &name, why)) {
        if(why->empty()) *why = "type <window> <text>";
        return false;
    }
    TextGridWindow *w = WindowNamed(name);
    if(!w->editControl.shown) {
        *why = "there's no edit box open in the " + name + " window; click a link that opens one";
        return false;
    }
    if(w == &SS.TW && UsersSetting(SS.TW.edit.meaning) && SettingsLeftToUser(why)) {
        return false;
    }
    std::string text = args[1];
    if(w->editControl.colorPicker.show) {
        if(!ColourTyped(args, &text, why)) return false;
    } else if(args.size() != 2) {
        *why = "type <window> <text>";
        return false;
    }
    // As when Enter is pressed in it.
    if(w == &SS.TW) {
        SS.TW.EditControlDone(text);
    } else {
        SS.MW.EditControlDone(text);
    }
    ShowAgain(w);
    *result = Window(name);
    return true;
}

bool VerbHome(const Args &, std::string *result, std::string *) {
    SS.GW.ClearSuper();
    SS.TW.HideEditControl();
    SS.MW.HideEditControl();
    SS.TW.ClearSuper();
    SS.MW.tab = MotionWindow::TAB_TIMING;
    SS.ScheduleShowTW();
    SS.MW.Show();
    SS.GW.Invalidate();
    SS.Refresh();
    *result = Window("property");
    return true;
}

// What's answered to the dialogs of the request after this one, in order.
std::vector<std::string> answersNext;

bool VerbAnswerNext(const Args &args, std::string *result, std::string *why) {
    std::vector<std::string> answers;
    std::vector<std::string> said;
    for(size_t i = 0; i < args.size(); i++) {
        const std::string &a = args[i];
        if(a == "yes" || a == "no" || a == "ok" || a == "cancel") {
            answers.push_back(a);
            said.push_back(Quote(a));
        } else if(a == "file" && i + 1 < args.size()) {
            // To be written over, if it's there, only if it's said to be.
            std::string path = Plain(AbsolutePath(args[++i]));
            bool overwrite = i + 1 < args.size() && args[i + 1] == "overwrite";
            if(overwrite) i++;
            answers.push_back((overwrite ? "file-overwrite:" : "file:") + path);
            said.push_back(Quote("file " + path + (overwrite ? " overwrite" : "")));
        } else {
            answers.clear();
        }
        if(answers.empty()) break;
    }
    if(answers.empty()) {
        *why = "answer-next yes, no, ok, cancel or file <path> [overwrite], as many as "
               "there'll be dialogs, in order";
        return false;
    }
    answersNext = answers;
    *result = Array(said);
    return true;
}

bool VerbHover(const Args &args, std::string *result, std::string *why) {
    std::string name;
    Link hovered = {};
    if(!LinkArg(args, "hover <window> <text> [<n>], hover <window> id:<id>, or "
                "hover <window> @<row>:<col>",
                &name, &hovered, why)) {
        return false;
    }
    TextGridWindow *w = WindowNamed(name);
    // While an edit box is open, the mouse does nothing over the window.
    if(w->editControl.shown || (w == &SS.TW && SketchEditing() != "null")) {
        *why = "an edit box is open, and till it's closed the mouse does nothing over the " +
               name + " window";
        return false;
    }
    // As the mouse moved over it: the link underlined, and what's hovered in
    // the sketch what the link shows there, or nothing.
    GraphicsWindow::Selection was = SS.GW.hover;
    SS.GW.hover.Clear();
    w->hoveredRow = hovered.row;
    w->hoveredCol = hovered.col;
    const auto &m = w->meta[hovered.row][hovered.col];
    if(m.h) m.h(m.link, m.data);
    std::string tip = "null";
    if(w == &SS.MW) {
        const MotionWindow::Tip *at = SS.MW.TipAt(hovered.row, hovered.col);
        SS.MW.shownTip = at ? at->text : "";
        if(at) tip = Quote(at->text);
    } else {
        SS.TW.ShowTipAt(hovered.row, hovered.col);
        const TextWindow::Tip *at = SS.TW.TipAt(hovered.row, hovered.col);
        if(at && !at->text.empty()) tip = Quote(at->text);
    }
    if(!was.Equals(&SS.GW.hover)) SS.GW.Invalidate();
    *result = Object()
        .Add("hovered", Object()
            .Add("text", Quote(hovered.text)).Add("n", Number(hovered.n))
            .Add("id", Quote(hovered.id))
            .Add("row", Number(hovered.row)).Add("col", Number(hovered.col))
            .Done())
        .Add("hover", Item(SS.GW.hover))
        .Add("tip", tip)
        .Add("textwindow", Window(name))
        .Done();
    return true;
}

bool VerbTips(const Args &args, std::string *result, std::string *why) {
    std::string name;
    if(args.size() > 1 || !WindowArg(args, 0, &name, why)) {
        if(why->empty()) *why = "tips <window>";
        return false;
    }
    std::vector<std::string> tips;
    if(name == "motion") {
        for(const MotionWindow::Tip &t : SS.MW.tips) {
            tips.push_back(Object()
                .Add("row", Number(t.row)).Add("col0", Number(t.col0))
                .Add("col1", Number(t.col1)).Add("text", Quote(t.text))
                .Done());
        }
    } else {
        for(const TextWindow::Tip &t : SS.TW.tips) {
            tips.push_back(Object()
                .Add("row", Number(t.row)).Add("col0", Number(t.col0))
                .Add("col1", Number(t.col1)).Add("text", Quote(t.text))
                .Done());
        }
    }
    *result = Array(tips);
    return true;
}

bool VerbScrub(const Args &args, std::string *result, std::string *why) {
    char *end = NULL;
    double t = args.size() == 1 ? strtod(args[0].c_str(), &end) : 0;
    if(args.size() != 1 || end == args[0].c_str() || *end != '\0' || !std::isfinite(t)) {
        *why = "scrub <seconds>";
        return false;
    }
    MotionWindow &mw = SS.MW;
    Group *g = SK.group.FindByIdNoOops(mw.group);
    if((mw.window && !mw.window->IsVisible()) || mw.tab != MotionWindow::TAB_TIMING ||
       mw.plots.empty() || !(mw.totalTime > 0) || !g || !g->PoseModeActive()) {
        *why = "the motion window shows no timing plots to drag along: they're on its timing "
               "tab, for the active group in pose mode, once its moves are timed";
        return false;
    }
    // Any edit box open closed first, as Esc would, rather than by the press,
    // which would do only that. Then pressed on the plots where they start, at
    // the first pose, and dragged along them to the time, as the user would,
    // which remembers it to undo, and stops it playing.
    CloseEditBoxes();
    if(SS.posePlay.playing) SS.StopPosePlay();
    mw.scrubbing   = true;
    mw.scrubRemembered = false;
    mw.scrubColumn = MotionWindow::VALUE;
    const int steps = 20;
    for(int i = 0; i <= steps; i++) mw.ScrubTo(t * i / steps);
    mw.scrubbing = false;
    ShowAgain(&SS.MW);
    *result = Window("motion");
    return true;
}

static std::string IconsShown() {
    std::vector<std::string> icons;
    for(const Icon &icon : Icons()) {
        Object o;
        o.Add("name", Quote(icon.name)).Add("on", Boolean(icon.on));
        if(!icon.state.empty()) o.Add("state", Quote(icon.state));
        icons.push_back(o.Add("tip", Quote(icon.tip)).Done());
    }
    return Array(icons);
}

bool VerbIcons(const Args &args, std::string *result, std::string *why) {
    if(!args.empty()) {
        *why = "icons";
        return false;
    }
    *result = IconsShown();
    return true;
}

bool VerbClickIcon(const Args &args, std::string *result, std::string *why) {
    std::vector<Icon> icons = Icons();
    if(args.size() != 1 ||
       std::none_of(icons.begin(), icons.end(),
                    [&](const Icon &icon) { return icon.name == args[0]; })) {
        *why = "click-icon <name>, one of:";
        for(const Icon &icon : icons) *why += " " + icon.name;
        return false;
    }
    // Any edit box open closed first, as Esc would, rather than by this
    // click, as a click would.
    CloseEditBoxes();
    ClickIcon(args[0]);
    ShowAgain(&SS.TW);
    *result = Object()
        .Add("clicked", Quote(args[0]))
        .Add("icons", IconsShown())
        .Done();
    return true;
}

const Verb windowsList[] = {
    { "textwindow",      false, false, VerbTextWindow },
    { "click",           true,  false, VerbClick },
    { "type",            true,  false, VerbType },
    { "home",            true,  false, VerbHome },
    { "answer-next",     false, false, VerbAnswerNext },
    { "hover",           true,  false, VerbHover },
    { "tips",            false, false, VerbTips },
    { "scrub",           true,  false, VerbScrub },
    { "icons",           false, false, VerbIcons },
    { "click-icon",      true,  false, VerbClickIcon },
};
const Verbs windowsVerbs = { windowsList, sizeof(windowsList) / sizeof(windowsList[0]) };

}
}
