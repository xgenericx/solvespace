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

// A link, as it's shown: a run of the cells of a row that do the same.
struct Link {
    int         row, col, end, n;
    std::string text;
};

std::vector<Link> LinksOf(TextGridWindow *w) {
    std::vector<Link> links;
    std::map<std::string, int> seen;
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
            if(!text.empty()) links.push_back({ r, c, end, ++seen[text], text });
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
            .Done());
    }
    std::string edit = "null";
    if(w->editControl.shown) {
        edit = Object()
            .Add("row", Number(w->editControl.halfRow / 2))
            .Add("col", Number(w->editControl.col))
            .Add("value", Quote(w->editControl.value))
            .Done();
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
    if(WindowNamed(*name)) return true;
    *why = "the window is property or motion, not '" + *name + "'";
    return false;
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

bool VerbClick(const Args &args, std::string *result, std::string *why) {
    std::string name;
    if(args.size() < 2 || !WindowArg(args, 0, &name, why)) {
        if(why->empty()) *why = "click <window> <text> [<n>], or click <window> @<row>:<col>";
        return false;
    }
    TextGridWindow *w = WindowNamed(name);
    std::vector<Link> links = LinksOf(w);
    const Link *found = NULL;
    int row, col;
    if(sscanf(args[1].c_str(), "@%d:%d", &row, &col) == 2) {
        for(const Link &l : links) {
            if(l.row == row && col >= l.col && col < l.end) found = &l;
        }
        if(!found) {
            *why = ssprintf("there's no link at row %d, column %d", row, col);
            return false;
        }
    } else {
        int n = (args.size() > 2) ? atoi(args[2].c_str()) : 1;
        int count = 0;
        for(const Link &l : links) {
            if(l.text != args[1]) continue;
            count++;
            if(l.n == n) found = &l;
        }
        if(!found) {
            *why = (count == 0)
                ? "there's no link '" + args[1] + "' in the " + name + " window; see textwindow"
                : ssprintf("there are %d links '%s', not %d", count, args[1].c_str(), n);
            return false;
        }
    }
    Link clicked = *found;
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
    f(link, data);
    ShowAgain(w);
    *result = Object()
        .Add("clicked", Object()
            .Add("text", Quote(clicked.text)).Add("n", Number(clicked.n))
            .Add("row", Number(clicked.row)).Add("col", Number(clicked.col))
            .Done())
        .Add("textwindow", Window(name))
        .Done();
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
    if(args.size() != 2 || !WindowArg(args, 0, &name, why)) {
        if(why->empty()) *why = "type <window> <text>";
        return false;
    }
    TextGridWindow *w = WindowNamed(name);
    if(!w->editControl.shown) {
        *why = "there's no edit box open in the " + name + " window; click a link that opens one";
        return false;
    }
    // As when Enter is pressed in it.
    if(w == &SS.TW) {
        SS.TW.EditControlDone(args[1]);
    } else {
        SS.MW.EditControlDone(args[1]);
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
            std::string path = Plain(AbsolutePath(args[++i]));
            answers.push_back("file:" + path);
            said.push_back(Quote("file " + path));
        } else {
            answers.clear();
        }
        if(answers.empty()) break;
    }
    if(answers.empty()) {
        *why = "answer-next yes, no, ok, cancel or file <path>, as many as there'll be "
               "dialogs, in order";
        return false;
    }
    answersNext = answers;
    *result = Array(said);
    return true;
}

const Verb windowsList[] = {
    { "textwindow",      false, false, VerbTextWindow },
    { "click",           true,  false, VerbClick },
    { "type",            true,  false, VerbType },
    { "home",            true,  false, VerbHome },
    { "answer-next",     false, false, VerbAnswerNext },
};
const Verbs windowsVerbs = { windowsList, sizeof(windowsList) / sizeof(windowsList[0]) };

}
}
