//-----------------------------------------------------------------------------
// The motion tools: for the active group's moves, what the motion window,
// which is about how they go in time, has no room for. The dimensions watched
// through the moves, with the least and the most that each is in them, and
// where; what the tools have drawn over the sketch, shown or hidden; and
// exporting the moves.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

static const int NAME_COLS = 26, VALUE_COLS = 16;

// Padding, after what's in a column, to the next one: at least a space.
static std::string Pad(const std::string &str, int cols) {
    return SS.TB.PadToColumns(str + " ", cols).substr(str.size());
}

// A dimension's value, in its units.
static std::string ValueOf(const Constraint *c, double v) {
    if(c->type == Constraint::Type::ANGLE) return SS.DegreeToString(v) + "°";
    if(c->ValueIsDistance()) return SS.MmToString(v, /*editable=*/true) + " " + SS.UnitName();
    return ssprintf("%.4g", v);
}

void ToolboxWindow::Init() {
    if(!window) {
        window = Platform::CreateWindow(Platform::Window::Kind::TOOL, SS.GW.window);
        if(window) {
            canvas = CreateRenderer();

            using namespace std::placeholders;
            window->onClose = []() {
                SS.TB.HideEditControl();
                SS.GW.showToolbox = false;
                SS.GW.EnsureValidActives();
            };
            window->onMouseEvent = [this](Platform::MouseEvent event) {
                using Platform::MouseEvent;

                if(event.type == MouseEvent::Type::PRESS ||
                   event.type == MouseEvent::Type::DBL_PRESS ||
                   event.type == MouseEvent::Type::MOTION) {
                    bool isClick  = (event.type != MouseEvent::Type::MOTION);
                    bool leftDown = (event.button == MouseEvent::Button::LEFT);
                    this->MouseEvent(isClick, leftDown, event.x, event.y);
                    return true;
                } else if(event.type == MouseEvent::Type::LEAVE) {
                    MouseLeave();
                    return true;
                } else if(event.type == MouseEvent::Type::SCROLL_VERT) {
                    if(event.scrollDelta == 0) {
                        return true;
                    }
                    if(fabs(event.scrollDelta) < 0.2) {
                        event.scrollDelta = (event.scrollDelta > 0) ? 0.2 : -0.2;
                    }
                    double offset = LINE_HEIGHT / 2 * event.scrollDelta;
                    ScrollbarEvent(window->GetScrollbarPosition() - offset);
                }
                return false;
            };
            window->onKeyboardEvent = SS.GW.window->onKeyboardEvent;
            window->onRender = std::bind(&ToolboxWindow::Paint, this);
            window->onEditingDone = std::bind(&ToolboxWindow::EditControlDone, this, _1);
            window->onScrollbarAdjusted = std::bind(&ToolboxWindow::ScrollbarEvent, this, _1);
            window->SetMinContentSize(370, 250);
        }
    }

    MakeColorTable(fgColors, fgColorTable);
    MakeColorTable(bgColors, bgColorTable);
    HideEditControl();
    edit = {};
    scrollPos = 0;
    ClearScreen();
    Show();
}

void ToolboxWindow::Show() {
    // Hidden, it's shown when it's next shown.
    if(window && !window->IsVisible()) return;

    ClearScreen();
    ShowTools();
    Printf(false, "");
    uint64_t print = ShownPrint();
    if(window && print != shownPrint) {
        shownPrint = print;
        Resize();
    }
}

uint64_t ToolboxWindow::ShownPrint() const {
    uint64_t h = 1469598103934665603ull;
    auto bytes = [&](const void *p, size_t n) {
        const unsigned char *c = (const unsigned char *)p;
        for(size_t i = 0; i < n; i++) {
            h ^= c[i];
            h *= 1099511628211ull;
        }
    };
    auto add = [&](double v) { bytes(&v, sizeof(v)); };
    add(rows); add(halfRows); add(scrollPos);
    for(int r = 0; r < rows; r++) {
        add(top[r]);
        bytes(text[r], sizeof(text[r]));
        for(int c = 0; c < MAX_COLS; c++) {
            const auto &m = meta[r][c];
            add(m.fg); add(m.bg); add(m.bgRgb.ToPackedInt()); add(m.link); add(m.data);
            add((double)(uintptr_t)m.f); add((double)(uintptr_t)m.h);
        }
    }
    return h;
}

void ToolboxWindow::ShowTools() {
    Group *g = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    group = g ? g->h : hGroup{};
    Printf(false, "");
    if(!g || g->PoseCount() < 2 || !g->PoseModeActive()) {
        Printf(false, "%Ft motion tools%E");
        Printf(false, "   %Fg(for the active group, in pose mode, once it has two poses or "
                      "more)%E");
    } else {
        hGroup hg = g->h;
        Printf(false, "%Ft motion tools%E for %s", g->DescriptionString().c_str());

        // The dimensions watched, and what each does through the moves.
        Printf(true, "%Ft watched%E   %Fl%Ll%f[watch selected]%E   "
                     "%Fl%Ll%f[measure clearance between the two selected]%E",
               &ScreenWatchSelected, &ScreenClearanceSelected);
        const auto &tm = SS.poseTiming;
        bool timed = (tm.group == hg && tm.steps > 0);
        int shown = 0;
        for(const Constraint &c : SK.constraint) {
            if(c.group == hg && c.watched && c.CanBeWatched()) shown++;
        }
        if(shown == 0) {
            Printf(false, "   %Fg(none: select dimensions and watch them, or measure the "
                          "clearance between two things)%E");
        } else {
            std::string header = "   " + PadToColumns("dimension", NAME_COLS) +
                                 PadToColumns("now", VALUE_COLS) +
                                 PadToColumns("least in the moves", VALUE_COLS + 10) +
                                 "most";
            Printf(false, "%Fg%s%E", header.c_str());
        }
        shown = 0;
        for(const Constraint &c : SK.constraint) {
            if(c.group != hg || !c.watched || !c.CanBeWatched()) continue;
            std::string name = c.DescriptionString();
            double now = c.MeasuredValue();
            std::string least, most;
            bool past = false;
            size_t i = std::find(tm.dims.begin(), tm.dims.end(), c.h) - tm.dims.begin();
            if(timed && i < tm.dims.size() && i < tm.values.size()) {
                double lo = VERY_POSITIVE, hi = VERY_NEGATIVE;
                int loAt = -1, hiAt = -1;
                const std::vector<double> &y = tm.values[i];
                for(int k = 0; k < (int)y.size(); k++) {
                    if(!std::isfinite(y[k])) continue;
                    if(y[k] < lo) { lo = y[k]; loAt = k; }
                    if(y[k] > hi) { hi = y[k]; hiAt = k; }
                    if(!c.LimitsAllow(y[k])) past = true;
                }
                if(loAt >= 0) {
                    double tLo = SS.PoseTimeAtS(hg, (double)loAt / tm.steps),
                           tHi = SS.PoseTimeAtS(hg, (double)hiAt / tm.steps);
                    least = ValueOf(&c, lo) + ssprintf(" at %.3g s", tLo);
                    most = ValueOf(&c, hi) + ssprintf(" at %.3g s", tHi);
                }
            }
            std::string nowText = ValueOf(&c, now);
            Printf(false, "%Bp   %s%s%Fd%s%E%s%Fp%s%E%s%Fp%s%E   %Fl%Ll%D%f[unwatch]%E",
                   (shown & 1) ? 'd' : 'a',
                   name.c_str(), Pad(name, NAME_COLS).c_str(),
                   nowText.c_str(), Pad(nowText, VALUE_COLS).c_str(),
                   past ? (int)'x' : (int)'s', least.empty() ? "-" : least.c_str(),
                   Pad(least.empty() ? "-" : least, VALUE_COLS + 10).c_str(),
                   past ? (int)'x' : (int)'s', most.empty() ? "-" : most.c_str(),
                   c.h.v, &ScreenUnwatch);
            shown++;
        }

        // Exporting what the moves do.
        Printf(true, "%Ft export%E   %Fl%Ll%D%f[table and plots]%E",
               hg.v, &MotionWindow::ScreenExport);
    }

    // What the tools have drawn over the sketch.
    if(!SS.GW.overlays.empty()) {
        Printf(true, "%Ft drawn over the sketch%E");
        for(size_t i = 0; i < SS.GW.overlays.size(); i++) {
            const GraphicsWindow::Overlay &o = SS.GW.overlays[i];
            Printf(false, "%Bp   %Fl%Ll%D%f%s%E %s   %Fl%Ll%D%f[remove]%E",
                   (i & 1) ? 'd' : 'a', (uint32_t)i, &ScreenShowOverlay,
                   o.shown ? CHECK_TRUE : CHECK_FALSE, o.name.c_str(),
                   (uint32_t)i, &ScreenRemoveOverlay);
        }
    }
}

// Watching the dimensions selected, that can be.
void ToolboxWindow::ScreenWatchSelected(int link, uint32_t v) {
    SS.GW.GroupSelection();
    std::vector<hConstraint> chosen;
    for(hConstraint hc : SS.GW.gs.constraint) {
        Constraint *c = SK.constraint.FindByIdNoOops(hc);
        if(c && c->CanBeWatched() && !c->watched) chosen.push_back(hc);
    }
    if(chosen.empty()) {
        Error(_("Select the dimensions to watch through the moves first."));
        return;
    }
    SS.UndoRemember();
    for(hConstraint hc : chosen) {
        Constraint *c = SK.GetConstraint(hc);
        c->watched = 1;
        SS.MarkGroupDirty(c->group);
    }
    SS.GW.ClearSelection();
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
}

// A clearance between the two selected, watched.
void ToolboxWindow::ScreenClearanceSelected(int link, uint32_t v) {
    hConstraint last = {};
    for(const Constraint &c : SK.constraint) last.v = max(last.v, c.h.v);
    Constraint::MenuConstrain(Command::CLEARANCE);
    Constraint *made = NULL;
    for(Constraint &c : SK.constraint) {
        if(c.h.v > last.v && c.type == Constraint::Type::CLEARANCE) made = &c;
    }
    if(!made) return;
    made->watched = 1;
    SS.MarkGroupDirty(made->group);
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
}

void ToolboxWindow::ScreenUnwatch(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) return;
    SS.UndoRemember();
    c = SK.GetConstraint(hConstraint{ v });
    c->watched = 0;
    SS.MarkGroupDirty(c->group);
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
}

void ToolboxWindow::ScreenShowOverlay(int link, uint32_t v) {
    if(v >= SS.GW.overlays.size()) return;
    const GraphicsWindow::Overlay &o = SS.GW.overlays[v];
    SS.GW.ShowOverlay(o.name, !o.shown);
}

void ToolboxWindow::ScreenRemoveOverlay(int link, uint32_t v) {
    if(v >= SS.GW.overlays.size()) return;
    std::string name = SS.GW.overlays[v].name;
    SS.GW.RemoveOverlay(name);
}

void ToolboxWindow::Paint() {
    UiCanvas uiCanvas;
    double width, height;
    if(!StartPaint(&uiCanvas, &width, &height)) return;
    PaintText(&uiCanvas, width);
    FinishPaint();
}

void ToolboxWindow::MouseEvent(bool isClick, bool leftDown, double x, double y) {
    using Platform::Window;

    if(window && window->IsEditorVisible()) {
        if(isClick) HideEditControl();
        return;
    }

    int prevHoveredRow = hoveredRow,
        prevHoveredCol = hoveredCol;
    hoveredRow = 0;
    hoveredCol = 0;

    int r, c;
    if(RowColAt(x, y, &r, &c)) {
        hoveredRow = r;
        hoveredCol = c;
        const auto &item = meta[r][c];
        if(isClick) {
            if(item.link && item.f) {
                (item.f)(item.link, item.data);
                Show();
                SS.GW.Invalidate();
            }
        } else {
            if(window) {
                window->SetCursor(item.link ? Window::Cursor::HAND : Window::Cursor::POINTER);
            }
            if(item.h) (item.h)(item.link, item.data);
        }
    }

    if(prevHoveredRow != hoveredRow || prevHoveredCol != hoveredCol) {
        if(window) window->Invalidate();
    }
}

void ToolboxWindow::MouseLeave() {
    hoveredRow = 0;
    hoveredCol = 0;
    if(window) window->Invalidate();
}

// Edit a value in the row clicked on, at a column, or as near it as leaves
// room to type in the window.
void ToolboxWindow::EditAt(int col, const std::string &str) {
    if(window) {
        double width, height;
        window->GetContentSize(&width, &height);
        col = max(3, min(col, (int)((width - LEFT_MARGIN) / CHAR_WIDTH_) - 16));
    }
    ShowEditControl(col, str);
}

void ToolboxWindow::EditControlDone(std::string s) {
    switch(edit.meaning) {
        default:
            break;
    }
    HideEditControl();
    edit.meaning = TextWindow::Edit::NOTHING;
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
    SS.GW.Invalidate();
}

} // namespace SolveSpace
