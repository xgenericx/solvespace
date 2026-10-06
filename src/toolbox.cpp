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

// A time, in seconds, short; what's no time at all but for rounding, as 0.
static std::string Seconds(double t) {
    if(fabs(t) < 1e-9) t = 0;
    return ssprintf("%.3g s", t);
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
        // Nothing to show yet; but how to begin.
        Printf(false, "%Ft motion tools%E  %Fg(for the moves between the poses of the active "
                      "group)%E  %Fl%Ll%f[guide]%E", &ScreenGuide);
        Printf(true, "   to begin, in the group of the mechanism:");
        Printf(false, "   1. set its dimensions for the first pose, and teach it: "
                      "%FlAnalyze > Teach New Pose%E");
        Printf(false, "   2. set them for the next pose, and teach that; and so on, for two "
                      "or more");
        Printf(false, "   3. turn on pose mode: %FlAnalyze > Toggle Pose Mode%E");
        Printf(false, "   4. select a point, and preview its path: "
                      "%FlAnalyze > Preview Pose Paths%E");
        if(g && g->PoseCount() >= 2 && !g->poseMode) {
            Printf(true, "   %Fg(this group has %d poses: turn on pose mode)%E", g->PoseCount());
        } else if(g && g->PoseCount() < 2) {
            Printf(true, "   %Fg(this group has %d pose%s so far)%E", g->PoseCount(),
                   g->PoseCount() == 1 ? "" : "s");
        }
    } else {
        hGroup hg = g->h;
        Printf(false, "%Ft motion tools%E for %s   %Fl%Ll%f[guide]%E",
               g->DescriptionString().c_str(), &ScreenGuide);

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
            // Each in red if it's past a limit.
            bool pastLo = false, pastHi = false;
            size_t i = std::find(tm.dims.begin(), tm.dims.end(), c.h) - tm.dims.begin();
            if(timed && i < tm.dims.size() && i < tm.values.size()) {
                double lo = VERY_POSITIVE, hi = VERY_NEGATIVE;
                int loAt = -1, hiAt = -1;
                const std::vector<double> &y = tm.values[i];
                for(int k = 0; k < (int)y.size(); k++) {
                    if(!std::isfinite(y[k])) continue;
                    if(y[k] < lo) { lo = y[k]; loAt = k; }
                    if(y[k] > hi) { hi = y[k]; hiAt = k; }
                }
                if(loAt >= 0) {
                    pastLo = !c.LimitsAllow(lo);
                    pastHi = !c.LimitsAllow(hi);
                    double tLo = SS.PoseTimeAtS(hg, (double)loAt / tm.steps),
                           tHi = SS.PoseTimeAtS(hg, (double)hiAt / tm.steps);
                    least = ValueOf(&c, lo) + " at " + Seconds(tLo);
                    most = ValueOf(&c, hi) + " at " + Seconds(tHi);
                }
            }
            std::string nowText = ValueOf(&c, now);
            Printf(false, "%Bp   %s%s%Fd%s%E%s%Fp%s%E%s%Fp%s%E   %Fl%Ll%D%f[unwatch]%E",
                   (shown & 1) ? 'd' : 'a',
                   name.c_str(), Pad(name, NAME_COLS).c_str(),
                   nowText.c_str(), Pad(nowText, VALUE_COLS).c_str(),
                   pastLo ? (int)'x' : (int)'s', least.empty() ? "-" : least.c_str(),
                   Pad(least.empty() ? "-" : least, VALUE_COLS + 10).c_str(),
                   pastHi ? (int)'x' : (int)'s', most.empty() ? "-" : most.c_str(),
                   c.h.v, &ScreenUnwatch);
            shown++;
        }

        ShowDesign(hg);
        ShowMoves(hg);
        ShowChecks(hg);
        ShowSweepGap(hg);

        // Exporting what the moves do; and the paths, as geometry.
        Printf(true, "%Ft export%E   %Fl%Ll%D%f[table and plots]%E   "
                     "%Fl%Ll%D%f[paths as splines, in a sketch of their own]%E",
               hg.v, &MotionWindow::ScreenExport, hg.v, &ScreenPathsAsSplines);
        std::string every = ssprintf("%.6g s", SS.exportEvery);
        Printf(false, "   for a controller, every %Fl%Ll%f%s%E:  %Fl%Lr%D%f[ROS trajectory]%E  "
                      "%Fl%La%D%f[Arduino header]%E  %Fl%Lu%D%f[URScript]%E  "
                      "%Fl%Lg%D%f[G-code of the path]%E",
               &ScreenChangeExportEvery, every.c_str(), hg.v, &ScreenExportAs,
               hg.v, &ScreenExportAs, hg.v, &ScreenExportAs, hg.v, &ScreenExportAs);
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

// A value typed for a dimension, in its units.
static bool ValueTyped(const Constraint *c, const std::string &s, double *v) {
    Expr *e = Expr::From(s, /*popUpError=*/true);
    if(!e) return false;
    *v = c->ValueIsDistance() ? SS.ExprToMm(e) : e->Eval();
    return std::isfinite(*v);
}

// The design variables, which the tools may vary, each with its value and
// the range it's varied over; and sweeping one of them.
void ToolboxWindow::ShowDesign(hGroup hg) {
    Printf(true, "%Ft design variables%E   %Fl%Ll%f[mark selected]%E", &ScreenMarkSelected);
    std::vector<hConstraint> vars;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && c.designVar && c.CanBeDesignVariable()) vars.push_back(c.h);
    }
    if(vars.empty()) {
        Printf(false, "   %Fg(none: select the dimensions of the mechanism, as its links' "
                      "lengths, to vary)%E");
        // And the sweep, once there is one.
        Printf(true, "%Ft sweep%E  %Fg(mark a design variable above, to try it at several "
                     "values and see the paths each makes)%E");
        return;
    }
    std::string header = "   " + PadToColumns("dimension", NAME_COLS) +
                         PadToColumns("value", VALUE_COLS + 9) + "range";
    Printf(false, "%Fg%s%E", header.c_str());
    for(size_t i = 0; i < vars.size(); i++) {
        Constraint *c = SK.GetConstraint(vars[i]);
        std::string name = c->DescriptionString(), value = ValueOf(c, c->MeasuredValue());
        double lo, hi;
        c->DesignRange(c->MeasuredValue(), &lo, &hi);
        std::string range = ValueOf(c, lo) + " to " + ValueOf(c, hi);
        if(!(c->limits & Constraint::LIMIT_MIN) || !(c->limits & Constraint::LIMIT_MAX)) {
            range += " (no limits)";
        }
        Printf(false, "%Bp   %s%s%Fd%s%E %Fl%Ll%D%f[change]%E%s%s   %Fl%Ll%D%f[unmark]%E",
               (i & 1) ? 'd' : 'a', name.c_str(), Pad(name, NAME_COLS).c_str(),
               value.c_str(), c->h.v, &ScreenChangeDesignValue,
               Pad(value + " [change]", VALUE_COLS + 9).c_str(), range.c_str(),
               c->h.v, &ScreenUnmark);
    }

    // The sweep, of the one chosen, or the first.
    auto &sw = SS.designSweep;
    Constraint *var = SK.constraint.FindByIdNoOops(sw.var);
    if(!var || std::find(vars.begin(), vars.end(), var->h) == vars.end()) {
        var = SK.GetConstraint(vars[0]);
        sw.var = var->h;
        sw.count = 0;
    }
    if(sw.count == 0) {
        var->DesignRange(var->MeasuredValue(), &sw.from, &sw.to);
        sw.count = 5;
    }
    std::string name = var->DescriptionString(), from = ValueOf(var, sw.from),
                to = ValueOf(var, sw.to);
    std::vector<hEntity> points = SS.FollowedPoints(hg);
    bool anyRuns = (sw.group == hg && !sw.runs.empty() && !sw.running);
    Printf(true, "%Ft sweep%E %s %Fl%Ll%f[other]%E from %Fl%Ll%f%s%E to %Fl%Ll%f%s%E, "
                 "%Fl%Ll%f%d%E values   %Fl%Ll%f[%s]%E %Fl%Lc%f%s%E",
           name.c_str(), &ScreenSweepOther, &ScreenSweepFrom, from.c_str(),
           &ScreenSweepTo, to.c_str(), &ScreenSweepCount, sw.count,
           &ScreenSweepRun, sw.running ? "stop" : "run",
           anyRuns ? &ScreenSweepClear : NULL, anyRuns ? "[clear]" : "");
    if(points.empty()) {
        Printf(false, "   %Fg(preview the paths of some points, to see how each value "
                      "would move them)%E");
    } else {
        Printf(false, "   %Fg(the paths of %d point%s, drawn over the sketch, from blue to "
                      "red)%E", (int)points.size(), points.size() == 1 ? "" : "s");
    }
    bool ofThis = (sw.group == hg);
    for(size_t i = 0; ofThis && i < sw.runs.size(); i++) {
        const SolveSpaceUI::DesignSweepRun &run = sw.runs[i];
        RgbaColor color = SolveSpaceUI::SweepColor(i, (size_t)sw.count);
        std::string value = ValueOf(var, run.value);
        std::string how = !run.walked ? "not walked" : !run.solved ? "can't be solved" :
                          run.pastLimit ? "past a limit" : "solved";
        std::string time = run.walked ? ssprintf("%.4g s", run.time) : std::string();
        Printf(false, "   %Bz   %Bd %s%s%Fp%s%E%s%s%s   %Fl%Ll%D%f[apply]%E",
               &color, value.c_str(), Pad(value, VALUE_COLS).c_str(),
               (how == "solved") ? (int)'s' : (int)'x', how.c_str(),
               Pad(how, VALUE_COLS).c_str(), time.c_str(), Pad(time, 10).c_str(),
               (uint32_t)i, &ScreenSweepApply);
    }
    if(ofThis && sw.running) {
        Printf(false, "   %Fg(walking %d of %d)%E", (int)sw.runs.size() + 1, sw.count);
    }
}

// How each move speeds up and slows down, its shape, as in the motion window's
// moves, which has the rest of their timing: a trapezoid, an S-curve, or a cam
// law; and how long it takes, and what set that.
void ToolboxWindow::ShowMoves(hGroup hg) {
    Group *g = SK.GetGroup(hg);
    const auto &tm = SS.poseTiming;
    int n = g->PoseCount();
    Printf(true, "%Ft moves%E  %Fg(click a shape to change it: trapezoid, S-curve, cycloidal, "
                 "harmonic, modified sine, ...)%E");
    bool timed = (tm.group == hg && (int)tm.moves.size() == n - 1);
    int moveCols = 14;
    for(int k = 0; k + 1 < n; k++) moveCols = max(moveCols, (int)g->PoseMoveName(k).size() + 2);
    std::string header = "   " + PadToColumns("move", moveCols) + PadToColumns("shape", 21) +
                         PadToColumns("time", 12) + "set by";
    Printf(false, "%Fg%s%E", header.c_str());
    for(int k = 0; k + 1 < n; k++) {
        int to = k + 1;
        std::string move = g->PoseMoveName(k), shape = g->PoseShapeName(to), time, why;
        if(timed) {
            const SolveSpaceUI::PoseMoveTiming &m = tm.moves[k];
            time = ssprintf("%.4g s", m.time);
            Constraint *by = SK.constraint.FindByIdNoOops(m.limitedBy);
            std::string byName = m.limitedByPoint.v ? std::string("a point's limit")
                               : by ? by->DescriptionString() : std::string("?");
            switch(m.why) {
                case SolveSpaceUI::MOVE_TIME_TYPED:   why = "typed"; break;
                case SolveSpaceUI::MOVE_TIME_DEFAULT: why = "no limits, so a second"; break;
                case SolveSpaceUI::MOVE_TIME_SPEED:   why = "the speed limit of " + byName; break;
                case SolveSpaceUI::MOVE_TIME_ACCEL:   why = "the acceleration limit of " + byName;
                                                      break;
            }
        }
        Printf(false, "%Bp   %s%s%Fl%Ll%D%f%s%E%s%Fd%s%E%s%Fg%s%E", (k & 1) ? 'd' : 'a',
               move.c_str(), Pad(move, moveCols).c_str(),
               TextWindow::PoseLink(hg, to), &ScreenChangeShape, shape.c_str(),
               Pad(shape, 21).c_str(), time.c_str(), Pad(time, 12).c_str(), why.c_str());
    }
}

void ToolboxWindow::ScreenChangeShape(int link, uint32_t v) {
    hGroup hg = TextWindow::PoseLinkGroup(v);
    int i = TextWindow::PoseLinkIndex(v);
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return;
    SS.TB.EditAt(17, g->PoseShapeName(i));
    SS.TB.edit.meaning = TextWindow::Edit::POSE_JERK;
    SS.TB.edit.group = hg;
    SS.TB.edit.i = i;
}

// How near singular each move comes: at a singular position, as of an arm
// reaching straight out, the solve can't tell which way to go, and the joints
// go far for a little of the tip's way, and fast. As the least pivot of the
// Jacobian's factoring against the most, against how that usually is through
// the moves, so whatever the units.
void ToolboxWindow::ShowChecks(hGroup hg) {
    Group *g = SK.GetGroup(hg);
    const auto &walk = SS.poseWalk;
    std::string below = ssprintf("%.3g", walk.singularBelow);
    Printf(true, "%Ft near singular%E below %Fl%Ll%f%s%E of usual",
           &ScreenChangeSingularBelow, walk.singularBelow > 0 ? below.c_str() : "never");
    int n = g->PoseCount();
    if(walk.group != hg || (int)walk.leastCondition.size() != n - 1 ||
       !(walk.usualCondition > 0)) {
        Printf(false, "   %Fg(not walked yet)%E");
        return;
    }
    std::string header = "   " + PadToColumns("move", 14) + PadToColumns("least", 12) + "at";
    Printf(false, "%Fg%s%E", header.c_str());
    for(int m = 0; m + 1 < n; m++) {
        double least = walk.leastCondition[m];
        int at = walk.leastConditionAt[m];
        std::string move = g->PoseMoveName(m),
                    value = std::isfinite(least) ? ssprintf("%.3g", least) : std::string("-"),
                    when = (at >= 0 && SS.poseTiming.steps > 0)
                        ? Seconds(SS.PoseTimeAtS(hg, (double)at / SS.poseTiming.steps))
                        : std::string();
        bool near = SS.PoseNearSingularIn(m);
        Printf(false, "%Bp   %s%s%Fp%s%E%s%s%Fp%s%E", (m & 1) ? 'd' : 'a',
               move.c_str(), Pad(move, 14).c_str(), near ? (int)'m' : (int)'s', value.c_str(),
               Pad(value, 12).c_str(), when.c_str(), (int)'m', near ? "   near singular" : "");
    }
}

// The groups whose sweeps this group's can be measured against: any other
// with lines or curves; first those that move between poses.
static std::vector<hGroup> OtherSweepGroups(hGroup hg) {
    std::vector<hGroup> moving, still;
    for(hGroup other : SK.groupOrder) {
        if(other == hg || other == Group::HGROUP_REFERENCES) continue;
        bool any = false;
        for(const Entity &e : SK.entity) {
            if(e.group != other || e.construction) continue;
            if(e.IsPoint() || e.IsNormal() || e.IsWorkplane() || e.IsFace()) continue;
            any = true;
            break;
        }
        if(!any) continue;
        (SK.GetGroup(other)->PoseModeActive() ? moving : still).push_back(other);
    }
    moving.insert(moving.end(), still.begin(), still.end());
    return moving;
}

// The least gap between the space this group sweeps through its moves and
// another group's, through its own, or as it is if it doesn't move; and the
// gap at the mouse.
void ToolboxWindow::ShowSweepGap(hGroup hg) {
    auto &gap = SS.sweepGap;
    std::vector<hGroup> others = OtherSweepGroups(hg);
    Printf(true, "%Ft clearance between sweeps%E  %Fg(the space this group's moves sweep "
                 "through, against another group's)%E");
    if(others.empty()) {
        Printf(false, "   %Fg(no other group has lines or curves)%E");
        return;
    }
    if(std::find(others.begin(), others.end(), gap.other) == others.end()) gap.other = others[0];
    Group *o = SK.GetGroup(gap.other);
    std::string name = o->DescriptionString();
    bool shown = gap.found && gap.group == hg;
    Printf(false, "   with %s %Fl%Ll%f[other]%E   %Fl%Ll%f[find]%E %Fl%Lc%f%s%E   "
                  "%Fl%Ll%f%s%E the gap under the mouse",
           name.c_str(), &ScreenSweepGapOther, &ScreenSweepGapFind,
           shown ? &ScreenSweepGapClear : NULL, shown ? "[clear]" : "",
           &ScreenSweepGapMouse, gap.underMouse ? CHECK_TRUE : CHECK_FALSE);
    if(!o->PoseModeActive()) {
        Printf(false, "   %Fg(%s isn't in pose mode with two poses or more, so as it is)%E",
               name.c_str());
    }
    if(!gap.found || gap.group != hg || gap.other != o->h) {
        Printf(false, "   %Fg(click find: each group is walked through its moves, and the least "
                      "gap between their sweeps found)%E");
        return;
    }
    auto when = [&](hGroup of, int step, int steps, bool moved) {
        Group *g = SK.GetGroup(of);
        if(!moved || step < 0 || steps <= 0) return std::string("as it is");
        double s = (double)step / steps;
        std::string w = ssprintf("at S %.3f, %s", s,
                                 g->PoseMoveName(g->PoseSegment(s)).c_str());
        if(of == hg) {
            double t = SS.PoseTimeAtS(hg, s);
            if(fabs(t) < 1e-9) t = 0;
            w += ssprintf(", %.3g s", t);
        }
        return w;
    };
    std::string least = SS.MmToString(gap.least, /*editable=*/true) + " " + SS.UnitName();
    bool crossing = gap.least < 1e3 * LENGTH_EPS;
    Printf(false, "   least gap %Fp%s%E%s", crossing ? (int)'x' : (int)'s', least.c_str(),
           crossing ? "  (the sweeps cross)" : "");
    std::string mine = when(hg, gap.atStep, gap.mySteps, gap.myMoved),
                theirs = when(o->h, gap.toStep, gap.theirSteps, gap.theirMoved);
    Printf(false, "     this group %s; %s %s", mine.c_str(), name.c_str(), theirs.c_str());
    if(gap.stale) {
        Printf(false, "   %Fm(the moves have changed since: find it again)%E");
    }
}

void ToolboxWindow::ScreenSweepGapOther(int link, uint32_t v) {
    std::vector<hGroup> others = OtherSweepGroups(SS.GW.activeGroup);
    if(others.empty()) return;
    auto &gap = SS.sweepGap;
    size_t i = std::find(others.begin(), others.end(), gap.other) - others.begin();
    gap.other = others[(i + 1) % others.size()];
}

void ToolboxWindow::ScreenSweepGapFind(int link, uint32_t v) {
    SS.FindSweepGap(SS.sweepGap.other);
}

void ToolboxWindow::ScreenSweepGapClear(int link, uint32_t v) {
    SS.ClearSweepGap();
    SS.GW.Invalidate();
}

void ToolboxWindow::ScreenSweepClear(int link, uint32_t v) {
    SS.ClearDesignSweep();
    SS.GW.Invalidate();
}

void ToolboxWindow::ScreenGuide(int link, uint32_t v) {
    SS.OpenMotionToolsGuide();
}

void ToolboxWindow::ScreenSweepGapMouse(int link, uint32_t v) {
    auto &gap = SS.sweepGap;
    gap.underMouse = !gap.underMouse;
    if(!gap.underMouse) gap.hovering = false;
    // Measured once it's found.
    if(gap.underMouse && !gap.found) SS.FindSweepGap(gap.other);
    SS.GW.Invalidate();
}

void ToolboxWindow::ScreenChangeSingularBelow(int link, uint32_t v) {
    SS.TB.EditAt(20, ssprintf("%.3g", SS.poseWalk.singularBelow));
    SS.TB.edit.meaning = TextWindow::Edit::SINGULAR_BELOW;
}

void ToolboxWindow::ScreenMarkSelected(int link, uint32_t v) {
    SS.GW.GroupSelection();
    std::vector<hConstraint> chosen;
    for(hConstraint hc : SS.GW.gs.constraint) {
        Constraint *c = SK.constraint.FindByIdNoOops(hc);
        if(c && c->CanBeDesignVariable() && !c->designVar) chosen.push_back(hc);
    }
    if(chosen.empty()) {
        Error(_("Select the dimensions of the mechanism to vary first: not those that "
                "only measure, nor those that move it between its poses."));
        return;
    }
    SS.UndoRemember();
    for(hConstraint hc : chosen) SK.GetConstraint(hc)->designVar = 1;
    SS.GW.ClearSelection();
    SS.ScheduleShowTW();
}

void ToolboxWindow::ScreenUnmark(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) return;
    SS.UndoRemember();
    SK.GetConstraint(hConstraint{ v })->designVar = 0;
    SS.ScheduleShowTW();
}

void ToolboxWindow::ScreenChangeDesignValue(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) return;
    double now = c->MeasuredValue();
    SS.TB.EditAt(3 + NAME_COLS, c->ValueIsDistance() ? SS.MmToString(now, /*editable=*/true)
                                                      : ssprintf("%.6g", now));
    SS.TB.edit.meaning = TextWindow::Edit::DESIGN_VALUE;
    SS.TB.edit.constraint = c->h;
}

void ToolboxWindow::ScreenSweepOther(int link, uint32_t v) {
    std::vector<hConstraint> vars;
    for(const Constraint &c : SK.constraint) {
        if(c.group == SS.GW.activeGroup && c.designVar && c.CanBeDesignVariable()) {
            vars.push_back(c.h);
        }
    }
    if(vars.empty()) return;
    auto &sw = SS.designSweep;
    size_t i = std::find(vars.begin(), vars.end(), sw.var) - vars.begin();
    sw.var = vars[(i + 1) % vars.size()];
    sw.count = 0;
}

void ToolboxWindow::ScreenSweepFrom(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(SS.designSweep.var);
    if(!c) return;
    double from = SS.designSweep.from;
    SS.TB.EditAt(10, c->ValueIsDistance() ? SS.MmToString(from, /*editable=*/true)
                                           : ssprintf("%.6g", from));
    SS.TB.edit.meaning = TextWindow::Edit::SWEEP_FROM;
    SS.TB.edit.constraint = c->h;
}

void ToolboxWindow::ScreenSweepTo(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(SS.designSweep.var);
    if(!c) return;
    double to = SS.designSweep.to;
    SS.TB.EditAt(10, c->ValueIsDistance() ? SS.MmToString(to, /*editable=*/true)
                                           : ssprintf("%.6g", to));
    SS.TB.edit.meaning = TextWindow::Edit::SWEEP_TO;
    SS.TB.edit.constraint = c->h;
}

void ToolboxWindow::ScreenSweepCount(int link, uint32_t v) {
    SS.TB.EditAt(10, ssprintf("%d", SS.designSweep.count));
    SS.TB.edit.meaning = TextWindow::Edit::SWEEP_COUNT;
}

void ToolboxWindow::ScreenSweepRun(int link, uint32_t v) {
    auto &sw = SS.designSweep;
    if(sw.running) {
        SS.StopDesignSweep();
        return;
    }
    SS.StartDesignSweep(sw.var, sw.from, sw.to, sw.count);
}

void ToolboxWindow::ScreenSweepApply(int link, uint32_t v) {
    SS.ApplyDesignSweep(v);
}

void ToolboxWindow::ScreenPathsAsSplines(int link, uint32_t v) {
    SS.MakePathsIntoSplines(hGroup{ v });
}

void ToolboxWindow::ScreenChangeExportEvery(int link, uint32_t v) {
    SS.TB.EditAt(24, ssprintf("%.6g", SS.exportEvery));
    SS.TB.edit.meaning = TextWindow::Edit::EXPORT_EVERY;
}

// The moves exported in a format for a controller, to a file chosen.
void ToolboxWindow::ScreenExportAs(int link, uint32_t v) {
    using Format = SolveSpaceUI::TrajectoryFormat;
    Format format;
    std::vector<Platform::FileFilter> filters;
    std::string suffix;
    switch(link) {
        case 'r':
            format = Format::ROS_JSON;
            filters = { { "ROS JointTrajectory (JSON)", { "json" } } };
            suffix = "-trajectory";
            break;
        case 'a':
            format = Format::ARDUINO;
            filters = { { "C header", { "h" } } };
            suffix = "-trajectory";
            break;
        case 'u':
            format = Format::URSCRIPT;
            filters = { { "URScript", { "script" } } };
            suffix = "-moves";
            break;
        default:
            format = Format::GCODE;
            filters = { { "G-code", { "nc", "gcode", "ngc" } } };
            suffix = "-path";
            break;
    }
    Platform::SettingsRef settings = Platform::GetSettings();
    Platform::FileDialogRef dialog = Platform::CreateSaveFileDialog(SS.GW.window);
    dialog->AddFilters(filters);
    dialog->ThawChoices(settings, "PoseTrajectoryAs");
    if(!SS.saveFile.IsEmpty()) {
        dialog->SuggestFilename(SS.saveFile.Parent().Join(SS.saveFile.FileStem() + suffix));
    }
    if(!dialog->RunModal()) return;
    dialog->FreezeChoices(settings, "PoseTrajectoryAs");
    SS.ExportPoseTrajectoryAs(hGroup{ v }, format, SS.exportEvery, dialog->GetFilename());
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
    auto &sw = SS.designSweep;
    switch(edit.meaning) {
        case TextWindow::Edit::DESIGN_VALUE: {
            Constraint *c = SK.constraint.FindByIdNoOops(edit.constraint);
            double v;
            if(c && ValueTyped(c, s, &v)) SS.SetDesignValue(c->h, v);
            break;
        }
        case TextWindow::Edit::SWEEP_FROM:
        case TextWindow::Edit::SWEEP_TO: {
            Constraint *c = SK.constraint.FindByIdNoOops(edit.constraint);
            double v;
            if(!c || !ValueTyped(c, s, &v)) break;
            if(edit.meaning == TextWindow::Edit::SWEEP_FROM) sw.from = v; else sw.to = v;
            break;
        }
        case TextWindow::Edit::SWEEP_COUNT: {
            Expr *e = Expr::From(s, /*popUpError=*/true);
            if(!e) break;
            int n = (int)floor(e->Eval() + 0.5);
            if(n < 2 || n > 50) {
                Error(_("A sweep is of from 2 to 50 values."));
                break;
            }
            sw.count = n;
            break;
        }
        case TextWindow::Edit::POSE_JERK:
            MotionWindow::EditJerk(edit.group, edit.i, s);
            break;
        case TextWindow::Edit::EXPORT_EVERY: {
            Expr *e = Expr::From(s, /*popUpError=*/true);
            if(!e) break;
            double dt = e->Eval();
            if(!(dt >= 1e-4 && dt <= 10)) {
                Error(_("Sample the moves every 0.0001 s to 10 s."));
                break;
            }
            SS.exportEvery = dt;
            break;
        }
        case TextWindow::Edit::SINGULAR_BELOW: {
            std::string t = s;
            t.erase(0, t.find_first_not_of(" \t"));
            double f = 0;
            if(t.find("never") != 0) {
                Expr *e = Expr::From(s, /*popUpError=*/true);
                if(!e) break;
                f = e->Eval();
            }
            if(f < 0 || f >= 1) {
                Error(_("Near singular is from 0, for never, up to 1, as near as usual."));
                break;
            }
            SS.poseWalk.singularBelow = f;
            // Walked again, to show where.
            SS.ForgetPoseWalkCache();
            SS.poseWalk.dirty = true;
            SS.UpdatePoseWalk();
            break;
        }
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
