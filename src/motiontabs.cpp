//-----------------------------------------------------------------------------
// The motion window's tabs but the first: its timing is in motionwin.cpp.
// Design: the design variables, the dimensions of the mechanism that the
// tools may vary, and sweeping one. Checks: the dimensions watched through
// the moves, with the least and most each is in them; how near singular each
// move comes; and the clearance between this group's sweep and another's.
// Output: exporting the moves, for a controller or as a table and plots, and
// the paths as splines. And under each, what the tools have drawn over the
// sketch, to show, hide or remove. Before the group has poses to move
// between, each says how to begin.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"

namespace SolveSpace {

static const int NAME_COLS = 26, VALUE_COLS = 16;

// Padding, after what's in a column, to the next one: at least a space.
static std::string Pad(const std::string &str, int cols) {
    return SS.MW.PadToColumns(str + " ", cols).substr(str.size());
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

// A value typed for a dimension, in its units.
static bool ValueTyped(const Constraint *c, const std::string &s, double *v) {
    Expr *e = Expr::From(s, /*popUpError=*/true);
    if(!e) return false;
    *v = c->ValueIsDistance() ? SS.ExprToMm(e) : e->Eval();
    return std::isfinite(*v);
}

//-----------------------------------------------------------------------------
// The tabs, and how to begin.
//-----------------------------------------------------------------------------

static const char *TabName(int tab) {
    switch(tab) {
        case MotionWindow::TAB_DESIGN: return "design";
        case MotionWindow::TAB_CHECKS: return "checks";
        case MotionWindow::TAB_OUTPUT: return "output";
        case MotionWindow::TAB_UNCERTAINTY: return "uncertainty";
        default:                       return "timing";
    }
}

// Which group, the tabs, the one shown in its own colour and the others as
// links; and the guide.
void MotionWindow::ShowTabs(Group *g) {
    std::string of = g ? " of " + g->DescriptionString() : std::string();
    // And which of its motion sets, if it has more than the one.
    if(g && g->MotionSetCount() > 1) {
        of += ", set " + g->MotionSetName(g->activeMotionSet);
    }
    // The one shown in white on a background of its own, as a tab in front.
    auto bg = [&](int t) { return (t == tab) ? (int)'i' : (int)'d'; };
    auto color = [&](int t) { return (t == tab) ? (int)'d' : (int)'l'; };
    auto link = [&](int t) { return (t == tab) ? (int)NOT_A_LINK : (int)'t'; };
    Printf(false, "%Ft motion%E%s   %Bp%Fp%Lp%D%f[%s]%E%Bd %Bp%Fp%Lp%D%f[%s]%E%Bd "
                  "%Bp%Fp%Lp%D%f[%s]%E%Bd %Bp%Fp%Lp%D%f[%s]%E%Bd %Bp%Fp%Lp%D%f[%s]%E%Bd   "
                  "%Fl%Ll%f[guide]%E",
           of.c_str(),
           bg(TAB_TIMING), color(TAB_TIMING), link(TAB_TIMING), (uint32_t)TAB_TIMING,
           &ScreenTab, TabName(TAB_TIMING),
           bg(TAB_DESIGN), color(TAB_DESIGN), link(TAB_DESIGN), (uint32_t)TAB_DESIGN,
           &ScreenTab, TabName(TAB_DESIGN),
           bg(TAB_CHECKS), color(TAB_CHECKS), link(TAB_CHECKS), (uint32_t)TAB_CHECKS,
           &ScreenTab, TabName(TAB_CHECKS),
           bg(TAB_OUTPUT), color(TAB_OUTPUT), link(TAB_OUTPUT), (uint32_t)TAB_OUTPUT,
           &ScreenTab, TabName(TAB_OUTPUT),
           bg(TAB_UNCERTAINTY), color(TAB_UNCERTAINTY), link(TAB_UNCERTAINTY),
           (uint32_t)TAB_UNCERTAINTY, &ScreenTab, TabName(TAB_UNCERTAINTY), &ScreenGuide);
    AddTip(0, MAX_COLS, "timing: each move's time and shape, and plots;  design: the design "
                        "variables, and sweeping them;  checks: watched dimensions, near "
                        "singular, clearance;  output: exports, and the paths as splines;  "
                        "uncertainty: what the dimensions' ± make of the points and bodies "
                        "tracked, and of what's measured");
}

// Before the group has two poses or more, in pose mode, there are no moves to
// show; but how to make them.
bool MotionWindow::ShowHowToBegin(Group *g) {
    if(g && g->PoseCount() >= 2 && g->PoseModeActive()) return false;
    Printf(true, "   to begin, in the group of the mechanism:");
    Printf(false, "   1. set its dimensions for the first pose, and teach it: "
                  "%FlMotion > Teach New Pose%E");
    Printf(false, "   2. set them for the next pose, and teach that; and so on, for two "
                  "or more");
    Printf(false, "   3. turn on pose mode: %FlMotion > Toggle Pose Mode%E");
    Printf(false, "   4. select a point, and preview its path: "
                  "%FlMotion > Preview Pose Paths%E");
    if(g && g->PoseCount() >= 2 && !g->poseMode) {
        Printf(true, "   %Fg(this group has %d poses: turn on pose mode)%E", g->PoseCount());
    } else if(g) {
        Printf(true, "   %Fg(this group has %d pose%s so far)%E", g->PoseCount(),
               g->PoseCount() == 1 ? "" : "s");
    }
    return true;
}

void MotionWindow::ScreenTab(int link, uint32_t v) {
    if(v > TAB_UNCERTAINTY || (int)v == SS.MW.tab) return;
    SS.MW.HideEditControl();
    SS.MW.tab = (int)v;
    SS.MW.scrollPos = 0;
}

// The motion window, shown at a tab, and to the front.
void MotionWindow::ShowTab(int tab) {
    bool shown = SS.GW.showMotionWindow;
    SS.MW.HideEditControl();
    if(SS.MW.tab != tab) SS.MW.scrollPos = 0;
    SS.MW.tab = tab;
    SS.GW.showMotionWindow = true;
    SS.GW.EnsureValidActives();
    SS.MW.Show();
    if(shown && SS.MW.window) SS.MW.window->Focus();
}

void MotionWindow::ScreenGuide(int link, uint32_t v) {
    SS.OpenMotionToolsGuide();
}

// What the tools have drawn over the sketch, under each tab.
void MotionWindow::ShowOverlays() {
    if(SS.GW.overlays.empty()) return;
    Printf(true, "%Ft drawn over the sketch%E");
    AddTip(0, MAX_COLS, "what the tools have drawn over the sketch: click the box to hide or "
                        "show it; it isn't saved");
    for(size_t i = 0; i < SS.GW.overlays.size(); i++) {
        const GraphicsWindow::Overlay &o = SS.GW.overlays[i];
        Printf(false, "%Bp   %Fl%Ll%D%f%s%E %s   %Fl%Ll%D%f[remove]%E",
               (i & 1) ? 'd' : 'a', (uint32_t)i, &ScreenShowOverlay,
               o.shown ? CHECK_TRUE : CHECK_FALSE, o.name.c_str(),
               (uint32_t)i, &ScreenRemoveOverlay);
    }
}

void MotionWindow::ScreenShowOverlay(int link, uint32_t v) {
    if(v >= SS.GW.overlays.size()) return;
    const GraphicsWindow::Overlay &o = SS.GW.overlays[v];
    Act::ShowOverlay(o.name, !o.shown);
}

void MotionWindow::ScreenRemoveOverlay(int link, uint32_t v) {
    if(v >= SS.GW.overlays.size()) return;
    std::string name = SS.GW.overlays[v].name;
    Act::RemoveOverlay(name);
}

// Only what's shown; none of it saved, nor undone.
static bool OverlayThere(const std::string &name) {
    if(SS.GW.FindOverlay(name)) return true;
    Error(_("Nothing called '%s' is drawn over the sketch."), name.c_str());
    return false;
}

bool Act::ShowOverlay(const std::string &name, bool shown) {
    if(!OverlayThere(name)) return false;
    SS.GW.ShowOverlay(name, shown);
    SS.ScheduleShowMW();
    return true;
}

bool Act::RemoveOverlay(const std::string &name) {
    if(!OverlayThere(name)) return false;
    SS.GW.RemoveOverlay(name);
    SS.ScheduleShowMW();
    return true;
}

//-----------------------------------------------------------------------------
// Design: the design variables, and sweeping one.
//-----------------------------------------------------------------------------

// The design variables, which the tools may vary, each with its value and
// the range it's varied over; and sweeping one of them.
void MotionWindow::ShowDesign(hGroup hg) {
    Printf(true, "%Ft design variables%E   %Fl%Ll%f[mark selected]%E", &ScreenMarkSelected);
    AddTip(0, MAX_COLS, "the dimensions of the mechanism, as its links' lengths, that the "
                        "tools may vary: select them, then mark them; each is the same at "
                        "every pose");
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
        AddTip(0, MAX_COLS, "change: its value everywhere, at every pose too;  the range is "
                            "its limits, or a fifth either way, set on its page");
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
    AddTip(0, MAX_COLS, "the moves walked again with the design variable at each of so many "
                        "values, from one to the other: other picks which; click a value to "
                        "type it");
    Group *g = SK.GetGroup(hg);
    if(g->MotionSetCount() > 1) {
        Printf(false, "   %Fl%Ll%f%s%E in every motion set  %Fg(a value works only if every "
                      "set's moves do; the time is of them all)%E",
               &ScreenSweepEverySet, sw.everySet ? CHECK_TRUE : CHECK_FALSE);
    }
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
        AddTip(0, MAX_COLS, "how the moves went at this value, and how long they'd take in "
                            "all; apply gives the design variable this value");
    }
    // The rows of the runs still to come kept, blank, so that what's below
    // them stays put as they're walked; how far it's got is in the status.
    for(size_t i = sw.runs.size(); ofThis && sw.running && i < (size_t)sw.count; i++) {
        Printf(false, "");
    }
}

void MotionWindow::ScreenMarkSelected(int link, uint32_t v) {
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
    SS.ScheduleShowMW();
}

void MotionWindow::ScreenUnmark(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) return;
    SS.UndoRemember();
    SK.GetConstraint(hConstraint{ v })->designVar = 0;
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
}

void MotionWindow::ScreenChangeDesignValue(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) return;
    double now = c->MeasuredValue();
    SS.MW.EditAt(3 + NAME_COLS, c->ValueIsDistance() ? SS.MmToString(now, /*editable=*/true)
                                                      : ssprintf("%.6g", now));
    SS.MW.edit.meaning = TextWindow::Edit::DESIGN_VALUE;
    SS.MW.edit.constraint = c->h;
}

void MotionWindow::ScreenSweepOther(int link, uint32_t v) {
    std::vector<hConstraint> vars;
    for(const Constraint &c : SK.constraint) {
        if(c.group == SS.GW.activeGroup && c.designVar && c.CanBeDesignVariable()) {
            vars.push_back(c.h);
        }
    }
    if(vars.empty()) return;
    auto &sw = SS.designSweep;
    size_t i = std::find(vars.begin(), vars.end(), sw.var) - vars.begin();
    Act::SweepVariable(vars[(i + 1) % vars.size()]);
}

// The design variable swept, over its range till another's typed.
bool Act::SweepVariable(hConstraint var) {
    Constraint *c = SK.constraint.FindByIdNoOops(var);
    if(!c || c->group != SS.GW.activeGroup || !c->designVar || !c->CanBeDesignVariable()) {
        Error(_("Only a design variable of the active group can be swept."));
        return false;
    }
    SS.designSweep.var = var;
    SS.designSweep.count = 0;
    return true;
}

void MotionWindow::ScreenSweepFrom(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(SS.designSweep.var);
    if(!c) return;
    double from = SS.designSweep.from;
    SS.MW.EditAt(10, c->ValueIsDistance() ? SS.MmToString(from, /*editable=*/true)
                                           : ssprintf("%.6g", from));
    SS.MW.edit.meaning = TextWindow::Edit::SWEEP_FROM;
    SS.MW.edit.constraint = c->h;
}

void MotionWindow::ScreenSweepTo(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(SS.designSweep.var);
    if(!c) return;
    double to = SS.designSweep.to;
    SS.MW.EditAt(10, c->ValueIsDistance() ? SS.MmToString(to, /*editable=*/true)
                                           : ssprintf("%.6g", to));
    SS.MW.edit.meaning = TextWindow::Edit::SWEEP_TO;
    SS.MW.edit.constraint = c->h;
}

void MotionWindow::ScreenSweepCount(int link, uint32_t v) {
    SS.MW.EditAt(10, ssprintf("%d", SS.designSweep.count));
    SS.MW.edit.meaning = TextWindow::Edit::SWEEP_COUNT;
}

void MotionWindow::ScreenSweepRun(int link, uint32_t v) {
    Act::RunSweep(!SS.designSweep.running);
}

// The sweep run, as it's set, or stopped.
bool Act::RunSweep(bool run) {
    auto &sw = SS.designSweep;
    if(!run) {
        SS.StopDesignSweep();
        return true;
    }
    return SS.StartDesignSweep(sw.var, sw.from, sw.to, sw.count);
}

void MotionWindow::ScreenSweepApply(int link, uint32_t v) {
    Act::ApplySweep(v);
}

// The design variable given the value of one of the sweep's runs, from 0.
bool Act::ApplySweep(size_t run) {
    return SS.ApplyDesignSweep(run);
}

void MotionWindow::ScreenSweepClear(int link, uint32_t v) {
    Act::ClearSweep();
}

// Only what's drawn over the sketch, and listed; not undone.
bool Act::ClearSweep() {
    SS.ClearDesignSweep();
    SS.GW.Invalidate();
    SS.ScheduleShowMW();
    return true;
}

void MotionWindow::ScreenSweepEverySet(int link, uint32_t v) {
    Act::SetSweepEverySet(!SS.designSweep.everySet);
}

// What was found of the one, or the others, isn't of the other: cleared, if
// it's changed.
bool Act::SetSweepEverySet(bool on) {
    if(SS.designSweep.everySet != on) {
        SS.ClearDesignSweep();
        SS.designSweep.everySet = on;
    }
    SS.GW.Invalidate();
    SS.ScheduleShowMW();
    return true;
}

//-----------------------------------------------------------------------------
// Checks: watched dimensions, near singular, and the clearance between sweeps.
//-----------------------------------------------------------------------------

// The dimensions watched, and the least and most each is in the moves, and
// when; each in red past its limits.
void MotionWindow::ShowWatched(hGroup hg) {
    Printf(true, "%Ft watched%E   %Fl%Ll%f[watch selected]%E   "
                 "%Fl%Ll%f[measure clearance between the two selected]%E",
           &ScreenWatchSelected, &ScreenClearanceSelected);
    AddTip(0, MAX_COLS, "dimensions measured at every step of the moves, and plotted on the "
                        "timing tab: select dimensions to watch them, or two things to measure "
                        "the clearance between them");
    const auto &tm = SS.poseTiming;
    bool timed = (tm.group == hg && tm.steps > 0);
    int shown = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && c.watched && c.CanBeWatched()) shown++;
    }
    if(shown == 0) {
        Printf(false, "   %Fg(none: select dimensions and watch them, or measure the "
                      "clearance between two things)%E");
        return;
    }
    std::string header = "   " + PadToColumns("dimension", NAME_COLS) +
                         PadToColumns("now", VALUE_COLS) +
                         PadToColumns("least in the moves", VALUE_COLS + 10) + "most";
    Printf(false, "%Fg%s%E", header.c_str());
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
        AddTip(0, MAX_COLS, "what it is where S is now, and the least and most it is through "
                            "all of the moves, and when; red past its limits, set on its page");
        shown++;
    }
}

// Watching the dimensions selected, that can be.
void MotionWindow::ScreenWatchSelected(int link, uint32_t v) {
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
void MotionWindow::ScreenClearanceSelected(int link, uint32_t v) {
    std::vector<GraphicsWindow::Selection> selected(SS.GW.selection.begin(),
                                                    SS.GW.selection.end());
    Act::WatchClearance(selected, NULL);
}

// Selected, in that order, as the user would; then made as by Constrain >
// Clearance, which says why it can't be, and is undone with it; and if it
// can't be, what was selected put back.
bool Act::WatchClearance(const std::vector<GraphicsWindow::Selection> &between,
                         hConstraint *madeAs) {
    std::vector<GraphicsWindow::Selection> was(SS.GW.selection.begin(),
                                               SS.GW.selection.end());
    SS.GW.ClearSelection();
    for(GraphicsWindow::Selection s : between) SS.GW.MakeSelected(&s);
    hConstraint last = {};
    for(const Constraint &c : SK.constraint) last.v = max(last.v, c.h.v);
    Constraint::MenuConstrain(Command::CLEARANCE);
    Constraint *made = NULL;
    for(Constraint &c : SK.constraint) {
        if(c.h.v > last.v && c.type == Constraint::Type::CLEARANCE) made = &c;
    }
    if(!made) {
        SS.GW.ClearSelection();
        for(GraphicsWindow::Selection s : was) SS.GW.MakeSelected(&s);
        return false;
    }
    made->watched = 1;
    if(madeAs) *madeAs = made->h;
    SS.MarkGroupDirty(made->group);
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
    return true;
}

void MotionWindow::ScreenUnwatch(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) return;
    SS.UndoRemember();
    c = SK.GetConstraint(hConstraint{ v });
    c->watched = 0;
    SS.MarkGroupDirty(c->group);
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
}

// How near singular each move comes: at a singular position, as of an arm
// reaching straight out, the solve can't tell which way to go, and the joints
// go far for a little of the tip's way, and fast. As the least singular value
// of the Jacobian, its columns scaled, against how that usually is through
// the moves, so whatever the units.
void MotionWindow::ShowNearSingular(hGroup hg) {
    Group *g = SK.GetGroup(hg);
    const auto &walk = SS.poseWalk;
    std::string below = ssprintf("%.3g", walk.singularBelow);
    Printf(true, "%Ft near singular%E below %Fl%Ll%f%s%E of usual",
           &ScreenChangeSingularBelow, walk.singularBelow > 0 ? below.c_str() : "never");
    AddTip(0, MAX_COLS, "how near each move comes to a singular position, as an arm reaching "
                        "out straight, against how it usually is; the paths are orange there; "
                        "click to change how near counts, or never");
    int n = g->PoseCount();
    // The moves are listed, with nothing found for them, as walked or not, so
    // that the rows below stay put.
    bool walked = !(walk.group != hg || (int)walk.leastCondition.size() != n - 1 ||
                    !(walk.usualCondition > 0));
    std::string header = "   " + PadToColumns("move", 14) + PadToColumns("least", 12) + "at";
    if(!walked) header += "      (not walked yet)";
    Printf(false, "%Fg%s%E", header.c_str());
    for(int m = 0; m + 1 < n; m++) {
        double least = walked ? walk.leastCondition[m] : NAN;
        int at = walked ? walk.leastConditionAt[m] : -1;
        std::string move = g->PoseMoveName(m),
                    value = std::isfinite(least) ? ssprintf("%.3g", least) : std::string("-"),
                    when = (at >= 0 && SS.poseTiming.steps > 0)
                        ? Seconds(SS.PoseTimeAtS(hg, (double)at / SS.poseTiming.steps))
                        : std::string();
        bool near = walked && SS.PoseNearSingularIn(m);
        Printf(false, "%Bp   %s%s%Fp%s%E%s%s%Fp%s%E", (m & 1) ? 'd' : 'a',
               move.c_str(), Pad(move, 14).c_str(), near ? (int)'m' : (int)'s', value.c_str(),
               Pad(value, 12).c_str(), when.c_str(), (int)'m', near ? "   near singular" : "");
    }
}

void MotionWindow::ScreenChangeSingularBelow(int link, uint32_t v) {
    SS.MW.EditAt(20, ssprintf("%.3g", SS.poseWalk.singularBelow));
    SS.MW.edit.meaning = TextWindow::Edit::SINGULAR_BELOW;
}

// How near everything that moves comes to each obstacle, nearest first: the
// least through the moves, when, and where S is now; each obstacle's
// clearance and goal; and, opened, each body's. Hovered, the obstacle or the
// body is shown in the sketch; clicked, selected, as its page then shows;
// and [go] puts S where it comes nearest.
//
// Of the links, each obstacle by its place in the list, and each body by
// that and its own, as below.
uint32_t MotionWindow::ClearanceLink(size_t obstacle, size_t body) {
    return (uint32_t)(obstacle * 1024 + body + 1);
}
static bool ClearanceOfLink(uint32_t v, const SolveSpaceUI::ObstacleClearance **oc,
                            const SolveSpaceUI::BodyClearance **bc) {
    const auto &all = SS.ObstacleClearances();
    size_t i = (v - 1) / 1024, j = (v - 1) % 1024;
    if(v == 0 || i >= all.size()) return false;
    *oc = &all[i];
    *bc = (j < all[i].bodies.size()) ? &all[i].bodies[j] : NULL;
    return true;
}

// The gap's colour: red if it's closer than the clearance, orange if than the
// goal, green if it's kept to the goal, grey if only at least so much.
static int ClearanceColor(const SolveSpaceUI::ObstacleClearance &oc, double gap, bool bound) {
    if(!std::isfinite(gap)) return 'g';
    if(gap < oc.clearance - 1e2 * LENGTH_EPS) return 'x';
    if(oc.goal > oc.clearance && gap < oc.goal - 1e2 * LENGTH_EPS) return 'o';
    if(oc.goal > oc.clearance) return 's';
    return bound ? 'g' : 'd';
}

void MotionWindow::ShowClearances(hGroup hg) {
    Group *g = SK.GetGroup(hg);
    const auto &all = SS.ObstacleClearances();
    const auto &cl = SS.clearances;
    Printf(true, "%Ft obstacles%E   %Fl%Ll%D%f[push to goals]%E   %Fl%Ll%f%s%E gaps in the sketch",
           0, &ScreenPushToGoals, &ScreenClearanceShown,
           cl.shown ? CHECK_TRUE : CHECK_FALSE);
    AddTip(0, MAX_COLS, "how near everything that moves comes to each obstacle, nearest first; "
                        "push to goals changes the poses' soft values, the least, so that each "
                        "obstacle with a goal is kept that clear all along the moves");
    if(all.empty()) {
        Printf(false, "   %Fg(none: select lines or curves round the mechanism, then "
                      "Motion > Toggle Obstacle)%E");
        return;
    }
    std::string header = "     " + PadToColumns("obstacle", 30) + PadToColumns("least", 16) +
                         PadToColumns("when", 22) + PadToColumns("now", 14) +
                         PadToColumns("clearance", 12) + "goal";
    if(SS.poseWalk.group != hg) header += "  (not walked yet)";
    Printf(false, "%Fg%s%E", header.c_str());
    int steps = g->PoseSteps();
    auto when = [&](int k) {
        if(k < 0 || steps <= 0) return std::string();
        double s = (double)k / steps;
        return Seconds(SS.PoseTimeAtS(hg, s)) + ", " + g->PoseMoveName(g->PoseSegment(s));
    };
    for(size_t i = 0; i < all.size(); i++) {
        const SolveSpaceUI::ObstacleClearance &oc = all[i];
        std::string name = SS.ObstacleName(oc.obstacle);
        if(name.size() > 28) name = name.substr(0, 27) + "~";
        std::string clearance = SS.MmToString(oc.clearance, true),
                    goal = (oc.goal > 0) ? SS.MmToString(oc.goal, true) : std::string("none");
        bool open = std::find(cl.expanded.begin(), cl.expanded.end(), oc.obstacle) !=
                    cl.expanded.end();
        char bg = (i & 1) ? 'd' : 'a';
        if(!oc.counts) {
            Printf(false, "%Bp     %Fl%Ll%D%f%h%s%E%s%Fg(not kept: %s)%E", bg,
                   oc.obstacle.v, &ScreenSelectObstacle, &ScreenHoverObstacle, name.c_str(),
                   Pad(name, 30).c_str(), oc.why.c_str());
            continue;
        }
        const SolveSpaceUI::BodyClearance *near = oc.bodies.empty() ? NULL : &oc.bodies[0];
        // Of the nearest body, through the moves, and where S is now, the
        // nearest of them all then.
        double least = near ? near->least : NAN, now = NAN;
        bool leastBound = near && near->leastBound, nowBound = false;
        for(const SolveSpaceUI::BodyClearance &b : oc.bodies) {
            if(std::isfinite(b.now) && !(b.now >= now)) {
                now = b.now;
                nowBound = b.nowBound;
            }
        }
        std::string leastText = SS.ClearanceText(least, leastBound, oc.area),
                    nowText = SS.ClearanceText(now, nowBound, oc.area),
                    whenText = near ? when(near->leastAt) : std::string();
        uint32_t link = ClearanceLink(i, 0);
        Printf(false, "%Bp   %Fl%Lx%D%f%s%E %Fl%Ll%D%f%h%s%E%s%Fp%s%E%s%Fl%Ll%D%f%h%s%E%s"
                      "%Fp%s%E%s%Fl%Ll%D%f%s%E%s%Fl%Ll%D%f%s%E   %Fl%Ll%D%f[push]%E",
               bg, oc.obstacle.v, &ScreenClearanceOpen, open ? "-" : "+",
               oc.obstacle.v, &ScreenSelectObstacle, &ScreenHoverObstacle, name.c_str(),
               Pad(name, 30).c_str(),
               ClearanceColor(oc, least, leastBound), leastText.c_str(),
               Pad(leastText, 16).c_str(),
               link, &ScreenClearanceGo, &ScreenHoverClearanceBody,
               whenText.empty() ? "" : whenText.c_str(), Pad(whenText, 22).c_str(),
               ClearanceColor(oc, now, nowBound), nowText.c_str(), Pad(nowText, 14).c_str(),
               oc.obstacle.v, &ScreenChangeObstacleClearanceHere, clearance.c_str(),
               Pad(clearance, 12).c_str(),
               oc.obstacle.v, &ScreenChangeObstacleGoal, goal.c_str(),
               oc.obstacle.v, &ScreenPushToGoals);
        AddTip(0, MAX_COLS, "hover to see it, click its name to select it; least is how near "
                            "anything that moves comes in the moves, click when to go there; "
                            "+ lists each body; click the clearance or goal to change it");
        if(!open) continue;
        for(size_t j = 0; j < oc.bodies.size(); j++) {
            const SolveSpaceUI::BodyClearance &b = oc.bodies[j];
            std::string body = SS.ClearanceBodyName(b);
            if(body.size() > 26) body = body.substr(0, 25) + "~";
            std::string l = SS.ClearanceText(b.least, b.leastBound, oc.area),
                        n = SS.ClearanceText(b.now, b.nowBound, oc.area),
                        w = when(b.leastAt);
            uint32_t bl = ClearanceLink(i, j);
            Printf(false, "%Bp       %Fl%Ll%D%f%h%s%E%s%Fp%s%E%s%Fl%Ll%D%f%h%s%E%s%Fp%s%E",
                   bg, bl, &ScreenSelectClearanceBody, &ScreenHoverClearanceBody, body.c_str(),
                   Pad(body, 28).c_str(),
                   ClearanceColor(oc, b.least, b.leastBound), l.c_str(), Pad(l, 16).c_str(),
                   bl, &ScreenClearanceGo, &ScreenHoverClearanceBody, w.c_str(),
                   Pad(w, 22).c_str(), ClearanceColor(oc, b.now, b.nowBound), n.c_str());
        }
    }
}

void MotionWindow::ScreenHoverObstacle(int link, uint32_t v) {
    SS.GW.hover.Clear();
    SS.GW.hover.entity = hEntity{ v };
}

void MotionWindow::ScreenSelectObstacle(int link, uint32_t v) {
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(hEntity{ v });
    SS.ScheduleShowTW();
}

void MotionWindow::ScreenHoverClearanceBody(int link, uint32_t v) {
    const SolveSpaceUI::ObstacleClearance *oc;
    const SolveSpaceUI::BodyClearance *bc;
    if(!ClearanceOfLink(v, &oc, &bc) || !bc || !bc->standIn.v) return;
    SS.GW.hover.Clear();
    SS.GW.hover.entity = bc->standIn;
    SS.GW.hover.body = true;
}

void MotionWindow::ScreenSelectClearanceBody(int link, uint32_t v) {
    const SolveSpaceUI::ObstacleClearance *oc;
    const SolveSpaceUI::BodyClearance *bc;
    if(!ClearanceOfLink(v, &oc, &bc) || !bc || !bc->standIn.v) return;
    Act::SelectClearanceBody(oc->obstacle, (size_t)(bc - oc->bodies.data()));
}

// Of the active group's obstacle, any of its lines or curves, the body, from
// 0, nearest first; or, saying why not, none.
static const SolveSpaceUI::BodyClearance *ClearanceBodyOf(hEntity obstacle, size_t body) {
    const SolveSpaceUI::ObstacleClearance *oc = SS.ObstacleClearanceOf(obstacle);
    if(!oc) {
        Error(_("That isn't an obstacle the active group keeps clear of."));
        return NULL;
    }
    if(!oc->counts) {
        Error(_("That obstacle isn't kept clear of: %s."), oc->why.c_str());
        return NULL;
    }
    if(body >= oc->bodies.size()) {
        Error(_("There's no such body near that obstacle."));
        return NULL;
    }
    return &oc->bodies[body];
}

// As the whole body selected, by what stands for it; only what's selected.
bool Act::SelectClearanceBody(hEntity obstacle, size_t body) {
    const SolveSpaceUI::BodyClearance *bc = ClearanceBodyOf(obstacle, body);
    if(!bc) return false;
    if(!bc->standIn.v) {
        Error(_("That body has nothing in the sketch that stands for it."));
        return false;
    }
    SS.GW.ClearSelection();
    GraphicsWindow::Selection sel = {};
    sel.entity = bc->standIn;
    sel.body = true;
    SS.GW.MakeSelected(&sel);
    SS.ScheduleShowTW();
    return true;
}

// To where it comes nearest, as a plot clicked goes to its time: not undone,
// as only where S is.
void MotionWindow::ScreenClearanceGo(int link, uint32_t v) {
    const SolveSpaceUI::ObstacleClearance *oc;
    const SolveSpaceUI::BodyClearance *bc;
    if(!ClearanceOfLink(v, &oc, &bc) || !bc || bc->leastAt < 0) return;
    Act::GoToLeastClearance(oc->obstacle, (size_t)(bc - oc->bodies.data()));
}

bool Act::GoToLeastClearance(hEntity obstacle, size_t body) {
    const SolveSpaceUI::BodyClearance *bc = ClearanceBodyOf(obstacle, body);
    if(!bc) return false;
    Group *g = SK.GetGroup(SS.GW.activeGroup);
    if(bc->leastAt < 0 || g->PoseSteps() <= 0) {
        Error(_("The moves aren't walked yet: where it comes nearest is known once they are."));
        return false;
    }
    // Copied, as moving the poses finds the clearances again.
    double s = (double)bc->leastAt / g->PoseSteps();
    if(SS.posePlay.playing) SS.StopPosePlay();
    SS.MovePoseTo(g->h, s);
    SS.GW.Invalidate();
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
    return true;
}

void MotionWindow::ScreenClearanceOpen(int link, uint32_t v) {
    auto &open = SS.clearances.expanded;
    auto it = std::find(open.begin(), open.end(), hEntity{ v });
    if(it == open.end()) {
        open.push_back(hEntity{ v });
    } else {
        open.erase(it);
    }
}

void MotionWindow::ScreenClearanceShown(int link, uint32_t v) {
    Act::ShowClearances(!SS.clearances.shown);
}

// Only what's drawn; not undone.
bool Act::ShowClearances(bool shown) {
    SS.clearances.shown = shown;
    SS.GW.Invalidate();
    SS.ScheduleShowMW();
    return true;
}

void MotionWindow::ScreenPushToGoals(int link, uint32_t v) {
    Act::PushToGoals(SS.GW.activeGroup, hEntity{ v });
}

// Of the obstacles with goals, or the one given, each kept as clear as its
// goal, by the poses' soft values; what came of it said under the heading.
bool Act::PushToGoals(hGroup hg, hEntity only) {
    bool pushed = SS.PushToGoals(hg, only);
    // What came of it is in the status, not in a row above the obstacles'.
    SS.MW.pushedGroup = hg;
    SS.MW.SyncPushStatus();
    SS.GW.Invalidate();
    return pushed;
}

void MotionWindow::ScreenChangeObstacleGoal(int link, uint32_t v) {
    Request *r = SK.request.FindByIdNoOops(hEntity{ v }.request());
    if(!r) return;
    SS.MW.EditAt(99, (r->obstacleGoal > 0) ? SS.MmToString(r->obstacleGoal, true)
                                            : std::string("none"));
    SS.MW.edit.meaning = TextWindow::Edit::CLEARANCE_GOAL;
    SS.MW.edit.point = hEntity{ v };
}

void MotionWindow::ScreenChangeObstacleClearanceHere(int link, uint32_t v) {
    Request *r = SK.request.FindByIdNoOops(hEntity{ v }.request());
    if(!r) return;
    SS.MW.EditAt(87, SS.MmToString(r->obstacleClearance, true));
    SS.MW.edit.meaning = TextWindow::Edit::CLEARANCE_OF;
    SS.MW.edit.point = hEntity{ v };
}

// A distance typed, or none, for no goal.
static bool DistanceTyped(const std::string &s, bool noneIsZero, double *v) {
    std::string t = s;
    t.erase(0, t.find_first_not_of(" \t"));
    if(noneIsZero && t.find("none") == 0) {
        *v = 0;
        return true;
    }
    Expr *e = Expr::From(s, /*popUpError=*/true);
    if(!e) return false;
    *v = SS.ExprToMm(e);
    if(!(*v >= 0) || !std::isfinite(*v)) {
        Error(_("A clearance can't be less than none."));
        return false;
    }
    return true;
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
void MotionWindow::ShowSweepGap(hGroup hg) {
    auto &gap = SS.sweepGap;
    std::vector<hGroup> others = OtherSweepGroups(hg);
    Printf(true, "%Ft clearance between sweeps%E  %Fg(the space this group's moves sweep "
                 "through, against another group's)%E");
    AddTip(0, MAX_COLS, "the least gap between everywhere this group's lines and curves go "
                        "in its moves and everywhere another group's do, whenever each is "
                        "there");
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
    AddTip(0, MAX_COLS, "other picks the group; find walks both and finds the least gap; with "
                        "the gap under the mouse, hovering between the two sweeps shows the "
                        "shortest line from one to the other through the mouse");
    if(SK.GetGroup(hg)->MotionSetCount() > 1 || o->MotionSetCount() > 1) {
        Printf(false, "   %Fl%Ll%f%s%E every motion set of each but tests  %Fg(all of their "
                      "moves, not just each group's own)%E",
               &ScreenSweepGapEverySet, gap.everySet ? CHECK_TRUE : CHECK_FALSE);
    }
    if(!o->PoseModeActive()) {
        Printf(false, "   %Fg(%s isn't in pose mode with two poses or more, so as it is)%E",
               name.c_str());
    }
    if(!gap.found || gap.group != hg || gap.other != o->h) {
        Printf(false, "   %Fg(click find: each group is walked through its moves, and the least "
                      "gap between their sweeps found)%E");
        return;
    }
    // Where in the moves: of the set it's in, which the moves' names are of,
    // if not the group's own; that one is timed.
    auto when = [&](hGroup of, int step, int steps, bool moved, int set) {
        Group *g = SK.GetGroup(of);
        if(!moved || step < 0 || steps <= 0) return std::string("as it is");
        double s = (double)step / steps;
        bool own = (set < 0 || g->motionSets.empty() || set == g->activeMotionSet);
        std::string w = ssprintf("at S %.3f", s);
        if(g->MotionSetCount() > 1 && set >= 0) w += ", in set " + g->MotionSetName(set);
        if(own) w += ", " + g->PoseMoveName(g->PoseSegment(s));
        if(own && of == hg) w += ", " + Seconds(SS.PoseTimeAtS(hg, s));
        return w;
    };
    std::string least = SS.MmToString(gap.least, /*editable=*/true) + " " + SS.UnitName();
    bool crossing = gap.least < 1e3 * LENGTH_EPS;
    Printf(false, "   least gap %Fp%s%E%s%s", crossing ? (int)'x' : (int)'s', least.c_str(),
           crossing ? "  (the sweeps cross)" : "",
           gap.stale ? "   (the moves have changed since: find it again)" : "");
    std::string mine = when(hg, gap.atStep, gap.mySteps, gap.myMoved, gap.atSet),
                theirs = when(o->h, gap.toStep, gap.theirSteps, gap.theirMoved, gap.toSet);
    Printf(false, "     this group %s; %s %s", mine.c_str(), name.c_str(), theirs.c_str());
}

void MotionWindow::ScreenSweepGapOther(int link, uint32_t v) {
    std::vector<hGroup> others = OtherSweepGroups(SS.GW.activeGroup);
    if(others.empty()) return;
    auto &gap = SS.sweepGap;
    size_t i = std::find(others.begin(), others.end(), gap.other) - others.begin();
    Act::SetSweepGapOther(others[(i + 1) % others.size()]);
}

// Of those it can be measured against; what was found against another is
// kept, but not shown, till it's found again.
bool Act::SetSweepGapOther(hGroup other) {
    std::vector<hGroup> others = OtherSweepGroups(SS.GW.activeGroup);
    if(std::find(others.begin(), others.end(), other) == others.end()) {
        Error(_("The sweep can be measured only against another group with lines or "
                "curves."));
        return false;
    }
    SS.sweepGap.other = other;
    SS.ScheduleShowMW();
    return true;
}

hGroup Act::SweepGapOtherAsShown() {
    std::vector<hGroup> others = OtherSweepGroups(SS.GW.activeGroup);
    if(others.empty()) return {};
    auto &gap = SS.sweepGap;
    if(std::find(others.begin(), others.end(), gap.other) == others.end()) gap.other = others[0];
    return gap.other;
}

// Against the other group, as the window shows it: the first of them, until
// another's chosen.
static bool SweepGapOtherShown(hGroup *other) {
    std::vector<hGroup> others = OtherSweepGroups(SS.GW.activeGroup);
    if(others.empty()) {
        Error(_("No other group has lines or curves to find the clearance to."));
        return false;
    }
    auto &gap = SS.sweepGap;
    if(std::find(others.begin(), others.end(), gap.other) == others.end()) gap.other = others[0];
    *other = gap.other;
    return true;
}

void MotionWindow::ScreenSweepGapFind(int link, uint32_t v) {
    Act::FindSweepGap();
}

// Each group walked, and put back as it was; nothing to undo.
bool Act::FindSweepGap() {
    hGroup other;
    if(!SweepGapOtherShown(&other)) return false;
    bool found = SS.FindSweepGap(other);
    SS.GW.Invalidate();
    SS.ScheduleShowMW();
    return found;
}

void MotionWindow::ScreenSweepGapClear(int link, uint32_t v) {
    Act::ClearSweepGap();
}

bool Act::ClearSweepGap() {
    SS.ClearSweepGap();
    SS.GW.Invalidate();
    SS.ScheduleShowMW();
    return true;
}

void MotionWindow::ScreenSweepGapEverySet(int link, uint32_t v) {
    Act::SetSweepGapEverySet(!SS.sweepGap.everySet);
}

// Found again, if it was, as now asked.
bool Act::SetSweepGapEverySet(bool on) {
    auto &gap = SS.sweepGap;
    bool done = true;
    if(gap.everySet != on) {
        gap.everySet = on;
        hGroup other;
        if(gap.found) done = SweepGapOtherShown(&other) && SS.FindSweepGap(other);
    }
    SS.GW.Invalidate();
    SS.ScheduleShowMW();
    return done;
}

void MotionWindow::ScreenSweepGapMouse(int link, uint32_t v) {
    Act::SetSweepGapUnderMouse(!SS.sweepGap.underMouse);
}

// Measured once it's found: found first, if it isn't; and if it can't be,
// not ticked.
bool Act::SetSweepGapUnderMouse(bool on) {
    auto &gap = SS.sweepGap;
    bool done = true;
    gap.underMouse = on;
    if(!on) gap.hovering = false;
    if(on && !gap.found) {
        hGroup other;
        done = SweepGapOtherShown(&other) && SS.FindSweepGap(other);
        if(!done) gap.underMouse = false;
    }
    SS.GW.Invalidate();
    SS.ScheduleShowMW();
    return done;
}

//-----------------------------------------------------------------------------
// Output: exports, and the paths as splines.
//-----------------------------------------------------------------------------

void MotionWindow::ShowOutput(hGroup hg) {
    Printf(true, "%Ft export%E   %Fl%Ll%D%f[table and plots]%E", hg.v, &ScreenExport);
    AddTip(0, MAX_COLS, "what the dimensions that drive the moves, and those watched, do "
                        "through all of them: a table, as comma separated values, and plots, "
                        "as an SVG");
    std::string every = ssprintf("%.6g s", SS.exportEvery);
    Printf(false, "   for a controller, every %Fl%Ll%f%s%E:  %Fl%Lr%D%f[ROS trajectory]%E  "
                  "%Fl%La%D%f[Arduino header]%E  %Fl%Lu%D%f[URScript]%E  "
                  "%Fl%Lg%D%f[G-code of the path]%E",
           &ScreenChangeExportEvery, every.c_str(), hg.v, &ScreenExportAs,
           hg.v, &ScreenExportAs, hg.v, &ScreenExportAs, hg.v, &ScreenExportAs);
    AddTip(0, MAX_COLS, "the moves sampled evenly in time, for a controller: the joints, as a "
                        "ROS JointTrajectory, a C table, or a UR script; or the path of the "
                        "first point previewed, as G-code");
    Group *g = SK.GetGroup(hg);
    bool choose = !g->motionSets.empty() && g->MotionSetCount() > 1;
    Printf(true, "%Ft analysis%E   %Fl%Ll%D%f[everything, of %s]%E", hg.v,
           &ScreenExportAnalysis, choose ? "the motion sets ticked" : "the motion set");
    AddTip(0, MAX_COLS, "into a folder, with a page that shows it all: for each motion set, "
                        "an image at each pose, as viewed, with the dimensions that have "
                        "aliases, which are tabled too; the paths previewed, as an image and "
                        "an SVG; the trajectory and its plots; the warnings; and which drive "
                        "set drives the moves");
    Printf(false, "   %Fl%Ll%f%s%E with a video of the moves, played in time, as an MP4 at %d "
                  "frames a second", &ScreenAnalysisVideo,
           SS.analysisVideo ? CHECK_TRUE : CHECK_FALSE, SS.analysisVideoFps);
    AddTip(0, MAX_COLS, "each motion set's moves played through, as viewed, with the paths as "
                        "they're previewed, as a high quality H.264 video; it takes a while "
                        "with a large sketch");
    // Of more than one motion set, which are tests, like throwaways, left out
    // of it, as they are of the paths of every set. Kept with the set, and
    // saved, as its page has it too.
    if(choose) {
        for(int i = 0; i < (int)g->motionSets.size(); i++) {
            Printf(false, "%Bp   %Fl%Ll%D%f%s%E test  %s", (i & 1) ? 'd' : 'a', (uint32_t)i,
                   &ScreenAnalysisSet, g->motionSets[i].leftOut ? CHECK_TRUE : CHECK_FALSE,
                   g->MotionSetName(i).c_str());
        }
        AddTip(0, MAX_COLS, "which motion sets are tests, like throwaways: those ticked are "
                            "left out of the analysis, of the paths of every set, and of the "
                            "clearance between every set's sweeps; saved with each set");
    }
    Printf(true, "%Ft geometry%E   %Fl%Ll%D%f[paths as splines, in a sketch of their own]%E",
           hg.v, &ScreenPathsAsSplines);
    AddTip(0, MAX_COLS, "the paths of the points previewed, as splines through every step of "
                        "the moves, in a new group after this one");
}

void MotionWindow::ScreenPathsAsSplines(int link, uint32_t v) {
    Act::PathsAsSplines(hGroup{ v });
}

bool Act::PathsAsSplines(hGroup hg) {
    return SS.MakePathsIntoSplines(hg);
}

void MotionWindow::ScreenChangeExportEvery(int link, uint32_t v) {
    SS.MW.EditAt(24, ssprintf("%.6g", SS.exportEvery));
    SS.MW.edit.meaning = TextWindow::Edit::EXPORT_EVERY;
}

// The moves exported in a format for a controller, to a file chosen.
void MotionWindow::ScreenExportAs(int link, uint32_t v) {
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
    Act::ExportTrajectoryAs(hGroup{ v }, format, dialog->GetFilename());
}

// Sampled as often as set on the tab.
bool Act::ExportTrajectoryAs(hGroup hg, SolveSpaceUI::TrajectoryFormat format,
                             const Platform::Path &path) {
    return SS.ExportPoseTrajectoryAs(hg, format, SS.exportEvery, path);
}

//-----------------------------------------------------------------------------
// What's typed in the tabs; and the Motion menu.
//-----------------------------------------------------------------------------

// A design variable's value, typed in its units, everywhere, at every pose
// too.
bool Act::SetDesignValue(hConstraint hc, const std::string &s) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    double v;
    if(!c || !ValueTyped(c, s, &v)) return false;
    return SS.SetDesignValue(c->h, v);
}

// Where the sweep starts, or ends, typed in the design variable's units.
bool Act::SetSweepEnd(bool to, const std::string &s) {
    Constraint *c = SK.constraint.FindByIdNoOops(SS.designSweep.var);
    double v;
    if(!c || !ValueTyped(c, s, &v)) return false;
    if(!to) SS.designSweep.from = v; else SS.designSweep.to = v;
    return true;
}

// How many values the sweep tries.
bool Act::SetSweepCount(const std::string &s) {
    Expr *e = Expr::From(s, /*popUpError=*/true);
    if(!e) return false;
    int n = (int)floor(e->Eval() + 0.5);
    if(n < 2 || n > 50) {
        Error(_("A sweep is of from 2 to 50 values."));
        return false;
    }
    SS.designSweep.count = n;
    return true;
}

// How often the moves are sampled for a controller.
bool Act::SetExportEvery(const std::string &s) {
    Expr *e = Expr::From(s, /*popUpError=*/true);
    if(!e) return false;
    double dt = e->Eval();
    if(!(dt >= 1e-4 && dt <= 10)) {
        Error(_("Sample the moves every 0.0001 s to 10 s."));
        return false;
    }
    SS.exportEvery = dt;
    return true;
}

// How near singular counts, against how it usually is through the moves; or
// never; and the moves walked again, to show where.
bool Act::SetNearSingularBelow(const std::string &s) {
    std::string t = s;
    t.erase(0, t.find_first_not_of(" \t"));
    double f = 0;
    if(t.find("never") != 0) {
        Expr *e = Expr::From(s, /*popUpError=*/true);
        if(!e) return false;
        f = e->Eval();
    }
    if(f < 0 || f >= 1) {
        Error(_("Near singular is from 0, for never, up to 1, as near as usual."));
        return false;
    }
    SS.poseWalk.singularBelow = f;
    SS.ForgetPoseWalkCache();
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    return true;
}

// True if it's one of the tabs', and done.
bool MotionWindow::EditTabDone(const std::string &s) {
    using Edit = TextWindow::Edit;
    switch(edit.meaning) {
        case Edit::DESIGN_VALUE:   Act::SetDesignValue(edit.constraint, s); return true;
        case Edit::SWEEP_FROM:     Act::SetSweepEnd(/*to=*/false, s); return true;
        case Edit::SWEEP_TO:       Act::SetSweepEnd(/*to=*/true, s); return true;
        case Edit::SWEEP_COUNT:    Act::SetSweepCount(s); return true;
        case Edit::EXPORT_EVERY:   Act::SetExportEvery(s); return true;
        case Edit::SINGULAR_BELOW: Act::SetNearSingularBelow(s); return true;
        case Edit::CLEARANCE_GOAL:
        case Edit::CLEARANCE_OF: {
            bool goal = (edit.meaning == Edit::CLEARANCE_GOAL);
            double v;
            if(!DistanceTyped(s, goal, &v)) return true;
            if(goal) {
                SS.SetObstacleGoal(edit.point, v);
            } else if(SS.SetObstacleClearance(edit.point, v)) {
                // Pushed, as typed on its page, if that breaks it.
                SS.GenerateAll();
                SS.PushObstacleAfterEdit(edit.point);
            }
            return true;
        }
        default:                   return false;
    }
}

void MotionWindow::MenuMotion(Command id) {
    Group *g = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    auto moving = [&]() {
        if(g && g->PoseModeActive()) return true;
        Error(_("Teach the active group two poses or more, and turn on pose mode, to move "
                "between them."));
        return false;
    };
    switch(id) {
        case Command::MOTION_PLAY:
            if(moving()) Act::PlayPoses(g->h, !SS.posePlay.playing);
            break;
        case Command::MOTION_STEP_BACK:
            if(moving()) Act::StepPose(g->h, -1);
            break;
        case Command::MOTION_STEP_FORWARD:
            if(moving()) Act::StepPose(g->h, 1);
            break;
        case Command::MOTION_WATCH:
            ScreenWatchSelected(0, 0);
            break;
        case Command::MOTION_DESIGN_VAR:
            ScreenMarkSelected(0, 0);
            break;
        case Command::MOTION_TIMING: ShowTab(TAB_TIMING); break;
        case Command::MOTION_DESIGN: ShowTab(TAB_DESIGN); break;
        case Command::MOTION_CHECKS: ShowTab(TAB_CHECKS); break;
        case Command::MOTION_OUTPUT: ShowTab(TAB_OUTPUT); break;
        case Command::MOTION_UNCERTAINTY: ShowTab(TAB_UNCERTAINTY); break;
        case Command::MOTION_TRACK_UNCERTAINTY:
            if(SS.TrackSelectedUncertainty()) ShowTab(TAB_UNCERTAINTY);
            break;
        case Command::MOTION_SPLINES:
            if(moving()) Act::PathsAsSplines(g->h);
            break;
        case Command::MOTION_MAKE_SIGNED: {
            // The distance selected, and the line it's along, if that's too.
            SS.GW.GroupSelection();
            const auto &gs = SS.GW.gs;
            hConstraint hc = {};
            for(hConstraint c : gs.constraint) {
                Constraint *k = SK.constraint.FindByIdNoOops(c);
                if(k && k->type == Constraint::Type::PT_PT_DISTANCE) hc = c;
            }
            hEntity line = (gs.lineSegments == 1) ? gs.entity[0] : Entity::NO_ENTITY;
            if(!hc.v) {
                Error(_("Select a distance between two points first, and, if neither point is "
                        "constrained to be on a line, the line it's along."));
                break;
            }
            if(SS.MakeDistanceSigned(hc, line)) SS.GW.ClearSelection();
            break;
        }
        case Command::MOTION_MAKE_CHAIN: {
            // The base point, and the line to measure from, if that's too.
            SS.GW.GroupSelection();
            const auto &gs = SS.GW.gs;
            hEntity line = {};
            for(int i = 0; i < gs.entities; i++) {
                Entity *e = SK.entity.FindByIdNoOops(gs.entity[i]);
                if(e && e->type == Entity::Type::LINE_SEGMENT) line = e->h;
            }
            if(gs.points != 1 || gs.n != gs.points + (line.v ? 1 : 0)) {
                Error(_("Select the point that the arm's base is at, and, to measure its "
                        "joints and where it is from a line, that line."));
                break;
            }
            if(SS.DimensionAsChain(gs.point[0], line)) SS.GW.ClearSelection();
            break;
        }
        case Command::MOTION_LOCK:
        case Command::MOTION_UNLOCK: {
            SS.GW.GroupSelection();
            bool lock = (id == Command::MOTION_LOCK);
            if(SS.GW.gs.constraints == 0) {
                Error(_("Select the dimensions to lock against a drag that shapes a pose, "
                        "or to unlock."));
                break;
            }
            if(!SS.LockAgainstShaping(SS.GW.gs.constraint, lock)) {
                Error(lock ? _("Those dimensions are locked already, or a lock can't hold "
                               "them: a clearance only measures, and a dimension that "
                               "follows a joint angle is held by it.")
                           : _("None of those dimensions is locked."));
            }
            break;
        }
        case Command::MOTION_MAKE_RIGID: {
            std::vector<hEntity> entities = SS.SelectedBodyEntities();
            if(entities.empty()) {
                Error(_("Select the lines and curves to hold rigid, as one body: a link drawn "
                        "as several lines, say."));
                break;
            }
            if(SS.MakeRigid(entities)) SS.GW.ClearSelection();
            break;
        }
        case Command::MOTION_UNRIGID: {
            std::vector<hEntity> entities = SS.SelectedBodyEntities();
            if(SS.Unrigid(entities, SS.GW.gs.constraint) == 0) {
                Error(_("None of what's selected is of a rigid body."));
                break;
            }
            SS.GW.ClearSelection();
            break;
        }
        case Command::MOTION_FULLY_DIMENSION: {
            std::vector<hEntity> entities = SS.SelectedBodyEntities();
            if(entities.empty()) {
                Error(_("Select the lines and curves to dimension till their shape is "
                        "determined."));
                break;
            }
            int added = SS.FullyDimension(entities);
            if(added == 0) {
                Message(_("Its shape is determined already, by its own dimensions or by what "
                          "it's joined to; nothing was added."));
            } else if(added > 0) {
                SS.GW.ClearSelection();
            }
            break;
        }
        case Command::MOTION_BRANCH_FLIPS: {
            std::vector<hEntity> entities = SS.SelectedBodyEntities();
            if(entities.empty() || SS.GW.gs.constraints > 0) {
                Error(_("Select the points, lines or curves to hold where they are, to find the "
                        "branch flips of the rest: the other arrangements that the constraints "
                        "allow it in, as an elbow bent the other way."));
                break;
            }
            std::string why;
            if(!SS.FindBranchFlips(entities, &why)) Error("%s", why.c_str());
            SS.ScheduleShowTW();
            break;
        }
        // The poses of the motion set mirrored across the line selected, in
        // the group's workplane: their dimensions, as the mirror has them.
        case Command::MOTION_MIRROR: {
            SS.GW.GroupSelection();
            const auto &gs = SS.GW.gs;
            if(gs.n != 1 || gs.lineSegments != 1 || gs.constraints > 0) {
                Error(_("Select one line, of any group, to mirror the poses of the motion set "
                        "across: a line through a joint of an arm mirrors what hangs from it, "
                        "and one square to a track, the track too."));
                break;
            }
            Act::MirrorMotionSet(SS.GW.activeGroup, gs.entity[0]);
            break;
        }
        case Command::MOTION_TOGGLE_PIN: {
            // A pin at the pose the group is at, or those ticked, of the
            // point or line selected; or a point and a line, the point held
            // on the line; or none, if there's one.
            SS.GW.GroupSelection();
            const auto &gs = SS.GW.gs;
            hEntity he = {}, on = {};
            if(gs.n == 1 && gs.points == 1) he = gs.point[0];
            if(gs.n == 1 && gs.lineSegments == 1) he = gs.entity[0];
            if(gs.n == 2 && gs.points == 1 && gs.lineSegments == 1) {
                he = gs.point[0];
                on = gs.entity[0];
            }
            if(!he.v) {
                Error(_("Select one point, or one line segment, of the active group to pin at "
                        "the pose it's at, or to unpin; or a point and a line, to hold the "
                        "point on the line."));
                break;
            }
            Act::TogglePin(he, on);
            break;
        }
        case Command::MOTION_SET_NEW:
        case Command::MOTION_SET_COPY:
            if(g) Act::NewMotionSet(g->h, id == Command::MOTION_SET_COPY);
            break;
        case Command::MOTION_SET_NEXT:
            if(!g || g->MotionSetCount() < 2) {
                Error(_("The active group has just the one motion set; make another with "
                        "Motion > New Motion Set."));
                break;
            }
            Act::SwitchMotionSet(g->h, (g->activeMotionSet + 1) % g->MotionSetCount());
            break;
        case Command::MOTION_SET_OTHERS:
            // The active group's paths, of every set but the tests, or back
            // to those of the set it's in.
            if(!g) break;
            Act::ShowOtherMotionSets(g->h, g->pathsShown != Group::PATHS_EVERY_SET);
            break;
        case Command::MOTION_DRIVE_SET_NEW:
            if(!g) break;
            SS.GW.GroupSelection();
            if(Act::NewDriveSet(g->h, SS.GW.gs.constraint)) SS.GW.ClearSelection();
            break;
        case Command::MOTION_DRIVE_SET_NEXT:
            if(g) SS.NextDriveSet(g->h);
            break;
        default: ssassert(false, "Unexpected menu ID");
    }
}

// The poses of the group's motion set mirrored across a line, in its
// workplane: their dimensions, as the mirror has them; and what was mirrored,
// said.
bool Act::MirrorMotionSet(hGroup hg, hEntity line) {
    std::string report;
    if(!SS.MirrorMotionSet(hg, line, &report)) {
        Error("%s", report.c_str());
        return false;
    }
    Message("%s", report.c_str());
    return true;
}

//-----------------------------------------------------------------------------
// The uncertainty tab: the inputs' ±, and what's tracked and what's measured,
// as they make it, at the pose the group's at. See uncertainty.cpp.
//-----------------------------------------------------------------------------

static std::string UncName(const Constraint &c) {
    return c.alias.empty() ? c.DescriptionString() : c.alias;
}

static std::string UncLength(double mm) {
    return ssprintf("%.3g %s", mm / SS.MmPerUnit(), SS.UnitName());
}

// The inputs it most comes from, as shares of its spread.
static std::string UncShares(const std::vector<SolveSpaceUI::UncertaintyShare> &shares) {
    std::string s;
    for(size_t i = 0; i < shares.size() && i < 3; i++) {
        Constraint *c = SK.constraint.FindByIdNoOops(shares[i].input);
        if(!c || shares[i].share < 0.005) continue;
        s += ssprintf("%s%s %.0f%%", s.empty() ? "" : ", ", UncName(*c).c_str(),
                      100 * shares[i].share);
    }
    return s;
}

void MotionWindow::ShowUncertainty(hGroup hg) {
    Group *g = SK.GetGroup(hg);
    SS.ScheduleUncertainty();
    const auto &u = SS.uncertainty;
    bool ofThis = (u.group == hg),
         current = u.valid && !u.finding && ofThis && u.keyGroup == hg && u.key == u.keyNow;
    Printf(true, "%Ft uncertainty%E  at the pose it's at, as the ± of its dimensions make it");
    Printf(false, "   %Fd%f%Ll%s  shown in the sketch: each point as ellipses holding "
                  "50, 90 and 99%% of where it may be; each rigid body where it may be",
           &ScreenUncHide, u.hidden ? CHECK_FALSE : CHECK_TRUE);

    // The inputs: the axes it drives first, then the rest that have a ±.
    Printf(true, "   %Ftinputs%E  (each ± as three standard deviations, unless spread "
                 "evenly; set on the dimension's page)");
    int listed = 0;
    for(bool axes : { true, false }) {
        for(const Constraint &c : SK.constraint) {
            if(c.group != hg || !c.CanHaveUncertainty() || c.IsActuated() != axes) continue;
            if(!axes && !c.HasUncertainty()) continue;
            std::string pm;
            if(c.uncRepeat > 0) pm += "± " + SS.UncertaintyValueString(c, c.uncRepeat) + " repeat";
            if(c.uncFixed > 0) {
                pm += std::string(pm.empty() ? "" : ", ") + "± " +
                      SS.UncertaintyValueString(c, c.uncFixed) + " fixed";
            }
            if(pm.empty()) pm = "(no ±: exact)";
            if(c.uncUniform && c.HasUncertainty()) pm += ", spread evenly";
            bool aims = ofThis && std::find(u.aiming.begin(), u.aiming.end(), c.h) != u.aiming.end();
            std::string name = UncName(c);
            Printf(false, "%Bp     %Fl%Ll%D%f%h%s%E%s  %s%s %Fg%s%E",
                   (listed & 1) ? 'd' : 'a', c.h.v, &TextWindow::ScreenSelectConstraint,
                   &TextWindow::ScreenHoverConstraint, name.c_str(), Pad(name, 24).c_str(),
                   axes ? "axis  " : "      ", pm.c_str(),
                   aims ? "(only aims this pose, so isn't an input here)" : "");
            listed++;
        }
    }
    if(listed == 0) {
        Printf(false, "     %Fg(none yet: select a dimension, and give it a ± on its page)%E");
    }

    // What's tracked, each as it's found.
    Printf(true, "   %Fttracked%E   %Fl%f%Ll[track selected]%E  %Fg(points, lines or "
                 "curves; a rigid body by any of them)%E",
           &ScreenUncTrack);
    for(size_t i = 0; i < g->uncTracked.size(); i++) {
        hEntity he = g->uncTracked[i];
        Entity *e = SK.entity.FindByIdNoOops(he);
        std::string name = !e           ? std::string("(deleted)") :
                           e->IsPoint() ? "point of " + e->DescriptionString()
                                        : e->DescriptionString();
        std::string found;
        if(current && ofThis) {
            for(const auto &b : u.bodies) {
                if(b.tracked != he) continue;
                found = ssprintf("rigid body: 99%% within %s;  most from %s",
                                 UncLength(b.reach99).c_str(), UncShares(b.shares).c_str());
            }
            for(const auto &p : u.points) {
                bool of = (p.point == he);
                if(e && !e->IsPoint()) {
                    for(int k = 0; k < ConstraintBase::CurvePoints(e); k++) of = of || p.point == e->point[k];
                }
                if(!of || p.axes == 0) continue;
                double k = SolveSpaceUI::UncertaintyRadius(p.axes, 2);
                std::string axes = UncLength(k * p.axis[0].Magnitude());
                for(int a = 1; a < p.axes; a++) axes += " × " + UncLength(k * p.axis[a].Magnitude());
                found += ssprintf("%s99%% within ± %s;  most from %s", found.empty() ? "" : ";  ",
                                  axes.c_str(), UncShares(p.shares).c_str());
            }
        }
        Printf(false, "%Bp     %s%s  %s  %Fl%Ll%D%f[untrack]%E", (i & 1) ? 'd' : 'a',
               name.c_str(), Pad(name, 24).c_str(), found.c_str(), (uint32_t)i, &ScreenUncUntrack);
    }
    if(g->uncTracked.empty()) {
        Printf(false, "     %Fg(nothing yet: select a point, or a line of a rigid body, and "
                      "track it)%E");
    }

    // And what only measures, with how far it may be off.
    // Of the pose it was last found at, in grey, while it's not found again;
    // so that the rows below stay put as the pose moves.
    if(ofThis && !u.dims.empty()) {
        Printf(true, "   %Ftmeasured%E  (± as three standard deviations%s)",
               current ? "" : "; at the pose it was last found at");
        for(size_t i = 0; i < u.dims.size(); i++) {
            const auto &d = u.dims[i];
            Constraint *c = SK.constraint.FindByIdNoOops(d.dim);
            if(!c) continue;
            std::string name = UncName(*c);
            Printf(false, "%Bp     %Fl%Ll%D%f%h%s%E%s  %Fp%s ± %s  %Fg%s%E", (i & 1) ? 'd' : 'a',
                   c->h.v, &TextWindow::ScreenSelectConstraint, &TextWindow::ScreenHoverConstraint,
                   name.c_str(), Pad(name, 24).c_str(), current ? 'd' : 'g',
                   SS.UncertaintyValueString(*c, d.value).c_str(),
                   SS.UncertaintyValueString(*c, 3 * d.sigma).c_str(), UncShares(d.shares).c_str());
        }
    }
    if(ofThis && !u.why.empty() && u.keyGroup == hg && u.key == u.keyNow) {
        Printf(true, "   %Fx%s%E", u.why.c_str());
    } else if(current && ofThis) {
        Printf(true, "   %Fg%s%E", ssprintf("(found in %.0f ms, to first order, from %d input%s)",
                                            u.ms, (int)u.inputs.size(),
                                            u.inputs.size() == 1 ? "" : "s").c_str());
    } else {
        Printf(true, "   %Fg(found once nothing's moving)%E");
    }
}

void MotionWindow::ScreenUncTrack(int link, uint32_t v) {
    SS.TrackSelectedUncertainty();
}

void MotionWindow::ScreenUncUntrack(int link, uint32_t v) {
    SS.UntrackUncertainty(SS.GW.activeGroup, (size_t)v);
}

void MotionWindow::ScreenUncHide(int link, uint32_t v) {
    Act::ShowUncertainty(SS.uncertainty.hidden);
}

// Only what's drawn; not undone.
bool Act::ShowUncertainty(bool shown) {
    SS.uncertainty.hidden = !shown;
    SS.ScheduleUncertainty();
    SS.GW.Invalidate();
    SS.ScheduleShowMW();
    return true;
}

} // namespace SolveSpace
