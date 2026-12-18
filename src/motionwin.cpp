//-----------------------------------------------------------------------------
// The motion window: how the active group's moves between its poses go in
// time. Playing them, and going to a time; a table of the moves, how long each
// takes and speeds up for, and what set that; a table of the dimensions that
// drive any move, their limits, and how fast each goes, and speeds up or slows
// down, in the move that S is in and the most in any; and a table of plots, a
// row for each of those dimensions, of its value, speed and acceleration
// against time, which S can be moved along by clicking or dragging on them.
// And in both, for each point that two or more of those dimensions place, as
// x and y place the tip of an arm, how fast the point itself goes, and speeds
// up, in whatever direction, and how far it has gone along its path.
// What can be changed is in the colour of a link, and hovering over anything
// in the tables says what it is, and how it can be changed, if it can.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"

namespace SolveSpace {

// The widths of the columns of the tables, in characters.
static const int TIME_COLS = 12, RAMP_COLS = 12, SHAPE_COLS = 20, BLEND_COLS = 16,
                 WHY_COLS = 36;
// That of the moves, wider for the poses' names, if they're long; as found
// each time the window's shown.
static int MOVE_COLS = 12;
static const int NAME_COLS = 23, RATE_COLS = 12;
// How many times through all of the moves the plots are found at.
static const int CURVE_SAMPLES = 600;

// A dimension's units: degrees for angles, the sketch's for distances, and
// none for ratios. A point's are the sketch's.
static int UnitOf(const Constraint *c) {
    if(c->type == Constraint::Type::ANGLE) return MotionWindow::UNIT_ANGLE;
    if(c->ValueIsDistance()) return MotionWindow::UNIT_DISTANCE;
    return MotionWindow::UNIT_NONE;
}
// A speed or acceleration, short, to keep the tables narrow: to a tenth; or
// below a tenth, to a hundredth; or below that, in powers of ten.
static std::string RateNumber(double v) {
    double a = fabs(v);
    // Found by differences, a rate that's really nothing comes out as a
    // little more, like 7e-37, from rounding.
    if(a < 1e-9) return "0";
    if(a >= 0.095) return ssprintf("%.1f", v);
    if(a >= 0.00995) return ssprintf("%.2f", v);
    std::string s = ssprintf("%.1e", v);
    // As 3.2e-3, not 3.2e-03.
    size_t e = s.find('e');
    if(e != std::string::npos) {
        std::string sign = (s[e + 1] == '-') ? "-" : "";
        size_t digits = s.find_first_not_of("+-0", e + 1);
        s = s.substr(0, e + 1) + sign + ((digits == std::string::npos) ? "0" : s.substr(digits));
    }
    return s;
}
// A value, or how fast that changes a second, or a second per second, in
// those units.
static std::string InUnits(int unit, double v, int per) {
    std::string after = (per == 0) ? "" : (per == 1) ? "/s" : "/s²";
    if(per > 0) {
        if(unit == MotionWindow::UNIT_ANGLE) return RateNumber(v) + "°" + after;
        if(unit == MotionWindow::UNIT_DISTANCE) {
            return RateNumber(v / SS.MmPerUnit()) + " " + SS.UnitName() + after;
        }
        return RateNumber(v) + after;
    }
    if(unit == MotionWindow::UNIT_ANGLE) return SS.DegreeToString(v) + "°" + after;
    if(unit == MotionWindow::UNIT_DISTANCE) {
        return SS.MmToString(v, /*editable=*/true) + " " + SS.UnitName() + after;
    }
    return ssprintf("%.3g", v) + after;
}
// A limit, or a peak, of how fast it changes; a limit of zero is none.
static std::string RateString(int unit, double v, bool accel) {
    if(v <= 0) return "none";
    return InUnits(unit, v, accel ? 2 : 1);
}
static std::string RateString(const Constraint *c, double v, bool accel) {
    return RateString(UnitOf(c), v, accel);
}

// Padding, after what's in a column, to the next one: at least a space.
static std::string Pad(const std::string &str, int cols) {
    return SS.MW.PadToColumns(str + " ", cols).substr(str.size());
}

static RgbaColor TableColor(const float *table, char c) {
    return RgbaColor::FromFloat(table[c*3+0], table[c*3+1], table[c*3+2]);
}

// A point whose motion is followed, by the dimensions that place it, if any.
static std::string PointName(hEntity he) {
    const auto &tm = SS.poseTiming;
    auto at = std::find(tm.points.begin(), tm.points.end(), he);
    size_t i = at - tm.points.begin();
    if(at == tm.points.end() || i >= tm.pointDims.size()) return SS.PosePointName(he, {});
    return SS.PosePointName(he, tm.pointDims[i]);
}

void MotionWindow::Init() {
    if(!window) {
        window = Platform::CreateWindow(Platform::Window::Kind::TOOL, SS.GW.window);
        if(window) {
            canvas = CreateRenderer();

            using namespace std::placeholders;
            window->onClose = []() {
                SS.MW.HideEditControl();
                SS.GW.showMotionWindow = false;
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
                } else if(event.type == MouseEvent::Type::RELEASE) {
                    scrubbing = false;
                    user.at = GetMilliseconds();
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
            window->onRender = std::bind(&MotionWindow::Paint, this);
            window->onEditingDone = [this](std::string s) {
                UserActed();
                EditControlDone(s);
            };
            window->onScrollbarAdjusted = std::bind(&MotionWindow::ScrollbarEvent, this, _1);
            window->SetMinContentSize(370, 370);
        }
    }

    MakeColorTable(fgColors, fgColorTable);
    MakeColorTable(bgColors, bgColorTable);
    HideEditControl();
    edit = {};
    scrubbing = false;
    scrubRemembered = false;
    shownTip.clear();
    scrollPos = 0;
    ClearScreen();
    Show();
}

void MotionWindow::AddTip(int col0, int col1, const std::string &text) {
    if(rows < 1) return;
    tips.push_back({ rows - 1, col0, col1, text });
}

const MotionWindow::Tip *MotionWindow::TipAt(int row, int col) {
    for(const Tip &tip : tips) {
        if(tip.row == row && col >= tip.col0 && col < tip.col1) return &tip;
    }
    return NULL;
}

void MotionWindow::SyncPushStatus() {
    bool there = SS.GW.showMotionWindow && tab == TAB_CHECKS && pushedGroup.v &&
                 pushedGroup == SS.GW.activeGroup;
    SS.SetStatus("motion.push", there ? SS.clearances.pushed : std::string());
}

void MotionWindow::Show() {
    SyncPushStatus();
    // Hidden, it's shown when it's next shown.
    if(window && !window->IsVisible()) return;

    ClearScreen();
    tips.clear();
    plots.clear();
    plotHeaderRow = -1;
    curveTime.clear();
    poseTimes.clear();
    totalTime = 0;
    nowTime = 0;

    // Which group's motion, and the tabs; then the tab shown, once there are
    // moves to show, or else how to make them. And under each, what the
    // tools have drawn over the sketch.
    Group *g = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    group = g ? g->h : hGroup{};
    Printf(false, "");
    ShowTabs(g);
    // The uncertainty is of the pose it's at, which needs no moves.
    if(tab == TAB_UNCERTAINTY && g) {
        ShowUncertainty(g->h);
    } else if(!ShowHowToBegin(g)) {
        switch(tab) {
            case TAB_DESIGN:
                ShowDesign(g->h);
                break;
            case TAB_CHECKS:
                ShowClearances(g->h);
                ShowWatched(g->h);
                ShowNearSingular(g->h);
                ShowSweepGap(g->h);
                break;
            case TAB_OUTPUT:
                ShowOutput(g->h);
                break;
            default:
                ShowMotion();
                break;
        }
    }
    ShowOverlays();

    Printf(false, "");
    KeepEditWithRow();
    // Drawn again only if that's changed what's shown; as at each step of a
    // drag that the walk, which it's found from, isn't done with, it hasn't.
    // Drawing it takes long, with as many lines as the plots have.
    uint64_t print = ShownPrint();
    if(window && print != shownPrint) {
        shownPrint = print;
        Resize();
    }
    if(window) {
        PlaceEditor();
        FindHovered();
    }
    user.shownSince = true;
    user.heldBack = false;
}

// As the Property Browser's: held back, while the user's at work here, if it
// would move or change the links where the user is.
bool MotionWindow::ShowUnlessHeld() {
    if(!HoldsRedraw() || !window->IsVisible()) {
        Show();
        return true;
    }
    if(!TryHeld()) return false;
    HeldRows held;
    SaveRows(&held);
    uint64_t layout = LayoutPrint(), print = shownPrint;
    std::vector<Tip> wasTips;
    std::vector<PlotRow> wasPlots;
    std::vector<double> wasCurveTime, wasPoseTimes;
    std::swap(wasTips, tips);
    std::swap(wasPlots, plots);
    std::swap(wasCurveTime, curveTime);
    std::swap(wasPoseTimes, poseTimes);
    hGroup wasGroup = group;
    int wasPlotHeaderRow = plotHeaderRow;
    double wasTotalTime = totalTime, wasNowTime = nowTime;
    user.trying = true;
    Show();
    user.trying = false;
    if(LayoutPrint() == layout) return true;
    RestoreRows(held);
    std::swap(wasTips, tips);
    std::swap(wasPlots, plots);
    std::swap(wasCurveTime, curveTime);
    std::swap(wasPoseTimes, poseTimes);
    group = wasGroup;
    plotHeaderRow = wasPlotHeaderRow;
    totalTime = wasTotalTime;
    nowTime = wasNowTime;
    if(shownPrint != print) {
        shownPrint = print;
        Resize();
    }
    HoldBack();
    return false;
}

uint64_t MotionWindow::ShownPrint() const {
    ShownPrinter p;
    auto add = [&](double v) { p.Number(v); };
    auto addAll = [&](const std::vector<double> &v) {
        p.Word(v.size());
        if(!v.empty()) p.Bytes(v.data(), v.size() * sizeof(double));
    };
    PrintRows(&p);
    add(plotHeaderRow); add(totalTime); add(nowTime);
    addAll(curveTime);
    addAll(poseTimes);
    for(const PlotRow &pr : plots) {
        add(pr.dim.v); add(pr.point.v); add(pr.unit); add(pr.color); add(pr.row);
        for(int q = 0; q < 3; q++) {
            addAll(pr.curve[q]);
            add(pr.low[q]); add(pr.high[q]); add(pr.limit[q]);
        }
    }
    for(const Tip &t : tips) {
        add(t.row); add(t.col0); add(t.col1);
        p.Bytes(t.text.data(), t.text.size());
    }
    return p.h;
}

void MotionWindow::ShowMotion() {
    Group *g = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    if(!g || g->PoseCount() < 2 || !g->PoseModeActive()) return;
    hGroup hg = g->h;
    int n = g->PoseCount();
    MOVE_COLS = 12;
    for(int k = 0; k + 1 < n; k++) {
        MOVE_COLS = std::max(MOVE_COLS, (int)g->PoseMoveName(k).size() + 2);
        MOVE_COLS = std::max(MOVE_COLS, (int)g->PoseTitle(k + 1).size() + 7);
    }
    const auto &tm = SS.poseTiming;
    // Not yet walked along the moves, which the next regeneration does; and
    // when anything's changed, as they were last walked, till they are again,
    // as after a drag.
    if(tm.group != hg || (int)tm.moves.size() != n - 1) {
        Printf(false, "   %Fg(not timed yet)%E");
        return;
    }
    // The move that S is in, whose drivers are chosen, and whose peaks are
    // shown.
    int chosen = g->PoseDriversTo(g->poseS) - 1;
    // Each pose at the time it's reached, or where it's blended past, half way
    // through the blend.
    if(tm.start.size() != tm.moves.size() || (int)tm.blend.size() != n) {
        Printf(false, "   %Fg(not timed yet)%E");
        return;
    }
    poseTimes.push_back(0);
    for(int at = 1; at + 1 < n; at++) poseTimes.push_back(tm.start[at] + tm.blend[at] / 2);
    totalTime = tm.start.back() + tm.moves.back().time;
    poseTimes.push_back(totalTime);
    nowTime = SS.PoseTimeNow(hg);

    // Playing, and going to a time.
    bool playing = SS.posePlay.playing && SS.posePlay.group == hg;
    double speed = (SS.posePlay.speed > 0) ? SS.posePlay.speed : 1;
    std::string speedText = ssprintf("%.3gx", speed), nowText = ssprintf("%.3f s", nowTime),
                totalText = ssprintf("%.4g s", totalTime), sText = ssprintf("%.3f", g->poseS);
    Printf(true, "%Bd   %Fl%L<%D%f[< step]%E  %Fl%Ly%D%f[%s]%E  %Fl%L>%D%f[step >]%E   "
                  "%Fl%Ll%D%f%s%E loop   speed %s %Fl%Ls%D%f[change]%E   "
                  "at %Fl%Lt%D%f%s%E of %s   S %s",
           hg.v, &TextWindow::ScreenPoseStep, hg.v, &TextWindow::ScreenPosePlay,
           playing ? "stop" : "play", hg.v, &TextWindow::ScreenPoseStep,
           hg.v, &TextWindow::ScreenPoseLoop, SS.posePlay.loop ? CHECK_TRUE : CHECK_FALSE,
           speedText.c_str(), hg.v, &ScreenChangeSpeed,
           hg.v, &ScreenChangeTimeNow, nowText.c_str(), totalText.c_str(), sText.c_str());
    Printf(false, "   %Flblue%E: click to change   white: worked out   %Fggray%E: doesn't "
                  "apply   %Fxred%E: over its limit");

    // The moves.
    Printf(true, "%Ft moves%E");
    std::string header = "   " + PadToColumns("move", MOVE_COLS) +
                         PadToColumns("time", TIME_COLS) +
                         PadToColumns("speeds up", RAMP_COLS) +
                         PadToColumns("shape", SHAPE_COLS) +
                         PadToColumns("blend at next", BLEND_COLS) +
                         PadToColumns("set by", WHY_COLS) + "freedom";
    Printf(false, "%Ft%s%E", header.c_str());
    const auto &walk = SS.poseWalk;
    bool walked = walk.group == hg && (int)walk.segmentDof.size() == n - 1 &&
                  (int)walk.segmentSolved.size() == n - 1;
    // What the walks and blends find wrong with a move comes and goes as they
    // finish, so it isn't printed between the moves, whose links it would
    // move; but below everything that can be clicked, as the last rows.
    struct MoveNote {
        bool here;
        char color;
        std::string text, tip;
    };
    std::vector<MoveNote> notes;
    auto showNotes = [&]() {
        if(notes.empty()) return;
        Printf(true, "%Ft notes%E");
        for(const MoveNote &note : notes) {
            Printf(false, "%Bp   %Fp%s%E", note.here ? 'i' : 'd', note.color,
                   note.text.c_str());
            AddTip(0, MAX_COLS, note.tip);
        }
    };
    for(int k = 0; k + 1 < n; k++) {
        const SolveSpaceUI::PoseMoveTiming &m = tm.moves[k];
        int to = k + 1;
        uint32_t link = TextWindow::PoseLink(hg, to);
        bool typed = (m.why == SolveSpaceUI::MOVE_TIME_TYPED);
        Constraint *by = SK.constraint.FindByIdNoOops(m.limitedBy);
        std::string byName = by ? by->DescriptionString() : std::string("?");
        if(m.limitedByPoint.v) byName = PointName(m.limitedByPoint);
        std::string move = g->PoseMoveName(k),
                    time = ssprintf("%.4g s", m.time), ramp = ssprintf("%.3g s", m.accel),
                    smooth = g->PoseShapeName(to),
                    why, freedom;
        // By a law, it speeds up for half of it, as the law has it.
        bool lawful = (m.law != Group::LAW_TRAPEZOID);
        if(lawful) ramp = "-";
        switch(m.why) {
            case SolveSpaceUI::MOVE_TIME_TYPED:   why = "typed"; break;
            case SolveSpaceUI::MOVE_TIME_DEFAULT: why = "no limits, so a second"; break;
            case SolveSpaceUI::MOVE_TIME_SPEED:   why = "the speed limit of " + byName; break;
            case SolveSpaceUI::MOVE_TIME_ACCEL:
                why = "the acceleration limit of " + byName;
                break;
            // Slowed for it in the blend at either end, more than for its own;
            // said shorter, to fit.
            case SolveSpaceUI::MOVE_TIME_BLEND_SPEED:
                why = "blend at " + g->PoseTitle(m.blendAt) + ": speed limit of " + byName;
                break;
            case SolveSpaceUI::MOVE_TIME_BLEND_ACCEL:
                why = "blend at " + g->PoseTitle(m.blendAt) + ": accel limit of " + byName;
                break;
        }
        char freedomColor = 's';
        if(!walked) {
            freedomColor = 'g';
        } else if(!walk.segmentSolved[k]) {
            freedom = "can't be solved";
            freedomColor = 'x';
        } else if(walk.segmentDof[k] > 0) {
            freedom = ssprintf("%d degree%s of freedom", walk.segmentDof[k],
                               walk.segmentDof[k] == 1 ? "" : "s");
            freedomColor = 'm';
        } else {
            freedom = "fully driven";
        }
        if(walked && to < (int)walk.mismatch.size() && walk.mismatch[to]) {
            freedom += freedom.empty() ? "arrives differently" : ", arrives differently";
            if(freedomColor == 's') freedomColor = 'm';
        }
        // Or otherwise than the pose is defined, as the Property Browser says.
        if(walked && to < (int)walk.offDefined.size() && !walk.offDefined[to].empty()) {
            freedom += freedom.empty() ? "arrives off" : ", arrives off";
            freedomColor = 'x';
        }
        // At the pose it goes to, if another goes on from there: whether the
        // two are blended, by how much, how long they overlap, and how far
        // that misses the pose; and what goes furthest past its limit in it.
        bool hasNext = (to + 1 < n);
        double f = hasNext ? g->poseBlend[to] : 0, overlap = hasNext ? tm.blend[to] : 0;
        std::string how, overlapText, miss, past;
        bool overLimit = false;
        int unsolved = 0;
        if(hasNext) {
            how = (f > 0) ? ssprintf("%.3g", f) : std::string("stop");
            if(f > 0 && tm.joints.empty()) {
                overLimit = true;
                miss = "nothing to blend in: no joints drive any move";
            } else if(f > 0) {
                overlapText = ssprintf(" (%.3g s)", overlap);
                const auto &misses = tm.blendMiss[to];
                double most = 0;
                size_t worst = 0;
                for(size_t i = 0; i < misses.size(); i++) {
                    if(misses[i] > most) {
                        most = misses[i];
                        worst = i;
                    }
                }
                if(most > 0 && worst < tm.points.size()) {
                    miss = PointName(tm.points[worst]) + " misses " + g->PoseTitle(to) +
                           " by " + SS.MmToString(most, /*editable=*/true) + " " +
                           SS.UnitName();
                }
                const auto &bw = tm.blendWindows[to];
                double furthest = 1 + 1e-6;
                auto against = [&](double v, double limit, int unit, bool accel,
                                   const std::string &name) {
                    if(limit <= 0 || v / limit <= furthest) return;
                    furthest = v / limit;
                    past = name + (accel ? " speeds up at " : " goes at ") +
                           RateString(unit, v, accel) + ", over its " +
                           RateString(unit, limit, accel);
                };
                for(size_t i = 0; bw.solved && i < tm.dims.size() && i < bw.peakSpeed.size();
                    i++) {
                    Constraint *c = SK.constraint.FindByIdNoOops(tm.dims[i]);
                    if(!c) continue;
                    against(bw.peakSpeed[i], c->maxSpeed, UnitOf(c), false,
                            c->DescriptionString());
                    against(bw.peakAccel[i], c->maxAccel, UnitOf(c), true,
                            c->DescriptionString());
                }
                for(size_t i = 0;
                    bw.solved && i < tm.points.size() && i < bw.pointPeakSpeed.size(); i++) {
                    const Group::PointMotion *pm = g->PointMotionOf(tm.points[i]);
                    if(!pm) continue;
                    against(bw.pointPeakSpeed[i], pm->maxSpeed, UNIT_DISTANCE, false,
                            PointName(tm.points[i]));
                    against(bw.pointPeakAccel[i], pm->maxAccel, UNIT_DISTANCE, true,
                            PointName(tm.points[i]));
                }
                if(!past.empty()) overLimit = true;
                // Or not solved through, so that how fast anything goes in it
                // isn't known, nor counted.
                unsolved = SS.PoseBlendUnsolved(to);
                if(unsolved == 1) overLimit = true;
            }
        }
        std::string blend = how + overlapText;

        bool here = (k == chosen);
        Printf(false, "%Bp  %s%Fl%Lg%D%f%s%E%s%Fl%Lw%D%f%s%E%s%Fp%Lp%D%f%s%E%s"
                      "%Fl%Lj%D%f%s%E%s%Fp%Lp%D%f%s%E%Fd%s%E%s%s%s%Fp%s%E",
               here ? 'i' : ((k & 1) ? 'd' : 'a'), here ? ">" : " ",
               link, &TextWindow::ScreenPoseGo, move.c_str(), Pad(move, MOVE_COLS).c_str(),
               link, &ScreenChangeMoveTime, time.c_str(), Pad(time, TIME_COLS).c_str(),
               (typed && !lawful) ? 'l' : 'd', (typed && !lawful) ? (int)'r' : (int)NOT_A_LINK,
               link, &ScreenChangeRamp, ramp.c_str(), Pad(ramp, RAMP_COLS).c_str(),
               link, &ScreenChangeJerk, smooth.c_str(), Pad(smooth, SHAPE_COLS).c_str(),
               overLimit ? 'x' : (unsolved == 2 ? 'g' : 'l'), hasNext ? (int)'b' : (int)NOT_A_LINK, link,
               &ScreenChangeBlend, how.c_str(), overlapText.c_str(),
               Pad(blend, BLEND_COLS).c_str(),
               why.c_str(), Pad(why, WHY_COLS).c_str(),
               freedomColor, freedom.c_str());
        int col = 3;
        AddTip(col, col + MOVE_COLS,
               ssprintf("go to %s, which chooses this move, for what drives it and for its "
                        "peaks", g->PoseTitle(to).c_str()));
        col += MOVE_COLS;
        AddTip(col, col + TIME_COLS, typed ?
               "typed: click to change it, to auto, seconds, or seconds and how long it "
               "speeds up for" :
               "worked out, as quick as the limits allow: click to type a time instead");
        col += TIME_COLS;
        AddTip(col, col + RAMP_COLS, lawful ?
               "by a cam law, which speeds up for half of the move, as the law has it" :
               typed ?
               "how long it speeds up for, and slows down for, at most half its time: "
               "click to change it, keeping its time" :
               "worked out from the limits: type the move's time to set this");
        col += RAMP_COLS;
        AddTip(col, col + SHAPE_COLS,
               "how it speeds up and slows down: a trapezoid, or an S-curve, as smooth as the "
               "fraction of that time spent changing how hard, from 0, a trapezoid, whose "
               "acceleration jumps, to 1, whose acceleration never does but goes higher, "
               "twice as high; or by a cam law, for all of the move: cycloidal, harmonic, "
               "modified sine, modified trapezoid, 3-4-5 (least jerk) or 4-5-6-7 (least "
               "snap): click to change it");
        col += SHAPE_COLS;
        if(hasNext) {
            std::string tip =
                "at " + g->PoseTitle(to) + ", whether this move and the next are blended: "
                "the next starts while this one slows down, as a fraction, from 0, to stop "
                "there, of the shorter of the time this one slows down for and the next "
                "speeds up for, as made by the joints; more than 1 overlaps for longer, up to "
                "half of either move, which needs less acceleration to blend; and, in "
                "brackets, how long they overlap, the same both ways: click to change it";
            if(!miss.empty()) tip += "; " + miss;
            if(unsolved == 2) {
                tip += "; grey, as not solved through yet, so how fast anything goes in it "
                       "isn't counted: put off while dragging, and solved once the drag's done";
            }
            AddTip(col, col + BLEND_COLS, tip);
        } else {
            AddTip(col, col + BLEND_COLS, "the last move, which no other follows");
        }
        col += BLEND_COLS;
        AddTip(col, col + WHY_COLS,
               "what set the move's time: typed, or the limit that any quicker would go past, "
               "in it, or in the blend at either end of it");
        col += WHY_COLS;
        AddTip(col, MAX_COLS, "from walking the move: whether what drives it is enough to "
                              "make it");

        // And what it takes past its limits; which is only shown, the move
        // being made as it was taught.
        if(walked && k < (int)walk.pastLimits.size() && !walk.pastLimits[k].empty()) {
            std::string names;
            for(hConstraint hc : walk.pastLimits[k]) {
                names += (names.empty() ? "" : ", ") + Constraint::NameOf(hc);
            }
            notes.push_back({ here, 'x', move + ": past the limits of " + names,
                              "found walking the move; the move goes as it was taught, and "
                              "only drags are held to the limits" });
        }
        // And where it comes near a singular position, as an arm reaching out
        // straight, where its joints turn far for a little of its tip's way.
        if(walked && SS.PoseNearSingularIn(k)) {
            int at = walk.leastConditionAt[k];
            double t = (at >= 0 && tm.steps > 0) ? SS.PoseTimeAtS(hg, (double)at / tm.steps)
                                                 : NAN;
            if(fabs(t) < 1e-9) t = 0;
            std::string when = std::isfinite(t) ? ssprintf(", at %.3g s", t) : std::string();
            std::string against = ssprintf("%.2g", walk.leastCondition[k]);
            notes.push_back({ here, 'm',
                              move + ": near singular" + when + ", " + against + " of usual",
                              "found walking the move: how near the solve comes to losing "
                              "rank, against how it usually is through the moves; the "
                              "paths are orange there; see the motion tools" });
        }

        // And likewise, in red, what the blend at the pose it goes to can't do:
        // with nothing to blend in, or going furthest past its limit in it. Put
        // off while dragging, it's only the blend's own cell that's grey.
        if(overLimit && unsolved == 1) {
            notes.push_back({ here, 'x',
                              "blending at " + g->PoseTitle(to) + ": can't be solved through, "
                              "so how fast anything goes in it isn't counted",
                              "solving through the blend failed, so the peaks of the moves "
                              "either side of it, and in any, leave it out" });
        } else if(overLimit) {
            std::string what = past.empty() ? miss : past;
            notes.push_back({ here, 'x', "blending at " + g->PoseTitle(to) + ": " + what,
                              past.empty() ?
                              "a blend is made by the joints, and nothing drives any move by "
                              "them" :
                              "the most past its limit of anything in the blend, as found by "
                              "solving through it: overlap the moves for longer, blending "
                              "more gently, or slow them down" });
        }
    }
    if(tm.dims.empty()) {
        Printf(true, "   %Fg(nothing drives any move)%E");
        showNotes();
        return;
    }

    // The dimensions that drive any move: their limits, and how fast each
    // goes, and speeds up or slows down, in the move and in any.
    const auto &move = tm.moves[chosen];
    // Of the blends at either end of it, any that isn't solved, which its
    // peaks leave out, as said with the moves.
    std::string uncounted;
    for(int at : { chosen, chosen + 1 }) {
        if(!SS.PoseBlendUnsolved(at)) continue;
        uncounted += (uncounted.empty() ? "" : " or ") + g->PoseTitle(at);
    }
    std::string moveName = "in " + SK.GetGroup(hg)->PoseMoveName(chosen);
    Printf(true, "%Ft dimensions%E  %Fg(that drive any move, or are watched: their limits, "
                 "and how fast each goes, and speeds up)%E");
    Printf(false, "%Ft%s%s%sin any move%E",
           std::string(3 + NAME_COLS + 2 * RATE_COLS, ' ').c_str(), moveName.c_str(),
           Pad(moveName, 2 * RATE_COLS).c_str());
    header = "   " + PadToColumns("dimension", NAME_COLS) + PadToColumns("max speed", RATE_COLS) +
             PadToColumns("max accel", RATE_COLS) + PadToColumns("speed", RATE_COLS) +
             PadToColumns("accel", RATE_COLS) + PadToColumns("speed", RATE_COLS) + "accel";
    Printf(false, "%Ft%s%E", header.c_str());
    for(size_t i = 0; i < tm.dims.size(); i++) {
        Constraint *c = SK.constraint.FindByIdNoOops(tm.dims[i]);
        if(!c) continue;
        int to = chosen + 1, state = c->TimedStateIn(to);
        bool settable = SS.PosePeakCanBeSet(hg, to, c->h);
        // In the move, and in the blends at either end of it, which it goes on
        // through.
        double pv, pa, av = tm.peakSpeed[i], aa = tm.peakAccel[i];
        SolveSpaceUI::PoseMovePeaks(move, i, /*point=*/false, &pv, &pa);
        // Over its limit, which only a move with its time typed can be, or a
        // blend.
        auto over = &SolveSpaceUI::PosePeakOver;
        // In the move: a link, if it can be set; nothing, if it's held there.
        auto peakColor = [&](double v, double limit) {
            if(over(v, limit)) return 'x';
            if(settable) return 'l';
            if(state == Constraint::POSE_HELD) return 'g';
            return 'd';
        };
        std::string name = c->DescriptionString(),
                    vmax = RateString(c, c->maxSpeed, false),
                    amax = RateString(c, c->maxAccel, true),
                    vin = (pv > 0) ? RateString(c, pv, false) : "0",
                    ain = (pa > 0) ? RateString(c, pa, true) : "0",
                    vany = (av > 0) ? RateString(c, av, false) : "0",
                    aany = (aa > 0) ? RateString(c, aa, true) : "0";
        Printf(false, "%Bp   %Fp%Ll%D%f%h%s%E%s"
                      "%Fl%Ls%D%f%h%s%E%s%Fl%La%D%f%h%s%E%s"
                      "%Fp%Lp%D%f%h%s%E%s%Fp%Lp%D%f%h%s%E%s"
                      "%Fp%s%E%s%Fp%s%E",
               (i & 1) ? 'd' : 'a',
               TextWindow::KindColor(c), c->h.v, &TextWindow::ScreenSelectConstraint,
               &TextWindow::ScreenHoverConstraint, name.c_str(), Pad(name, NAME_COLS).c_str(),
               c->h.v, &ScreenChangeLimit, &TextWindow::ScreenHoverConstraint, vmax.c_str(),
               Pad(vmax, RATE_COLS).c_str(),
               c->h.v, &ScreenChangeLimit, &TextWindow::ScreenHoverConstraint, amax.c_str(),
               Pad(amax, RATE_COLS).c_str(),
               peakColor(pv, c->maxSpeed), settable ? (int)'s' : (int)NOT_A_LINK, c->h.v,
               &ScreenChangePeak, &TextWindow::ScreenHoverConstraint, vin.c_str(),
               Pad(vin, RATE_COLS).c_str(),
               peakColor(pa, c->maxAccel), settable ? (int)'a' : (int)NOT_A_LINK, c->h.v,
               &ScreenChangePeak, &TextWindow::ScreenHoverConstraint, ain.c_str(),
               Pad(ain, RATE_COLS).c_str(),
               over(av, c->maxSpeed) ? 'x' : 'd', vany.c_str(), Pad(vany, RATE_COLS).c_str(),
               over(aa, c->maxAccel) ? 'x' : 'd', aany.c_str());

        std::string inMove = SK.GetGroup(hg)->PoseMoveName(chosen),
                    peakTip;
        if(settable) {
            peakTip = "in " + inMove + ", whose time is typed: click to set it; the move keeps "
                      "its time, and speeds up for as long as that takes";
        } else if(state == Constraint::POSE_HELD) {
            peakTip = "held in " + inMove + ", so it doesn't move";
        } else if(state == Constraint::POSE_FREE) {
            peakTip = "free in " + inMove + ", so it goes as the sketch takes it: worked out "
                      "from walking the move";
        } else if(move.why != SolveSpaceUI::MOVE_TIME_TYPED) {
            peakTip = "worked out, as " + inMove + " is as quick as the limits allow: type "
                      "its time to set this";
        } else {
            peakTip = "it doesn't change in " + inMove;
        }
        // And blended at either end, the most of that too.
        bool blended = (chosen < (int)tm.blend.size() && tm.blend[chosen] > 0) ||
                       (chosen + 1 < (int)tm.blend.size() && tm.blend[chosen + 1] > 0);
        if(blended) {
            peakTip += "; the most in it, or in the blend at either end of it, which it goes on "
                       "through";
            if(settable) peakTip += ", though a click sets the move's own";
            if(!uncounted.empty()) {
                peakTip += "; but not the blend at " + uncounted + ", which isn't solved";
            }
        }
        int col = 3;
        AddTip(col, col + NAME_COLS, "click to select it in the sketch");
        col += NAME_COLS;
        AddTip(col, col + RATE_COLS, "the fastest it may go, in its units a second: click to "
                                     "change it, or to none; moves timed auto keep to it");
        col += RATE_COLS;
        AddTip(col, col + RATE_COLS, "the most it may speed up or slow down, in its units a "
                                     "second per second: click to change it, or to none");
        col += RATE_COLS;
        AddTip(col, col + 2 * RATE_COLS, peakTip);
        col += 2 * RATE_COLS;
        AddTip(col, MAX_COLS, "worked out: the most in any of the moves, and of the blends "
                              "between them, solved for; red, where a move with its time "
                              "typed, or a blend, goes past a limit");
    }
    // And the points that two or more of them place, or that are followed:
    // how fast each goes, and speeds up, itself, in whatever direction; with
    // limits of their own, if set, which moves timed auto keep to, along a
    // path that bends too; and in a move with its time typed, its peaks set
    // by clicking them, as for a dimension that drives it.
    std::string inMove = SK.GetGroup(hg)->PoseMoveName(chosen);
    for(size_t i = 0; i < tm.points.size() && i < tm.pointDims.size(); i++) {
        Entity *e = SK.entity.FindByIdNoOops(tm.points[i]);
        if(!e || i >= move.pointPeakSpeed.size()) continue;
        const Group::PointMotion *pm = g->PointMotionOf(e->h);
        double maxSpeed = pm ? pm->maxSpeed : 0, maxAccel = pm ? pm->maxAccel : 0;
        bool settable = SS.PosePointPeakCanBeSet(hg, chosen + 1, e->h);
        double pv, pa, av = tm.pointPeakSpeed[i], aa = tm.pointPeakAccel[i];
        SolveSpaceUI::PoseMovePeaks(move, i, /*point=*/true, &pv, &pa);
        auto over = &SolveSpaceUI::PosePeakOver;
        auto peakColor = [&](double v, double limit) {
            if(over(v, limit)) return 'x';
            return settable ? 'l' : 'd';
        };
        std::string name = PointName(e->h),
                    vmax = RateString(UNIT_DISTANCE, maxSpeed, false),
                    amax = RateString(UNIT_DISTANCE, maxAccel, true),
                    vin = (pv > 0) ? RateString(UNIT_DISTANCE, pv, false) : "0",
                    ain = (pa > 0) ? RateString(UNIT_DISTANCE, pa, true) : "0",
                    vany = (av > 0) ? RateString(UNIT_DISTANCE, av, false) : "0",
                    aany = (aa > 0) ? RateString(UNIT_DISTANCE, aa, true) : "0";
        Printf(false, "%Bp   %Fl%Ll%D%f%h%s%E%s"
                      "%Fl%Ls%D%f%h%s%E%s%Fl%La%D%f%h%s%E%s"
                      "%Fp%Lp%D%f%h%s%E%s%Fp%Lp%D%f%h%s%E%s"
                      "%Fp%s%E%s%Fp%s%E",
               ((tm.dims.size() + i) & 1) ? 'd' : 'a',
               e->h.v, &TextWindow::ScreenSelectEntity, &TextWindow::ScreenHoverEntity,
               name.c_str(), Pad(name, NAME_COLS).c_str(),
               e->h.v, &ScreenChangePointLimit, &TextWindow::ScreenHoverEntity, vmax.c_str(),
               Pad(vmax, RATE_COLS).c_str(),
               e->h.v, &ScreenChangePointLimit, &TextWindow::ScreenHoverEntity, amax.c_str(),
               Pad(amax, RATE_COLS).c_str(),
               peakColor(pv, maxSpeed), settable ? (int)'s' : (int)NOT_A_LINK, e->h.v,
               &ScreenChangePointPeak, &TextWindow::ScreenHoverEntity, vin.c_str(),
               Pad(vin, RATE_COLS).c_str(),
               peakColor(pa, maxAccel), settable ? (int)'a' : (int)NOT_A_LINK, e->h.v,
               &ScreenChangePointPeak, &TextWindow::ScreenHoverEntity, ain.c_str(),
               Pad(ain, RATE_COLS).c_str(),
               over(av, maxSpeed) ? 'x' : 'd', vany.c_str(), Pad(vany, RATE_COLS).c_str(),
               over(aa, maxAccel) ? 'x' : 'd', aany.c_str());

        std::string placedBy;
        for(size_t j = 0; j < tm.pointDims[i].size(); j++) {
            placedBy += ssprintf("%s%s%s", (j == 0) ? "" : ", ",
                                 (j > 0 && j + 1 == tm.pointDims[i].size()) ? "and " : "",
                                 Constraint::NameOf(tm.pointDims[i][j]).c_str());
        }
        std::string peakTip;
        if(settable) {
            peakTip = "in " + inMove + ", whose time is typed: click to set it; the move keeps "
                      "its time, and speeds up for as long as that takes";
        } else if(move.why != SolveSpaceUI::MOVE_TIME_TYPED) {
            peakTip = "worked out, as " + inMove + " is as quick as the limits allow: type "
                      "its time to set this";
        } else {
            peakTip = "it doesn't move in " + inMove;
        }
        bool blended = (chosen < (int)tm.blend.size() && tm.blend[chosen] > 0) ||
                       (chosen + 1 < (int)tm.blend.size() && tm.blend[chosen + 1] > 0);
        if(blended) {
            peakTip += "; the most in it, or in the blend at either end of it, which it goes on "
                       "through";
            if(settable) peakTip += ", though a click sets the move's own";
            if(!uncounted.empty()) {
                peakTip += "; but not the blend at " + uncounted + ", which isn't solved";
            }
        }
        int col = 3;
        AddTip(col, col + NAME_COLS, "the point of " + e->DescriptionString() +
                                     (placedBy.empty() ? std::string(", followed")
                                                       : " that " + placedBy + " place") +
                                     ": click to select it in the sketch");
        col += NAME_COLS;
        AddTip(col, col + RATE_COLS, "the fastest the point itself may go, in whatever "
                                     "direction: click to change it, or to none; moves timed "
                                     "auto keep to it, along curves too");
        col += RATE_COLS;
        AddTip(col, col + RATE_COLS, "the most it may speed up, or slow down, or turn, a second "
                                     "per second: click to change it, or to none");
        col += RATE_COLS;
        AddTip(col, col + 2 * RATE_COLS, peakTip + "; for distances square to each other, like "
                                         "x and y, the root of the sum of the squares of theirs");
        col += 2 * RATE_COLS;
        AddTip(col, MAX_COLS, "worked out: the most in any of the moves, and of the blends "
                              "between them, solved for; red, where a move with its time "
                              "typed, or a blend, goes past a limit");
    }

    // And the plots: at times through all of the moves, in order, with each
    // end of each stretch of speeding up, going steadily, and slowing down, of
    // each move as it's timed, found either side of it, where the acceleration
    // jumps; which includes where moves blended together start and stop
    // overlapping.
    std::vector<double> cuts, times;
    for(size_t k = 0; k < tm.moves.size(); k++) {
        const auto &m = tm.moves[k];
        double ta = min(m.accel, m.time / 2);
        for(double c : { 0.0, ta, m.time - ta, m.time }) cuts.push_back(tm.start[k] + c);
    }
    std::sort(cuts.begin(), cuts.end());
    const double eps = 1e-9 * max(1.0, totalTime);
    for(size_t p = 0; p + 1 < cuts.size(); p++) {
        double a = cuts[p], b = cuts[p + 1];
        if(b - a <= 2 * eps) continue;
        int count = max(2, (int)ceil(CURVE_SAMPLES * (b - a) / totalTime));
        for(int j = 0; j <= count; j++) {
            double t = a + (b - a) * j / count;
            times.push_back(max(a + eps, min(b - eps, t)));
        }
    }
    SolveSpaceUI::PoseTrajectory tr = SS.PoseCurves(hg, times),
                                 now = SS.PoseCurves(hg, { nowTime });
    if(!tr.solved || !now.solved) {
        showNotes();
        return;
    }
    curveTime = tr.time;

    Printf(true, "%Ft plots%E  %Fg(click or drag on them to move S to that time)%E");
    Printf(false, "   %Ftdimension%E");
    plotHeaderRow = rows - 1;
    Printf(false, "");
    // The range to plot each over: speeds and accelerations from zero, and to
    // the limits, on whichever side they go.
    auto range = [&](PlotRow *p) {
        for(int q = 0; q < 3; q++) {
            double lo = INFINITY, hi = -INFINITY;
            for(double v : p->curve[q]) {
                if(!std::isfinite(v)) continue;
                lo = min(lo, v);
                hi = max(hi, v);
            }
            if(q != VALUE && std::isfinite(lo)) {
                double limit = p->limit[q];
                lo = min(lo, 0.0);
                hi = max(hi, 0.0);
                if(limit > 0 && hi > 0) hi = max(hi, limit);
                if(limit > 0 && lo < 0) lo = min(lo, -limit);
            }
            if(!std::isfinite(lo)) {
                lo = -1;
                hi = 1;
            } else if(hi - lo <= 1e-9 * max(1.0, fabs(hi))) {
                lo -= 1;
                hi += 1;
            }
            p->low[q] = lo;
            p->high[q] = hi;
        }
    };
    // Its name, and beside the plots, where it is at the time S is at, and
    // how fast it goes, and speeds up, there.
    auto showName = [&](PlotRow *p, const std::string &text, uint32_t data, LinkFunction *select,
                        LinkFunction *hover, const std::string &tip,
                        const std::vector<std::string> &lines) {
        Printf(true, "   %Fp%Ll%D%f%h%s%E", p->color, data, select, hover, text.c_str());
        p->row = rows - 1;
        AddTip(3, 3 + PLOT_NAME_COLS, tip);
        for(const std::string &line : lines) {
            Printf(false, "   %Fg%s%E", line.c_str());
            AddTip(3, 3 + PLOT_NAME_COLS, "at the time that S is at: where it is, and how fast "
                                          "it goes, and speeds up, there");
        }
    };
    for(size_t i = 0; i < tr.dims.size(); i++) {
        Constraint *c = SK.constraint.FindByIdNoOops(tr.dims[i]);
        if(!c) continue;
        PlotRow p = {};
        p.dim = c->h;
        p.unit = UnitOf(c);
        p.color = TextWindow::KindColor(c);
        p.curve[VALUE] = tr.value[i];
        p.curve[SPEED] = tr.speed[i];
        p.curve[ACCEL] = tr.accel[i];
        p.limit[SPEED] = c->maxSpeed;
        p.limit[ACCEL] = c->maxAccel;
        range(&p);
        showName(&p, c->DescriptionString(), c->h.v, &TextWindow::ScreenSelectConstraint,
                 &TextWindow::ScreenHoverConstraint, "click to select it in the sketch",
                 { "at " + InUnits(p.unit, now.value[i][0], 0),
                   "going " + InUnits(p.unit, now.speed[i][0], 1),
                   "speeding up " + InUnits(p.unit, now.accel[i][0], 2) });
        plots.push_back(p);
    }
    // And for the points, how far each has gone along its path, and how fast
    // it goes, and speeds up, itself; which with limits of its own it has
    // none of.
    for(size_t i = 0; i < tr.points.size() && i < tm.pointDims.size(); i++) {
        Entity *e = SK.entity.FindByIdNoOops(tr.points[i]);
        if(!e) continue;
        PlotRow p = {};
        p.point = e->h;
        p.unit = UNIT_DISTANCE;
        p.color = 'd';
        p.curve[VALUE] = tr.pointTravel[i];
        p.curve[SPEED] = tr.pointSpeed[i];
        p.curve[ACCEL] = tr.pointAccel[i];
        if(const Group::PointMotion *pm = g->PointMotionOf(e->h)) {
            p.limit[SPEED] = pm->maxSpeed;
            p.limit[ACCEL] = pm->maxAccel;
        }
        range(&p);
        showName(&p, PointName(e->h), e->h.v, &TextWindow::ScreenSelectEntity,
                 &TextWindow::ScreenHoverEntity,
                 "the point itself: how far it has gone along its path, and how fast it goes, "
                 "and speeds up, in whatever direction; click to select it in the sketch",
                 { "travelled " + InUnits(p.unit, now.pointTravel[i][0], 0),
                   "going " + InUnits(p.unit, now.pointSpeed[i][0], 1),
                   "acceleration " + InUnits(p.unit, now.pointAccel[i][0], 2) });
        plots.push_back(p);
    }
    showNotes();
}

// Where each of the plots is: to the right of the names, in three columns
// that share the width of the window, each as tall as its rows of text.
std::vector<MotionWindow::PlotBox> MotionWindow::PlotBoxes(double width) {
    std::vector<PlotBox> boxes;
    double left = LEFT_MARGIN + (3 + PLOT_NAME_COLS) * CHAR_WIDTH_, right = width - 12,
           gap = 14, w = (right - left - 2 * gap) / 3;
    if(w < 40) return boxes;
    for(size_t i = 0; i < plots.size(); i++) {
        int r = plots[i].row;
        if(r < 0 || r >= rows) continue;
        double y0 = (top[r] - scrollPos) * (LINE_HEIGHT / 2) + 3,
               y1 = y0 + PLOT_ROWS * LINE_HEIGHT - 5;
        for(int q = 0; q < 3; q++) {
            PlotBox b = {};
            b.left = left + q * (w + gap);
            b.right = b.left + w;
            b.top = y0;
            b.bottom = y1;
            b.dim = i;
            b.quantity = q;
            boxes.push_back(b);
        }
    }
    return boxes;
}

bool MotionWindow::PlotTimeAt(double width, double x, double y, int *column, double *t) {
    if(totalTime <= 0) return false;
    for(const PlotBox &b : PlotBoxes(width)) {
        if(x < b.left || x > b.right || y < b.top || y > b.bottom) continue;
        *column = b.quantity;
        *t = totalTime * (x - b.left) / (b.right - b.left);
        return true;
    }
    return false;
}

double MotionWindow::PlotTimeAcross(double width, int column, double x) {
    for(const PlotBox &b : PlotBoxes(width)) {
        if(b.quantity != column) continue;
        return totalTime * max(0.0, min(1.0, (x - b.left) / (b.right - b.left)));
    }
    return nowTime;
}

// Move S to where it is at a time, as the moves are timed.
// Remembered to undo once, as S is first moved by a press or a drag; not for
// one that leaves it where it was, or can't move it.
void MotionWindow::ScrubTo(double t) {
    Group *g = SK.group.FindByIdNoOops(group);
    if(!g || !g->PoseModeActive() || totalTime <= 0) return;
    hGroup hg = group;
    double s = g->poseS;
    bool remember = !scrubRemembered;
    if(remember) SS.UndoRemember();
    SS.MovePoseToTime(hg, max(0.0, min(totalTime, t)));
    if(remember) {
        g = SK.group.FindByIdNoOops(hg);
        if(g && g->poseS == s) {
            SS.UndoUnremember();
        } else {
            scrubRemembered = true;
        }
    }
    SS.ScheduleShowTW();
}

// A line in dashes, across or up and down.
static void DashedLine(UiCanvas *uiCanvas, double x0, double y0, double x1, double y1,
                       RgbaColor color, int zIndex) {
    double length = sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
    if(length < 1) return;
    for(double d = 0; d < length; d += 7) {
        double e = min(length, d + 4);
        uiCanvas->DrawLine((int)(x0 + (x1 - x0) * d / length), (int)(y0 + (y1 - y0) * d / length),
                           (int)(x0 + (x1 - x0) * e / length), (int)(y0 + (y1 - y0) * e / length),
                           color, 1, zIndex);
    }
}

void MotionWindow::PaintPlots(UiCanvas *uiCanvas, double width) {
    if(plots.empty() || totalTime <= 0 || plotHeaderRow < 0) return;
    std::vector<PlotBox> boxes = PlotBoxes(width);
    if(boxes.empty()) return;

    RgbaColor frame = RGBi(75, 75, 75), inside = RGBi(14, 14, 14), zero = RGBi(60, 60, 60),
              poses = RGBi(105, 105, 105), limits = RGBi(255, 60, 60),
              label = TableColor(fgColorTable, 'g'), title = TableColor(fgColorTable, 't'),
              now = TableColor(fgColorTable, 'i');
    auto X = [&](const PlotBox &b, double t) {
        return b.left + (b.right - b.left) * t / totalTime;
    };
    auto Baseline = [&](int r) {
        return (top[r] - scrollPos) * (LINE_HEIGHT / 2) + 4 + CHAR_HEIGHT;
    };

    // Over each column: what it plots, and where the poses are.
    const char *titles[3] = { "value", "speed", "acceleration" };
    for(int q = 0; q < 3 && q < (int)boxes.size(); q++) {
        const PlotBox &b = boxes[q];
        uiCanvas->DrawBitmapText(titles[q], (int)b.left, Baseline(plotHeaderRow), title);
        for(size_t k = 0; k < poseTimes.size(); k++) {
            std::string name(1, Group::PoseName((int)k));
            uiCanvas->DrawBitmapText(name, (int)X(b, poseTimes[k]) - 4,
                                     Baseline(plotHeaderRow + 1), label);
        }
    }

    for(const PlotBox &b : boxes) {
        int q = b.quantity;
        const PlotRow &p = plots[b.dim];
        double lo = p.low[q], hi = p.high[q];
        auto Y = [&](double v) { return b.bottom - (b.bottom - b.top) * (v - lo) / (hi - lo); };
        int l = (int)b.left, r = (int)b.right, t = (int)b.top, bt = (int)b.bottom;
        uiCanvas->DrawRect(l, r, t, bt, inside, frame, /*zIndex=*/1);
        if(lo < 0 && hi > 0) uiCanvas->DrawLine(l, (int)Y(0), r, (int)Y(0), zero, 1, 2);
        for(size_t k = 1; k + 1 < poseTimes.size(); k++) {
            DashedLine(uiCanvas, X(b, poseTimes[k]), b.top, X(b, poseTimes[k]), b.bottom, poses, 2);
        }
        double limit = p.limit[q];
        for(double v : { limit, -limit }) {
            if(limit > 0 && v >= lo && v <= hi) {
                DashedLine(uiCanvas, b.left, Y(v), b.right, Y(v), limits, 3);
            }
        }
        const std::vector<double> &y = p.curve[q];
        RgbaColor color = TableColor(fgColorTable, p.color);
        // Through the pixels that it's drawn at: where it goes on the same
        // way, as where it's level, as one line, and none where it doesn't
        // go on to another pixel; the same pixels, with far fewer lines.
        std::vector<std::pair<int, int>> run;
        size_t samples = 0;
        auto drawRun = [&]() {
            // A sample by itself, with none either side, isn't drawn; but
            // several at the one pixel are, there.
            if(run.size() == 1 && samples > 1) run.push_back(run[0]);
            samples = 0;
            for(size_t a = 0; a + 1 < run.size();) {
                size_t z = a + 1;
                int dx = run[z].first - run[a].first, dy = run[z].second - run[a].second;
                while(z + 1 < run.size()) {
                    int ex = run[z + 1].first - run[z].first, ey = run[z + 1].second - run[z].second;
                    if(dx * ey != dy * ex || dx * ex + dy * ey <= 0) break;
                    z++;
                }
                uiCanvas->DrawLine(run[a].first, run[a].second, run[z].first, run[z].second,
                                   color, 1, 4);
                a = z;
            }
            run.clear();
        };
        for(size_t j = 0; j < y.size() && j < curveTime.size(); j++) {
            if(!std::isfinite(y[j])) {
                drawRun();
                continue;
            }
            std::pair<int, int> at = { (int)X(b, curveTime[j]), (int)Y(y[j]) };
            samples++;
            if(run.empty() || run.back() != at) run.push_back(at);
        }
        drawRun();
        int x = (int)X(b, nowTime);
        uiCanvas->DrawLine(x, t, x, bt, now, 1, 5);
        // The range plotted, inside the top and bottom, under everything
        // plotted, so as to hide none of it.
        uiCanvas->DrawBitmapText(InUnits(p.unit, hi, q), l + 3, t + CHAR_HEIGHT + 1, label, 2);
        uiCanvas->DrawBitmapText(InUnits(p.unit, lo, q), l + 3, bt - 2, label, 2);
    }
}

void MotionWindow::Paint() {
    UiCanvas uiCanvas;
    double width, height;
    if(!StartPaint(&uiCanvas, &width, &height)) return;
    PaintText(&uiCanvas, width);
    PaintPlots(&uiCanvas, width);
    FinishPaint();
}

void MotionWindow::MouseEvent(bool isClick, bool leftDown, double x, double y) {
    using Platform::Window;

    UserAt(x, y);
    // What was held back shown before a click, which then must be on what
    // was under the mouse before, to be taken.
    if(isClick && user.heldBack) Show();

    if(window && window->IsEditorVisible()) {
        if(isClick) HideEditControl();
        return;
    }
    double width = 0, height = 0;
    if(window) window->GetContentSize(&width, &height);

    // Pressing on a plot moves S to the time there, and dragging from there
    // goes on doing so, across that column of plots.
    int column;
    double t;
    if(isClick && leftDown && PlotTimeAt(width, x, y, &column, &t)) {
        scrubbing = true;
        scrubRemembered = false;
        scrubColumn = column;
        if(SS.posePlay.playing) SS.StopPosePlay();
        ScrubTo(t);
        return;
    }
    if(scrubbing && leftDown && !isClick) {
        ScrubTo(PlotTimeAcross(width, scrubColumn, x));
        return;
    }
    scrubbing = false;

    GraphicsWindow::Selection ps = SS.GW.hover;
    SS.GW.hover.Clear();

    int prevHoveredRow = hoveredRow,
        prevHoveredCol = hoveredCol;
    hoveredRow = 0;
    hoveredCol = 0;
    std::string tip;

    int r, c;
    if(RowColAt(x, y, &r, &c)) {
        hoveredRow = r;
        hoveredCol = c;
        const auto &item = meta[r][c];
        if(isClick) {
            if(item.link && item.f && ClickMeant(r, c)) {
                user.inEvent = true;
                (item.f)(item.link, item.data);
                user.inEvent = false;
                UserActed();
                Show();
                SS.GW.Invalidate();
            }
        } else {
            UserHovered(r, c);
            if(window) {
                window->SetCursor(item.link ? Window::Cursor::HAND : Window::Cursor::POINTER);
            }
            if(item.h) (item.h)(item.link, item.data);
            if(const Tip *at = TipAt(r, c)) tip = at->text;
        }
    } else if(!isClick) {
        UserHovered(-1, -1);
    }
    if(!isClick && PlotTimeAt(width, x, y, &column, &t)) {
        if(window) window->SetCursor(Window::Cursor::HAND);
    }

    // Say what's hovered over.
    if(window && tip != shownTip) {
        shownTip = tip;
        const Tip *at = tip.empty() ? NULL : TipAt(r, c);
        if(!at) {
            window->SetTooltip("", 0, 0, 0, 0);
        } else {
            window->SetTooltip(at->text, LEFT_MARGIN + at->col0 * CHAR_WIDTH_,
                               (top[at->row] - scrollPos) * (LINE_HEIGHT / 2),
                               (at->col1 - at->col0) * CHAR_WIDTH_, LINE_HEIGHT);
        }
    }

    // As the Property Browser: the sketch drawn again only if what's hovered
    // in it has changed, and this only if the link underlined has.
    if(!ps.Equals(&(SS.GW.hover))) {
        SS.GW.Invalidate();
    }
    if(window &&
       UnderlinedAt(prevHoveredRow, prevHoveredCol) != UnderlinedAt(hoveredRow, hoveredCol)) {
        window->Invalidate();
    }
}

void MotionWindow::MouseLeave() {
    hoveredRow = 0;
    hoveredCol = 0;
    scrubbing = false;
    shownTip.clear();
    UserHovered(-1, -1);
    UserLeft();
    if(window) {
        window->SetTooltip("", 0, 0, 0, 0);
        window->Invalidate();
    }
}

// Edit a value in the row clicked on, at a column, or as near it as leaves
// room to type in the window.
void MotionWindow::EditAt(int col, const std::string &str) {
    if(window) {
        double width, height;
        window->GetContentSize(&width, &height);
        col = max(3, min(col, (int)((width - LEFT_MARGIN) / CHAR_WIDTH_) - 16));
    }
    ShowEditControl(col, str);
}

void MotionWindow::ScreenChangeSpeed(int link, uint32_t v) {
    double speed = (SS.posePlay.speed > 0) ? SS.posePlay.speed : 1;
    SS.MW.EditAt(3, ssprintf("%.6g", speed));
    SS.MW.edit.meaning = TextWindow::Edit::POSE_PLAY_SPEED;
}
void MotionWindow::ScreenChangeTimeNow(int link, uint32_t v) {
    SS.MW.EditAt(3, ssprintf("%.6g", SS.MW.nowTime));
    SS.MW.edit.meaning = TextWindow::Edit::POSE_AT_TIME;
    SS.MW.edit.group = hGroup{ v };
}
// How long a move takes: auto, for as little as its limits allow, or typed as
// seconds, or as seconds and how long it speeds up for.
void MotionWindow::ScreenChangeMoveTime(int link, uint32_t v) {
    hGroup hg = TextWindow::PoseLinkGroup(v);
    int i = TextWindow::PoseLinkIndex(v);
    Group *g = SK.GetGroup(hg);
    std::string now = "auto";
    if(g->poseTime[i] > 0) {
        now = ssprintf("%.6g", g->poseTime[i]);
        if(g->poseAccel[i] > 0) now += ssprintf(", %.6g", g->poseAccel[i] * g->poseTime[i]);
    }
    SS.MW.EditAt(3 + MOVE_COLS, now);
    SS.MW.edit.meaning = TextWindow::Edit::POSE_TIME;
    SS.MW.edit.group = hg;
    SS.MW.edit.i = i;
}
// How a move speeds up and slows down: how smoothly, or by which law.
void MotionWindow::ScreenChangeJerk(int link, uint32_t v) {
    hGroup hg = TextWindow::PoseLinkGroup(v);
    int i = TextWindow::PoseLinkIndex(v);
    Group *g = SK.GetGroup(hg);
    SS.MW.EditAt(3 + MOVE_COLS + TIME_COLS + RAMP_COLS, g->PoseShapeName(i));
    SS.MW.edit.meaning = TextWindow::Edit::POSE_JERK;
    SS.MW.edit.group = hg;
    SS.MW.edit.i = i;
}
// How much the moves either side of a pose are blended there.
void MotionWindow::ScreenChangeBlend(int link, uint32_t v) {
    hGroup hg = TextWindow::PoseLinkGroup(v);
    int i = TextWindow::PoseLinkIndex(v);
    Group *g = SK.GetGroup(hg);
    SS.MW.EditAt(3 + MOVE_COLS + TIME_COLS + RAMP_COLS + SHAPE_COLS,
                 (g->poseBlend[i] > 0) ? ssprintf("%.6g", g->poseBlend[i]) : std::string("stop"));
    SS.MW.edit.meaning = TextWindow::Edit::POSE_BLEND;
    SS.MW.edit.group = hg;
    SS.MW.edit.i = i;
}
// How long a move with its time typed speeds up for, and slows down for.
void MotionWindow::ScreenChangeRamp(int link, uint32_t v) {
    hGroup hg = TextWindow::PoseLinkGroup(v);
    int i = TextWindow::PoseLinkIndex(v);
    const auto &tm = SS.poseTiming;
    if(tm.group != hg || i < 1 || i > (int)tm.moves.size()) return;
    SS.MW.EditAt(3 + MOVE_COLS + TIME_COLS, ssprintf("%.6g", tm.moves[i - 1].accel));
    SS.MW.edit.meaning = TextWindow::Edit::POSE_RAMP;
    SS.MW.edit.group = hg;
    SS.MW.edit.i = i;
}
// A dimension's limit on its speed, 's', or acceleration, 'a', in the moves.
void MotionWindow::ScreenChangeLimit(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) return;
    double now = (link == 's') ? c->maxSpeed : c->maxAccel;
    if(c->ValueIsDistance()) now /= SS.MmPerUnit();
    SS.MW.EditAt(3 + NAME_COLS + ((link == 's') ? 0 : RATE_COLS),
                 (now > 0) ? ssprintf("%.6g", now) : std::string("none"));
    SS.MW.edit.meaning = (link == 's') ? TextWindow::Edit::DIM_MAX_SPEED
                                       : TextWindow::Edit::DIM_MAX_ACCEL;
    SS.MW.edit.constraint = c->h;
}
// The top speed, 's', or the acceleration, 'a', of one that drives the move
// that S is in, when the move's time is typed; set by how long the move
// speeds up for, and slows down for, in that time.
void MotionWindow::ScreenChangePeak(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) return;
    Group *g = SK.GetGroup(c->group);
    const auto &tm = SS.poseTiming;
    int to = g->PoseDriversTo(g->poseS);
    auto at = std::find(tm.dims.begin(), tm.dims.end(), c->h);
    if(tm.group != g->h || to > (int)tm.moves.size() || at == tm.dims.end()) return;
    if(!SS.PosePeakCanBeSet(g->h, to, c->h)) return;
    const auto &m = tm.moves[to - 1];
    size_t i = at - tm.dims.begin();
    double now = (link == 's') ? m.peakSpeed[i] : m.peakAccel[i];
    if(c->ValueIsDistance()) now /= SS.MmPerUnit();
    SS.MW.EditAt(3 + NAME_COLS + 2 * RATE_COLS + ((link == 's') ? 0 : RATE_COLS),
                 ssprintf("%.6g", now));
    SS.MW.edit.meaning = (link == 's') ? TextWindow::Edit::DIM_PEAK_SPEED
                                       : TextWindow::Edit::DIM_PEAK_ACCEL;
    SS.MW.edit.constraint = c->h;
    SS.MW.edit.group = g->h;
    SS.MW.edit.i = to;
}
// A limit on how fast a point itself goes, 's', or speeds up, 'a', in any
// direction.
void MotionWindow::ScreenChangePointLimit(int link, uint32_t v) {
    Group *g = SK.group.FindByIdNoOops(SS.MW.group);
    if(!g) return;
    hEntity he = { v };
    const Group::PointMotion *pm = g->PointMotionOf(he);
    double now = pm ? ((link == 's') ? pm->maxSpeed : pm->maxAccel) : 0;
    now /= SS.MmPerUnit();
    SS.MW.EditAt(3 + NAME_COLS + ((link == 's') ? 0 : RATE_COLS),
                 (now > 0) ? ssprintf("%.6g", now) : std::string("none"));
    SS.MW.edit.meaning = (link == 's') ? TextWindow::Edit::POINT_MAX_SPEED
                                       : TextWindow::Edit::POINT_MAX_ACCEL;
    SS.MW.edit.group = g->h;
    SS.MW.edit.point = he;
}
// The top speed, 's', or acceleration, 'a', of a point in the move that S is
// in, when the move's time is typed; set by how long it speeds up for.
void MotionWindow::ScreenChangePointPeak(int link, uint32_t v) {
    Group *g = SK.group.FindByIdNoOops(SS.MW.group);
    if(!g) return;
    hEntity he = { v };
    int to = g->PoseDriversTo(g->poseS);
    if(!SS.PosePointPeakCanBeSet(g->h, to, he)) return;
    const auto &tm = SS.poseTiming;
    size_t i = std::find(tm.points.begin(), tm.points.end(), he) - tm.points.begin();
    const auto &m = tm.moves[to - 1];
    if(i >= m.pointPeakSpeed.size()) return;
    double now = ((link == 's') ? m.pointPeakSpeed[i] : m.pointPeakAccel[i]) / SS.MmPerUnit();
    SS.MW.EditAt(3 + NAME_COLS + 2 * RATE_COLS + ((link == 's') ? 0 : RATE_COLS),
                 ssprintf("%.6g", now));
    SS.MW.edit.meaning = (link == 's') ? TextWindow::Edit::POINT_PEAK_SPEED
                                       : TextWindow::Edit::POINT_PEAK_ACCEL;
    SS.MW.edit.group = g->h;
    SS.MW.edit.point = he;
    SS.MW.edit.i = to;
}

// Export what the dimensions that drive any move do through all of them: a
// table, and next to it, plots.
void MotionWindow::ScreenExport(int link, uint32_t v) {
    hGroup hg = { v };
    Platform::SettingsRef settings = Platform::GetSettings();
    Platform::FileDialogRef dialog = Platform::CreateSaveFileDialog(SS.GW.window);
    dialog->AddFilters(Platform::CsvFileFilters);
    dialog->ThawChoices(settings, "PoseTrajectory");
    if(!SS.saveFile.IsEmpty()) {
        dialog->SuggestFilename(SS.saveFile.Parent().Join(SS.saveFile.FileStem() + "-trajectory"));
    }
    if(!dialog->RunModal()) return;
    dialog->FreezeChoices(settings, "PoseTrajectory");
    // The plots beside the table, where a tool chose it, held to what the
    // table is.
    std::string why;
    if(!Platform::MayWriteBeside(dialog->GetFilename().WithExtension("svg"), &why)) {
        Error("no trajectory exported: %s", why.c_str());
        return;
    }
    Act::ExportTrajectory(hg, dialog->GetFilename());
}

// As a table, there, and as plots, beside it, as an SVG.
bool Act::ExportTrajectory(hGroup hg, const Platform::Path &csv) {
    if(!SS.ExportPoseTrajectory(hg, csv, csv.WithExtension("svg"))) {
        Error(_("Couldn't export the trajectory to '%s'."), csv.raw.c_str());
        return false;
    }
    return true;
}

// Everything of every motion set, for analysis, into the folder of the page
// that shows it.
void MotionWindow::ScreenExportAnalysis(int link, uint32_t v) {
    hGroup hg = { v };
    Platform::SettingsRef settings = Platform::GetSettings();
    Platform::FileDialogRef dialog = Platform::CreateSaveFileDialog(SS.GW.window);
    dialog->AddFilters(Platform::HtmlFileFilters);
    dialog->ThawChoices(settings, "Analysis");
    if(!SS.saveFile.IsEmpty()) {
        dialog->SuggestFilename(SS.saveFile.Parent().Join(SS.saveFile.FileStem() + "-analysis"));
    }
    if(!dialog->RunModal()) return;
    dialog->FreezeChoices(settings, "Analysis");
    // And then shown, in the browser, as only the user's is.
    if(Act::ExportAnalysis(hg, dialog->GetFilename())) {
        Platform::OpenInBrowser(dialog->GetFilename().raw);
    }
}

// The page there, and beside it, a folder for each motion set not left out;
// where a tool chose the page, each folder held to what the page is.
bool Act::ExportAnalysis(hGroup hg, const Platform::Path &page) {
    return SS.ExportAnalysis(hg, page);
}

// A motion set marked as a test, which leaves it out of the analysis, or not.
void MotionWindow::ScreenAnalysisSet(int link, uint32_t v) {
    Group *g = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    if(!g || v >= g->motionSets.size()) return;
    Act::SetMotionSetTest(g->h, (int)v, !g->motionSets[v].leftOut);
}

// As a test, which is what leaves it out.
bool Act::LeaveOutOfAnalysis(hGroup hg, int set, bool out) {
    return Act::SetMotionSetTest(hg, set, out);
}

void MotionWindow::ScreenAnalysisVideo(int link, uint32_t v) {
    Act::SetAnalysisVideo(!SS.analysisVideo);
}

// Not of the sketch, nor saved; so not undone.
bool Act::SetAnalysisVideo(bool on) {
    SS.analysisVideo = on;
    SS.ScheduleShowMW();
    return true;
}

// How much faster than real time the moves play.
bool Act::SetPlaySpeed(const std::string &s) {
    Expr *e = Expr::From(s, /*popUpError=*/true);
    if(!e) return false;
    if(e->Eval() <= 0) {
        Error(_("The speed to play at must be more than zero."));
        return false;
    }
    SS.posePlay.speed = e->Eval();
    return true;
}

// A move's time: seconds, or seconds and how long it speeds up for, or auto.
bool Act::SetMoveTime(hGroup hg, int to, const std::string &s) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || to < 1 || to >= g->PoseCount()) return false;
    std::string t = s;
    t.erase(0, t.find_first_not_of(" \t"));
    t.erase(t.find_last_not_of(" \t") + 1);
    double time = 0, accel = 0;
    if(!t.empty() && t != "auto" && t != "AUTO" && t != "Auto") {
        size_t comma = t.find(',');
        Expr *e = Expr::From(t.substr(0, comma), /*popUpError=*/true);
        if(!e) return false;
        time = e->Eval();
        if(comma != std::string::npos) {
            Expr *ea = Expr::From(t.substr(comma + 1), /*popUpError=*/true);
            if(!ea) return false;
            accel = ea->Eval();
        }
        if(time <= 0 || accel < 0 || accel > time / 2) {
            Error(_("A move's time must be more than zero seconds, and the time it "
                    "speeds up for, and slows down for, at most half of that."));
            return false;
        }
    }
    SS.UndoRemember();
    g->poseTime[to] = time;
    g->poseAccel[to] = (time > 0) ? accel / time : 0;
    SS.MarkGroupDirty(hg);
    return true;
}

// How a move speeds up and slows down: how smoothly, from 0, a trapezoid, to
// 1, an S-curve all the way; or by a cam law, by its name.
bool Act::SetMoveShape(hGroup hg, int to, const std::string &s) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || to < 1 || to >= g->PoseCount()) return false;
    std::string t;
    for(char c : s) {
        if(c == ' ' || c == '\t' || c == '-' || c == '_') continue;
        t += (char)tolower((unsigned char)c);
    }
    int law = -1;
    double r = -1;
    for(int l = 1; l < Group::LAW_COUNT; l++) {
        std::string name;
        for(const char *c = Group::PoseLawName(l); *c; c++) {
            if(*c != ' ' && *c != '-') name += *c;
        }
        if(t == name) law = l;
    }
    if(t == "minjerk" || t == "leastjerk" || t == "minimumjerk") law = Group::LAW_345;
    if(t == "minsnap" || t == "leastsnap" || t == "minimumsnap") law = Group::LAW_4567;
    if(t == "simpleharmonic") law = Group::LAW_HARMONIC;
    if(t == "trapezoid") r = 0;
    if(t.compare(0, 6, "scurve") == 0) {
        r = 1;
        if(t.size() > 6) {
            Expr *e = Expr::From(t.substr(6), /*popUpError=*/true);
            if(!e) return false;
            r = e->Eval();
        }
    }
    if(law < 0 && r < 0) {
        Expr *e = Expr::From(s, /*popUpError=*/false);
        if(!e) {
            Error(_("A move speeds up and slows down as a trapezoid, an S-curve, or by one "
                    "of the cam laws: cycloidal, harmonic, modified sine, modified "
                    "trapezoid, 3-4-5 or 4-5-6-7."));
            return false;
        }
        r = e->Eval();
    }
    if(law < 0 && (r < 0 || r > 1)) {
        Error(_("How smoothly a move speeds up is from 0, a trapezoid, its acceleration "
                "jumping, to 1, an S-curve, its acceleration changing all the time it "
                "speeds up and slows down."));
        return false;
    }
    SS.UndoRemember();
    if(law > 0) {
        g->poseLaw[to] = law;
    } else {
        g->poseLaw[to] = Group::LAW_TRAPEZOID;
        g->poseJerk[to] = r;
    }
    SS.MarkGroupDirty(hg);
    return true;
}

// How much the moves either side of a pose are blended: from 0, or stop, to
// stop there, up.
bool Act::SetBlend(hGroup hg, int at, const std::string &s) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || at < 1 || at + 1 >= g->PoseCount()) return false;
    std::string t = s;
    t.erase(0, t.find_first_not_of(" 	"));
    t.erase(t.find_last_not_of(" 	") + 1);
    double f = 0;
    if(!t.empty() && t != "stop" && t != "STOP" && t != "Stop") {
        Expr *e = Expr::From(t, /*popUpError=*/true);
        if(!e) return false;
        f = e->Eval();
        if(f < 0) {
            Error(_("A blend is from 0, to stop at the pose, up: 1 overlaps the moves for "
                    "all of the shorter of the time one slows down for and the other speeds "
                    "up for, and more for longer, up to half of either move."));
            return false;
        }
    }
    // As it is already, nothing to undo.
    if(g->poseBlend[at] == f) return true;
    SS.UndoRemember();
    g->poseBlend[at] = f;
    SS.MarkGroupDirty(hg);
    return true;
}

// How long a move with its time typed speeds up for, and slows down for,
// keeping its time.
bool Act::SetMoveRamp(hGroup hg, int to, const std::string &s) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || to < 1 || to >= g->PoseCount() || g->poseTime[to] <= 0) return false;
    Expr *e = Expr::From(s, /*popUpError=*/true);
    if(!e) return false;
    double ta = e->Eval(), T = g->poseTime[to];
    if(ta <= 0 || ta > T / 2 * (1 + 1e-9)) {
        Error(_("A move speeds up for more than no time, and for at most half of its "
                "time, which for %s is %s."),
              g->PoseMoveName(to - 1).c_str(),
              ssprintf("%.4g s", T / 2).c_str());
        return false;
    }
    // As it is already, but for rounding, nothing to undo.
    if(fabs(g->poseAccel[to] - min(ta, T / 2) / T) < 1e-12) return true;
    SS.UndoRemember();
    g->poseAccel[to] = min(ta, T / 2) / T;
    SS.MarkGroupDirty(g->h);
    return true;
}

// S moved to where it is at a time typed, as the moves are timed.
bool Act::GoToTime(hGroup hg, const std::string &s) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || !g->PoseModeActive()) return false;
    Expr *e = Expr::From(s, /*popUpError=*/true);
    if(!e) return false;
    double total = SS.PoseTimelineLength(hg);
    if(total <= 0) {
        Error(_("There's no time in the moves to go to: they aren't timed yet."));
        return false;
    }
    SS.UndoRemember();
    SS.MovePoseToTime(hg, max(0.0, min(total, e->Eval())));
    SS.ScheduleShowTW();
    return true;
}

// A dimension's limit on its speed, or its acceleration, in the moves; none,
// or zero, for none.
bool Act::SetDimensionLimit(hConstraint hc, bool accel, const std::string &s) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return false;
    double v = 0;
    if(s.find_first_not_of(" \t") != std::string::npos &&
       s.find("none") == std::string::npos) {
        Expr *e = Expr::From(s, /*popUpError=*/true);
        if(!e) return false;
        v = c->ValueIsDistance() ? SS.ExprToMm(e) : e->Eval();
        if(v < 0) {
            Error(_("A limit must be zero, for none, or more."));
            return false;
        }
    }
    SS.UndoRemember();
    if(!accel) {
        c->maxSpeed = v;
    } else {
        c->maxAccel = v;
    }
    SS.MarkGroupDirty(c->group);
    return true;
}

// The top speed, or the acceleration, of a dimension that drives the move to
// a pose, with its time typed: how long the move speeds up for, and slows
// down for, in its time, for the peak typed; or if it can't have that, what
// it can.
bool Act::SetDimensionPeak(hConstraint hc, int to, bool accel, const std::string &s) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    Group *g = c ? SK.group.FindByIdNoOops(c->group) : NULL;
    if(!c || !g) return false;
    Expr *e = Expr::From(s, /*popUpError=*/true);
    if(!e) return false;
    double want = c->ValueIsDistance() ? SS.ExprToMm(e) : e->Eval(), lo, hi;
    double ta = SS.PoseRampForPeak(g->h, to, c->h, accel, want, &lo, &hi);
    if(ta < 0) {
        if(lo <= 0) {
            Error(_("Only the peaks of a dimension that drives a move, and changes "
                    "in it, can be set, in a move with its time typed."));
        } else if(!accel) {
            Error(_("In the %s that %c to %c takes, as typed, the top speed of %s "
                    "can be more than %s, and at most %s. For another, change the "
                    "move's time."),
                  ssprintf("%.4g s", g->poseTime[to]).c_str(),
                  Group::PoseName(to - 1), Group::PoseName(to),
                  c->DescriptionString().c_str(), RateString(c, lo, false).c_str(),
                  RateString(c, hi, false).c_str());
        } else {
            Error(_("In the %s that %c to %c takes, as typed, the acceleration of "
                    "%s can be %s, or more. For a gentler one, make the move take "
                    "longer."),
                  ssprintf("%.4g s", g->poseTime[to]).c_str(),
                  Group::PoseName(to - 1), Group::PoseName(to),
                  c->DescriptionString().c_str(), RateString(c, lo, true).c_str());
        }
        return false;
    }
    SS.UndoRemember();
    g->poseAccel[to] = ta / g->poseTime[to];
    SS.MarkGroupDirty(g->h);
    return true;
}

// A limit on how fast a point itself goes, or speeds up, in any direction,
// which follows it; none, or zero, for none.
bool Act::SetPointLimit(hGroup hg, hEntity point, bool accel, const std::string &s) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    double v = 0;
    if(s.find_first_not_of(" \t") != std::string::npos &&
       s.find("none") == std::string::npos) {
        Expr *e = Expr::From(s, /*popUpError=*/true);
        if(!e) return false;
        v = SS.ExprToMm(e);
        if(v < 0) {
            Error(_("A limit must be zero, for none, or more."));
            return false;
        }
    }
    // With a slot for it, before anything's remembered to undo.
    bool room = g->PointMotionOf(point) != NULL;
    for(const Group::PointMotion &slot : g->pointMotion) room = room || !slot.point.v;
    if(!room) {
        Error(_("A group can follow, and limit, at most %d points."),
              (int)Group::MAX_POINT_MOTIONS);
        return false;
    }
    SS.UndoRemember();
    Group::PointMotion *pm = g->AddPointMotion(point);
    if(!accel) {
        pm->maxSpeed = v;
    } else {
        pm->maxAccel = v;
    }
    g->TidyPointMotions();
    SS.MarkGroupDirty(g->h);
    return true;
}

// The top speed, or acceleration, of a point in the move to a pose, with its
// time typed: as for a dimension, but found by trying, as the point's path
// may bend.
bool Act::SetPointPeak(hGroup hg, hEntity point, int to, bool accel, const std::string &s) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    Expr *e = Expr::From(s, /*popUpError=*/true);
    if(!e) return false;
    double want = SS.ExprToMm(e), lo, hi;
    double ta = SS.PoseRampForPointPeak(g->h, to, point, accel, want, &lo, &hi);
    if(ta < 0) {
        std::string name = PointName(point),
                    time = ssprintf("%.4g s", g->poseTime[to]);
        if(lo <= 0 && hi <= 0) {
            Error(_("Only the peaks of a point that moves in a move, with its time "
                    "typed, can be set."));
        } else if(!accel) {
            Error(_("In the %s that %c to %c takes, as typed, the top speed of %s can "
                    "be from %s to %s. For another, change the move's time."),
                  time.c_str(), Group::PoseName(to - 1), Group::PoseName(to),
                  name.c_str(), RateString(MotionWindow::UNIT_DISTANCE, lo, false).c_str(),
                  RateString(MotionWindow::UNIT_DISTANCE, hi, false).c_str());
        } else {
            Error(_("In the %s that %c to %c takes, as typed, the acceleration of %s "
                    "can be %s, or more. For a gentler one, make the move take "
                    "longer."),
                  time.c_str(), Group::PoseName(to - 1), Group::PoseName(to),
                  name.c_str(), RateString(MotionWindow::UNIT_DISTANCE, lo, true).c_str());
        }
        return false;
    }
    SS.UndoRemember();
    g->poseAccel[to] = ta / g->poseTime[to];
    SS.MarkGroupDirty(g->h);
    return true;
}

bool MotionWindow::EditPlaySpeed(const std::string &s) {
    return Act::SetPlaySpeed(s);
}
bool MotionWindow::EditMoveTime(hGroup hg, int to, const std::string &s) {
    return Act::SetMoveTime(hg, to, s);
}
bool MotionWindow::EditBlend(hGroup hg, int at, const std::string &s) {
    return Act::SetBlend(hg, at, s);
}
bool MotionWindow::EditJerk(hGroup hg, int to, const std::string &s) {
    return Act::SetMoveShape(hg, to, s);
}

void MotionWindow::EditControlDone(std::string s) {
    using Edit = TextWindow::Edit;
    switch(edit.meaning) {
        case Edit::POSE_PLAY_SPEED:
            Act::SetPlaySpeed(s);
            break;

        case Edit::POSE_TIME:
            Act::SetMoveTime(edit.group, edit.i, s);
            break;

        case Edit::POSE_RAMP:
            Act::SetMoveRamp(edit.group, edit.i, s);
            break;

        case Edit::POSE_BLEND:
            Act::SetBlend(edit.group, edit.i, s);
            break;

        case Edit::POSE_JERK:
            Act::SetMoveShape(edit.group, edit.i, s);
            break;

        case Edit::POSE_AT_TIME:
            Act::GoToTime(edit.group, s);
            break;

        case Edit::DIM_MAX_SPEED:
        case Edit::DIM_MAX_ACCEL:
            Act::SetDimensionLimit(edit.constraint, edit.meaning == Edit::DIM_MAX_ACCEL, s);
            break;

        case Edit::DIM_PEAK_SPEED:
        case Edit::DIM_PEAK_ACCEL:
            Act::SetDimensionPeak(edit.constraint, edit.i, edit.meaning == Edit::DIM_PEAK_ACCEL,
                                  s);
            break;

        case Edit::POINT_MAX_SPEED:
        case Edit::POINT_MAX_ACCEL:
            Act::SetPointLimit(edit.group, edit.point, edit.meaning == Edit::POINT_MAX_ACCEL, s);
            break;

        case Edit::POINT_PEAK_SPEED:
        case Edit::POINT_PEAK_ACCEL:
            Act::SetPointPeak(edit.group, edit.point, edit.i,
                              edit.meaning == Edit::POINT_PEAK_ACCEL, s);
            break;

        default:
            // Or one of the other tabs'.
            EditTabDone(s);
            break;
    }
    SS.GW.Invalidate();
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();

    HideEditControl();
    edit.meaning = Edit::NOTHING;
}

} // namespace SolveSpace
