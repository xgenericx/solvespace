//-----------------------------------------------------------------------------
// The motion tools, for synthesizing and tweaking the moves of the active
// group: design variables, the dimensions of the mechanism that they may
// vary; and sweeping one, to see the moves, and the paths, that each of a
// range of values would make.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

// Its value everywhere: its own, and at every pose, which with all the same
// is what it is through the moves.
bool SolveSpaceUI::SetDesignValue(hConstraint hc, double value) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanBeDesignVariable() || !std::isfinite(value)) return false;
    UndoRemember();
    c = SK.GetConstraint(hc);
    c->valA = value;
    for(int i = 0; i < Group::MAX_POSES; i++) c->poseValue[i] = value;
    MarkGroupDirty(c->group);
    ScheduleShowTW();
    ScheduleShowMW();
    return true;
}

std::vector<hEntity> SolveSpaceUI::FollowedPoints(hGroup hg) {
    std::vector<hEntity> points;
    if(posePreview.group == hg) {
        for(hEntity he : posePreview.points) {
            Entity *e = SK.entity.FindByIdNoOops(he);
            if(e && e->IsPoint()) points.push_back(he);
        }
    }
    if(points.empty() && poseTiming.group == hg) points = poseTiming.points;
    return points;
}

// From blue, for the first, through green, to red, for the last.
RgbaColor SolveSpaceUI::SweepColor(size_t i, size_t count) {
    double t = (count > 1) ? (double)i / (double)(count - 1) : 0;
    double h = (1 - t) * 4, s = 0.85, v = 1;
    int sector = (int)floor(h);
    double f = h - sector, p = v * (1 - s), q = v * (1 - s * f), u = v * (1 - s * (1 - f));
    double r, g, b;
    switch(sector) {
        case 0:  r = v; g = u; b = p; break;
        case 1:  r = q; g = v; b = p; break;
        case 2:  r = p; g = v; b = u; break;
        case 3:  r = p; g = q; b = v; break;
        default: r = u; g = p; b = v; break;
    }
    return RgbaColor::FromFloat((float)r, (float)g, (float)b);
}

bool SolveSpaceUI::StartDesignSweep(hConstraint var, double from, double to, int count) {
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    Constraint *c = SK.constraint.FindByIdNoOops(var);
    if(!g || !g->PoseModeActive() || g->PoseCount() < 2) {
        Error(_("Sweep a design variable of the active group, in pose mode, once it has two "
                "poses or more."));
        return false;
    }
    if(!c || c->group != g->h || !c->designVar || !c->CanBeDesignVariable()) {
        Error(_("Only a design variable of the active group can be swept."));
        return false;
    }
    if(count < 2 || count > 50 || !std::isfinite(from) || !std::isfinite(to) || from == to) {
        Error(_("A sweep is of from 2 to 50 values, from one to another."));
        return false;
    }
    std::vector<hEntity> points = FollowedPoints(g->h);
    if(points.empty()) {
        Error(_("Preview the paths of some points first, for the sweep to show how they "
                "would go."));
        return false;
    }
    StopDesignSweep();
    ClearDesignSweep();
    designSweep.group = g->h;
    designSweep.var = var;
    designSweep.from = from;
    designSweep.to = to;
    designSweep.count = count;
    designSweep.points = points;
    designSweep.running = true;
    if(!designSweep.timer) {
        designSweep.timer = Platform::CreateTimer();
        designSweep.timer->onTimeout = [this] {
            if(StepDesignSweep()) designSweep.timer->RunAfter(1);
            GW.Invalidate();
            ScheduleShowTW();
        };
    }
    designSweep.timer->RunAfter(1);
    return true;
}

bool SolveSpaceUI::StepDesignSweep() {
    auto &sw = designSweep;
    if(!sw.running) return false;
    Group *g = SK.group.FindByIdNoOops(sw.group);
    Constraint *c = SK.constraint.FindByIdNoOops(sw.var);
    if(!g || g->h != GW.activeGroup || !g->PoseModeActive() || !c) {
        StopDesignSweep();
        return false;
    }
    size_t i = sw.runs.size();
    if(i >= (size_t)sw.count) {
        sw.running = false;
        return false;
    }
    DesignSweepRun run = {};
    run.value = sw.from + (sw.to - sw.from) * (double)i / (double)(sw.count - 1);
    PoseWalkResult r;
    run.walked = WalkPoseWith(sw.group, { { sw.var, -1, run.value } }, &r);
    run.solved = run.walked && r.solved;
    run.pastLimit = run.walked && r.PastAnyLimit();
    run.time = r.time;
    for(hEntity he : sw.points) {
        const std::vector<Vector> *path = r.PathOf(he);
        run.paths.push_back(path ? *path : std::vector<Vector>());
    }
    sw.runs.push_back(std::move(run));
    DrawDesignSweep();
    if(sw.runs.size() >= (size_t)sw.count) sw.running = false;
    return sw.running;
}

void SolveSpaceUI::StopDesignSweep() {
    designSweep.running = false;
}

void SolveSpaceUI::ClearDesignSweep() {
    StopDesignSweep();
    if(!designSweep.overlay.empty()) GW.RemoveOverlay(designSweep.overlay);
    designSweep.overlay.clear();
    designSweep.runs.clear();
    designSweep.points.clear();
}

// Each walk's paths, as far as each was solved, in its colour.
void SolveSpaceUI::DrawDesignSweep() {
    auto &sw = designSweep;
    Constraint *c = SK.constraint.FindByIdNoOops(sw.var);
    std::string name = "sweep of " + (c ? c->DescriptionString() : std::string("?"));
    if(!sw.overlay.empty() && sw.overlay != name) GW.RemoveOverlay(sw.overlay);
    sw.overlay = name;
    std::vector<GraphicsWindow::OverlayLine> lines;
    for(size_t i = 0; i < sw.runs.size(); i++) {
        RgbaColor color = SweepColor(i, (size_t)sw.count);
        for(const std::vector<Vector> &path : sw.runs[i].paths) {
            GraphicsWindow::OverlayLine line = { {}, color, 1.5 };
            for(const Vector &p : path) {
                if(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
                    line.points.push_back(p);
                    continue;
                }
                if(line.points.size() > 1) lines.push_back(line);
                line.points.clear();
            }
            if(line.points.size() > 1) lines.push_back(line);
        }
    }
    GW.SetOverlay(name, std::move(lines));
}

bool SolveSpaceUI::ApplyDesignSweep(size_t run) {
    if(run >= designSweep.runs.size()) return false;
    return SetDesignValue(designSweep.var, designSweep.runs[run].value);
}

} // namespace SolveSpace
