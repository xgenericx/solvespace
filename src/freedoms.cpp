//-----------------------------------------------------------------------------
// A group's degrees of freedom, shaken one at a time: what each moves wiggled
// a little either way about where it is, without solving, so that it can be
// seen, and whether it ought to be free; and then everything put back.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

// How far what's of the group moves as these unknowns go along a way, for
// each unit along it: its points, how far; its distances, as a circle's
// radius, how much; its normals, how far a point as far off along one as
// reach would. And of each request, or the group, the most of what's of it,
// by its name.
static double MovedAlong(hGroup hg, const std::vector<hParam> &params,
                         const std::vector<double> &at, const std::vector<double> &way,
                         double reach, std::map<std::string, double> *byName) {
    double largest = 0;
    for(double w : way) largest = max(largest, fabs(w));
    if(largest <= 0) return 0;
    // So small a step that it's as the first order says.
    double scale = 0;
    for(double a : at) scale = max(scale, fabs(a));
    double h = 1e-7 * (1 + scale) / largest;

    struct Was {
        hEntity     h;
        Vector      point;
        double      distance;
        Quaternion  normal;
    };
    std::vector<Was> was;
    SK.ForEachEntityOf(hg, [&](Entity &e) {
        if(e.IsPoint()) {
            was.push_back({ e.h, e.PointGetNum(), 0, {} });
        } else if(e.IsDistance()) {
            was.push_back({ e.h, {}, e.DistanceGetNum(), {} });
        } else if(e.IsNormal()) {
            was.push_back({ e.h, {}, 0, e.NormalGetNum() });
        }
    });
    for(size_t i = 0; i < params.size(); i++) {
        if(Param *p = SK.param.FindByIdNoOops(params[i])) p->val = at[i] + h * way[i];
    }
    for(const Was &w : was) {
        Entity *e = SK.GetEntity(w.h);
        double moved;
        if(e->IsPoint()) {
            moved = e->PointGetNum().Minus(w.point).Magnitude();
        } else if(e->IsDistance()) {
            moved = fabs(e->DistanceGetNum() - w.distance);
        } else {
            Quaternion q = e->NormalGetNum();
            moved = max(q.RotationU().Minus(w.normal.RotationU()).Magnitude(),
                        q.RotationV().Minus(w.normal.RotationV()).Magnitude()) * reach;
        }
        moved /= h;
        if(moved <= 0) continue;
        std::string name = e->h.isFromRequest()
                               ? SK.GetRequest(e->h.request())->DescriptionString()
                               : SK.GetGroup(e->group)->DescriptionString();
        double &most = (*byName)[name];
        most = max(most, moved);
    }
    for(size_t i = 0; i < params.size(); i++) {
        if(Param *p = SK.param.FindByIdNoOops(params[i])) p->val = at[i];
    }
    double most = 0;
    for(const auto &n : *byName) most = max(most, n.second);
    return most;
}

bool SolveSpaceUI::ShakeFreedoms(hGroup hg, int driveSet) {
    SettleFreedomShake();
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || !g->IsSolvedOkay()) {
        Error(_("The group isn't solved, so its freedoms can't be shaken."));
        return false;
    }
    // Its unknowns, and the ways they can move: as it's solved, or as the
    // set, driving, would leave it.
    std::vector<std::vector<double>> ways;
    std::vector<hParam> params;
    bool found = false;
    auto find = [&]() {
        WriteEqSystemForGroup(hg);
        found = sys.FindFreedoms(SK.GetGroup(hg), &ways);
        params = sys.mat.param;
    };
    if(driveSet >= 0 && driveSet < (int)g->driveSets.size()) {
        std::vector<uint32_t> dims = g->driveSets[driveSet].dims;
        TryDriveSet(hg, dims, driveSet, find);
    } else {
        driveSet = -1;
        find();
        Platform::FreeAllTemporary();
    }
    if(!found) {
        Error(_("The group has too many unknowns for its freedoms to be shaken."));
        return false;
    }
    if(ways.empty()) {
        Message(_("Nothing is free: the group is fully determined."));
        return false;
    }

    // Each so that what it moves most moves as far on the screen.
    std::vector<double> at;
    for(hParam hp : params) {
        Param *p = SK.param.FindByIdNoOops(hp);
        at.push_back(p ? p->val : 0);
    }
    double far = SHAKE_PIXELS / GW.scale;
    std::vector<FreedomShown> freedoms;
    for(const std::vector<double> &way : ways) {
        std::map<std::string, double> byName;
        double most = MovedAlong(hg, params, at, way, far * 4, &byName);
        FreedomShown f = {};
        f.way = way;
        if(most > 0) {
            for(double &w : f.way) w *= far / most;
        }
        // What it moves, the most first: all of what moves a fifth as far as
        // that, up to three.
        std::vector<std::pair<double, std::string>> moved;
        for(const auto &n : byName) {
            if(n.second >= most / 5) moved.push_back({ n.second, n.first });
        }
        std::sort(moved.begin(), moved.end(), [](const std::pair<double, std::string> &a,
                                                 const std::pair<double, std::string> &b) {
            return a.first > b.first;
        });
        for(size_t i = 0; i < moved.size() && i < 3; i++) {
            if(i > 0) f.moves += ", ";
            f.moves += moved[i].second;
        }
        if(moved.size() > 3) f.moves += ssprintf(" and %d more", (int)moved.size() - 3);
        if(moved.empty()) f.moves = _("nothing that's drawn");
        freedoms.push_back(f);
    }

    freedomShake.shaking = true;
    freedomShake.framing = false;
    freedomShake.group = hg;
    freedomShake.driveSet = driveSet;
    freedomShake.params = params;
    freedomShake.at = at;
    freedomShake.freedoms = freedoms;
    freedomShake.shown = -1;
    freedomShake.startMillis = GetMilliseconds();
    if(!freedomShake.timer) freedomShake.timer = Platform::CreateTimer();
    freedomShake.timer->onTimeout = [this] {
        if(!freedomShake.shaking) return;
        // Stopped by anything else, as a drag.
        if(GW.pending.operation != GraphicsWindow::Pending::NONE ||
           GW.activeGroup != freedomShake.group) {
            StopShakingFreedoms();
            return;
        }
        double seconds = (GetMilliseconds() - freedomShake.startMillis) / 1000.0;
        if(ShakeFreedomsAt(seconds)) freedomShake.timer->RunAfter(15);
    };
    freedomShake.timer->RunAfterNextFrame();
    ScheduleShowTW();
    return true;
}

bool SolveSpaceUI::ShakeFreedomsAt(double seconds) {
    if(!freedomShake.shaking) return false;
    double each = SHAKE_FOR + SHAKE_GAP;
    int k = (int)floor(seconds / each);
    if(k < 0 || k >= (int)freedomShake.freedoms.size()) {
        StopShakingFreedoms();
        return false;
    }
    double into = seconds - k * each, along = 0;
    freedomShake.shown = -1;
    if(into < SHAKE_FOR) {
        along = sin(2 * PI * into / SHAKE_PERIOD);
        freedomShake.shown = k;
    }
    const std::vector<double> &way = freedomShake.freedoms[k].way;
    for(size_t i = 0; i < freedomShake.params.size(); i++) {
        Param *p = SK.param.FindByIdNoOops(freedomShake.params[i]);
        if(p) p->val = freedomShake.at[i] + along * way[i];
    }
    freedomShake.framing = true;
    GenerateAll(Generate::REGEN);
    freedomShake.framing = false;
    GW.Invalidate();
    return true;
}

void SolveSpaceUI::StopShakingFreedoms() {
    if(!freedomShake.shaking) return;
    freedomShake.shaking = false;
    for(size_t i = 0; i < freedomShake.params.size(); i++) {
        Param *p = SK.param.FindByIdNoOops(freedomShake.params[i]);
        if(p) p->val = freedomShake.at[i];
    }
    freedomShake.framing = true;
    GenerateAll(Generate::REGEN);
    freedomShake.framing = false;
    freedomShake.freedoms.clear();
    freedomShake.params.clear();
    freedomShake.at.clear();
    freedomShake.shown = -1;
    GW.Invalidate();
    ScheduleShowTW();
}

void SolveSpaceUI::SettleFreedomShake() {
    if(freedomShake.shaking && !freedomShake.framing) StopShakingFreedoms();
}

} // namespace SolveSpace
