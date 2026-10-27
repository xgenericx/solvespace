//-----------------------------------------------------------------------------
// Obstacles: lines and curves of what's round the mechanism, as posts and
// fixtures, which everything that moves must keep out of; and work areas,
// which it must keep inside. Not of the mechanism, nor of any solid.
//
// An obstacle keeps itself, in each group in pose mode that it's drawn in or
// comes before, by an overlap rule of its own there, made from it and not
// saved: that everything that moves in the group keeps apart from it, or
// inside it, by its clearance; and a prod, so that dragged, or moved by a
// value typed, it pushes the poses. One for each of its lines and curves, of
// which only the first of a closed loop counts, so that what each is made of
// never changes while it's dragged, as a loop comes open or shut.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

bool SolveSpaceUI::CanBeObstacle(const Request *r) {
    switch(r->type) {
        case Request::Type::LINE_SEGMENT:
        case Request::Type::CIRCLE:
        case Request::Type::ARC_OF_CIRCLE:
        case Request::Type::CUBIC:
        case Request::Type::CUBIC_PERIODIC:
            return !r->h.IsFromReferences();
        default:
            return false;
    }
}

bool SolveSpaceUI::SyncObstacleRules() {
    // What there should be: of each group in pose mode, for each line or
    // curve made an obstacle in it or before it, one; by the group and the
    // curve.
    struct Wanted {
        hGroup  group;
        hEntity curve;
        int     kind;
        hEntity workplane;
        double  clearance;
        bool    found;
    };
    std::vector<const Request *> obstacles;
    for(const Request &r : SK.request) {
        if(r.obstacle && CanBeObstacle(&r) && SK.group.FindByIdNoOops(r.group)) {
            obstacles.push_back(&r);
        }
    }
    std::vector<Wanted> wanted;
    std::map<std::pair<uint32_t, uint32_t>, size_t> wantedAt;
    for(const Group &g : SK.group) {
        if(!g.poseMode) continue;
        for(const Request *r : obstacles) {
            if(SK.GetGroup(r->group)->order > g.order) continue;
            wantedAt[{ g.h.v, r->h.entity(0).v }] = wanted.size();
            wanted.push_back({ g.h, r->h.entity(0), r->obstacle, r->workplane,
                               max(0.0, r->obstacleClearance), false });
        }
    }
    auto find = [&](hGroup hg, hEntity he) -> Wanted * {
        auto it = wantedAt.find({ hg.v, he.v });
        return (it == wantedAt.end()) ? NULL : &wanted[it->second];
    };
    auto typeOf = [](int kind) {
        return (kind == Request::WORK_AREA) ? Constraint::Type::OVERLAP_INSIDE
                                            : Constraint::Type::OVERLAP_APART;
    };
    // Those there are kept, as now wanted; the rest let go.
    std::vector<hGroup> changed;
    auto change = [&](hGroup hg) {
        if(std::find(changed.begin(), changed.end(), hg) == changed.end()) changed.push_back(hg);
    };
    std::vector<hConstraint> gone;
    for(Constraint &c : SK.constraint) {
        if(!c.IsObstacleRule()) continue;
        Wanted *w = find(c.group, c.entityB);
        if(!w || w->found) {
            gone.push_back(c.h);
            change(c.group);
            continue;
        }
        w->found = true;
        Constraint::Type type = typeOf(w->kind);
        if(c.type != type || c.workplane != w->workplane || c.valA != w->clearance ||
           !c.reshapesPoses || c.entityA.v != 0) {
            c.type = type;
            c.workplane = w->workplane;
            c.valA = w->clearance;
            c.reshapesPoses = 1;
            c.entityA = Entity::NO_ENTITY;
            c.overlapContacts.clear();
            change(c.group);
        }
    }
    for(hConstraint hc : gone) {
        SK.constraint.RemoveById(hc);
        ForgetOverlapRule(hc);
    }
    for(const Wanted &w : wanted) {
        if(w.found) continue;
        Constraint c = {};
        c.group = w.group;
        c.workplane = w.workplane;
        c.type = typeOf(w.kind);
        c.entityB = w.curve;
        c.valA = w.clearance;
        c.reshapesPoses = 1;
        c.obstacleRule = 1;
        SK.constraint.AddAndAssignId(&c);
        change(w.group);
    }
    // Each group whose rules changed solved again, and those after it, as
    // depend on it; here, as the sketch is being made, not later.
    for(hGroup hg : changed) {
        Group *g = SK.group.FindByIdNoOops(hg);
        if(!g) continue;
        g->dofCheckOk = false;
        for(Group &o : SK.group) {
            if(o.order >= g->order) o.clean = false;
        }
    }
    if(!changed.empty()) poseWalk.dirty = true;
    return !changed.empty();
}

bool SolveSpaceUI::ToggleObstacles(const std::vector<hEntity> &entities, int kind) {
    std::vector<hRequest> requests;
    for(hEntity he : entities) {
        if(!he.isFromRequest()) continue;
        Request *r = SK.request.FindByIdNoOops(he.request());
        if(!r || !CanBeObstacle(r)) continue;
        if(std::find(requests.begin(), requests.end(), r->h) == requests.end()) {
            requests.push_back(r->h);
        }
    }
    if(requests.empty()) return false;
    // All of them already so, none of them; or else all of them so, and not
    // for construction, which an obstacle isn't.
    bool all = true;
    for(hRequest hr : requests) all = all && SK.GetRequest(hr)->obstacle == kind;
    UndoRemember();
    for(hRequest hr : requests) {
        Request *r = SK.GetRequest(hr);
        if(all) {
            r->obstacle = 0;
        } else {
            if(r->obstacle == 0) r->obstacleClearance = max(0.0, obstacleClearance);
            r->obstacle = kind;
            r->construction = false;
        }
        MarkGroupDirty(r->group);
    }
    return true;
}

// Its clearance typed, or what places it, so that the active group's moves
// break it: the poses pushed to keep it, once, as a drag would, the rest kept
// no worse; undone apart from the typing.
void SolveSpaceUI::PushObstacleAfterEdit(hEntity he) {
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    if(!g || !g->PosesMove()) return;
    std::vector<hConstraint> focus;
    for(hConstraint hc : ObstacleRulesOf(he)) {
        Constraint *c = SK.constraint.FindByIdNoOops(hc);
        if(c && c->group == g->h) focus.push_back(hc);
    }
    if(focus.empty()) return;
    GenerateAll();
    UpdatePoseWalk();
    bool broken = false;
    for(const std::vector<hConstraint> &past : poseWalk.pastLimits) {
        for(hConstraint hc : past) {
            broken = broken || std::find(focus.begin(), focus.end(), hc) != focus.end();
        }
    }
    if(broken) PushProdsClear(GW.activeGroup, &focus);
}

bool SolveSpaceUI::SetObstacleClearance(hEntity he, double clearance) {
    if(!he.isFromRequest() || !(clearance >= 0) || !std::isfinite(clearance)) return false;
    Request *r = SK.request.FindByIdNoOops(he.request());
    if(!r || !r->obstacle) return false;
    // All of the loop it's of, if it's of one, the same.
    std::vector<hRequest> requests = { r->h };
    for(hEntity h : ObstacleShapeOf(he)) {
        if(!h.isFromRequest()) continue;
        if(std::find(requests.begin(), requests.end(), h.request()) == requests.end()) {
            requests.push_back(h.request());
        }
    }
    UndoRemember();
    for(hRequest hr : requests) {
        Request *o = SK.GetRequest(hr);
        o->obstacleClearance = clearance;
        MarkGroupDirty(o->group);
    }
    return true;
}

} // namespace SolveSpace
