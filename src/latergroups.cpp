//-----------------------------------------------------------------------------
// The groups after the active one that aren't built on it. The groups are in
// one line, each built on whatever's before it, and those after the active
// group aren't solved or drawn while it's active, since what's changed in it
// may change them. But two sketches that each go no further back than the
// references or a drawing linked in, as two arms in a cell, aren't built on
// each other, whichever comes first; so the one after is shown as it is, and
// solved again only when what it is built on changes, as it's not the active
// group. Not to be picked, though: what's picked may be constrained to, and
// the active group can't be constrained to what comes after it.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"

namespace SolveSpace {

// Whose an entity is, from its handle, whether or not it's been made yet: a
// request's, its request's group's; or the group's that it's in the block of,
// the last group with a handle up to it, since each group's handle is after
// every block of the groups before it (see Sketch::AddGroupAndAssignId).
static hGroup GroupOfEntity(hEntity he) {
    if(he.isFromRequest()) {
        Request *r = SK.request.FindByIdNoOops(he.request());
        return r ? r->group : hGroup{ 0 };
    }
    uint32_t block = he.group().v;
    hGroup found = { 0 };
    for(const Group &g : SK.group) {
        if(g.h.v <= block && g.h.v > found.v) found = g.h;
    }
    return found;
}

std::vector<SolveSpaceUI::GroupBuiltOnIt> SolveSpaceUI::GroupBuiltOn(const Group *g) {
    std::vector<GroupBuiltOnIt> on;
    // Of anything but a sketch, which makes what it does from what's before
    // it, as an extrusion of the solid so far, everything before it.
    if(g->type != Group::Type::DRAWING_WORKPLANE && g->type != Group::Type::DRAWING_3D) {
        for(hGroup hg : SK.groupOrder) {
            if(hg == g->h) break;
            on.push_back({ hg, "it's built on everything before it" });
        }
        return on;
    }
    // Said how only for the first way it's built on each, as it's found at
    // every frame.
    auto add = [&](hGroup hg, const std::function<std::string()> &why) {
        if(!hg.v || hg == g->h) return;
        for(const GroupBuiltOnIt &o : on) {
            if(o.group == hg) return;
        }
        on.push_back({ hg, why() });
    };
    auto addEntity = [&](hEntity he, const std::function<std::string()> &why) {
        if(!he.v || he == Entity::FREE_IN_3D) return;
        add(GroupOfEntity(he), why);
    };
    addEntity(g->predef.origin, [] { return "its workplane's origin is in it"; });
    addEntity(g->predef.entityB, [] { return "its workplane is in it"; });
    addEntity(g->predef.entityC, [] { return "its workplane is in it"; });
    for(const Request &r : SK.request) {
        if(r.group != g->h) continue;
        addEntity(r.workplane, [] { return "a workplane it's drawn in is in it"; });
    }
    for(const Constraint &c : SK.constraint) {
        if(c.group != g->h) continue;
        auto why = [&] { return "its constraint " + c.DescriptionString() + " is on it"; };
        for(hEntity he : { c.ptA, c.ptB, c.entityA, c.entityB, c.entityC, c.entityD,
                           c.workplane }) {
            addEntity(he, why);
        }
        if(c.jointLeader.v) {
            if(Constraint *leader = SK.constraint.FindByIdNoOops(c.jointLeader)) {
                add(leader->group, [&] {
                    return "its dimension " + c.DescriptionString() +
                           " follows a joint angle in it";
                });
            }
        }
    }
    return on;
}

// Going through those after the active group in order, each built on what's
// before it, whether it's built on the active group, or on one that is.
void SolveSpaceUI::FindLaterGroups() {
    auto &lg = laterGroups;
    lg.valid  = true;
    lg.active = GW.activeGroup;
    lg.on     = showIndependentGroups;
    lg.shown.clear();
    Group *active = SK.group.FindByIdNoOops(lg.active);
    if(!lg.on || !active) return;
    std::vector<hGroup> builtOnIt = { lg.active };
    for(hGroup hg : SK.groupOrder) {
        Group *g = SK.GetGroup(hg);
        if(g->order <= active->order) continue;
        bool on = false;
        for(const GroupBuiltOnIt &o : GroupBuiltOn(g)) {
            on = on || std::find(builtOnIt.begin(), builtOnIt.end(), o.group) != builtOnIt.end();
        }
        (on ? builtOnIt : lg.shown).push_back(hg);
    }
}

bool SolveSpaceUI::LaterGroupShown(hGroup hg) {
    auto &lg = laterGroups;
    if(!lg.valid || lg.active != GW.activeGroup || lg.on != showIndependentGroups) {
        FindLaterGroups();
    }
    return std::find(lg.shown.begin(), lg.shown.end(), hg) != lg.shown.end();
}

std::string SolveSpaceUI::WhyLaterGroupHidden(hGroup hg) {
    Group *g = SK.group.FindByIdNoOops(hg), *active = SK.group.FindByIdNoOops(GW.activeGroup);
    if(!g || !active || g->order <= active->order || LaterGroupShown(hg)) return "";
    if(!showIndependentGroups) {
        return "groups after the active one are hidden, as View > Show Independent Later "
               "Groups is off";
    }
    // Of what it's built on, the active group, or else a group after it that
    // is itself hidden, as it's built on it.
    for(const GroupBuiltOnIt &o : GroupBuiltOn(g)) {
        if(o.group == active->h) {
            return "it's built on the active group: " + o.why;
        }
    }
    for(const GroupBuiltOnIt &o : GroupBuiltOn(g)) {
        Group *on = SK.group.FindByIdNoOops(o.group);
        if(on && on->order > active->order && !LaterGroupShown(o.group)) {
            return "it's built on " + on->DescriptionString() + ", which is hidden: " + o.why;
        }
    }
    return "it's built on the active group";
}

bool Act::ShowIndependentGroups(bool on) {
    if(SS.showIndependentGroups == on) return true;
    SS.showIndependentGroups = on;
    // Solved, those now shown, which may not have been for a while; the
    // sketch unchanged.
    SS.laterGroups.valid = false;
    SS.ScheduleGenerateAll();
    SS.GW.EnsureValidActives();
    SS.GW.Invalidate(/*clearPersistent=*/true);
    SS.ScheduleGroupPaths();
    SS.ScheduleShowTW();
    return true;
}

} // namespace SolveSpace
