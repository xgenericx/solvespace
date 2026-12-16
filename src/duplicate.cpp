//-----------------------------------------------------------------------------
// A group duplicated: a new group, just after it, of the same kind, with a
// copy of everything in it, its lines and points and dimensions, and its
// poses, motion sets, drive sets and pins, each of the copy's own. What it's
// tied to in the groups before it stays tied, so that the copy is where the
// group is, to be changed as another version of it; and the aliases of its
// dimensions, which are each of one dimension, have a suffix, as _2.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

namespace {

bool SameAlias(const std::string &a, const std::string &b) {
    if(a.size() != b.size()) return false;
    for(size_t i = 0; i < a.size(); i++) {
        if(tolower((unsigned char)a[i]) != tolower((unsigned char)b[i])) return false;
    }
    return true;
}

// Whether each alias in the group, with the suffix, is one that can be, and
// isn't already another's; and if not, why, in *why.
bool AliasesFree(hGroup hg, const std::string &suffix, std::string *why) {
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || c.alias.empty() || c.IsObstacleRule()) continue;
        std::string alias = c.alias + suffix, whyNot;
        if(!Constraint::IsValidAlias(alias, &whyNot)) {
            if(why) *why = ssprintf(_("“%s” can't be an alias: %s"), alias.c_str(),
                                    whyNot.c_str());
            return false;
        }
        for(const Constraint &o : SK.constraint) {
            if(o.alias.empty() || !SameAlias(o.alias, alias)) continue;
            if(why) *why = ssprintf(_("“%s” is already the alias of %s."), alias.c_str(),
                                    o.HandleDescription().c_str());
            return false;
        }
    }
    return true;
}

// The handles of the copy, from those of the group: of its requests, and so
// of their entities and parameters; of its constraints, and theirs; and of
// the group itself, and so what it makes, as an extrusion's sides, or what's
// linked in, numbered as the group is, in as many blocks as it has.
struct Handles {
    hGroup                       from, to;
    int                          blocks;
    std::map<uint32_t, uint32_t> requests, constraints, params;

    bool OfGroup(uint32_t v) const {
        if(!(v & 0x80000000)) return false;
        uint32_t g = (v >> 16) & 0x3fff;
        return g >= from.v && g < from.v + (uint32_t)blocks;
    }
    uint32_t ToGroup(uint32_t v) const { return v + ((to.v - from.v) << 16); }

    hEntity Entity(hEntity he) const {
        if(he.v == 0) return he;
        if(he.isFromRequest()) {
            auto it = requests.find(he.request().v);
            return (it == requests.end()) ? he : hRequest{ it->second }.entity(he.v & 0xffff);
        }
        return OfGroup(he.v) ? hEntity{ ToGroup(he.v) } : he;
    }
    hConstraint Constraint(hConstraint hc) const {
        auto it = constraints.find(hc.v);
        return (it == constraints.end()) ? hc : hConstraint{ it->second };
    }
    uint32_t Constraint(uint32_t v) const { return Constraint(hConstraint{ v }).v; }
    uint32_t Param(uint32_t v) const {
        auto it = params.find(v);
        if(it != params.end()) return it->second;
        if(v & 0x80000000) return OfGroup(v) ? ToGroup(v) : v;
        auto r = requests.find(v >> 16);
        return (r == requests.end()) ? v : hRequest{ r->second }.param(v & 0xffff).v;
    }
    void Config(Group::Config *config) const {
        for(auto &kept : *config) kept.first = Param(kept.first);
    }
    void Pins(std::vector<Group::PosePin> *pins) const {
        for(Group::PosePin &pin : *pins) {
            pin.entity = Entity(pin.entity);
            pin.line   = Entity(pin.line);
        }
    }
    void PointMotions(Group::PointMotion *pm) const {
        for(int i = 0; i < Group::MAX_POINT_MOTIONS; i++) pm[i].point = Entity(pm[i].point);
    }
};

}

std::string SolveSpaceUI::DuplicateSuffix(hGroup hg) {
    for(int n = 2; n < 1000; n++) {
        std::string suffix = ssprintf("_%d", n);
        if(AliasesFree(hg, suffix, NULL)) return suffix;
    }
    return "_2";
}

hGroup SolveSpaceUI::DuplicateGroup(hGroup hg, const std::string &suffix) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg == Group::HGROUP_REFERENCES) return {};
    if(suffix.empty()) {
        Error(_("A duplicate needs a suffix, as _2, for its name and its aliases."));
        return {};
    }
    for(char ch : suffix) {
        if(!(isalnum((unsigned char)ch) || ch == '_' || ch == '.' || ch == '-')) {
            Error(_("A suffix can only have letters, digits, underscores, dots and dashes."));
            return {};
        }
    }
    std::string why;
    if(!AliasesFree(hg, suffix, &why)) {
        Error("%s", why.c_str());
        return {};
    }
    StopPosePlay();
    StopPoseBlend(hg);
    UndoRemember();
    g = SK.GetGroup(hg);

    // The group, as undo copies it, but for what's made of it again; what's
    // linked in is loaded again, from its file.
    EntityList impEntity = {};
    SShell impShell = {};
    std::swap(impEntity, g->impEntity);
    std::swap(impShell, g->impShell);
    Group ng(*g);
    std::swap(impEntity, g->impEntity);
    std::swap(impShell, g->impShell);
    ng.h = {};
    ng.name = g->name + suffix;
    ng.clean = false;
    ng.dofCheckOk = false;
    ng.solved = {};
    ng.polyLoops = {};
    ng.bezierLoops = {};
    ng.bezierOpens = {};
    ng.polyError = {};
    ng.thisMesh = {};
    ng.runningMesh = {};
    ng.thisShell = {};
    ng.runningShell = {};
    ng.runningShellMade = ng.runningShellFrom = 0;
    ng.displayMesh = {};
    ng.displayOutlines = {};
    ng.displayMade = ng.displayFrom = 0;
    ng.impMesh = {};
    ng.impShell = {};
    ng.impEntity = {};
    ng.impLoaded = 0;
    ng.madeFrom = 0;
    ng.entitiesKept = false;
    ng.boxKnown = false;
    ng.poseBlendJoints.clear();
    // Its paths, if drawn, in a colour of its own.
    ng.pathColor = 0;
    ng.laterSolvedFrom = 0;

    // Just after it, the rest after that.
    ng.order = g->order + 1;
    for(Group &gi : SK.group) {
        if(gi.order > g->order) gi.order += 1;
    }
    Handles to = {};
    to.from = hg;
    to.blocks = g->EntityBlocks();
    SK.AddGroupAndAssignId(&ng);
    to.to = ng.h;

    std::vector<Request> requests;
    for(const Request &r : SK.request) {
        if(r.group == hg) requests.push_back(r);
    }
    for(Request r : requests) {
        uint32_t was = r.h.v;
        r.group = to.to;
        to.requests[was] = SK.request.AddAndAssignId(&r).v;
    }
    for(const Request &r : requests) {
        Request *nr = SK.GetRequest(hRequest{ to.requests[r.h.v] });
        nr->workplane = to.Entity(r.workplane);
    }

    // Not what obstacles keep by themselves, which are made again from them.
    std::vector<Constraint> constraints;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && !c.IsObstacleRule()) constraints.push_back(c);
    }
    for(Constraint c : constraints) {
        uint32_t was = c.h.v;
        c.h = {};
        to.constraints[was] = SK.constraint.AddAndAssignId(&c).v;
    }
    for(const Constraint &c : constraints) {
        hConstraint nh = { to.constraints[c.h.v] };
        Constraint *nc = SK.GetConstraint(nh);
        nc->group       = to.to;
        nc->workplane   = to.Entity(c.workplane);
        nc->ptA         = to.Entity(c.ptA);
        nc->ptB         = to.Entity(c.ptB);
        nc->entityA     = to.Entity(c.entityA);
        nc->entityB     = to.Entity(c.entityB);
        nc->entityC     = to.Entity(c.entityC);
        nc->entityD     = to.Entity(c.entityD);
        nc->jointLeader = to.Constraint(c.jointLeader);
        nc->valP        = {};
        nc->overlapContacts.clear();
        if(!nc->alias.empty()) nc->alias += suffix;
        for(int k = 0; k <= 8; k++) to.params[c.h.param(k).v] = nh.param(k).v;
    }

    // Each parameter where it is, so that the copy is where the group is, as
    // the solve starts from what's there.
    std::vector<Param> params;
    for(const Param &p : SK.param) {
        uint32_t v = to.Param(p.h.v);
        if(v != p.h.v && !SK.param.FindByIdNoOops(hParam{ v })) {
            Param np = {};
            np.h.v = v;
            np.val = p.val;
            params.push_back(np);
        }
    }
    for(Param &p : params) SK.param.Add(&p);

    // And its poses, sets and pins, of what's the copy's.
    Group *dg = SK.GetGroup(to.to);
    dg->activeWorkplane = to.Entity(dg->activeWorkplane);
    for(int i = 0; i < Group::MAX_POSES; i++) to.Config(&dg->poseConfig[i]);
    to.Pins(&dg->posePins);
    to.PointMotions(dg->pointMotion);
    for(Group::MotionSet &ms : dg->motionSets) {
        for(Group::MotionSetDimension &d : ms.dimensions) d.constraint = to.Constraint(d.constraint);
        to.Config(&ms.params);
        for(auto &v : ms.values) v.first = to.Constraint(v.first);
        for(auto &s : ms.senses) s.first = to.Constraint(s.first);
        for(int i = 0; i < Group::MAX_POSES; i++) to.Config(&ms.poseConfig[i]);
        to.Pins(&ms.posePins);
        to.PointMotions(ms.pointMotion);
    }
    for(Group::DriveSet &ds : dg->driveSets) {
        for(uint32_t &v : ds.dims) v = to.Constraint(v);
    }
    std::map<uint32_t, uint32_t> linkedStyle;
    for(const auto &styled : dg->linkedStyle) {
        linkedStyle[to.Entity(hEntity{ styled.first }).v] = styled.second;
    }
    dg->linkedStyle = linkedStyle;
    for(hEntity &he : dg->uncTracked) he = to.Entity(he);

    if(dg->type == Group::Type::LINKED) ReloadAllLinked(saveFile);
    GW.ClearSelection();
    GW.activeGroup = to.to;
    MarkGroupDirty(to.to);
    GenerateAll(Generate::DIRTY);
    SK.GetGroup(to.to)->Activate();
    TW.GoToScreen(TextWindow::Screen::GROUP_INFO);
    TW.shown.group = to.to;
    return to.to;
}

}
