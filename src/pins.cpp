//-----------------------------------------------------------------------------
// Pins: at a pose, a point held where it is, or a line where it starts and the
// way it points. A prod keeps every pin as it reshapes the poses, as it keeps
// what's hard; everything else that isn't locked may give. Dragged, a pin pulls
// its pose after it, the least it can (see prod.cpp). Each motion set has its
// own, as it has its own poses; each is of a pose by its number, which stays
// the same as poses are put in and deleted before it.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

int Group::PosePinOf(hEntity he, int index) const {
    if(index < 0 || index >= PoseCount()) return -1;
    int root = PoseRoot(index);
    for(size_t i = 0; i < posePins.size(); i++) {
        int pose = PoseIndexOfId(posePins[i].poseId);
        if(posePins[i].entity == he && pose >= 0 && PoseRoot(pose) == root) return (int)i;
    }
    return -1;
}

bool Group::PosePinPlane(Vector *origin, Vector *u, Vector *v, Vector *n) const {
    if(activeWorkplane == Entity::FREE_IN_3D) return false;
    Entity *wp = SK.entity.FindByIdNoOops(activeWorkplane);
    if(!wp || !wp->IsWorkplane()) return false;
    EntityBase *normal = wp->Normal();
    *origin = wp->WorkplaneGetOffset();
    *u = normal->NormalU();
    *v = normal->NormalV();
    *n = normal->NormalN();
    return true;
}

std::string SolveSpaceUI::PosePinName(const Group::PosePin &pin) {
    Entity *e = SK.entity.FindByIdNoOops(pin.entity);
    if(e && !e->IsPoint() && pin.entity.isFromRequest()) {
        return ssprintf("line r%03x", pin.entity.request().v);
    }
    return PosePointName(pin.entity, {});
}

// A pin, or none, at the pose that the group is at, exactly, or that's being
// edited; of a point, or a line, of the active group, where it is now.
bool SolveSpaceUI::TogglePosePin(hEntity he) {
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    if(!g || !g->PoseModeActive()) {
        Error(_("Pins hold a point or a line at a pose: turn on pose mode, with two poses or "
                "more, to pin one."));
        return false;
    }
    int n = g->PoseCount(), pose = g->PoseEditing();
    if(pose < 0 && !g->PoseNext()) {
        int nearest = (int)floor(g->poseS + 0.5);
        if(fabs(g->poseS - nearest) < 1e-6 && nearest >= 0 && nearest < n) pose = nearest;
    }
    if(pose < 0) {
        Error(_("A pin is at a pose: go to the pose, or edit it, to pin something there."));
        return false;
    }
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(!e || e->group != g->h || (!e->IsPoint() && e->type != Entity::Type::LINE_SEGMENT)) {
        Error(_("Select one point, or one line segment, of the active group to pin."));
        return false;
    }
    Group::PosePin pin = {};
    pin.entity = he;
    if(e->IsPoint()) {
        pin.at = e->PointGetNum();
    } else {
        Vector a = SK.GetEntity(e->point[0])->PointGetNum(),
               b = SK.GetEntity(e->point[1])->PointGetNum();
        if(b.Minus(a).Magnitude() < LENGTH_EPS) {
            Error(_("That line has no length, and so no way it points, to pin."));
            return false;
        }
        pin.at = a;
        pin.dir = b.Minus(a).WithMagnitude(1);
    }
    UndoRemember();
    g = SK.GetGroup(GW.activeGroup);
    g->EnsurePoseIds();
    prodBlocked = {};
    int was = g->PosePinOf(he, pose);
    if(was >= 0) {
        g->posePins.erase(g->posePins.begin() + was);
    } else {
        pin.poseId = g->poseId[pose];
        g->posePins.push_back(pin);
    }
    GW.Invalidate();
    ScheduleShowTW();
    return true;
}

void SolveSpaceUI::RemovePosePin(hGroup hg, int i) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || i < 0 || i >= (int)g->posePins.size()) return;
    UndoRemember();
    g = SK.GetGroup(hg);
    g->posePins.erase(g->posePins.begin() + i);
    prodBlocked = {};
    GW.Invalidate();
    ScheduleShowTW();
}

} // namespace SolveSpace
