//-----------------------------------------------------------------------------
// Pins: at a pose, a point held where it is, or a line where it starts and the
// way it points. A prod keeps every pin as it reshapes the poses, as it keeps
// what's hard; everything else that isn't locked may give. Dragged, a pin pulls
// its pose after it, the least it can (see prod.cpp). Each motion set has its
// own, as it has its own poses; each is of a pose by its number, which stays
// the same as poses are put in and deleted before it.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"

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

int Group::PoseHere() const {
    int n = PoseCount(), pose = PoseEditing();
    if(pose >= 0 || PoseNext()) return pose;
    int nearest = (int)floor(poseS + 0.5);
    if(fabs(poseS - nearest) < 1e-6 && nearest >= 0 && nearest < n) return nearest;
    return -1;
}

// The ways square to dir that a pin's measured by: in the group's workplane,
// the one in it; or in 3d, two.
std::vector<Vector> SolveSpaceUI::PinAcross(const Group *g, Vector dir) {
    Vector origin, u, v, n;
    dir = dir.WithMagnitude(1);
    if(g->PosePinPlane(&origin, &u, &v, &n)) return { n.Cross(dir).WithMagnitude(1) };
    Vector e1 = dir.Normal(0).WithMagnitude(1);
    return { e1, dir.Cross(e1).WithMagnitude(1) };
}

// Within a thousandth of a millimetre, and of a degree, which a push keeps it
// to well within.
bool SolveSpaceUI::PinHeldNow(const Group *g, const Group::PosePin &pin, std::string *how) {
    Entity *e = SK.entity.FindByIdNoOops(pin.entity);
    if(!e || (!e->IsPoint() && e->type != Entity::Type::LINE_SEGMENT)) return true;
    Vector origin, u, v, n;
    bool plane = g->PosePinPlane(&origin, &u, &v, &n);
    Vector a = SK.GetEntity(e->IsPoint() ? e->h : e->point[0])->PointGetNum();
    Vector off = a.Minus(pin.at);
    if(plane) off = off.Minus(n.ScaledBy(off.Dot(n)));
    // On a line, only how far off it.
    if(e->IsPoint() && pin.onLine) {
        double far = 0;
        for(Vector way : PinAcross(g, pin.dir)) far += off.Dot(way) * off.Dot(way);
        far = sqrt(far);
        if(far > 1e-3 && how) *how = MmToString(far, true) + " off its line";
        return far <= 1e-3;
    }
    double far = off.Magnitude(), turned = 0;
    if(!e->IsPoint()) {
        Vector d = SK.GetEntity(e->point[1])->PointGetNum().Minus(a);
        if(plane) d = d.Minus(n.ScaledBy(d.Dot(n)));
        Vector p = pin.dir;
        if(plane) p = p.Minus(n.ScaledBy(p.Dot(n)));
        if(d.Magnitude() > LENGTH_EPS && p.Magnitude() > LENGTH_EPS) {
            double c = d.WithMagnitude(1).Dot(p.WithMagnitude(1));
            turned = acos(std::max(-1.0, std::min(1.0, c))) * 180 / PI;
        }
    }
    bool held = far <= 1e-3 && turned <= 1e-3;
    if(!held && how) {
        if(far > 1e-3) {
            *how = MmToString(far, true) + " off";
            if(turned > 1e-3) *how += ", ";
        } else {
            *how = "";
        }
        if(turned > 1e-3) *how += "turned " + DegreeToString(turned) + "°";
    }
    return held;
}

std::string SolveSpaceUI::PosePinName(const Group::PosePin &pin) {
    Entity *e = SK.entity.FindByIdNoOops(pin.entity);
    if(e && !e->IsPoint() && pin.entity.isFromRequest()) {
        return ssprintf("line r%03x", pin.entity.request().v);
    }
    std::string name = PosePointName(pin.entity, {});
    if(pin.onLine) {
        name += pin.line.isFromRequest() ? ssprintf(" on line r%03x", pin.line.request().v)
                                         : std::string(" on a line");
    }
    return name;
}

// A pin, or none, at the pose that the group is at, exactly, or that's being
// edited; of a point, or a line, of the active group, where it is now. Or
// with poses ticked, at each of those, where it is at each; or if it's pinned
// at all of them, at none. And with a line, the point held on the line,
// where the line is, at each.
bool SolveSpaceUI::TogglePosePin(hEntity he, hEntity onLine) {
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    if(!g || !g->PoseModeActive()) {
        Error(_("Pins hold a point or a line at a pose: turn on pose mode, with two poses or "
                "more, to pin one."));
        return false;
    }
    const int here = g->PoseHere();
    std::vector<int> poses = g->TickedPoses();
    if(poses.empty()) {
        if(here < 0) {
            Error(_("A pin is at a pose: go to the pose, or edit it, to pin something there; or "
                    "tick the poses to pin it at."));
            return false;
        }
        poses = { here };
    }
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(!e || e->group != g->h || (!e->IsPoint() && e->type != Entity::Type::LINE_SEGMENT)) {
        Error(_("Select one point, or one line segment, of the active group to pin."));
        return false;
    }
    Entity *line = onLine.v ? SK.entity.FindByIdNoOops(onLine) : NULL;
    if(onLine.v && (!e->IsPoint() || !line || line->type != Entity::Type::LINE_SEGMENT)) {
        Error(_("To hold a point on a line, select the point and the line segment."));
        return false;
    }

    // Where it is at each pose: here, as it is; or elsewhere, as that pose
    // was taught or last shaped.
    Group::Config now;
    g->KeepConfig(&now);
    std::vector<Group::PosePin> made;
    std::string why;
    for(int i : poses) {
        bool there = here >= 0 && g->PoseRoot(here) == g->PoseRoot(i);
        const Group::Config &config = g->poseConfig[g->PoseRoot(i)];
        if(!there && config.empty()) {
            why = ssprintf(_("Pose %s isn't kept as it was taught yet, to pin it there; go to it "
                             "once first."), g->PoseTitle(i).c_str());
            break;
        }
        if(!there) Group::PutConfig(config);
        Group::PosePin pin = {};
        pin.entity = he;
        auto pointAt = [](hEntity hp) { return SK.GetEntity(hp)->PointGetNum(); };
        if(line) {
            Vector a = pointAt(line->point[0]), b = pointAt(line->point[1]);
            if(b.Minus(a).Magnitude() < LENGTH_EPS) {
                why = _("That line has no length, and so no way it points, to hold a point on.");
            } else {
                pin.dir    = b.Minus(a).WithMagnitude(1);
                pin.at     = a.Plus(pin.dir.ScaledBy(pointAt(he).Minus(a).Dot(pin.dir)));
                pin.onLine = true;
                pin.line   = onLine;
            }
        } else if(e->IsPoint()) {
            pin.at = pointAt(he);
        } else {
            Vector a = pointAt(e->point[0]), b = pointAt(e->point[1]);
            if(b.Minus(a).Magnitude() < LENGTH_EPS) {
                why = _("That line has no length, and so no way it points, to pin.");
            } else {
                pin.at  = a;
                pin.dir = b.Minus(a).WithMagnitude(1);
            }
        }
        if(!there) Group::PutConfig(now);
        if(!why.empty()) break;
        pin.poseId = i;
        made.push_back(pin);
    }
    Group::PutConfig(now);
    if(!why.empty()) {
        Error("%s", why.c_str());
        return false;
    }

    UndoRemember();
    g = SK.GetGroup(GW.activeGroup);
    g->EnsurePoseIds();
    prodBlocked = {};
    SayProdResult();
    bool everywhere = true;
    for(int i : poses) everywhere = everywhere && g->PosePinOf(he, i) >= 0;
    for(Group::PosePin &pin : made) {
        int i = pin.poseId, was = g->PosePinOf(he, i);
        if(everywhere) {
            g->posePins.erase(g->posePins.begin() + was);
        } else if(was < 0) {
            pin.poseId = g->poseId[i];
            g->posePins.push_back(pin);
        }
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
    SayProdResult();
    GW.Invalidate();
    ScheduleShowTW();
}

// A pin, or none, of the point or line, as above; or the point held on the
// line, if one's given.
bool Act::TogglePin(hEntity he, hEntity onLine) {
    return SS.TogglePosePin(he, onLine);
}

} // namespace SolveSpace
