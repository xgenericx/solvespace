//-----------------------------------------------------------------------------
// Teaching poses by dragging: a group drawn without the dimensions that would
// drive it is dragged into each pose, and what the drags moved gets them, as
// the poses are taught. Joint angles first, where two lines meet, or a line
// meets the ground; then where a point slides along a line, how long a line
// is, a line's angle from the workplane's axis, and where a point is. Of
// those that moved, the ones that stay well conditioned along the drag, never
// turning back while the rest still moves, as a four-bar's crank does but its
// rocker doesn't, and those nearest the ground, first; each added only if it
// takes a freedom that nothing has yet. What didn't move is held, by the same
// kinds of dimension, so that the moves leave nothing free. Each is measured
// in every pose, from where everything was there, its turns counted along the
// drags between them.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

namespace {

// At most so many frames of each drag kept, and measured; and so many
// dimensions tried.
const size_t MOST_FRAMES     = 600;
const size_t MOST_MEASURED   = 150;
const size_t MOST_CANDIDATES = 600;

enum class Kind { JOINT = 0, SLIDE = 1, LENGTH = 2, TURN = 3, PLACE = 4 };

struct Candidate {
    Constraint          c;
    Kind                kind;
    int                 depth;
    bool                construction;
    std::vector<double> v;
    double              range;
    double              score;
    bool                moved;
};

bool Angular(const Candidate &d) {
    return d.c.type == Constraint::Type::ANGLE;
}

// The points of the group, as places: those that coincident constraints join
// are one. The ground is what's of other groups, or pinned where dragged.
struct Places {
    std::map<uint32_t, int>             of;
    std::vector<std::vector<hEntity>>   at;
    std::vector<char>                   ground;
    std::vector<std::vector<int>>       next;
    std::vector<int>                    depth;

    int Of(hEntity he) const {
        auto it = of.find(he.v);
        return (it == of.end()) ? -1 : it->second;
    }
    void Build(hGroup hg) {
        std::map<uint32_t, uint32_t> parent;
        std::function<uint32_t(uint32_t)> find = [&](uint32_t v) -> uint32_t {
            auto it = parent.find(v);
            if(it == parent.end() || it->second == v) return v;
            return it->second = find(it->second);
        };
        std::set<uint32_t> outside, pinned;
        for(const Constraint &c : SK.constraint) {
            if(c.group != hg) continue;
            if(c.type == Constraint::Type::POINTS_COINCIDENT) {
                uint32_t a = find(c.ptA.v), b = find(c.ptB.v);
                if(a != b) parent[a] = b;
                for(hEntity hp : { c.ptA, c.ptB }) {
                    Entity *p = SK.entity.FindByIdNoOops(hp);
                    if(p && p->group != hg) outside.insert(hp.v);
                }
            } else if(c.type == Constraint::Type::WHERE_DRAGGED) {
                pinned.insert(c.ptA.v);
            }
        }
        std::map<uint32_t, int> root;
        auto add = [&](hEntity hp) {
            uint32_t r = find(hp.v);
            auto it = root.find(r);
            int x;
            if(it == root.end()) {
                x = (int)at.size();
                root[r] = x;
                at.emplace_back();
                ground.push_back(0);
            } else {
                x = it->second;
            }
            if(!of.count(hp.v)) {
                of[hp.v] = x;
                at[x].push_back(hp);
            }
            if(outside.count(hp.v) || pinned.count(hp.v)) ground[x] = 1;
        };
        for(const Entity &e : SK.entity) {
            if(e.group == hg && e.IsPoint()) add(e.h);
        }
        for(uint32_t v : outside) add(hEntity{ v });
        for(size_t x = 0; x < at.size(); x++) {
            for(hEntity hp : at[x]) {
                Entity *p = SK.GetEntity(hp);
                if(p->group != hg || p->type != Entity::Type::POINT_IN_2D) ground[x] = 1;
            }
        }
        // Joined by whatever has two or more of them.
        next.assign(at.size(), {});
        auto join = [&](int x, int y) {
            if(x < 0 || y < 0 || x == y) return;
            next[x].push_back(y);
            next[y].push_back(x);
        };
        for(const Entity &e : SK.entity) {
            if(e.group != hg || e.IsPoint() || !e.h.isFromRequest()) continue;
            int first = -1;
            for(int i = 0; i < MAX_POINTS_IN_ENTITY; i++) {
                if(!e.point[i].v) continue;
                int x = Of(e.point[i]);
                if(first < 0) {
                    first = x;
                } else {
                    join(first, x);
                }
            }
        }
        for(const Constraint &c : SK.constraint) {
            if(c.group != hg || c.type != Constraint::Type::PT_ON_LINE) continue;
            Entity *line = SK.entity.FindByIdNoOops(c.entityA);
            if(line) join(Of(c.ptA), Of(line->point[0]));
        }
    }
    // How far each is from the ground, by what joins them; or in a part that
    // nothing grounds, from the one that moved least, which is its base.
    void Measure(const std::vector<double> &motion) {
        depth.assign(at.size(), -1);
        std::vector<int> queue;
        for(size_t x = 0; x < at.size(); x++) {
            if(ground[x]) {
                depth[x] = 0;
                queue.push_back((int)x);
            }
        }
        auto spread = [&](size_t from) {
            for(size_t q = from; q < queue.size(); q++) {
                for(int y : next[queue[q]]) {
                    if(depth[y] >= 0) continue;
                    depth[y] = depth[queue[q]] + 1;
                    queue.push_back(y);
                }
            }
        };
        spread(0);
        while(true) {
            int base = -1;
            for(size_t x = 0; x < at.size(); x++) {
                if(depth[x] >= 0) continue;
                if(base < 0 || motion[x] < motion[base]) base = (int)x;
            }
            if(base < 0) break;
            depth[base] = 0;
            size_t from = queue.size();
            queue.push_back(base);
            spread(from);
        }
    }
};

Vector Where(hEntity he) {
    return SK.GetEntity(he)->PointGetNum();
}

double Distance(const Group::Config &a, const Group::Config &b) {
    std::map<uint32_t, double> was;
    for(const auto &p : a) was[p.first] = p.second;
    double d = 0;
    for(const auto &p : b) {
        auto it = was.find(p.first);
        if(it != was.end()) d = std::max(d, fabs(it->second - p.second));
    }
    return d;
}

// What it measures where everything is now: a joint angle within a turn of
// zero, the rest as they are.
double Measured(const Constraint &c) {
    if(c.IsJointAngle()) return c.JointAngleMeasured();
    Constraint m = c;
    m.ModifyToSatisfy();
    return m.valA;
}

} // namespace

// Where everything is at each step of a drag that shapes a pose, from the pose
// before it, so that the dimensions added afterward can be measured along it;
// and what's moved since that pose, to be shown. The pose is the one being
// edited, or the next, not yet taught: in pose mode, as it's shaped after the
// last is taught; or out of it, wherever the group is dragged after a pose.
void SolveSpaceUI::RecordPoseTrail(hGroup hg) {
    Group *g = SK.GetGroup(hg);
    int n = g->PoseCount();
    int editing = g->PoseEditing();
    if(editing < 0 && n >= 1 && n < Group::MAX_POSES && (g->PoseNext() || !g->poseMode)) {
        editing = n;
    }
    auto &trail = poseTrail;
    // The one before kept, as the drag to the pose just taught.
    auto keep = [&]() {
        if(trail.group == hg && trail.frames.size() > 1) poseTrailBefore = std::move(trail);
        trail = {};
    };
    if(editing < 0) {
        if(trail.group == hg) keep();
        return;
    }
    if(trail.group != hg || trail.pose != editing) {
        keep();
        trail.group = hg;
        trail.pose = editing;
        if(editing > 0) {
            const Group::Config &before = g->poseConfig[g->PoseRoot(editing - 1)];
            if(!before.empty()) trail.frames.push_back(before);
        }
    }
    Group::Config now;
    g->KeepConfig(&now);
    double size = 1;
    SK.ForEachEntityOf(hg, [&](const Entity &e) {
        if(e.IsPoint()) size = std::max(size, Where(e.h).Magnitude());
    });
    if(trail.frames.empty() || Distance(trail.frames.back(), now) > 1e-9 * size) {
        trail.frames.push_back(now);
        // Every other one, once there are too many, but for the first and last.
        if(trail.frames.size() > MOST_FRAMES) {
            std::vector<Group::Config> fewer;
            for(size_t i = 0; i < trail.frames.size(); i++) {
                if(i % 2 == 0 || i + 1 == trail.frames.size()) fewer.push_back(trail.frames[i]);
            }
            trail.frames = std::move(fewer);
        }
    }

    // What's moved since the pose before, or the first, to be shown so.
    trail.moved.clear();
    bool added = false;
    for(const Constraint &c : SK.constraint) added = added || (c.group == hg && c.poseAuto);
    if(g->solved.dof == 0 && !added) return;
    const Group::Config &from = trail.frames.front();
    std::map<uint32_t, double> was;
    for(const auto &p : from) was[p.first] = p.second;
    SK.ForEachEntityOf(hg, [&](const Entity &e) {
        if(e.IsPoint() || !e.h.isFromRequest()) return;
        bool moved = false;
        for(int i = 0; i < MAX_POINTS_IN_ENTITY && !moved; i++) {
            Entity *p = SK.entity.FindByIdNoOops(e.point[i]);
            if(!p || p->group != hg) continue;
            for(hParam hp : p->param) {
                auto it = was.find(hp.v);
                Param *q = SK.param.FindByIdNoOops(hp);
                if(it != was.end() && q && fabs(q->val - it->second) > 1e-6 * size) moved = true;
            }
        }
        if(moved) trail.moved.insert(e.h.v);
    });
}

// Add the dimensions that drive the moves between the active group's poses,
// from how it was dragged into them, and hold what they don't move; each
// measured in every pose. How many were added, or -1 if none could be, said.
int SolveSpaceUI::AddPoseDrivers(hGroup hg, bool rememberForUndo, std::string *said) {
    Group *g = SK.GetGroup(hg);
    const int n = g->PoseCount();
    hEntity wrkpl = GW.ActiveWorkplane();
    if(hg != GW.activeGroup || wrkpl == Entity::FREE_IN_3D) {
        *said = _("Dimensions to drive the moves are added in a workplane; activate one.");
        return -1;
    }
    if(!g->IsSolvedOkay()) {
        *said = _("The group doesn't solve, so it can't be dimensioned from its poses.");
        return -1;
    }
    if(g->solved.dof <= 0) {
        *said = _("Nothing's left free, so there's nothing to add.");
        return 0;
    }
    // Free only as the free set has it, the moves are driven by a drive set,
    // which takes every freedom the free set leaves.
    if(!g->driveSets.empty() && g->activeDriveSet == 0) {
        *said = ssprintf(_("What's free is free only as the free set has it: the moves "
                           "taught are driven by the drive set “%s”, so nothing's added."),
                         g->DriveSetName(g->DriveSetForMoves() - 1).c_str());
        return 0;
    }
    if(n < 2) {
        *said = _("Teach two poses first, dragging the group from one to the other.");
        return -1;
    }
    for(int i = 0; i < n; i++) {
        if(g->poseConfig[g->PoseRoot(i)].empty()) {
            *said = ssprintf(_("Pose %c was taught before where everything is was kept; teach it "
                               "again first."), Group::PoseName(i));
            return -1;
        }
    }

    // The workplane's own axes, along the normals of two of the reference
    // planes, as for a chain; or none, if it isn't square to them.
    hEntity alongRef = {}, acrossRef = {}, origin = SK.GetEntity(wrkpl)->point[0];
    bool alongBack = false, acrossBack = false;
    {
        EntityBase *wn = SK.GetEntity(wrkpl)->Normal();
        Vector u = wn->NormalU(), v = wn->NormalV();
        for(hRequest hr : { Request::HREQUEST_REFERENCE_XY, Request::HREQUEST_REFERENCE_YZ,
                            Request::HREQUEST_REFERENCE_ZX }) {
            hEntity hn = SK.GetEntity(hr.entity(0))->normal;
            Vector d = SK.GetEntity(hn)->NormalN();
            if(fabs(fabs(d.Dot(u)) - 1) < LENGTH_EPS) {
                alongRef = hn;
                alongBack = (d.Dot(u) < 0);
            }
            if(fabs(fabs(d.Dot(v)) - 1) < LENGTH_EPS) {
                acrossRef = hn;
                acrossBack = (d.Dot(v) < 0);
            }
        }
        if(!alongRef.v || !acrossRef.v) alongRef = acrossRef = {};
    }

    // Everything as it is now, put back after it's been everywhere else.
    std::vector<double> saved;
    for(const Param &p : SK.param) saved.push_back(p.val);
    auto restore = [&]() {
        size_t i = 0;
        for(Param &p : SK.param) p.val = saved[i++];
    };

    // Where everything was: at each pose, and on the way, along the drag that
    // shaped it from the one before, if that's still from where that is, and
    // ends where it is now. Each move's frames after its first.
    std::vector<Group::Config> frames;
    std::vector<int> poseAt(n), moveOf;
    for(int i = 0; i < n; i++) {
        const Group::Config &here = g->poseConfig[std::max(0, g->PoseRoot(i))];
        const PoseTrail *trail = NULL;
        for(const PoseTrail *t : { &poseTrail, &poseTrailBefore }) {
            if(t->group == hg && t->pose == i && t->frames.size() > 2) trail = t;
        }
        if(i > 0 && trail) {
            const auto &t = trail->frames;
            if(Distance(t.front(), frames.back()) < 1e-6 && Distance(t.back(), here) < 1e-6) {
                size_t step = std::max((size_t)1, t.size() / MOST_MEASURED);
                for(size_t k = step; k + 1 < t.size(); k += step) {
                    frames.push_back(t[k]);
                    moveOf.push_back(i);
                }
            }
        }
        poseAt[i] = (int)frames.size();
        frames.push_back(here);
        moveOf.push_back(i);
    }

    Places P;
    P.Build(hg);
    const int places = (int)P.at.size();
    // Where each place is at each frame, and how far it goes in all.
    std::vector<std::vector<Vector>> placeAt(frames.size(), std::vector<Vector>(places));
    std::vector<double> motion(places, 0);
    double size = 1;
    for(size_t k = 0; k < frames.size(); k++) {
        Group::PutConfig(frames[k]);
        for(int x = 0; x < places; x++) {
            placeAt[k][x] = Where(P.at[x][0]);
            size = std::max(size, placeAt[k][x].Magnitude());
            if(k > 0) motion[x] += placeAt[k][x].Minus(placeAt[k - 1][x]).Magnitude();
        }
    }
    restore();
    P.Measure(motion);

    // What might be added.
    std::vector<Candidate> candidates;
    auto fresh = [&]() {
        Constraint c = {};
        c.group = hg;
        c.workplane = wrkpl;
        return c;
    };
    auto add = [&](const Constraint &c, Kind kind, int depth, bool construction) {
        if(candidates.size() >= MOST_CANDIDATES) return;
        candidates.push_back({ c, kind, depth, construction, {}, 0, 1, false });
    };
    struct End {
        hEntity line;
        int     place;
        bool    first;
    };
    std::vector<std::vector<End>> lineEnds(places);
    for(const Entity &e : SK.entity) {
        if(e.group != hg || e.type != Entity::Type::LINE_SEGMENT || !e.h.isFromRequest()) continue;
        int a = P.Of(e.point[0]), b = P.Of(e.point[1]);
        if(a < 0 || b < 0 || a == b) continue;
        lineEnds[a].push_back({ e.h, a, true });
        lineEnds[b].push_back({ e.h, b, false });
    }
    auto otherEnd = [&](hEntity line, int place) {
        Entity *e = SK.GetEntity(line);
        int a = P.Of(e->point[0]);
        return (a == place) ? P.Of(e->point[1]) : a;
    };
    // Joints: where two lines meet, measured from the one nearer the ground,
    // straight on past it at zero; a line's vector is from its second point
    // to its first. And where one meets the ground, from the axis.
    for(int x = 0; x < places; x++) {
        const auto &ends = lineEnds[x];
        for(size_t i = 0; i < ends.size(); i++) {
            for(size_t j = i + 1; j < ends.size(); j++) {
                End from = ends[i], to = ends[j];
                int di = P.depth[otherEnd(from.line, x)], dj = P.depth[otherEnd(to.line, x)];
                if(dj < di || (dj == di && to.line.v < from.line.v)) std::swap(from, to);
                Constraint c = fresh();
                c.type = Constraint::Type::ANGLE;
                c.jointAngle = 1;
                c.entityA = from.line;
                c.entityB = to.line;
                // Toward the joint, from the line before; away from it, on.
                c.other = (!from.first) != to.first;
                c.ptA = P.at[x][0];
                bool construction = SK.GetEntity(from.line)->construction ||
                                    SK.GetEntity(to.line)->construction;
                add(c, Kind::JOINT, P.depth[x], construction);
            }
            if(alongRef.v) {
                Constraint c = fresh();
                c.type = Constraint::Type::ANGLE;
                c.jointAngle = 1;
                c.entityA = alongRef;
                c.entityB = ends[i].line;
                c.other = alongBack != ends[i].first;
                c.ptA = P.at[x][0];
                bool construction = SK.GetEntity(ends[i].line)->construction;
                // At the end nearer the ground, or its first, if neither is.
                int d = P.depth[x], o = P.depth[otherEnd(ends[i].line, x)];
                if(P.ground[x]) {
                    add(c, Kind::JOINT, 0, construction);
                } else if(d < o || (d == o && ends[i].first)) {
                    add(c, Kind::TURN, d, construction);
                }
            }
        }
    }
    // Where a point slides along a line, from the line's end.
    for(const Constraint &on : SK.constraint) {
        if(on.group != hg || on.type != Constraint::Type::PT_ON_LINE) continue;
        Entity *line = SK.entity.FindByIdNoOops(on.entityA);
        if(!line || line->type != Entity::Type::LINE_SEGMENT) continue;
        Constraint c = fresh();
        c.type = Constraint::Type::PROJ_PT_DISTANCE;
        c.ptA = line->point[0];
        c.ptB = on.ptA;
        c.entityA = on.entityA;
        c.signedValue = 1;
        int x = P.Of(on.ptA);
        add(c, Kind::SLIDE, x >= 0 ? P.depth[x] : 0, false);
    }
    // How long each line is, and how big each circle.
    for(const Entity &e : SK.entity) {
        if(e.group != hg || !e.h.isFromRequest()) continue;
        Constraint c = fresh();
        int x = -1;
        if(e.type == Entity::Type::LINE_SEGMENT) {
            c.type = Constraint::Type::PT_PT_DISTANCE;
            c.ptA = e.point[0];
            c.ptB = e.point[1];
            x = P.Of(e.point[0]);
        } else if(e.type == Entity::Type::CIRCLE || e.type == Entity::Type::ARC_OF_CIRCLE) {
            c.type = Constraint::Type::DIAMETER;
            c.entityA = e.h;
            x = P.Of(e.point[0]);
        } else {
            continue;
        }
        add(c, Kind::LENGTH, x >= 0 ? P.depth[x] : 0, e.construction);
    }
    // Where each place is, along the axes from the workplane's origin.
    if(alongRef.v) {
        for(int x = 0; x < places; x++) {
            if(P.ground[x]) continue;
            hEntity at = P.at[x][0];
            for(int across = 0; across < 2; across++) {
                bool back = across ? acrossBack : alongBack;
                Constraint c = fresh();
                c.type = Constraint::Type::PROJ_PT_DISTANCE;
                c.ptA = back ? at : origin;
                c.ptB = back ? origin : at;
                c.entityA = across ? acrossRef : alongRef;
                c.signedValue = 1;
                add(c, Kind::PLACE, P.depth[x], false);
            }
        }
    }

    // Each measured at every frame, a joint angle's turns counted from one to
    // the next.
    for(size_t k = 0; k < frames.size(); k++) {
        Group::PutConfig(frames[k]);
        for(Candidate &d : candidates) {
            double v = Measured(d.c);
            if(Angular(d) && k > 0) v += 360 * round((d.v.back() - v) / 360);
            d.v.push_back(v);
        }
        Platform::FreeAllTemporary();
    }
    // And now, the same way, from the pose that's nearest.
    int nearest = (g->PoseEditing() >= 0) ? g->PoseEditing()
                                          : std::max(0, std::min(n - 1, (int)floor(g->poseS + 0.5)));
    restore();
    std::vector<double> now;
    for(Candidate &d : candidates) {
        double v = Measured(d.c);
        if(Angular(d)) {
            double at = d.v[poseAt[nearest]];
            v += 360 * round((at - v) / 360);
        }
        now.push_back(v);
    }
    Platform::FreeAllTemporary();

    // Whether each moved, and how well it would drive what did: how fast it
    // changes for how far everything moves, at its slowest along the drags,
    // to that on the whole. A rocker near where it turns back, with the crank
    // still turning, is slow there; a crank isn't.
    const double far = 1e-6 * size, turned = 1e-4;
    // How far everything moves from each frame to the next; each frame is in
    // the move to the pose after it, from the frame before.
    std::vector<double> step(frames.size(), 0);
    for(size_t k = 1; k < frames.size(); k++) {
        for(int x = 0; x < places; x++) step[k] += placeAt[k][x].Minus(placeAt[k - 1][x]).Magnitude();
    }
    for(Candidate &d : candidates) {
        double tol = Angular(d) ? turned : far;
        d.range = *std::max_element(d.v.begin(), d.v.end()) -
                  *std::min_element(d.v.begin(), d.v.end());
        d.moved = d.range > tol;
        double slowest = -1, moves = 0, total = 0;
        bool turnsBack = false;
        for(int i = 1; i < n; i++) {
            // Only in a move that it moves in, if only to come back.
            double lo = d.v[poseAt[i - 1]], hi = lo;
            for(int k = poseAt[i - 1]; k <= poseAt[i]; k++) {
                lo = std::min(lo, d.v[k]);
                hi = std::max(hi, d.v[k]);
            }
            if(hi - lo <= tol) continue;
            double up = 0, down = 0;
            for(int k = poseAt[i - 1] + 1; k <= poseAt[i]; k++) {
                double dv = d.v[k] - d.v[k - 1];
                (dv > 0 ? up : down) += fabs(dv);
                if(step[k] < 1e-9 * size) continue;
                moves += step[k];
                total += fabs(dv);
                double rate = fabs(dv) / step[k];
                if(slowest < 0 || rate < slowest) slowest = rate;
            }
            // And whether it goes one way and then back in the move, by more
            // than a little: as a rocker does, past where the crank and
            // coupler line up, which driven from one value to the other it
            // would never reach, so arriving with the loop crossed.
            if(min(up, down) > max(tol, 0.002 * (up + down))) turnsBack = true;
        }
        d.score = (slowest >= 0 && total > 0) ? slowest / (total / moves) : 1;
        if(turnsBack) d.score = 0;
    }
    // Nothing to drive, if nothing's moved yet.
    bool anyMoved = false;
    for(const Candidate &d : candidates) anyMoved = anyMoved || d.moved;
    if(!anyMoved) {
        *said = _("Nothing has moved between the poses yet; drag the group from one into the "
                  "next.");
        if(g->PoseEditing() >= 0) {
            *said += ssprintf(_(" A drag while pose %c is edited changes pose %c itself."),
                              Group::PoseName(g->PoseEditing()),
                              Group::PoseName(g->PoseEditing()));
        }
        return 0;
    }

    // In order: what moved, then what didn't; of each, by kind, joint angles
    // first; of what moved, the well conditioned first; then all but
    // construction lines, the nearest the ground, and the most moved.
    std::vector<size_t> order;
    for(size_t i = 0; i < candidates.size(); i++) order.push_back(i);
    std::stable_sort(order.begin(), order.end(), [&](size_t i, size_t j) {
        const Candidate &a = candidates[i], &b = candidates[j];
        if(a.moved != b.moved) return a.moved;
        if(a.kind != b.kind) return a.kind < b.kind;
        if(a.moved) {
            bool ga = a.score > 0.05, gb = b.score > 0.05;
            if(ga != gb) return ga;
        }
        if(a.construction != b.construction) return !a.construction;
        if(a.depth != b.depth) return a.depth < b.depth;
        return a.range > b.range;
    });

    // Each added if it takes a freedom that nothing has yet, until none is
    // left.
    if(rememberForUndo) UndoRemember();
    g = SK.GetGroup(hg);
    const bool allowRedundant = g->allowRedundant, suppressDof = g->suppressDofCalculation;
    g->allowRedundant = false;
    g->suppressDofCalculation = false;
    const int need = g->solved.dof;
    int rank;
    SolveResult was = TestRankForGroup(hg, &rank);
    struct Added {
        hConstraint h;
        size_t      i;
    };
    std::vector<Added> added;
    double reach = 0;
    for(int x = 0; x < places; x++) reach = std::max(reach, motion[x]);
    int movedAdded = 0;
    for(size_t i : order) {
        if((int)added.size() >= need) break;
        Candidate &d = candidates[i];
        // Only if something that's free moved, not just what's dimensioned
        // already, as by typing its values; the rest is held only then.
        if(!d.moved && movedAdded == 0) break;
        Constraint c = d.c;
        c.valA = now[i];
        c.poseAuto = 1;
        if(c.type == Constraint::Type::PT_PT_DISTANCE) {
            Vector along = Where(c.ptA).Minus(Where(c.ptB));
            Vector n = SK.GetEntity(wrkpl)->Normal()->NormalN();
            Vector side = n.Cross(along);
            if(side.Magnitude() > LENGTH_EPS) c.disp.offset = side.WithMagnitude(0.05 * size);
        }
        hConstraint hc = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
        int after;
        SolveResult result = TestRankForGroup(hg, &after);
        bool redundant = (result == SolveResult::REDUNDANT_OKAY &&
                          (was == SolveResult::OKAY || after == rank));
        if(redundant || result == SolveResult::DIDNT_CONVERGE ||
           result == SolveResult::REDUNDANT_DIDNT_CONVERGE) {
            Constraint::RemoveJustAdded(hc);
            continue;
        }
        was = result;
        rank = after;
        added.push_back({ hc, i });
        if(d.moved) movedAdded++;
    }
    g = SK.GetGroup(hg);
    g->allowRedundant = allowRedundant;
    g->suppressDofCalculation = suppressDof;
    if(movedAdded == 0) {
        *said = _("Nothing that's free has moved between the poses; what moved is dimensioned "
                  "already.");
        return 0;
    }

    // Taught in every pose, as it was there; driving every move, as a joint
    // angle does, from what it is in one pose to what it is in the next, which
    // holds it where that's the same. Held through the move instead, it would
    // be held at its value now, wherever it's since been dragged to.
    const int all = (1 << n) - 1;
    int driving = 0, held = 0;
    auto name = [&](const Candidate &d) {
        const Constraint &c = d.c;
        switch(d.kind) {
            case Kind::JOINT:  return "joint angle at " + PosePointName(c.ptA, {});
            case Kind::TURN:   return "angle of the line from " + PosePointName(c.ptA, {});
            case Kind::SLIDE:  return "slide of " + PosePointName(c.ptB, {});
            case Kind::LENGTH:
                if(c.type == Constraint::Type::DIAMETER) return std::string("diameter");
                return "length from " + PosePointName(c.ptA, {});
            case Kind::PLACE:
                return "where " + PosePointName(c.ptA == origin ? c.ptB : c.ptA, {}) + " is";
        }
        return std::string();
    };
    std::string drivers;
    for(const Added &a : added) {
        Constraint *c = SK.GetConstraint(a.h);
        const Candidate &d = candidates[a.i];
        c->poseTaught = all;
        c->poseFree = 1;
        c->poseHeld = 0;
        bool drives = false;
        for(int i = 0; i < n; i++) {
            c->poseValue[i] = d.v[poseAt[i]];
            // And a joint angle's own parameter, which counts its turns, kept
            // with where everything was at each pose, as if it had been there
            // as each was taught.
            if(c->IsJointAngle()) {
                Group::Config &config = g->poseConfig[g->PoseRoot(i)];
                uint32_t own = c->h.param(0).v;
                bool kept = false;
                for(auto &k : config) {
                    if(k.first == own) kept = true;
                }
                if(!kept && !config.empty()) config.push_back({ own, c->poseValue[i] });
            }
            if(i == 0) continue;
            drives = drives || fabs(d.v[poseAt[i]] - d.v[poseAt[i - 1]]) >
                               (Angular(d) ? turned : far);
        }
        if(drives) {
            driving++;
            if(!drivers.empty()) drivers += ", ";
            drivers += name(d);
        } else {
            held++;
        }
    }
    ForgetPoseWalkCache();
    poseWalk.dirty = true;
    MarkGroupDirty(hg);
    GenerateAll();
    g = SK.GetGroup(hg);

    if(added.empty()) {
        *said = _("Nothing could be added to drive the moves: what's free isn't a joint, a "
                  "slide, a length or where a point is.");
        return -1;
    }
    *said = ssprintf(_("Added %d dimensions from how the group was dragged between its poses: "
                       "%d for what moved (%s), %d holding what didn't move yet."),
                     (int)added.size(), driving, drivers.c_str(), held);
    if(!g->IsSolvedOkay()) {
        *said += _(" The group doesn't solve now; undo, and dimension it yourself.");
    } else if(g->solved.dof > 0) {
        *said += ssprintf(_(" %d freedoms are left, in what these can't dimension, as a curve."),
                          g->solved.dof);
    }
    return (int)added.size();
}

// As a pose is taught, a snapshot of where the group has been dragged to, or
// a pose edited is done with: the dimensions that would drive the moves, if
// what moves has none yet.
void SolveSpaceUI::FinishPoseShaping(hGroup hg, bool rememberForUndo) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg != GW.activeGroup) return;
    const int n = g->PoseCount();
    if(n < 2 || !g->IsSolvedOkay() || g->solved.dof <= 0) return;
    if(GW.ActiveWorkplane() == Entity::FREE_IN_3D) return;
    std::string said;
    if(AddPoseDrivers(hg, rememberForUndo, &said) != 0) Message("%s", said.c_str());
}

} // namespace SolveSpace
