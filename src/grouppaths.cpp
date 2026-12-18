//-----------------------------------------------------------------------------
// The paths of groups between their poses, drawn over the sketch whether or
// not each is the active group, as each group says: none, those of the
// motion set it's in, or of every set of it but those marked as tests. The
// active group's, of the set it's in, is the preview, walked and drawn as it
// goes. The rest, of the active group's other sets and of the groups before
// it, are each walked once, as a ghost, and again only when what it's of
// changes: the group's own lines and curves, its moves, and everything in the
// groups before it, which it's built on, and which may have poses of their
// own, as a carriage that an arm rides on, drawn where it is at its S. Each
// group in a colour of its own, kept with it, and each of its sets in a shade
// of that, the one it's in the strongest. The groups after the active one
// aren't solved, so they've nothing to draw; but those that aren't built on
// it, which are, and drawn as ghosts as the groups before it are (see
// latergroups.cpp).
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"

namespace SolveSpace {

// The first, the colour the preview's drawn in, as the Analyze style has it,
// so that one group's paths look as they always have; then others, told
// apart from it, and from the blue to red of a sweep.
RgbaColor SolveSpaceUI::GroupPathColor(int color) {
    static const RgbaColor colors[] = {
        RGBf(1.0, 0.55, 0.1),  RGBf(0.9, 0.3, 0.9),   RGBf(0.3, 0.9, 0.4),
        RGBf(1.0, 0.95, 0.3),  RGBf(0.5, 0.6, 1.0),   RGBf(1.0, 0.4, 0.4),
        RGBf(0.6, 0.85, 0.75),
    };
    const int n = (int)(sizeof(colors) / sizeof(colors[0]));
    if(color <= 1) return Style::Color(Style::ANALYZE);
    return colors[(color - 2) % n];
}

// The set the group's in, in its colour; the others lighter and darker by
// turns, more so further on.
RgbaColor SolveSpaceUI::GroupPathShade(const Group *g, int set) {
    RgbaColor c = GroupPathColor(g->pathColor);
    int own = g->motionSets.empty() ? 0 : g->activeMotionSet;
    if(set == own) return c;
    int rank = (set < own) ? set + 1 : set;
    float t = std::min(0.65f, 0.1f + 0.2f * (float)((rank + 1) / 2));
    float r = c.redF(), gr = c.greenF(), b = c.blueF();
    if(rank % 2) {
        r += (1 - r) * t;
        gr += (1 - gr) * t;
        b += (1 - b) * t;
    } else {
        r *= 1 - t;
        gr *= 1 - t;
        b *= 1 - t;
    }
    return RgbaColor::FromFloat(r, gr, b);
}

// How many poses set i has, as taught in a row from A.
static int PosesOfSet(const Group *g, int set) {
    int own = g->motionSets.empty() ? 0 : g->activeMotionSet;
    if(set == own) return g->PoseCount();
    int n = 0;
    while(n < Group::MAX_POSES && (g->motionSets[set].posesTaught & (1 << n))) n++;
    return n;
}

std::vector<int> SolveSpaceUI::GroupPathSets(const Group *g) {
    std::vector<int> sets;
    if(g->pathsShown == Group::PATHS_NONE) return sets;
    int own = g->motionSets.empty() ? 0 : g->activeMotionSet;
    if(g->PoseModeActive()) sets.push_back(own);
    if(g->pathsShown != Group::PATHS_EVERY_SET) return sets;
    for(int i = 0; i < (int)g->motionSets.size(); i++) {
        if(i == own || g->motionSets[i].leftOut || PosesOfSet(g, i) < 2) continue;
        sets.push_back(i);
    }
    return sets;
}

bool SolveSpaceUI::GroupPathsDrawable(const Group *g, std::string *why) {
    if(g->h == Group::HGROUP_REFERENCES) {
        if(why) *why = "the references have no poses";
        return false;
    }
    // After the active group, as it's not built on it; else not solved.
    Group *active = SK.group.FindByIdNoOops(GW.activeGroup);
    if(active && g->order > active->order && !LaterGroupShown(g->h)) {
        if(why) {
            *why = "it's hidden while " + active->DescriptionString() + " is active, as " +
                   WhyLaterGroupHidden(g->h) + "; activate it, or a later group, to draw " +
                   "its paths";
        }
        return false;
    }
    return true;
}

bool SolveSpaceUI::SetGroupPathsShown(hGroup hg, int paths) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || g->pathsShown == paths) return false;
    UndoRemember();
    g = SK.GetGroup(hg);
    g->pathsShown = paths;
    // The first colour no other group has, kept with it, so that it stays the
    // same as groups come and go.
    if(paths != Group::PATHS_NONE && g->pathColor == 0) {
        std::vector<bool> used;
        for(const Group &o : SK.group) {
            if(o.h == hg || o.pathColor <= 0) continue;
            if((int)used.size() <= o.pathColor) used.resize(o.pathColor + 1);
            used[o.pathColor] = true;
        }
        int color = 1;
        while(color < (int)used.size() && used[color]) color++;
        g->pathColor = color;
    }
    ScheduleGroupPaths();
    return true;
}

bool Act::SetGroupPaths(hGroup hg, int paths) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    if(hg == Group::HGROUP_REFERENCES) {
        Error(_("The references have no poses, so no paths to draw."));
        return false;
    }
    if(paths < Group::PATHS_NONE || paths > Group::PATHS_EVERY_SET) return false;
    SS.SetGroupPathsShown(hg, paths);
    SS.SyncPosePreview();
    SS.ScheduleGroupPaths();
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
    SS.GW.Invalidate();
    return true;
}

// Kept with the set, and saved; so undone. A test's left out of the analysis,
// of the paths of every set, and of the clearance between every set's sweeps.
bool Act::SetMotionSetTest(hGroup hg, int set, bool test) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || set < 0 || set >= (int)g->motionSets.size()) {
        Error(_("There's no such motion set to mark as a test."));
        return false;
    }
    // As it is already, nothing to remember.
    if(g->motionSets[set].leftOut == test) return true;
    SS.UndoRemember();
    g = SK.GetGroup(hg);
    g->motionSets[set].leftOut = test;
    SS.ScheduleGroupPaths();
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
    SS.GW.Invalidate();
    return true;
}

void SolveSpaceUI::SyncPosePreview() {
    if(groupPaths.held) return;
    hGroup active = GW.activeGroup;
    // Of another group, as before this one was activated: ended, since that
    // group's paths are drawn as a ghost now, if at all.
    if(posePreview.group.v && posePreview.group != active) ClearPosePreview();
    Group *g = SK.group.FindByIdNoOops(active);
    if(!g) return;
    if(g->pathsShown == Group::PATHS_NONE) {
        if(posePreview.group == active) ClearPosePreview();
        return;
    }
    if(posePreview.group != active && g->PoseModeActive()) StartPosePreview(active, {});
}

//-----------------------------------------------------------------------------
// What a ghost's walked from, so as to walk it again only when that changes.
//-----------------------------------------------------------------------------

static uint64_t Mix(uint64_t h, uint64_t v) {
    return h ^ (v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2));
}
static uint64_t Mix(uint64_t h, double d) {
    uint64_t v;
    memcpy(&v, &d, sizeof(v));
    return Mix(h, v);
}
static uint64_t Mix(uint64_t h, int i) {
    return Mix(h, (uint64_t)(int64_t)i);
}

// What a sketch's group is built on, in the groups before it: what its
// constraints and its lines are of there, and its workplane's origin and
// normal; or, for a group of another kind, which copies what's before it,
// or with nothing known of it, everything before it, as *all.
static std::vector<hEntity> BuiltOn(const Group *g, bool *all) {
    std::vector<hEntity> on;
    *all = !(g->type == Group::Type::DRAWING_WORKPLANE || g->type == Group::Type::DRAWING_3D);
    if(*all) return on;
    auto add = [&](hEntity he) {
        if(!he.v || he == Entity::FREE_IN_3D) return;
        Entity *e = SK.entity.FindByIdNoOops(he);
        if(!e || e->group == g->h) return;
        if(std::find(on.begin(), on.end(), he) == on.end()) on.push_back(he);
    };
    for(const Constraint &c : SK.constraint) {
        if(c.group != g->h) continue;
        for(hEntity he : { c.ptA, c.ptB, c.entityA, c.entityB, c.entityC, c.entityD,
                           c.workplane }) {
            add(he);
        }
    }
    for(const Request &r : SK.request) {
        if(r.group == g->h) add(r.workplane);
    }
    add(g->predef.origin);
    add(g->predef.entityB);
    add(g->predef.entityC);
    return on;
}

// Of a group the paths are walked for, the groups before it, with poses of
// their own, whose S says where it's drawn from.
std::vector<hGroup> SolveSpaceUI::GroupPathsDrawnFrom(const Group *g) {
    bool all;
    std::vector<hEntity> on = BuiltOn(g, &all);
    std::vector<hGroup> from;
    for(hGroup before : SK.groupOrder) {
        if(before == g->h) break;
        Group *b = SK.GetGroup(before);
        if(!b->PoseModeActive()) continue;
        bool uses = all;
        for(hEntity he : on) uses = uses || SK.GetEntity(he)->group == before;
        if(uses) from.push_back(before);
    }
    return from;
}

static uint64_t MixEntity(uint64_t key, const Entity &e) {
    if(e.IsPoint()) {
        Vector p = e.PointGetNum();
        key = Mix(Mix(Mix(key, p.x), p.y), p.z);
    } else if(e.IsNormal()) {
        Quaternion q = e.NormalGetNum();
        key = Mix(Mix(Mix(Mix(key, q.w), q.vx), q.vy), q.vz);
    } else if(e.IsDistance()) {
        key = Mix(key, e.DistanceGetNum());
    }
    return key;
}

// Where it is, if asked; where what it's built on is, before it; its
// dimensions; and the set's poses, moves and points followed, and where it
// left the group, which it starts from.
static uint64_t PathKey(hGroup hg, int set, bool where) {
    Group *g = SK.GetGroup(hg);
    int own = g->motionSets.empty() ? 0 : g->activeMotionSet;
    uint64_t key = Mix(Mix(Mix((uint64_t)hg.v, set), g->PoseSteps()), g->poseMode);
    bool all;
    std::vector<hEntity> on = BuiltOn(g, &all);
    if(where) SK.ForEachEntityOf(hg, [&](const Entity &e) { key = MixEntity(key, e); });
    if(all) {
        for(const Entity &e : SK.entity) {
            if(e.group == hg) continue;
            Group *eg = SK.group.FindByIdNoOops(e.group);
            if(eg && eg->order < g->order) key = MixEntity(key, e);
        }
    }
    // Each with its points, and its normal, as a workplane, a line or an arc.
    for(hEntity he : on) {
        const Entity *e = SK.GetEntity(he);
        key = MixEntity(Mix(key, (int)he.v), *e);
        for(int i = 0; i < MAX_POINTS_IN_ENTITY; i++) {
            if(e->point[i].v) key = MixEntity(key, *SK.GetEntity(e->point[i]));
        }
        if(e->normal.v) key = MixEntity(key, *SK.GetEntity(e->normal));
        if(e->distance.v) key = MixEntity(key, *SK.GetEntity(e->distance));
    }
    // Of its dimensions' values, only those it's solved from: not those that
    // only measure, nor those found from the poses at S or from what they
    // follow, which the set and S already say. Each solve finds those again,
    // a digit off in the last place, so that each solve would change the key,
    // and solve it, and walk it, again.
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        key = Mix(Mix(Mix(key, (int)c.h.v), (int)c.type), (int)c.reference);
        double blended;
        if(c.ActsAsReferenceApartFromDrag() || c.IsPoseDriver() || c.JointLeader() ||
           c.IsReferenceHeldAtPose() || c.limitHeld || c.BlendDriven(&blended)) {
            continue;
        }
        key = Mix(key, c.valA);
    }
    Group::MotionSet kept;
    const Group::MotionSet *ms = &kept;
    if(set == own) {
        g->KeepMotionSet(&kept);
    } else {
        ms = &g->motionSets[set];
    }
    key = Mix(key, ms->posesTaught);
    for(int i = 0; i < Group::MAX_POSES; i++) {
        key = Mix(Mix(Mix(Mix(key, ms->poseTime[i]), ms->poseAccel[i]), ms->poseJerk[i]),
                  ms->poseBlend[i]);
        key = Mix(Mix(key, ms->poseLaw[i]), ms->poseLink[i]);
        for(const auto &kv : ms->poseConfig[i]) key = Mix(Mix(key, (int)kv.first), kv.second);
    }
    for(const Group::PointMotion &pm : ms->pointMotion) key = Mix(key, (int)pm.point.v);
    for(const Group::MotionSetDimension &d : ms->dimensions) {
        key = Mix(Mix(Mix(Mix(key, (int)d.constraint), d.poseTaught), d.poseFree), d.poseHeld);
        for(int i = 0; i < Group::MAX_POSES; i++) key = Mix(key, d.poseValue[i]);
    }
    for(const auto &kv : ms->senses) key = Mix(Mix(key, (int)kv.first), kv.second);
    // Where the set left the group, which its walk starts from; for the set
    // it's in, where the group is, as above.
    if(set != own) {
        for(const auto &kv : ms->params) key = Mix(Mix(key, (int)kv.first), kv.second);
        for(const auto &kv : ms->values) key = Mix(Mix(key, (int)kv.first), kv.second);
    }
    return key;
}

// Where it is, unless it's the active group, which moves as S does, which
// doesn't change its moves.
static uint64_t GroupPathKey(hGroup hg, int set) {
    return PathKey(hg, set, /*where=*/hg != SS.GW.activeGroup);
}

// As its paths are, of the set it's in, and its S; and its lines, and the
// options it's solved with, and the joint angles its dimensions follow.
uint64_t SolveSpaceUI::GroupInputsKey(hGroup hg) {
    Group *g = SK.GetGroup(hg);
    int own = g->motionSets.empty() ? 0 : g->activeMotionSet;
    uint64_t key = Mix(PathKey(hg, own, /*where=*/false), g->poseS);
    key = Mix(Mix(Mix(key, (int)g->relaxConstraints), (int)g->allowRedundant),
              (int)g->allDimsReference);
    for(const Request &r : SK.request) {
        if(r.group != hg) continue;
        key = Mix(Mix(Mix(Mix(key, (int)r.h.v), (int)r.type), (int)r.construction),
                  (int)r.workplane.v);
    }
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !c.jointLeader.v) continue;
        if(Constraint *leader = SK.constraint.FindByIdNoOops(c.jointLeader)) {
            key = Mix(Mix(Mix(Mix(key, leader->valA), c.jointRatio), c.jointOffset),
                      c.jointPaused);
        }
    }
    return key;
}

//-----------------------------------------------------------------------------
// Walking them
//-----------------------------------------------------------------------------

// The group's lines and curves at every step of the set's moves, those that
// move; and the paths of the points it follows; and where it couldn't be
// solved, after the last step it could.
static void WalkGroupPath(hGroup hg, int set, uint64_t key) {
    auto &gp = SS.groupPaths;
    SolveSpaceUI::GroupPath ghost = {};
    ghost.group = hg;
    ghost.set = set;
    ghost.key = key;
    ghost.failedAt = -1;
    ghost.dirty = true;

    Group *g = SK.GetGroup(hg);
    // Not what's only there to construct the rest, nor obstacles, which
    // aren't of the mechanism.
    std::vector<hEntity> curves;
    SK.ForEachEntityOf(hg, [&](const Entity &e) {
        if(e.construction || e.obstacle) return;
        if(e.IsPoint() || e.IsNormal() || e.IsWorkplane() || e.IsFace()) return;
        curves.push_back(e.h);
    });
    int poses = PosesOfSet(g, set), st = g->PoseSteps(), lastK = (poses - 1) * st;
    ghost.steps = st;
    SolveSpaceUI::PoseWalkResult r;
    std::vector<std::vector<std::vector<std::pair<Vector, Vector>>>> at;
    if(poses >= 2) {
        auto &sweep = SS.sweepCollect;
        sweep.on = true;
        sweep.curves = curves;
        sweep.at.assign(lastK + 1, {});
        ghost.walked = SS.WalkMotionSet(hg, set, {}, &r);
        at = std::move(sweep.at);
        sweep.on = false;
        sweep.curves.clear();
        sweep.at.clear();
    }
    g = SK.GetGroup(hg);

    if(ghost.walked) {
        // Which move at all, from the first step solved.
        int first = -1;
        for(int k = 0; k <= lastK && first < 0; k++) {
            if(at[k].size() == curves.size()) first = k;
        }
        std::vector<bool> moves(curves.size(), false);
        for(size_t i = 0; i < curves.size() && first >= 0; i++) {
            const auto &start = at[first][i];
            for(int k = first + 1; k <= lastK && !moves[i]; k++) {
                if(at[k].size() != curves.size()) continue;
                const auto &now = at[k][i];
                if(now.size() != start.size()) {
                    moves[i] = true;
                    break;
                }
                for(size_t j = 0; j < now.size() && !moves[i]; j++) {
                    moves[i] = now[j].first.Minus(start[j].first).Magnitude() > 1e3 * LENGTH_EPS ||
                               now[j].second.Minus(start[j].second).Magnitude() > 1e3 * LENGTH_EPS;
                }
            }
        }
        // Each moving curve at each step, as lines joined end to end where
        // they meet; and where a step couldn't be solved, a mark at the last
        // that could.
        Vector lastGood = Vector::From(VERY_POSITIVE, 0, 0);
        bool failing = false;
        for(int k = 0; k <= lastK; k++) {
            if(at[k].size() != curves.size()) {
                if(!failing && lastGood.x != VERY_POSITIVE) ghost.fails.push_back(lastGood);
                if(ghost.failedAt < 0) ghost.failedAt = k;
                failing = true;
                continue;
            }
            failing = false;
            for(size_t i = 0; i < curves.size(); i++) {
                if(!moves[i]) continue;
                SolveSpaceUI::GroupPathLine line = { {}, k };
                for(const auto &p : at[k][i]) {
                    if(!line.points.empty() && line.points.back().Equals(p.first)) {
                        line.points.push_back(p.second);
                        continue;
                    }
                    if(line.points.size() > 1) ghost.lines.push_back(line);
                    line.points = { p.first, p.second };
                }
                if(line.points.size() > 1) ghost.lines.push_back(line);
                if(!at[k][i].empty()) lastGood = at[k][i][0].first;
            }
        }
        // And the paths of the points it follows, a step a point.
        std::vector<hEntity> points = SS.FollowedPoints(hg);
        for(hEntity he : r.timedPoints) {
            if(std::find(points.begin(), points.end(), he) == points.end()) points.push_back(he);
        }
        for(hEntity he : points) {
            const std::vector<Vector> *path = r.PathOf(he);
            if(!path) continue;
            SolveSpaceUI::GroupPathLine line = { {}, -1 };
            for(size_t k = 0; k < path->size(); k++) {
                const Vector &v = (*path)[k];
                if(std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z)) {
                    if(line.points.empty()) line.step = -2 - (int)k;
                    line.points.push_back(v);
                    continue;
                }
                if(line.points.size() > 1) ghost.lines.push_back(line);
                line.points.clear();
            }
            if(line.points.size() > 1) ghost.lines.push_back(line);
        }
    }

    // Round all of it, so that the mouse is tried against only those near.
    ghost.lo = Vector::From(VERY_POSITIVE, VERY_POSITIVE, VERY_POSITIVE);
    ghost.hi = ghost.lo.ScaledBy(-1);
    for(const SolveSpaceUI::GroupPathLine &line : ghost.lines) {
        for(const Vector &p : line.points) {
            ghost.lo = Vector::From(min(ghost.lo.x, p.x), min(ghost.lo.y, p.y), min(ghost.lo.z, p.z));
            ghost.hi = Vector::From(max(ghost.hi.x, p.x), max(ghost.hi.y, p.y), max(ghost.hi.z, p.z));
        }
    }

    for(SolveSpaceUI::GroupPath &old : gp.ghosts) {
        if(old.group != hg || old.set != set) continue;
        old = std::move(ghost);
        SS.GW.Invalidate();
        return;
    }
    gp.ghosts.push_back(std::move(ghost));
    SS.GW.Invalidate();
}

bool SolveSpaceUI::RefreshGroupPaths(bool all) {
    auto &gp = groupPaths;
    // The active group's own, as the preview, which may have become another
    // group's, as one's activated.
    SyncPosePreview();
    // Not while the active group's own moves are walked, a slice at a time,
    // which walking another's would upset: later, or if all's wanted now,
    // once that's done.
    if(poseWalk.inProgress && !gp.held) {
        if(!all) return true;
        for(int i = 0; i < 10000 && poseWalk.inProgress; i++) UpdatePoseWalk(/*budget=*/1000000);
    }
    // What's to be drawn, in the order of the groups; the preview's not.
    std::vector<std::pair<hGroup, int>> wanted;
    if(!gp.held) {
        for(hGroup hg : SK.groupOrder) {
            Group *g = SK.GetGroup(hg);
            if(g->pathsShown == Group::PATHS_NONE || !GroupPathsDrawable(g)) continue;
            int own = g->motionSets.empty() ? 0 : g->activeMotionSet;
            for(int set : GroupPathSets(g)) {
                if(hg == GW.activeGroup && set == own) continue;
                wanted.push_back({ hg, set });
            }
        }
    }
    // Those no longer wanted, gone.
    for(size_t i = 0; i < gp.ghosts.size();) {
        auto it = std::find(wanted.begin(), wanted.end(),
                            std::make_pair(gp.ghosts[i].group, gp.ghosts[i].set));
        if(it != wanted.end()) {
            i++;
            continue;
        }
        gp.ghosts.erase(gp.ghosts.begin() + i);
        gp.hovered = -1;
        GW.Invalidate();
    }
    // Of the rest, those not walked as they are now.
    auto stale = [&]() {
        gp.queue.clear();
        for(const auto &w : wanted) {
            uint64_t key = GroupPathKey(w.first, w.second);
            bool walked = false;
            for(const GroupPath &ghost : gp.ghosts) {
                if(ghost.group == w.first && ghost.set == w.second && ghost.key == key) {
                    walked = true;
                }
            }
            if(!walked) gp.queue.push_back(w);
        }
    };
    stale();
    if(gp.queued < (int)gp.queue.size()) gp.queued = (int)gp.queue.size();
    while(!gp.queue.empty()) {
        std::pair<hGroup, int> w = gp.queue.front();
        gp.queue.erase(gp.queue.begin());
        WalkGroupPath(w.first, w.second, GroupPathKey(w.first, w.second));
        if(!all) break;
    }
    if(gp.queue.empty()) {
        gp.walking = {};
        gp.queued = 0;
        SayGroupPathsWalking();
        return false;
    }
    gp.walking = gp.queue.front().first;
    SayGroupPathsWalking();
    return true;
}

// Which is walked next, of how many, while more than one is: along the foot of
// the sketch, as it goes on between them.
void SolveSpaceUI::SayGroupPathsWalking() {
    const auto &gp = groupPaths;
    Group *w = gp.walking.v ? SK.group.FindByIdNoOops(gp.walking) : NULL;
    std::string said;
    if(w) {
        said = ssprintf("walking the paths of %s, %d of %d...", w->DescriptionString().c_str(),
                        gp.queued - (int)gp.queue.size() + 1, gp.queued);
    }
    SetStatus("paths", said);
}

void SolveSpaceUI::ClearGroupPaths() {
    groupPaths.ghosts.clear();
    groupPaths.queue.clear();
    groupPaths.queued = 0;
    groupPaths.walking = {};
    SetStatus("paths", "");
    groupPaths.hovered = -1;
    groupPaths.armed = false;
    GW.groupPathTip.clear();
    GW.Invalidate();
}

// Once things have settled: not while anything's dragged, nor while the
// active group's own moves are still being walked; then a ghost a time, so
// that the window can go on between them.
void SolveSpaceUI::ScheduleGroupPaths() {
    auto &gp = groupPaths;
    if(gp.held) return;
    bool any = !gp.ghosts.empty() || posePreview.group.v != 0;
    for(const Group &g : SK.group) any = any || g.pathsShown != Group::PATHS_NONE;
    if(!any) return;
    // Once armed, not put off again, so that as the moves play, which solves
    // the sketch again at every frame, it's still done.
    if(gp.armed) return;
    gp.armed = true;
    if(!gp.timer) {
        gp.timer = Platform::CreateTimer();
        gp.timer->onTimeout = [this] {
            auto &gp = groupPaths;
            gp.armed = false;
            if(gp.held) return;
            if(GW.pending.operation != GraphicsWindow::Pending::NONE ||
               poseWalk.inProgress) {
                gp.armed = true;
                gp.timer->RunAfter(300);
                return;
            }
            bool more = RefreshGroupPaths(/*all=*/false);
            ScheduleShowTW();
            if(more) {
                gp.armed = true;
                gp.timer->RunAfter(1);
            }
        };
    }
    gp.timer->RunAfter(300);
}

//-----------------------------------------------------------------------------
// Drawing them, and which is under the mouse
//-----------------------------------------------------------------------------

static Canvas::hStroke GhostStroke(Canvas *canvas, RgbaColor color, double width) {
    Canvas::Stroke stroke = {};
    stroke.layer = Canvas::Layer::NORMAL;
    stroke.zIndex = 3;
    stroke.unit = Canvas::Unit::PX;
    stroke.width = width;
    stroke.color = color;
    return canvas->GetStroke(stroke);
}

// Faintly, the frames; the paths of the points over them; and both brighter
// and bolder, for the one under the mouse.
static void DrawGhostLines(Canvas *canvas, const SolveSpaceUI::GroupPath &ghost) {
    Group *g = SK.group.FindByIdNoOops(ghost.group);
    if(!g) return;
    RgbaColor shade = SS.GroupPathShade(g, ghost.set);
    Canvas::hStroke frame = ghost.lit ? GhostStroke(canvas, shade.WithAlpha(170), 1.5)
                                      : GhostStroke(canvas, shade.WithAlpha(70), 1),
                    path  = ghost.lit ? GhostStroke(canvas, shade, 3)
                                      : GhostStroke(canvas, shade.WithAlpha(200), 2);
    for(const SolveSpaceUI::GroupPathLine &line : ghost.lines) {
        Canvas::hStroke hcs = (line.step >= 0) ? frame : path;
        for(size_t j = 1; j < line.points.size(); j++) {
            canvas->DrawLine(line.points[j - 1], line.points[j], hcs);
        }
    }
}

void GraphicsWindow::DrawGroupPaths(Canvas *canvas, bool cached) {
    auto &gp = SS.groupPaths;
    if(gp.held) return;
    for(SolveSpaceUI::GroupPath &ghost : gp.ghosts) {
        if(cached || drawingOffscreen) {
            DrawGhostLines(canvas, ghost);
        } else {
            if(ghost.batch == NULL && this->canvas != NULL) {
                ghost.batch = this->canvas->CreateBatch();
                ghost.dirty = true;
            }
            if(ghost.batch != NULL) {
                if(ghost.dirty) {
                    ghost.batch->Clear();
                    DrawGhostLines(&*ghost.batch, ghost);
                    ghost.batch->Finalize();
                    ghost.dirty = false;
                }
                ghost.batch->Draw();
            } else {
                DrawGhostLines(canvas, ghost);
            }
        }
        if(ghost.fails.empty()) continue;
        // Where it couldn't be solved, a cross in red, sized on the screen.
        const Camera &camera = canvas->GetCamera();
        Vector tu = camera.projRight.Plus(camera.projUp).WithMagnitude(5 / camera.scale),
               tv = camera.projRight.Minus(camera.projUp).WithMagnitude(5 / camera.scale);
        Canvas::Stroke stroke = {};
        stroke.layer = Canvas::Layer::FRONT;
        stroke.zIndex = 4;
        stroke.unit = Canvas::Unit::PX;
        stroke.width = 2;
        stroke.color = Style::Color(Style::DRAW_ERROR);
        Canvas::hStroke hcs = canvas->GetStroke(stroke);
        for(const Vector &at : ghost.fails) {
            canvas->DrawLine(at.Minus(tu), at.Plus(tu), hcs);
            canvas->DrawLine(at.Minus(tv), at.Plus(tv), hcs);
        }
    }
}

int SolveSpaceUI::GroupPathAt(Point2d mp, double reach, int *step) {
    auto &gp = groupPaths;
    *step = -1;
    if(gp.held) return -1;
    int best = -1;
    double nearest = reach;
    for(size_t i = 0; i < gp.ghosts.size(); i++) {
        // Not near the box round it, on the screen, not near any of it.
        const GroupPath &ghost = gp.ghosts[i];
        if(ghost.lines.empty()) continue;
        double x0 = VERY_POSITIVE, y0 = VERY_POSITIVE, x1 = VERY_NEGATIVE, y1 = VERY_NEGATIVE;
        for(int c = 0; c < 8; c++) {
            Vector corner = Vector::From((c & 1) ? ghost.hi.x : ghost.lo.x,
                                         (c & 2) ? ghost.hi.y : ghost.lo.y,
                                         (c & 4) ? ghost.hi.z : ghost.lo.z);
            Point2d p = GW.ProjectPoint(corner);
            x0 = min(x0, p.x);
            y0 = min(y0, p.y);
            x1 = max(x1, p.x);
            y1 = max(y1, p.y);
        }
        if(mp.x < x0 - nearest || mp.x > x1 + nearest || mp.y < y0 - nearest ||
           mp.y > y1 + nearest) {
            continue;
        }
        for(const GroupPathLine &line : ghost.lines) {
            if(line.points.empty()) continue;
            Point2d from = GW.ProjectPoint(line.points[0]);
            for(size_t j = 1; j < line.points.size(); j++) {
                Point2d to = GW.ProjectPoint(line.points[j]);
                double d = mp.DistanceToLine(from, to.Minus(from), /*asSegment=*/true);
                if(d < nearest) {
                    nearest = d;
                    best = (int)i;
                    // A frame's all of one step; a point's path, a step a
                    // point, the nearer end.
                    if(line.step >= 0) {
                        *step = line.step;
                    } else {
                        int k0 = -2 - line.step;
                        bool nearer = mp.DistanceTo(from) <= mp.DistanceTo(to);
                        *step = k0 + (int)j - (nearer ? 1 : 0);
                    }
                }
                from = to;
            }
        }
    }
    return best;
}

std::string SolveSpaceUI::GroupPathName(int ghost, int step) {
    auto &gp = groupPaths;
    if(ghost < 0 || ghost >= (int)gp.ghosts.size()) return "";
    const GroupPath &gh = gp.ghosts[ghost];
    Group *g = SK.group.FindByIdNoOops(gh.group);
    if(!g) return "";
    std::string name = g->DescriptionString();
    if(g->MotionSetCount() > 1) name += ", set " + g->MotionSetName(gh.set);
    if(step >= 0 && gh.steps > 0) {
        name += ssprintf(", step %d (S %.2f)", step, (double)step / gh.steps);
    }
    return name;
}

// Lit, and named in a tip by the mouse; or none.
void GraphicsWindow::SetGroupPathHover(int ghost, int step, Point2d mp) {
    auto &gp = SS.groupPaths;
    if(ghost != gp.hovered) {
        for(int i : { gp.hovered, ghost }) {
            if(i < 0 || i >= (int)gp.ghosts.size()) continue;
            gp.ghosts[i].lit = (i == ghost);
            gp.ghosts[i].dirty = true;
        }
        gp.hovered = ghost;
        Invalidate();
    }
    gp.hoveredStep = step;
    std::string tip = SS.GroupPathName(ghost, step);
    if(tip == groupPathTip) return;
    groupPathTip = tip;
    if(!window) return;
    double width, height;
    window->GetContentSize(&width, &height);
    groupPathTipX = mp.x + width / 2 - 8;
    groupPathTipY = height / 2 - mp.y - 8;
    window->SetTooltip(tip, groupPathTipX, groupPathTipY, 16, 16);
}

} // namespace SolveSpace
