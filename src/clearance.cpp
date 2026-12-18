//-----------------------------------------------------------------------------
// Clearances: how near everything that moves comes to each obstacle, body by
// body, through the moves as last walked, and where S is now; and goals for
// that, further clear than an obstacle's clearance, which the moves aren't
// kept to, but can be pushed to, by the poses' soft values, as a prod pushes
// them, the least that keeps them there.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

namespace {

const double TOL = 1e2 * LENGTH_EPS;

// What a rule must keep to, as JudgePair has it; a gap is that and how much
// more it keeps to.
double MustOf(const Constraint &c) {
    return (c.type == Constraint::Type::OVERLAP_APART) ? max(max(0.0, c.valA), 10 * TOL)
                                                       : max(0.0, c.valA);
}

Request *ObstacleRequestOf(hEntity he) {
    if(!he.isFromRequest()) return NULL;
    Request *r = SK.request.FindByIdNoOops(he.request());
    return (r && r->obstacle) ? r : NULL;
}

// How big a group is, as its points are now.
double SizeOf(hGroup hg) {
    Vector lo = Vector::From(VERY_POSITIVE, VERY_POSITIVE, VERY_POSITIVE),
           hi = lo.ScaledBy(-1);
    SK.ForEachEntityOf(hg, [&](const Entity &e) {
        if(!e.IsPoint()) return;
        Vector p = e.PointGetNum();
        lo = Vector::From(min(lo.x, p.x), min(lo.y, p.y), min(lo.z, p.z));
        hi = Vector::From(max(hi.x, p.x), max(hi.y, p.y), max(hi.z, p.z));
    });
    return (hi.x >= lo.x) ? hi.Minus(lo).Magnitude() : 1;
}

}

// A tenth of how big the group is, and twice as far as its furthest goal is
// past its clearance; kept as it was while that's within twice or half of it,
// so as not to change, as the group moves, what's found of each step, which
// would then all be found again.
double SolveSpaceUI::ClearanceBand(hGroup hg) {
    double beyond = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !c.IsObstacleRule()) continue;
        Request *r = ObstacleRequestOf(c.entityB);
        if(r && r->obstacleGoal > 0) beyond = max(beyond, r->obstacleGoal - MustOf(c));
    }
    double band = max(0.1 * SizeOf(hg), 2 * beyond);
    band = max(band, 1e3 * LENGTH_EPS);
    double was = poseWalk.nearBand;
    if(was > 0 && band >= 0.5 * was && band <= 2 * was && 2 * beyond <= was) return was;
    return band;
}

std::string SolveSpaceUI::ClearanceText(double gap, bool bound, bool area) {
    if(!std::isfinite(gap)) return "-";
    std::string of = MmToString(fabs(gap), /*editable=*/true) + " " + UnitName();
    if(bound) return "≥ " + of;
    if(gap < -TOL) return (area ? "out by " : "crossed by ") + of;
    return of;
}

std::string SolveSpaceUI::ObstacleName(hEntity he) {
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(!e) return "";
    std::vector<hEntity> shape = ObstacleShapeOf(he);
    std::string name = e->DescriptionString();
    if(shape.size() > 1) name = ssprintf("loop of %d, from %s", (int)shape.size(), name.c_str());
    return name;
}

std::string SolveSpaceUI::ClearanceBodyName(const BodyClearance &b) {
    Entity *e = SK.entity.FindByIdNoOops(b.standIn);
    return e ? "body of " + e->DescriptionString() : std::string("everything that moves");
}

// Found again only when anything they're found from may have: a walk, the
// sketch, or the goals.
const std::vector<SolveSpaceUI::ObstacleClearance> &SolveSpaceUI::ObstacleClearances() {
    auto &cl = clearances;
    hGroup hg = GW.activeGroup;
    // None, at once, for a group with no obstacles, as most have.
    bool any = false;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && c.IsObstacleRule()) {
            any = true;
            break;
        }
    }
    if(!any) {
        cl.group = hg;
        cl.key = 0;
        cl.obstacles.clear();
        return cl.obstacles;
    }
    uint64_t key = 1469598103934665603ULL;
    auto mix = [&](double d) {
        uint64_t bits;
        memcpy(&bits, &d, sizeof(bits));
        key = (key ^ bits) * 1099511628211ULL;
    };
    mix((double)hg.v);
    mix((double)poseWalk.nearWalk);
    mix((double)poseWalk.group.v);
    for(const Param &p : SK.param) mix(p.val);
    for(const Request &r : SK.request) {
        if(!r.obstacle) continue;
        mix((double)r.h.v);
        mix(r.obstacleClearance);
        mix(r.obstacleGoal);
    }
    uint64_t stamp = OverlapStructureStamp();
    mix((double)stamp);
    if(cl.group == hg && cl.key == key) return cl.obstacles;
    cl.group = hg;
    cl.key = key;
    cl.obstacles.clear();
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return cl.obstacles;
    bool walked = (poseWalk.group == hg);
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !c.IsObstacleRule()) continue;
        std::string why;
        bool counts = ObstacleRuleCounts(c, &why, stamp);
        // Each obstacle once, by the first of its lines and curves.
        std::vector<hEntity> shape = ObstacleShapeOf(c.entityB, stamp);
        if(shape.empty() || shape[0] != c.entityB) continue;
        ObstacleClearance oc = {};
        oc.rule = c.h;
        oc.obstacle = c.entityB;
        oc.area = (c.type == Constraint::Type::OVERLAP_INSIDE);
        Request *r = ObstacleRequestOf(c.entityB);
        oc.clearance = r ? r->obstacleClearance : c.valA;
        oc.goal = r ? r->obstacleGoal : 0;
        oc.counts = counts;
        oc.why = why;
        if(!counts) {
            cl.obstacles.push_back(oc);
            continue;
        }
        double must = MustOf(c);
        std::vector<double> margins;
        std::vector<char> bound;
        std::vector<ObstacleNear> nears;
        ObstaclePartsNow(c, stamp, VERY_POSITIVE, &margins, NULL, &bound, &nears);
        for(size_t p = 0; p < margins.size(); p++) {
            BodyClearance bc = {};
            bc.part = (int)p;
            bc.standIn = ObstaclePartStandIn(c, (int)p, stamp);
            bc.now = std::isfinite(margins[p]) ? margins[p] + must : NAN;
            bc.nowBound = p < bound.size() && bound[p];
            if(p < nears.size()) bc.nowNear = nears[p];
            bc.least = NAN;
            bc.leastAt = -1;
            for(size_t i = 0; walked && i < poseWalk.nearOf.size(); i++) {
                if(poseWalk.nearOf[i] != std::make_pair(c.h, (int)p)) continue;
                if(i >= poseWalk.nearAt.size()) break;
                const std::vector<ObstacleNearAt> &at = poseWalk.nearAt[i];
                for(size_t k = 0; k < at.size(); k++) {
                    if(!std::isfinite(at[k].margin)) continue;
                    double gap = at[k].margin + must;
                    if(std::isfinite(bc.least) && gap >= bc.least) continue;
                    bc.least = gap;
                    bc.leastBound = at[k].bound;
                    bc.leastAt = (int)k;
                    bc.leastNear = at[k].near;
                }
            }
            oc.bodies.push_back(bc);
        }
        // Nearest first: by how near each comes in the moves, or if they
        // aren't walked, now.
        auto nearest = [](const BodyClearance &b) {
            return std::isfinite(b.least) ? b.least : std::isfinite(b.now) ? b.now : VERY_POSITIVE;
        };
        std::stable_sort(oc.bodies.begin(), oc.bodies.end(),
                         [&](const BodyClearance &a, const BodyClearance &b) {
                             return nearest(a) < nearest(b);
                         });
        oc.least = oc.bodies.empty() ? NAN : nearest(oc.bodies[0]);
        if(oc.least >= VERY_POSITIVE) oc.least = NAN;
        cl.obstacles.push_back(oc);
    }
    // And the obstacles, nearest first, then those that don't count.
    std::stable_sort(cl.obstacles.begin(), cl.obstacles.end(),
                     [](const ObstacleClearance &a, const ObstacleClearance &b) {
                         if(a.counts != b.counts) return a.counts;
                         double x = std::isfinite(a.least) ? a.least : VERY_POSITIVE,
                                y = std::isfinite(b.least) ? b.least : VERY_POSITIVE;
                         return x < y;
                     });
    return cl.obstacles;
}

const SolveSpaceUI::ObstacleClearance *SolveSpaceUI::ObstacleClearanceOf(hEntity he) {
    std::vector<hEntity> shape = ObstacleShapeOf(he);
    if(shape.empty()) return NULL;
    for(const ObstacleClearance &oc : ObstacleClearances()) {
        if(oc.obstacle == shape[0]) return &oc;
    }
    return NULL;
}

bool SolveSpaceUI::SetObstacleGoal(hEntity he, double goal) {
    if(!(goal >= 0) || !std::isfinite(goal)) return false;
    Request *r = ObstacleRequestOf(he);
    if(!r) return false;
    // All of the loop it's of, if it's of one, the same.
    std::vector<hRequest> requests = { r->h };
    for(hEntity h : ObstacleShapeOf(he)) {
        if(!h.isFromRequest()) continue;
        if(std::find(requests.begin(), requests.end(), h.request()) == requests.end()) {
            requests.push_back(h.request());
        }
    }
    UndoRemember();
    for(hRequest hr : requests) SK.GetRequest(hr)->obstacleGoal = goal;
    // Measured again, as far as it now is.
    poseWalk.dirty = true;
    unsaved = true;
    GW.Invalidate();
    ScheduleShowTW();
    ScheduleShowMW();
    return true;
}

// Of the obstacles that have goals past their clearance, or the one asked
// for, each kept so much further than its clearance, by the poses' soft
// values, the least change; and those of the others with goals that are
// kept now, kept too. The rest kept no worse, as by a prod. Tried all the
// way, and if that can't be, part of the way, from the clearances to the
// goals, as far as a few tries find; and that, if any, made, as one change.
bool SolveSpaceUI::PushToGoals(hGroup hg, hEntity only) {
    auto &cl = clearances;
    cl.pushed.clear();
    // What it did, or why not, said along the foot of the sketch.
    auto told = [&](bool pushed) {
        SetStatus("push", cl.pushed);
        return pushed;
    };
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg != GW.activeGroup || !g->PosesMove() || g->PoseCount() < 2) {
        cl.pushed = "the poses are pushed in the active group, in pose mode, moving between "
                    "two poses or more, with none being edited";
        return told(false);
    }
    std::vector<hEntity> shape = only.v ? ObstacleShapeOf(only) : std::vector<hEntity>();
    std::vector<hConstraint> focus;
    std::vector<std::pair<hConstraint, double>> beyond;
    for(const ObstacleClearance &oc : ObstacleClearances()) {
        Constraint *c = SK.constraint.FindByIdNoOops(oc.rule);
        if(!c || !oc.counts || !(oc.goal > MustOf(*c) + TOL)) continue;
        bool asked = !only.v || (!shape.empty() && shape[0] == oc.obstacle);
        // Of another, only if it's kept now, to keep it so.
        bool kept = std::isfinite(oc.least) && oc.least >= oc.goal - TOL;
        if(!asked && !kept) continue;
        focus.push_back(oc.rule);
        beyond.push_back({ oc.rule, oc.goal - MustOf(*c) });
    }
    if(focus.empty()) {
        cl.pushed = only.v ? "it has no goal further than its clearance: give it one"
                           : "no obstacle has a goal further than its clearance: give them goals";
        return told(false);
    }
    PoseReshape best, first;
    double bestPart = 0, lo = 0, hi = 1, part = 1;
    bool found = false, started = false;
    const int TRIES = 4;
    for(int t = 0; t < TRIES; t++) {
        ShowProgress(t == 0 ? "pushing the poses to the goals"
                            : ssprintf("pushing the poses %d%% of the way to the goals",
                                       (int)lround(100 * part)),
                     (double)t / TRIES);
        std::vector<std::pair<hConstraint, double>> scaled = beyond;
        for(auto &b : scaled) b.second *= part;
        PoseReshape pr;
        if(!StartPoseReshape(hg, &pr, &focus, &scaled)) break;
        started = true;
        bool ok = StepPoseReshape(&pr);
        if(t == 0) first = pr;
        if(ok) {
            best = pr;
            bestPart = part;
            found = true;
            lo = part;
            if(t == 0) break;
        } else {
            hi = part;
        }
        part = (lo + hi) / 2;
    }
    HideProgress();
    if(!started) {
        cl.pushed = "nothing at the poses is soft to push";
        return told(false);
    }
    std::string blocked;
    if(bestPart < 1) {
        ProdBlockedBy(first);
        blocked = prodBlocked.said;
    }
    if(!found) {
        cl.pushed = "the goals can't be reached, even part of the way: " + blocked;
        return told(false);
    }
    std::string said = DescribePoseReshape(best);
    if(best.now != best.from) {
        UndoRemember();
        ApplyPoseReshape(best, /*teach=*/true);
    }
    if(bestPart >= 1) {
        cl.pushed = said.empty() ? std::string("the goals are kept already")
                                 : "pushed to the goals: " + said;
    } else {
        cl.pushed = ssprintf("the goals can't all be reached, so pushed %d%% of the way from "
                             "the clearances to them",
                             (int)floor(100 * bestPart));
        if(!said.empty()) cl.pushed += ": " + said;
        cl.pushed += "; " + blocked;
    }
    GW.Invalidate();
    ScheduleShowTW();
    ScheduleShowMW();
    return told(bestPart >= 1);
}

} // namespace SolveSpace
