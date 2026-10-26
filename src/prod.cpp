//-----------------------------------------------------------------------------
// Prods: overlap rules that reshape the poses. A prod, dragged into the space
// that a group sweeps through, changes the soft values of the group's poses,
// the least it can, so that the moves between them, each still going straight
// from one pose's values to the next's, keep it at every step; and keep the
// other rules that held all along the moves, and what's hard where it only
// measures, as they were.
//
// The moves are walked as they are; and then again for each dimension with a
// soft value, that dimension a little more at every pose, which finds how
// much each rule keeps to at each step changes with it. From that, and how
// much of each pose's value a step's is, going straight from one pose to the
// next, how it changes with each soft value; and so, as near as that's
// straight, the least change that keeps everything (see leastchange.h). That's
// walked again, to check; in rounds, each going only so far, till it holds,
// or it can't.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "leastchange.h"

namespace SolveSpace {

typedef SolveSpaceUI::PoseReshape PoseReshape;

namespace {

// What a walk found: whether every move could be solved; and at each step
// from the first pose to the last, how much each rule keeps to, and each hard
// dimension's value.
struct Walked {
    bool                             ok = false;
    std::vector<std::vector<double>> margin, value;
};

// How far a soft value may go in one round, as much of its range; and for a
// joint angle, in degrees, at most, so that nothing turns to the other way it
// could be.
const double ROUND_REACH         = 0.25;
const double MOST_DEGREES_ROUND  = 15;
const int    MOST_ROUNDS         = 8;
// How near breaking a rule is, at a step, as much of the size of what the
// group sweeps through, for the step to be held, before it's broken.
const double NEAR                = 0.02;

// The least that a rule must keep to, at every step: a little more than it
// would be broken at; or for one that's kept by touching, as overlapping
// without a depth is, touching.
double TargetOf(const Constraint &c) {
    const double tol = 1e2 * LENGTH_EPS;
    if(c.type == Constraint::Type::OVERLAP_OVERLAPS) {
        bool regions = SS.OverlapSideIsRegion(c, false) || SS.OverlapSideIsRegion(c, true);
        if(c.valA <= tol || !regions) return -0.5 * tol;
    }
    return 10 * tol;
}

// Of a step, which move it's taken in, and how far along it, as the walk
// leaves the group there: at a pose between two, in the move from it.
void StepAt(const Group *g, int k, int *move, double *u) {
    int n = g->PoseCount(), steps = g->PoseSteps(), last = (n - 1) * steps;
    if(k >= last) {
        *move = n - 2;
        *u = 1;
        return;
    }
    *move = k / steps;
    *u = (double)(k % steps) / steps;
}

// How much a step's value of a dimension is of its value at a pose: going
// straight from one pose to the next, what's left of the first, and as much
// of the next as it's gone; a reference held from the first, all of it; and
// nothing of a pose that the move isn't from or to, or of one held at its own
// value, or free.
double ShareOf(const Group *g, const Constraint &c, int move, double u, int pose) {
    int state = c.PoseStateIn(move + 1);
    if(state == Constraint::POSE_DRIVES) {
        if(pose == move) return 1 - u;
        if(pose == move + 1) return u;
        return 0;
    }
    if(state == Constraint::POSE_HELD && c.reference && pose == move) return 1;
    return 0;
}

// Walked with the soft values so; and that dimension, if any, more by so
// much at every pose.
bool WalkWith(const PoseReshape &pr, const std::vector<double> &x, hConstraint more, double by,
              Walked *w) {
    *w = {};
    Group *g = SK.GetGroup(pr.group);
    int n = g->PoseCount(), lastK = (n - 1) * g->PoseSteps();
    std::vector<SolveSpaceUI::PoseOverride> overrides;
    for(size_t i = 0; i < pr.soft.size(); i++) {
        for(int q : g->PoseLinked(pr.soft[i].pose)) overrides.push_back({ pr.soft[i].c, q, x[i] });
    }
    if(more.v) {
        Constraint *c = SK.GetConstraint(more);
        for(int q = 0; q < n; q++) {
            double v = c->poseValue[q];
            for(const SolveSpaceUI::PoseOverride &o : overrides) {
                if(o.c == more && o.pose == q) v = o.value;
            }
            overrides.push_back({ more, q, v + by });
        }
    }
    auto &collect = SS.prodCollect;
    collect.on = true;
    collect.rules = pr.prods;
    collect.rules.insert(collect.rules.end(), pr.kept.begin(), pr.kept.end());
    collect.dims.clear();
    for(const PoseReshape::Hard &h : pr.hard) collect.dims.push_back(h.c);
    collect.margin.assign(collect.rules.size(), std::vector<double>(lastK + 1, NAN));
    collect.value.assign(collect.dims.size(), std::vector<double>(lastK + 1, NAN));
    SolveSpaceUI::PoseWalkResult r;
    bool walked = SS.WalkPoseWith(pr.group, overrides, &r);
    w->margin = std::move(collect.margin);
    w->value = std::move(collect.value);
    collect = {};
    w->ok = walked && r.solved;
    for(const auto &m : w->margin) {
        for(double v : m) w->ok = w->ok && std::isfinite(v);
    }
    int steps = g->PoseSteps();
    for(size_t i = 0; i < pr.hard.size(); i++) {
        w->ok = w->ok && std::isfinite(w->value[i][pr.hard[i].pose * steps]);
    }
    return w->ok;
}

} // namespace

// What may change, what's kept, and as what; and the rules: from the poses as
// they are, walked.
bool SolveSpaceUI::StartPoseReshape(hGroup hg, PoseReshape *pr) {
    *pr = {};
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg != GW.activeGroup || !g->PosesMove() || g->PoseCount() < 2) return false;
    pr->group = hg;
    int n = g->PoseCount();
    std::vector<hConstraint> others;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        if(c.IsOverlapRule()) {
            if(c.reshapesPoses) {
                pr->prods.push_back(c.h);
            } else {
                others.push_back(c.h);
            }
            continue;
        }
        for(int k = 0; k < n; k++) {
            if(g->PoseRoot(k) != k || !c.CanBeSoftAtPose(k)) continue;
            if(c.SoftAtPose(k)) {
                // Only one that the moves take from it, there, or at a pose
                // the same as it: driving a move to or from it, or a reference
                // held from it.
                bool used = false;
                for(int q : g->PoseLinked(k)) {
                    for(int move : { q - 1, q }) {
                        if(move < 0 || move > n - 2) continue;
                        for(double u : { 0.0, 1.0 }) {
                            used = used || ShareOf(g, c, move, u, q) != 0;
                        }
                    }
                }
                if(!used) continue;
                PoseReshape::Soft s = {};
                s.c = c.h;
                s.pose = k;
                s.lo = -VERY_POSITIVE;
                s.hi = VERY_POSITIVE;
                double v = c.poseValue[k];
                if(c.limits != 0 && c.CanBeLimited() && c.AsLimited(v) == v) {
                    if(c.limits & Constraint::LIMIT_MIN) s.lo = c.limitMin;
                    if(c.limits & Constraint::LIMIT_MAX) s.hi = c.limitMax;
                }
                // As much as it changes between the poses, or its limits allow;
                // and at least a degree, or a millimetre.
                double least = v, most = v;
                for(int q = 0; q < n; q++) {
                    least = min(least, c.poseValue[q]);
                    most = max(most, c.poseValue[q]);
                }
                s.scale = most - least;
                if(s.lo > -VERY_POSITIVE && s.hi < VERY_POSITIVE) {
                    s.scale = max(s.scale, s.hi - s.lo);
                }
                s.scale = max(s.scale, 1.0);
                pr->soft.push_back(s);
            } else {
                // Hard where it only measures, at the pose as it's left.
                int move = (k < n - 1) ? k : n - 2;
                if(c.PoseStateIn(move + 1) == Constraint::POSE_FREE) {
                    pr->hard.push_back({ c.h, k, 0 });
                }
            }
        }
    }
    if(pr->prods.empty()) return false;
    for(const PoseReshape::Soft &s : pr->soft) pr->from.push_back(SK.GetConstraint(s.c)->poseValue[s.pose]);
    pr->now = pr->from;
    // Walked as it is: what's hard kept at what it is; and of the other
    // rules, those that hold all along, held.
    pr->kept = others;
    Walked w;
    pr->walks = 1;
    if(!WalkWith(*pr, pr->now, {}, 0, &w)) {
        // Some rule can't be measured, or a move solved: whatever doesn't
        // measure is let go of, the rest walked again.
        pr->kept.clear();
        if(!WalkWith(*pr, pr->now, {}, 0, &w)) return false;
        pr->walks++;
    }
    int steps = g->PoseSteps();
    for(size_t i = 0; i < pr->hard.size(); i++) {
        pr->hard[i].at = w.value[i][pr->hard[i].pose * steps];
    }
    std::vector<hConstraint> kept;
    for(size_t i = 0; i < pr->kept.size(); i++) {
        const std::vector<double> &m = w.margin[pr->prods.size() + i];
        Constraint *c = SK.GetConstraint(pr->kept[i]);
        bool holds = true;
        for(double v : m) holds = holds && v >= TargetOf(*c) - 1e2 * LENGTH_EPS;
        if(holds) kept.push_back(pr->kept[i]);
    }
    pr->kept = kept;
    pr->held.assign(pr->prods.size() + pr->kept.size(), {});
    return true;
}

// Rounds, from the soft values as found last, till every rule holds along the
// moves; the sketch as it was, after.
bool SolveSpaceUI::StepPoseReshape(PoseReshape *pr) {
    Group *g = SK.group.FindByIdNoOops(pr->group);
    if(!g || !g->PosesMove()) return false;
    pr->cleared = false;
    pr->worst = 0;
    pr->rounds = 0;
    const int n = g->PoseCount(), steps = g->PoseSteps(), lastK = (n - 1) * steps;
    const size_t nv = pr->soft.size();
    std::vector<hConstraint> rules = pr->prods;
    rules.insert(rules.end(), pr->kept.begin(), pr->kept.end());
    if(pr->held.size() != rules.size()) pr->held.assign(rules.size(), {});
    std::vector<double> target;
    for(hConstraint hc : rules) target.push_back(TargetOf(*SK.GetConstraint(hc)));

    // How big what it sweeps through is, to tell what's near breaking.
    double size = 0;
    {
        Vector lo = Vector::From(VERY_POSITIVE, VERY_POSITIVE, VERY_POSITIVE),
               hi = lo.ScaledBy(-1);
        SK.ForEachEntityOf(pr->group, [&](const Entity &e) {
            if(!e.IsPoint()) return;
            Vector p = e.PointGetNum();
            lo = Vector::From(min(lo.x, p.x), min(lo.y, p.y), min(lo.z, p.z));
            hi = Vector::From(max(hi.x, p.x), max(hi.y, p.y), max(hi.z, p.z));
        });
        size = (hi.x >= lo.x) ? hi.Minus(lo).Magnitude() : 1;
    }
    const double nearBy = NEAR * max(size, 1e3 * LENGTH_EPS);

    // The dimensions with soft values, each walked with more of it.
    std::vector<hConstraint> dims;
    for(const PoseReshape::Soft &s : pr->soft) {
        if(std::find(dims.begin(), dims.end(), s.c) == dims.end()) dims.push_back(s.c);
    }

    Walked base;
    pr->walks++;
    if(!WalkWith(*pr, pr->now, {}, 0, &base)) return false;
    auto worstOf = [&](const Walked &w) {
        double worst = 0;
        for(size_t r = 0; r < rules.size(); r++) {
            for(double m : w.margin[r]) worst = max(worst, target[r] - m);
        }
        for(size_t i = 0; i < pr->hard.size(); i++) {
            double v = w.value[i][pr->hard[i].pose * steps];
            worst = max(worst, fabs(v - pr->hard[i].at));
        }
        return worst;
    };
    const double close = 1e2 * LENGTH_EPS;
    for(int round = 0; round < MOST_ROUNDS; round++) {
        double worst = worstOf(base);
        pr->worst = worst;
        if(worst <= close) {
            pr->cleared = true;
            return true;
        }
        pr->rounds++;
        // How each rule at each step, and each hard value, changes with each
        // dimension that has soft values.
        std::vector<Walked> more(dims.size());
        std::vector<double> by(dims.size());
        for(size_t d = 0; d < dims.size(); d++) {
            double scale = 1;
            for(const PoseReshape::Soft &s : pr->soft) {
                if(s.c == dims[d]) scale = max(scale, s.scale);
            }
            by[d] = 1e-4 * scale;
            pr->walks++;
            if(!WalkWith(*pr, pr->now, dims[d], by[d], &more[d])) return false;
        }
        // Of each soft value, at the step: what share of it the step has,
        // as from every pose the same as its own.
        auto share = [&](size_t v, int k) {
            const Constraint *c = SK.GetConstraint(pr->soft[v].c);
            int move;
            double u;
            StepAt(g, k, &move, &u);
            double sum = 0;
            for(int q : g->PoseLinked(pr->soft[v].pose)) sum += ShareOf(g, *c, move, u, q);
            return sum;
        };
        auto slopeOf = [&](size_t v, int k, bool rule, size_t which) {
            size_t d = std::find(dims.begin(), dims.end(), pr->soft[v].c) - dims.begin();
            double was = rule ? base.margin[which][k] : base.value[which][k],
                   now = rule ? more[d].margin[which][k] : more[d].value[which][k];
            return (now - was) / by[d] * share(v, k);
        };

        LeastChange::Problem p;
        p.n = (int)nv;
        // The change from the start, y, from where it is now, x.
        std::vector<double> sofar(nv);
        for(size_t v = 0; v < nv; v++) {
            const PoseReshape::Soft &s = pr->soft[v];
            sofar[v] = pr->now[v] - pr->from[v];
            p.weight.push_back(1 / s.scale);
            double reach = ROUND_REACH * s.scale;
            if(SK.GetConstraint(s.c)->type == Constraint::Type::ANGLE) {
                reach = min(reach, MOST_DEGREES_ROUND);
            }
            p.lo.push_back(max(s.lo - pr->from[v], sofar[v] - reach));
            p.hi.push_back(min(s.hi - pr->from[v], sofar[v] + reach));
        }
        auto addRow = [&](std::vector<double> a, double b, bool equal) {
            // As y, not the change from now: a.(y - sofar) >= b.
            for(size_t v = 0; v < nv; v++) b += a[v] * sofar[v];
            if(equal) {
                p.Aeq.push_back(a);
                p.beq.push_back(b);
            } else {
                p.Aineq.push_back(a);
                p.bineq.push_back(b);
            }
        };
        for(size_t r = 0; r < rules.size(); r++) {
            std::vector<int> &held = pr->held[r];
            for(int k = 0; k <= lastK; k++) {
                double m = base.margin[r][k];
                bool isHeld = std::find(held.begin(), held.end(), k) != held.end();
                if(!isHeld && m >= target[r] + nearBy) continue;
                if(!isHeld) held.push_back(k);
                std::vector<double> a(nv);
                for(size_t v = 0; v < nv; v++) a[v] = slopeOf(v, k, /*rule=*/true, r);
                addRow(a, target[r] - m, /*equal=*/false);
            }
        }
        for(size_t i = 0; i < pr->hard.size(); i++) {
            int k = pr->hard[i].pose * steps;
            std::vector<double> a(nv);
            for(size_t v = 0; v < nv; v++) a[v] = slopeOf(v, k, /*rule=*/false, i);
            addRow(a, pr->hard[i].at - base.value[i][k], /*equal=*/true);
        }
        LeastChange::Result found = LeastChange::Solve(p);
        if(found.x.size() != nv) return false;

        // Walked so, and if that can't be, or is no better, only so far again
        // toward it, and again.
        std::vector<double> to(nv);
        for(size_t v = 0; v < nv; v++) to[v] = pr->from[v] + found.x[v];
        bool better = false;
        for(int tries = 0; tries < 4 && !better; tries++) {
            Walked w;
            pr->walks++;
            if(WalkWith(*pr, to, {}, 0, &w) && worstOf(w) < worst) {
                base = std::move(w);
                pr->now = to;
                better = true;
                break;
            }
            for(size_t v = 0; v < nv; v++) to[v] = (to[v] + pr->now[v]) / 2;
        }
        if(!better) break;
        // Found so near as it can be, that can't keep them all: it can't.
        if(!found.feasible && round > 0 && worstOf(base) >= worst - close) break;
    }
    pr->worst = worstOf(base);
    pr->cleared = pr->worst <= close;
    return pr->cleared;
}

// The soft values as found put in the poses, and those of poses linked to
// them; and taught, if asked, each pose changed taught again as the group is
// there, so that what it measures there, and where everything is, is as it
// now is. Then where S was.
void SolveSpaceUI::ApplyPoseReshape(const PoseReshape &pr, bool teach) {
    Group *g = SK.group.FindByIdNoOops(pr.group);
    if(!g || pr.now.size() != pr.soft.size()) return;
    std::vector<int> changed;
    for(size_t v = 0; v < pr.soft.size(); v++) {
        Constraint *c = SK.constraint.FindByIdNoOops(pr.soft[v].c);
        if(!c) continue;
        for(int q : g->PoseLinked(pr.soft[v].pose)) {
            if(c->poseValue[q] == pr.now[v]) continue;
            c->poseValue[q] = pr.now[v];
            if(std::find(changed.begin(), changed.end(), pr.soft[v].pose) == changed.end()) {
                changed.push_back(pr.soft[v].pose);
            }
        }
    }
    poseWalk.dirty = true;
    MarkGroupDirty(pr.group);
    if(!teach || changed.empty()) return;
    double s = g->poseS;
    std::sort(changed.begin(), changed.end());
    for(int k : changed) {
        if(!MovePoseTo(pr.group, k)) continue;
        RecordPose(pr.group, k);
    }
    MovePoseTo(pr.group, s);
}

bool SolveSpaceUI::PushProdsClear(hGroup hg) {
    PoseReshape pr;
    if(!StartPoseReshape(hg, &pr)) return false;
    if(!StepPoseReshape(&pr)) return false;
    if(pr.now != pr.from) {
        UndoRemember();
        ApplyPoseReshape(pr, /*teach=*/true);
    }
    return true;
}

} // namespace SolveSpace
