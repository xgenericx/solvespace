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
// dimension's value; and where each point that a pin's measured at is.
struct Walked {
    bool                             ok = false;
    std::vector<std::vector<double>> margin, gap, gapBack, value;
    std::vector<std::vector<Vector>> way, pointAt;
};

// What a pin's row measures, as walked, at a step: where its point is along
// its way; or for a line, how much it points along its way, which is square
// to the way it's pinned to. NaN where that isn't known.
double PinValueOf(const PoseReshape::PinRow &row, const Walked &w, int k) {
    if(row.a < 0 || row.a >= (int)w.pointAt.size() || k >= (int)w.pointAt[row.a].size()) {
        return NAN;
    }
    Vector p = w.pointAt[row.a][k];
    if(row.b < 0) return p.Dot(row.along);
    if(row.b >= (int)w.pointAt.size()) return NAN;
    Vector d = w.pointAt[row.b][k].Minus(p);
    if(!(d.Magnitude() > LENGTH_EPS)) return NAN;
    return d.WithMagnitude(1).Dot(row.along);
}

// How far it's off what it's kept at; and a line turned round, the other way
// to the way it's pinned to, which points along none of the ways square to
// that, as not held at all.
double PinOffOf(const PoseReshape::PinRow &row, const Walked &w, int k) {
    double v = PinValueOf(row, w, k);
    if(!std::isfinite(v)) return VERY_POSITIVE;
    double off = fabs(v - row.at);
    if(row.b >= 0) {
        Vector d = w.pointAt[row.b][k].Minus(w.pointAt[row.a][k]).WithMagnitude(1);
        if(d.Dot(row.dir) < 0) off = max(off, 1 - d.Dot(row.dir));
    }
    return off;
}

// The rows of the group's pins, each at the first of the poses linked with
// its own; and the points they're measured at. In the group's workplane, a
// point by its two ways, and a line by one more, square to the way it's
// pinned to, in the workplane; or in 3d, by all three, and two.
void MakePinRows(const Group *g, PoseReshape *pr) {
    pr->pinRows.clear();
    pr->pinPoints.clear();
    Vector origin, u, v, n;
    bool plane = g->PosePinPlane(&origin, &u, &v, &n);
    std::vector<Vector> ways;
    if(plane) {
        ways = { u, v };
    } else {
        ways = { Vector::From(1, 0, 0), Vector::From(0, 1, 0), Vector::From(0, 0, 1) };
    }
    auto pointOf = [&](hEntity he) {
        for(size_t i = 0; i < pr->pinPoints.size(); i++) {
            if(pr->pinPoints[i] == he) return (int)i;
        }
        pr->pinPoints.push_back(he);
        return (int)pr->pinPoints.size() - 1;
    };
    const Vector none = Vector::From(0, 0, 0);
    for(size_t i = 0; i < g->posePins.size(); i++) {
        const Group::PosePin &pin = g->posePins[i];
        int pose = g->PoseIndexOfId(pin.poseId);
        Entity *e = SK.entity.FindByIdNoOops(pin.entity);
        if(pose < 0 || !e || (!e->IsPoint() && e->type != Entity::Type::LINE_SEGMENT)) continue;
        pose = g->PoseRoot(pose);
        bool line = !e->IsPoint();
        int a = pointOf(line ? e->point[0] : e->h);
        // A point on a line, by the ways square to the line only.
        if(!line && pin.onLine) {
            for(Vector way : SS.PinAcross(g, pin.dir)) {
                pr->pinRows.push_back({ (int)i, pose, a, -1, way, none, pin.at.Dot(way) });
            }
            continue;
        }
        for(Vector way : ways) {
            pr->pinRows.push_back({ (int)i, pose, a, -1, way, none, pin.at.Dot(way) });
        }
        if(!line) continue;
        int b = pointOf(e->point[1]);
        Vector dir = pin.dir.WithMagnitude(1);
        for(Vector way : SS.PinAcross(g, dir)) {
            pr->pinRows.push_back({ (int)i, pose, a, b, way, dir, 0 });
        }
    }
}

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
// much at every pose; and of each rule given a way across, its gap that way.
bool WalkWith(const PoseReshape &pr, const std::vector<double> &x, hConstraint more, double by,
              const std::vector<Vector> &across, Walked *w) {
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
    // At a pose between moves driven otherwise, what only the move to it goes
    // to, as the pose then is in the move from it, so that both meet it there.
    for(int k = 1; k + 1 < n; k++) {
        if(g->PoseRoot(k) != k) continue;
        bool touched = false;
        for(const SolveSpaceUI::PoseOverride &o : overrides) {
            touched = touched || (o.pose >= 0 && g->PoseRoot(o.pose) == k);
        }
        if(!touched) continue;
        std::vector<SolveSpaceUI::PoseOverride> arriving;
        if(!SS.PoseAsLeft(pr.group, k, overrides, &arriving)) return false;
        g = SK.GetGroup(pr.group);
        for(const SolveSpaceUI::PoseOverride &a : arriving) {
            for(int q : g->PoseLinked(k)) overrides.push_back({ a.c, q, a.value });
        }
    }
    auto &collect = SS.prodCollect;
    collect.on = true;
    collect.rules = pr.prods;
    collect.rules.insert(collect.rules.end(), pr.kept.begin(), pr.kept.end());
    collect.parts = pr.prodParts;
    collect.parts.insert(collect.parts.end(), pr.keptParts.begin(), pr.keptParts.end());
    collect.band = pr.band;
    collect.dims.clear();
    for(const PoseReshape::Hard &h : pr.hard) collect.dims.push_back(h.c);
    for(const PoseReshape::Limit &l : pr.limits) collect.dims.push_back(l.c);
    collect.across = across;
    collect.margin.assign(collect.rules.size(), std::vector<double>(lastK + 1, NAN));
    collect.gap.assign(collect.rules.size(), std::vector<double>(lastK + 1, NAN));
    collect.gapBack.assign(collect.rules.size(), std::vector<double>(lastK + 1, NAN));
    collect.way.assign(collect.rules.size(),
                       std::vector<Vector>(lastK + 1, Vector::From(0, 0, 0)));
    collect.value.assign(collect.dims.size(), std::vector<double>(lastK + 1, NAN));
    collect.points = pr.pinPoints;
    collect.pointAt.assign(collect.points.size(),
                           std::vector<Vector>(lastK + 1, Vector::From(NAN, NAN, NAN)));
    SolveSpaceUI::PoseWalkResult r;
    bool walked = SS.WalkPoseWith(pr.group, overrides, &r);
    w->margin = std::move(collect.margin);
    w->gap = std::move(collect.gap);
    w->gapBack = std::move(collect.gapBack);
    w->way = std::move(collect.way);
    w->value = std::move(collect.value);
    w->pointAt = std::move(collect.pointAt);
    collect = {};
    // And each limit as a rule: how far within it, at each step where it only
    // measures; and wherever it doesn't, as far as can be.
    for(size_t i = 0; i < pr.limits.size(); i++) {
        const PoseReshape::Limit &l = pr.limits[i];
        const Constraint *c = SK.GetConstraint(l.c);
        const std::vector<double> &value = w->value[pr.hard.size() + i];
        std::vector<double> m(lastK + 1, VERY_POSITIVE);
        for(int k = 0; k <= lastK; k++) {
            int move;
            double u;
            StepAt(g, k, &move, &u);
            if(c->PoseStateIn(move + 1) != Constraint::POSE_FREE) continue;
            double v = c->AsLimited(value[k]);
            m[k] = (l.which == Constraint::LIMIT_MIN) ? v - c->limitMin : c->limitMax - v;
        }
        w->margin.push_back(m);
        w->gap.push_back(std::vector<double>(lastK + 1, NAN));
        w->gapBack.push_back(std::vector<double>(lastK + 1, NAN));
        w->way.push_back(std::vector<Vector>(lastK + 1, Vector::From(0, 0, 0)));
    }
    w->ok = walked && r.solved;
    for(const auto &m : w->margin) {
        for(double v : m) w->ok = w->ok && std::isfinite(v);
    }
    int steps = g->PoseSteps();
    for(size_t i = 0; i < pr.hard.size(); i++) {
        w->ok = w->ok && std::isfinite(w->value[i][pr.hard[i].pose * steps]);
    }
    for(const PoseReshape::PinRow &row : pr.pinRows) {
        w->ok = w->ok && std::isfinite(PinValueOf(row, *w, row.pose * steps));
    }
    return w->ok;
}

// How big what a group sweeps through is, as near as its points tell, to
// tell what's near breaking by.
double SizeOfGroup(hGroup hg) {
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

} // namespace

// What may change, what's kept, and as what; and the rules: from the poses as
// they are, walked. What must be kept: the prods, or the rules of the focus,
// if it's given, the rest then kept no worse; and the pins, exactly. Of an
// obstacle's rule, each part of everything that moves, each a body, a rule of
// its own.
bool SolveSpaceUI::StartPoseReshape(hGroup hg, PoseReshape *pr,
                                    const std::vector<hConstraint> *focus,
                                    const std::vector<std::pair<hConstraint, double>> *beyond) {
    *pr = {};
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg != GW.activeGroup || !g->PosesMove() || g->PoseCount() < 2) return false;
    pr->group = hg;
    // The bodies that the rules' sides count as, found from the moves as they
    // are now; and kept so through the walks that follow, which change them.
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg) FindPoseBodiesFor(c);
    }
    g = SK.GetGroup(hg);
    int n = g->PoseCount();
    // What's measured exactly, of how much the rules keep to: all that's near
    // breaking, which is held, and well beyond.
    pr->size = SizeOfGroup(hg);
    pr->band = 4 * NEAR * max(pr->size, 1e3 * LENGTH_EPS);
    // How much more than it must each of the focus is to keep to, if any is;
    // and measured exactly that much further too.
    auto beyondOf = [&](hConstraint hc) {
        for(const auto &b : beyond ? *beyond : std::vector<std::pair<hConstraint, double>>()) {
            if(b.first == hc) return max(0.0, b.second);
        }
        return 0.0;
    };
    double furthest = 0;
    for(const auto &b : beyond ? *beyond : std::vector<std::pair<hConstraint, double>>()) {
        furthest = max(furthest, b.second);
    }
    pr->band += furthest;
    std::vector<hConstraint> others;
    std::vector<int> otherParts;
    uint64_t stamp = OverlapStructureStamp();
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        if(c.IsOverlapRule()) {
            bool must = focus ? std::find(focus->begin(), focus->end(), c.h) != focus->end()
                              : c.reshapesPoses != 0;
            int parts = OverlapParts(c, stamp);
            for(int p = 0; p < parts; p++) {
                int part = c.IsObstacleRule() ? p : -1;
                if(must) {
                    pr->prods.push_back(c.h);
                    pr->prodParts.push_back(part);
                } else {
                    others.push_back(c.h);
                    otherParts.push_back(part);
                }
            }
            continue;
        }
        // Locked against drags, and so against prods, with no value at each
        // pose to be soft or hard by: a plain angle, as the way a tool points,
        // or one not yet taught at every pose. Where it only measures, hard at
        // every pose, as a drag keeps it there.
        if(!c.HasAllPoses() && c.LockedAgainstProds() && c.ActsAsReferenceApartFromDrag()) {
            for(int k = 0; k < n; k++) {
                if(g->PoseRoot(k) == k) pr->hard.push_back({ c.h, k, 0 });
            }
        }
        for(int k = 0; k < n; k++) {
            if(g->PoseRoot(k) != k || !c.CanBeSoftAtPose(k)) continue;
            if(c.SoftAtPose(k)) {
                // Not what only the move to a pose between two goes to, which
                // follows the pose as what the move from it goes from has it.
                if(c.ArrivesOnlyAt(k)) continue;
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
        // Its limits, if it only measures in any move.
        if(c.limits == 0 || !c.CanBeLimited()) continue;
        bool measures = false;
        for(int to = 1; to < n; to++) measures = measures || c.PoseStateIn(to) == Constraint::POSE_FREE;
        if(!measures) continue;
        for(int which : { (int)Constraint::LIMIT_MIN, (int)Constraint::LIMIT_MAX }) {
            if(c.limits & which) pr->limits.push_back({ c.h, which });
        }
    }
    MakePinRows(g, pr);
    if(pr->prods.empty() && pr->pinRows.empty()) return false;
    for(const PoseReshape::Soft &s : pr->soft) pr->from.push_back(SK.GetConstraint(s.c)->poseValue[s.pose]);
    pr->now = pr->from;
    // Walked as it is: what's hard kept at what it is; and the other rules,
    // and the limits, kept no worse than they are.
    pr->kept = others;
    pr->keptParts = otherParts;
    Walked w;
    pr->walks = 1;
    if(!WalkWith(*pr, pr->now, {}, 0, {}, &w)) {
        // Some rule can't be measured, or a move solved: whatever of the
        // others doesn't measure all along is let go of, the rest walked
        // again; and if it's that a move can't be solved, that's so again.
        std::vector<hConstraint> measured;
        std::vector<int> measuredParts;
        for(size_t i = 0; i < pr->kept.size(); i++) {
            size_t r = pr->prods.size() + i;
            bool all = r < w.margin.size();
            for(size_t k = 0; all && k < w.margin[r].size(); k++) {
                all = std::isfinite(w.margin[r][k]);
            }
            if(!all) continue;
            measured.push_back(pr->kept[i]);
            measuredParts.push_back(pr->keptParts[i]);
        }
        pr->kept = measured;
        pr->keptParts = measuredParts;
        if(!WalkWith(*pr, pr->now, {}, 0, {}, &w)) return false;
        pr->walks++;
    }
    int steps = g->PoseSteps(), lastK = (n - 1) * steps;
    for(size_t i = 0; i < pr->hard.size(); i++) {
        pr->hard[i].at = w.value[i][pr->hard[i].pose * steps];
    }
    // What each must keep to: a prod, a little more than it must; another
    // rule, or a limit, the same, or where it didn't at the start, no worse
    // than it was at its worst.
    size_t nr = pr->prods.size() + pr->kept.size() + pr->limits.size();
    const double tol = 1e2 * LENGTH_EPS;
    pr->floor.assign(nr, std::vector<double>(lastK + 1, 0));
    pr->relaxed.assign(nr, std::vector<char>(lastK + 1, 0));
    for(size_t r = 0; r < nr; r++) {
        bool prod = r < pr->prods.size(), rule = r < pr->prods.size() + pr->kept.size();
        double must = 0;
        if(rule) {
            hConstraint hc = prod ? pr->prods[r] : pr->kept[r - pr->prods.size()];
            must = TargetOf(*SK.GetConstraint(hc)) + (prod ? beyondOf(hc) : 0.0);
        }
        // One that didn't somewhere, at every step, no more broken than it
        // was at its worst: so it may be broken elsewhere along the moves,
        // as where it's broken slides along them, but never by more.
        double worst = must;
        for(int k = 0; k <= lastK; k++) worst = min(worst, w.margin[r][k]);
        bool broken = !prod && worst < must;
        for(int k = 0; k <= lastK; k++) {
            pr->floor[r][k] = broken ? worst - tol : must;
            pr->relaxed[r][k] = broken;
        }
    }
    pr->held.assign(nr, {});
    return true;
}

// Rounds, from the soft values as found last, till every rule holds along the
// moves; the sketch as it was, after.
//
// Each step is pushed the way that its own nearest way out goes, as far as
// that's straight; but where a rule's broken at steps whose ways out are on
// either side of what it's kept apart from, as a move going through a post,
// one step's would push the move one way and the next's the other, which no
// change of the poses can do, since they move the whole move together. Then,
// if nothing could keep it so, however far it went, it's tried too with the
// steps near it whose ways out go the other way to most of theirs pushed
// across instead, past a line between the two, square to that way; and with
// them pushed across the other way; and whichever leaves the least broken,
// walked, taken. Once it's all kept, the change is made as little as it can
// be, each step by its own way out again.
bool SolveSpaceUI::StepPoseReshape(PoseReshape *pr) {
    Group *g = SK.group.FindByIdNoOops(pr->group);
    if(!g || !g->PosesMove()) return false;
    pr->cleared = false;
    pr->worst = 0;
    pr->rounds = 0;
    pr->late = false;
    pr->brokenMoves.clear();
    pr->brokenPoses.clear();
    pr->brokenPins.clear();
    // Out of the time it was given, if any.
    int64_t started = GetMilliseconds();
    auto late = [&]() {
        if(pr->budget > 0 && GetMilliseconds() - started > pr->budget) pr->late = true;
        return pr->late;
    };
    const int n = g->PoseCount(), steps = g->PoseSteps(), lastK = (n - 1) * steps;
    const size_t nv = pr->soft.size();
    std::vector<hConstraint> rules = pr->prods;
    rules.insert(rules.end(), pr->kept.begin(), pr->kept.end());
    // And after those, each limit, kept as a rule is.
    const size_t nr = pr->floor.size();
    if(pr->held.size() != nr) pr->held.assign(nr, {});
    auto target = [&](size_t r, int k) { return pr->floor[r][k]; };
    const Vector none = Vector::From(0, 0, 0);
    const std::vector<Vector> noWay(nr, none);

    // How big what it sweeps through is, as found at the start, to tell what's
    // near breaking.
    const double nearBy = NEAR * max(pr->size, 1e3 * LENGTH_EPS);

    // The dimensions with soft values, each walked with more of it.
    std::vector<hConstraint> dims;
    for(const PoseReshape::Soft &s : pr->soft) {
        if(std::find(dims.begin(), dims.end(), s.c) == dims.end()) dims.push_back(s.c);
    }

    Walked base;
    pr->walks++;
    if(!WalkWith(*pr, pr->now, {}, 0, noWay, &base)) return false;
    // Whether a step of a rule counts: not if it's kept no worse, while
    // that's let go of.
    bool relax = false;
    auto counts = [&](size_t r, int k) { return !relax || !pr->relaxed[r][k]; };
    auto worstOf = [&](const Walked &w) {
        double worst = 0;
        for(size_t r = 0; r < nr; r++) {
            for(int k = 0; k <= lastK; k++) {
                if(counts(r, k)) worst = max(worst, target(r, k) - w.margin[r][k]);
            }
        }
        for(size_t i = 0; i < pr->hard.size(); i++) {
            double v = w.value[i][pr->hard[i].pose * steps];
            worst = max(worst, fabs(v - pr->hard[i].at));
        }
        for(const PoseReshape::PinRow &row : pr->pinRows) {
            worst = max(worst, PinOffOf(row, w, row.pose * steps));
        }
        return worst;
    };
    // How much is broken, all told: each step of each rule by as much as it's
    // short, squared, and each hard value by how far it's off, squared.
    auto brokenOf = [&](const Walked &w) {
        double broken = 0;
        for(size_t r = 0; r < nr; r++) {
            for(int k = 0; k <= lastK; k++) {
                if(!counts(r, k)) continue;
                double short_ = max(0.0, target(r, k) - w.margin[r][k]);
                broken += short_ * short_;
            }
        }
        for(size_t i = 0; i < pr->hard.size(); i++) {
            double off = w.value[i][pr->hard[i].pose * steps] - pr->hard[i].at;
            broken += off * off;
        }
        // And each pin's rows, the same.
        for(const PoseReshape::PinRow &row : pr->pinRows) {
            double off = PinOffOf(row, w, row.pose * steps);
            broken += off * off;
        }
        return broken;
    };
    auto isHeld = [&](size_t r, int k) {
        const std::vector<int> &held = pr->held[r];
        return std::find(held.begin(), held.end(), k) != held.end();
    };
    // The poses between two moves driven otherwise, where what only the move
    // to the pose goes to follows the pose as the move from it has it.
    std::vector<char> follows(n, 0);
    for(const Constraint &c : SK.constraint) {
        if(c.group != pr->group || !c.HasAllPoses()) continue;
        for(int q = 1; q + 1 < n; q++) {
            if(c.PoseStateIn(q) == Constraint::POSE_DRIVES &&
               c.PoseStateIn(q + 1) == Constraint::POSE_FREE) {
                follows[q] = 1;
            }
        }
    }
    // Of each soft value, at the step: what share of it the step has, as
    // from every pose the same as its own. And in a move that it doesn't
    // drive, to such a pose, where it drives the move from it, all of what
    // changes there, as where the move arrives follows from it, as the tip
    // does from the joints.
    auto share = [&](size_t v, int k) {
        const Constraint *c = SK.GetConstraint(pr->soft[v].c);
        int move;
        double u;
        StepAt(g, k, &move, &u);
        double sum = 0;
        for(int q : g->PoseLinked(pr->soft[v].pose)) sum += ShareOf(g, *c, move, u, q);
        if(sum == 0 && c->PoseStateIn(move + 1) == Constraint::POSE_FREE) {
            for(int q : g->PoseLinked(pr->soft[v].pose)) {
                if(q == move + 1 && follows[q] && ShareOf(g, *c, q, 0, q) != 0) sum = 1;
            }
        }
        return sum;
    };

    // Of each dimension with soft values, walked with a little more of it at
    // every pose: how each rule, as its own, or across, and each hard value,
    // changes with it.
    auto Slopes = [&](const std::vector<Vector> &across, std::vector<Walked> *more,
                      std::vector<double> *by) {
        more->assign(dims.size(), Walked());
        by->assign(dims.size(), 0);
        for(size_t d = 0; d < dims.size(); d++) {
            double scale = 1;
            for(const PoseReshape::Soft &s : pr->soft) {
                if(s.c == dims[d]) scale = max(scale, s.scale);
            }
            (*by)[d] = 1e-4 * scale;
            pr->walks++;
            if(!WalkWith(*pr, pr->now, dims[d], (*by)[d], across, &(*more)[d])) return false;
        }
        return true;
    };
    // How much a change from the start counts: each soft value's, by its
    // range.
    auto Cost = [&](const std::vector<double> &y) {
        double cost = 0;
        for(size_t v = 0; v < nv; v++) {
            double z = y[v] / pr->soft[v].scale;
            cost += z * z;
        }
        return cost;
    };
    // The least change from the start, y, from where it is now, x; each soft
    // value going only so far in a round, or less, as asked. A rule pushed
    // across is kept across at each step near it, that way, or the other.
    auto Least = [&](const std::vector<Walked> &more, const std::vector<double> &by,
                     const std::vector<Vector> &across, int side, double reachBy) {
        // A step near breaking, whose own way out is the other way to the
        // side that it's all pushed to.
        auto pushed = [&](size_t r, int k) {
            return across[r].Magnitude() > 0.5 && base.margin[r][k] < target(r, k) + nearBy &&
                   base.way[r][k].Dot(across[r].ScaledBy(side)) < 0;
        };
        auto keeps = [&](const Walked &w, size_t r, int k) {
            if(!pushed(r, k)) return w.margin[r][k];
            return (side > 0) ? w.gap[r][k] : w.gapBack[r][k];
        };
        auto slopeOf = [&](size_t v, int k, bool rule, size_t which) {
            size_t d = std::find(dims.begin(), dims.end(), pr->soft[v].c) - dims.begin();
            double was = rule ? keeps(base, which, k) : base.value[which][k],
                   now = rule ? keeps(more[d], which, k) : more[d].value[which][k];
            if(!std::isfinite(was) || !std::isfinite(now)) return 0.0;
            return (now - was) / by[d] * share(v, k);
        };
        std::vector<double> sofar(nv);
        for(size_t v = 0; v < nv; v++) sofar[v] = pr->now[v] - pr->from[v];
        LeastChange::Problem p;
        p.n = (int)nv;
        for(size_t v = 0; v < nv; v++) {
            const PoseReshape::Soft &s = pr->soft[v];
            p.weight.push_back(1 / s.scale);
            double reach = ROUND_REACH * s.scale;
            if(SK.GetConstraint(s.c)->type == Constraint::Type::ANGLE) {
                reach = min(reach, MOST_DEGREES_ROUND);
            }
            reach *= reachBy;
            p.lo.push_back(max(s.lo - pr->from[v], sofar[v] - reach));
            p.hi.push_back(min(s.hi - pr->from[v], sofar[v] + reach));
        }
        auto addRow = [&](std::vector<double> a, double b, bool equal) {
            // Not one held exactly that no soft value moves, as what's hard at
            // a pose that none of them is of: it's no choice of theirs, and
            // what it's off by, walked a little differently each time, can't
            // be met, and would leave nothing feasible. The walk tells whether
            // it's kept.
            bool moves = false;
            for(size_t v = 0; v < nv; v++) moves = moves || a[v] != 0;
            if(equal && !moves) return;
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
        for(size_t r = 0; r < nr; r++) {
            for(int k : pr->held[r]) {
                if(!counts(r, k)) continue;
                double m = keeps(base, r, k);
                if(!std::isfinite(m)) continue;
                std::vector<double> a(nv);
                for(size_t v = 0; v < nv; v++) a[v] = slopeOf(v, k, /*rule=*/true, r);
                addRow(a, target(r, k) - m, /*equal=*/false);
            }
        }
        for(size_t i = 0; i < pr->hard.size(); i++) {
            int k = pr->hard[i].pose * steps;
            std::vector<double> a(nv);
            for(size_t v = 0; v < nv; v++) a[v] = slopeOf(v, k, /*rule=*/false, i);
            addRow(a, pr->hard[i].at - base.value[i][k], /*equal=*/true);
        }
        // And each pin's rows, kept exactly, as what's hard is.
        for(const PoseReshape::PinRow &row : pr->pinRows) {
            int k = row.pose * steps;
            double was = PinValueOf(row, base, k);
            if(!std::isfinite(was)) continue;
            std::vector<double> a(nv);
            for(size_t v = 0; v < nv; v++) {
                size_t d = std::find(dims.begin(), dims.end(), pr->soft[v].c) - dims.begin();
                double now = PinValueOf(row, more[d], k);
                a[v] = std::isfinite(now) ? (now - was) / by[d] * share(v, k) : 0;
            }
            addRow(a, row.at - was, /*equal=*/true);
        }
        return LeastChange::Solve(p);
    };

    const double close = 1e2 * LENGTH_EPS;
    // First with what's kept no worse let go of, so that it can be worse on
    // the way, as where a collision slides along the moves; then kept.
    bool relaxing = false;
    for(size_t r = 0; r < nr; r++) {
        for(char c : pr->relaxed[r]) relaxing = relaxing || c;
    }
    for(int phase = relaxing ? 0 : 1; phase < 2; phase++) {
        relax = (phase == 0);
        for(int round = 0; round < MOST_ROUNDS && !late(); round++) {
            double worst = worstOf(base);
            pr->worst = worst;
            if(worst <= close) break;
            pr->rounds++;

            // Which rules are pushed across one way, and which.
            std::vector<Vector> across = noWay;
            bool anyAcross = false;
            for(size_t r = 0; r < rules.size(); r++) {
                if(SK.GetConstraint(rules[r])->type != Constraint::Type::OVERLAP_APART) continue;
                std::vector<Vector> ways;
                Vector sum = none, deepest = none;
                double most = 0;
                for(int k = 0; k <= lastK; k++) {
                    double m = base.margin[r][k];
                    Vector way = base.way[r][k];
                    if(!(m < target(r, k)) || way.Magnitude() < 0.5) continue;
                    ways.push_back(way);
                    sum = sum.Plus(way.ScaledBy(target(r, k) - m));
                    if(target(r, k) - m > most) {
                        most = target(r, k) - m;
                        deepest = way;
                    }
                }
                bool either = false;
                for(size_t i = 0; i < ways.size() && !either; i++) {
                    for(size_t j = i + 1; j < ways.size() && !either; j++) {
                        either = ways[i].Dot(ways[j]) < 0;
                    }
                }
                if(!either) continue;
                across[r] = (sum.Magnitude() > 1e-9 * most) ? sum.WithMagnitude(1) : deepest;
                anyAcross = true;
            }
            if(anyAcross) {
                Walked w;
                pr->walks++;
                if(!WalkWith(*pr, pr->now, {}, 0, across, &w)) return false;
                base.gap = std::move(w.gap);
                base.gapBack = std::move(w.gapBack);
            }

            // How each rule at each step, and each hard value, changes with each
            // dimension that has soft values.
            std::vector<Walked> more;
            std::vector<double> by;
            if(!Slopes(across, &more, &by)) return false;
            // Held from now on: each step near breaking.
            for(size_t r = 0; r < nr; r++) {
                for(int k = 0; k <= lastK; k++) {
                    if(base.margin[r][k] < target(r, k) + nearBy && !isHeld(r, k)) {
                        pr->held[r].push_back(k);
                    }
                }
            }

            // The least change, each step by its own way out; and if that can't
            // keep everything, as when it would push steps either side of a post
            // opposite ways, pushed across too, either way. Each walked to check,
            // and the one that leaves the least broken taken, if that's less than
            // now. If none is, what they came near breaking, held too, and found
            // again; or with nothing more to hold, going less far.
            bool better = false, feasible = false;
            double reachBy = 1;
            for(int attempt = 0; attempt < 6 && !better; attempt++) {
                bool learned = false;
                double bestBroken = brokenOf(base);
                // Pushed across only if by its own way out it can't be kept;
                // all found from the walks as they are, before any's walked.
                std::vector<LeastChange::Result> found;
                found.push_back(Least(more, by, noWay, 1, reachBy));
                // Can't be kept, that is, however far it went; not just not
                // in a round.
                bool cant = anyAcross && !found[0].feasible &&
                            !Least(more, by, noWay, 1, VERY_POSITIVE).feasible;
                if(cant) {
                    found.push_back(Least(more, by, across, 1, reachBy));
                    found.push_back(Least(more, by, across, -1, reachBy));
                }
                for(const LeastChange::Result &f : found) {
                    if(f.x.size() != nv) return false;
                    std::vector<double> to(nv);
                    for(size_t v = 0; v < nv; v++) to[v] = pr->from[v] + f.x[v];
                    if(to == pr->now) continue;
                    Walked w;
                    pr->walks++;
                    bool walkedTo = WalkWith(*pr, to, {}, 0, noWay, &w);
                    if(!walkedTo) continue;
                    double broken = brokenOf(w);
                    if(broken < bestBroken) {
                        bestBroken = broken;
                        base = std::move(w);
                        pr->now = to;
                        feasible = f.feasible;
                        better = true;
                        continue;
                    }
                    for(size_t r = 0; r < nr; r++) {
                        for(int k = 0; k <= lastK; k++) {
                            if(w.margin[r][k] < target(r, k) + nearBy && !isHeld(r, k)) {
                                pr->held[r].push_back(k);
                                learned = true;
                            }
                        }
                    }
                }
                if(!better && !learned) reachBy /= 2;
            }
            if(!better) break;
            // As near as it can be, but it can't keep them all: it can't.
            if(!feasible && worstOf(base) >= worst - close) break;
        }
        if(worstOf(base) > close) break;
    }
    relax = false;
    pr->worst = worstOf(base);
    pr->cleared = pr->worst <= close;
    if(!pr->cleared) {
        // What's still broken: in which moves, of the rules; at which poses,
        // of what's hard; and which pins, at theirs.
        auto add = [](std::vector<int> *list, int i) {
            if(std::find(list->begin(), list->end(), i) == list->end()) list->push_back(i);
        };
        for(size_t r = 0; r < nr; r++) {
            for(int k = 0; k <= lastK; k++) {
                if(!(target(r, k) - base.margin[r][k] <= close)) {
                    int move;
                    double u;
                    StepAt(g, k, &move, &u);
                    add(&pr->brokenMoves, move);
                }
            }
        }
        for(size_t i = 0; i < pr->hard.size(); i++) {
            if(!(fabs(base.value[i][pr->hard[i].pose * steps] - pr->hard[i].at) <= close)) {
                add(&pr->brokenPoses, pr->hard[i].pose);
            }
        }
        for(const PoseReshape::PinRow &row : pr->pinRows) {
            if(PinOffOf(row, base, row.pose * steps) <= close) continue;
            add(&pr->brokenPoses, row.pose);
            add(&pr->brokenPins, row.pin);
        }
        return false;
    }

    // Then, kept, as little changed as it can be: each step by its own way
    // out again, from the start, so long as it's still kept, and less. If
    // that's not kept, what it came near breaking, held too; or with nothing
    // more to hold, going less far.
    for(int round = 0; round < MOST_ROUNDS && !late(); round++) {
        pr->rounds++;
        std::vector<Walked> more;
        std::vector<double> by;
        if(!Slopes(noWay, &more, &by)) break;
        std::vector<double> sofar(nv);
        for(size_t v = 0; v < nv; v++) sofar[v] = pr->now[v] - pr->from[v];
        bool less = false;
        double reachBy = 1;
        for(int attempt = 0; attempt < 6 && !less; attempt++) {
            LeastChange::Result found = Least(more, by, noWay, 1, reachBy);
            if(found.x.size() != nv) break;
            if(Cost(found.x) >= Cost(sofar) * (1 - 1e-9)) break;
            std::vector<double> to(nv);
            for(size_t v = 0; v < nv; v++) to[v] = pr->from[v] + found.x[v];
            Walked w;
            pr->walks++;
            if(!WalkWith(*pr, to, {}, 0, noWay, &w)) {
                reachBy /= 2;
                continue;
            }
            if(worstOf(w) <= close) {
                base = std::move(w);
                pr->now = to;
                less = true;
                break;
            }
            bool learned = false;
            for(size_t r = 0; r < nr; r++) {
                for(int k = 0; k <= lastK; k++) {
                    if(w.margin[r][k] < target(r, k) + nearBy && !isHeld(r, k)) {
                        pr->held[r].push_back(k);
                        learned = true;
                    }
                }
            }
            if(!learned) reachBy /= 2;
        }
        if(!less) break;
    }
    pr->worst = worstOf(base);
    return true;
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
    // And at a pose between moves driven otherwise, what only the move to it
    // goes to, as the pose now is in the move from it.
    for(int k : changed) {
        std::vector<PoseOverride> arriving;
        if(!PoseAsLeft(pr.group, k, {}, &arriving)) continue;
        g = SK.GetGroup(pr.group);
        for(const PoseOverride &a : arriving) {
            Constraint *c = SK.GetConstraint(a.c);
            for(int q : g->PoseLinked(k)) c->poseValue[q] = a.value;
        }
    }
    poseWalk.dirty = true;
    MarkGroupDirty(pr.group);
    if(!teach || changed.empty()) return;
    double s = g->poseS;
    std::sort(changed.begin(), changed.end());
    for(int k : changed) {
        if(!MovePoseTo(pr.group, k)) continue;
        // What the moves go from or to there is as it was, or as found,
        // exactly, not as measured again; the rest, as it now measures.
        std::vector<std::pair<hConstraint, double>> exact;
        g = SK.GetGroup(pr.group);
        int n = g->PoseCount();
        for(const Constraint &c : SK.constraint) {
            if(c.group != pr.group || !c.HasAllPoses()) continue;
            bool used = false;
            for(int move : { k - 1, k }) {
                if(move < 0 || move > n - 2) continue;
                for(double u : { 0.0, 1.0 }) used = used || ShareOf(g, c, move, u, k) != 0;
            }
            if(used) exact.push_back({ c.h, c.poseValue[k] });
        }
        RecordPose(pr.group, k);
        g = SK.GetGroup(pr.group);
        for(const auto &e : exact) {
            Constraint *c = SK.GetConstraint(e.first);
            for(int q : g->PoseLinked(k)) c->poseValue[q] = e.second;
        }
    }
    MovePoseTo(pr.group, s);
}

std::vector<int> SolveSpaceUI::BlendsBreakingProds(hGroup hg) {
    std::vector<int> at;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || !g->PosesMove()) return at;
    UpdatePoseWalk();
    g = SK.GetGroup(hg);
    for(int i = 1; i + 1 < g->PoseCount() && i < (int)poseBlendsSolved.size(); i++) {
        for(hConstraint hc : poseBlendsSolved[i].broken) {
            Constraint *c = SK.constraint.FindByIdNoOops(hc);
            if(c && c->reshapesPoses) {
                at.push_back(i);
                break;
            }
        }
    }
    return at;
}

int SolveSpaceUI::FlipThatLetsProdsClear(hGroup hg, const std::vector<hConstraint> *focus) {
    // So many tried at most, since each is walked.
    const size_t MOST_TRIED = 6;
    std::string why;
    // Of the flips that the group can make about what's fixed where it is.
    std::vector<hEntity> fixed;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && c.type == Constraint::Type::WHERE_DRAGGED) fixed.push_back(c.ptA);
    }
    if(hg != GW.activeGroup || !FindBranchFlips(fixed, &why)) return -1;
    size_t count = min(branchFlips.flips.size(), MOST_TRIED);
    auto found = branchFlips;
    std::unique_ptr<UndoStack> trial(new UndoStack());
    *trial = {};
    int lets = -1;
    for(size_t i = 0; i < count && lets < 0; i++) {
        PushFromCurrentOnto(trial.get());
        branchFlips = found;
        std::string said;
        if(MakeBranchFlipAt(i, /*remember=*/false, &why, &said)) {
            PoseReshape pr;
            if(StartPoseReshape(hg, &pr, focus) && StepPoseReshape(&pr)) lets = (int)i;
        }
        PopOntoCurrentFrom(trial.get());
    }
    UndoClearStack(trial.get());
    branchFlips = found;
    return lets;
}

// Of the soft values changed, by pose: as "B: c007 +12.1°, c008 -3.2°".
std::string SolveSpaceUI::DescribePoseReshape(const PoseReshape &pr) {
    Group *g = SK.group.FindByIdNoOops(pr.group);
    if(!g || pr.now.size() != pr.soft.size()) return "";
    std::string said;
    for(int k = 0; k < g->PoseCount(); k++) {
        std::string at;
        for(size_t v = 0; v < pr.soft.size(); v++) {
            double d = pr.now[v] - pr.from[v];
            if(pr.soft[v].pose != k || fabs(d) < 1e-9 * max(1.0, fabs(pr.from[v]))) continue;
            Constraint *c = SK.constraint.FindByIdNoOops(pr.soft[v].c);
            if(!c) continue;
            std::string by = (c->type == Constraint::Type::ANGLE)
                                 ? SS.DegreeToString(fabs(d)) + "°"
                                 : c->ValueIsDistance() ? SS.MmToString(fabs(d), true)
                                                        : ssprintf("%.3f", fabs(d));
            at += ssprintf("%s%s %s%s", at.empty() ? "" : ", ", c->Name().c_str(),
                           (d < 0) ? "-" : "+", by.c_str());
        }
        if(at.empty()) continue;
        said += ssprintf("%s%s: %s", said.empty() ? "" : "; ", g->PoseTitle(k).c_str(),
                         at.c_str());
    }
    return said;
}

bool SolveSpaceUI::PushProdsClear(hGroup hg, const std::vector<hConstraint> *focus) {
    prodBlocked = {};
    prodPushed.clear();
    SayProdResult();
    PoseReshape pr;
    if(!StartPoseReshape(hg, &pr, focus)) return false;
    if(!StepPoseReshape(&pr)) {
        ProdBlockedBy(pr);
        return false;
    }
    if(pr.now != pr.from) {
        UndoRemember();
        prodPushed = DescribePoseReshape(pr);
        ApplyPoseReshape(pr, /*teach=*/true);
        SayProdResult();
    }
    return true;
}

// A value typed: if it's of a prod, its margin, or of what it's kept from, as
// where a post is, and that leaves a prod broken along the moves, the poses
// pushed to keep it, once, as a drag would; undone apart from the typing.
void SolveSpaceUI::PushProdsAfterEdit(hConstraint edited) {
    Constraint *c = SK.constraint.FindByIdNoOops(edited);
    if(!c) return;
    hGroup hg = c->group;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg != GW.activeGroup || !g->PosesMove()) return;
    // The prods it concerns: it, or those that what it places is of.
    std::vector<hConstraint> concerned;
    if(c->IsOverlapRule() && c->reshapesPoses) {
        concerned.push_back(c->h);
    } else {
        std::vector<hEntity> of;
        for(hEntity he : { c->ptA, c->ptB, c->entityA, c->entityB, c->entityC, c->entityD }) {
            if(he.v) of.push_back(he);
        }
        if(!of.empty()) concerned = ProdsWith(hg, of);
    }
    if(concerned.empty()) return;
    GenerateAll();
    UpdatePoseWalk();
    bool broken = false;
    for(const std::vector<hConstraint> &past : poseWalk.pastLimits) {
        for(hConstraint hc : past) {
            broken = broken || std::find(concerned.begin(), concerned.end(), hc) != concerned.end();
        }
    }
    if(broken) PushProdsClear(hg, &concerned);
}

std::vector<hConstraint> SolveSpaceUI::ProdsWith(hGroup hg, const std::vector<hEntity> &dragged) {
    std::vector<hConstraint> prods;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !c.IsOverlapRule() || !c.reshapesPoses) continue;
        bool with = false;
        for(hEntity he : dragged) {
            for(bool second : { false, true }) {
                // Of an obstacle's, only the obstacle: everything that moves
                // is moved by the poses, not dragged.
                if(c.IsObstacleRule() && !second) continue;
                with = with || OverlapSideHas(c, second, he);
            }
        }
        if(with) prods.push_back(c.h);
    }
    return prods;
}

bool SolveSpaceUI::DraggedIsProd(hGroup hg, const std::vector<hEntity> &dragged) {
    return !ProdsWith(hg, dragged).empty();
}

// As a drag begins, of a prod, where the poses are, and everything else. The
// prods dragged must be kept; the rest, as other rules, no worse.
void SolveSpaceUI::StartProdDrag(const std::vector<hEntity> &dragged) {
    prodDrag = {};
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    if(!g || !g->PosesMove()) return;
    std::vector<hConstraint> prods = ProdsWith(g->h, dragged);
    if(prods.empty()) return;
    prodBlocked = {};
    prodPushed.clear();
    SayProdResult();
    if(!StartPoseReshape(g->h, &prodDrag.pr, &prods)) return;
    prodDrag.active = true;
    prodDrag.cleared = true;
    prodDrag.budget = 30;
    prodDrag.goodPr = prodDrag.pr;
    for(const Param &p : SK.param) prodDrag.good.push_back(p.val);
}

// At each step of the drag, as it's been solved there: from the poses as at
// the last step, in no more than so long, so that the drag goes on as it
// should; and if they can't be found to keep the prods, the prod back where
// they last could. Out of time, as far as it got, to go on from at the next.
void SolveSpaceUI::StepProdDrag() {
    auto &d = prodDrag;
    if(!d.active || d.stepping) return;
    GraphicsWindow::Pending op = GW.pending.operation;
    if(op != GraphicsWindow::Pending::DRAGGING_POINTS &&
       op != GraphicsWindow::Pending::DRAGGING_RADIUS) return;
    Group *g = SK.group.FindByIdNoOops(d.pr.group);
    if(!g || !g->PosesMove()) return;
    d.stepping = true;
    PoseReshape trial = d.pr;
    trial.budget = d.budget;
    bool cleared = StepPoseReshape(&trial);
    if(cleared || trial.late) {
        trial.budget = 0;
        d.pr = trial;
        d.cleared = cleared;
        ApplyPoseReshape(d.pr, /*teach=*/false);
        GenerateAll(Generate::DIRTY);
        if(cleared) {
            d.good.clear();
            for(const Param &p : SK.param) d.good.push_back(p.val);
            d.goodPr = d.pr;
            prodBlocked = {};
            SayProdResult();
        }
    } else {
        ProdBlockedBy(trial);
        if(d.good.size() == (size_t)SK.param.n) {
            size_t i = 0;
            for(Param &p : SK.param) p.val = d.good[i++];
            MarkGroupDirty(d.pr.group);
            GenerateAll(Generate::DIRTY);
        }
    }
    d.stepping = false;
}

// The soft values as found put in the poses, and the poses changed taught
// again; from the values as they were at the start, since the steps of a
// drag have put them in already, and so nothing would be seen to change.
static void TeachFromStart(const PoseReshape &pr) {
    PoseReshape start = pr;
    start.now = start.from;
    SS.ApplyPoseReshape(start, /*teach=*/false);
    SS.ApplyPoseReshape(pr, /*teach=*/true);
}

// Let go: the poses as found taught again, which the drag's undo, remembered
// as it began, takes back with it. Left part way, out of time, found all the
// way where it's left; or if the prods can't be kept there, everything back
// where they last were, as a pin's drag is.
void SolveSpaceUI::EndProdDrag() {
    auto &d = prodDrag;
    if(!d.active) return;
    PoseReshape pr = d.pr;
    if(!d.cleared) {
        pr.budget = 0;
        if(StepPoseReshape(&pr)) {
            ApplyPoseReshape(pr, /*teach=*/false);
        } else {
            ProdBlockedBy(pr);
            if(d.good.size() == (size_t)SK.param.n) {
                size_t i = 0;
                for(Param &p : SK.param) p.val = d.good[i++];
            }
            pr = d.goodPr;
            ApplyPoseReshape(pr, /*teach=*/false);
        }
        MarkGroupDirty(pr.group);
    }
    d = {};
    if(pr.now != pr.from) {
        prodPushed = DescribePoseReshape(pr);
        TeachFromStart(pr);
    }
    SayProdResult();
    ScheduleShowTW();
}

// A pin dragged: from where everything is as it begins, its pose reshaped to
// keep it, and the other pins, exactly; and every rule, prods too, no worse.
// Remembered for undo once, as it begins, which takes back the poses too.
bool SolveSpaceUI::StartPinDrag(int pin) {
    pinDrag = {};
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    if(!g || !g->PosesMove() || pin < 0 || pin >= (int)g->posePins.size()) return false;
    if(g->PoseIndexOfId(g->posePins[pin].poseId) < 0) return false;
    prodBlocked = {};
    prodPushed.clear();
    SayProdResult();
    std::vector<hConstraint> none;
    PoseReshape pr;
    if(!StartPoseReshape(g->h, &pr, &none)) return false;
    UndoRemember();
    g = SK.GetGroup(pr.group);
    auto &d = pinDrag;
    d.active = true;
    d.pin = pin;
    d.budget = 30;
    d.pr = pr;
    d.good = pr;
    d.held = g->posePins[pin].at;
    return true;
}

// At each step of the drag, the pin's target where it's dragged to; and from
// the poses as at the last step, in no more than so long, as for a prod, the
// poses reshaped to hold it there. If they can't be, the target back where
// they last held it, so that the pin stops, as a prod does; out of time, as
// far as it got, to go on from at the next.
void SolveSpaceUI::PinDragTo(Vector at) {
    auto &d = pinDrag;
    if(!d.active || d.stepping) return;
    Group *g = SK.group.FindByIdNoOops(d.pr.group);
    if(!g || !g->PosesMove() || d.pin >= (int)g->posePins.size()) return;
    d.stepping = true;
    g->posePins[d.pin].at = at;
    PoseReshape trial = d.pr;
    MakePinRows(g, &trial);
    trial.budget = d.budget;
    bool cleared = StepPoseReshape(&trial);
    if(cleared || trial.late) {
        trial.budget = 0;
        d.pr = trial;
        d.cleared = cleared;
        ApplyPoseReshape(d.pr, /*teach=*/false);
        GenerateAll(Generate::DIRTY);
        if(cleared) {
            d.held = at;
            d.good = d.pr;
            prodBlocked = {};
            SayProdResult();
        }
    } else {
        ProdBlockedBy(trial);
        g = SK.GetGroup(d.pr.group);
        g->posePins[d.pin].at = d.held;
        MakePinRows(g, &d.pr);
    }
    d.stepping = false;
    GW.Invalidate();
}

// Let go: the poses as found taught again, as for a prod. Left part way, out
// of time, found all the way where it's left; or if it can't be held there,
// back where it last was.
void SolveSpaceUI::EndPinDrag() {
    auto &d = pinDrag;
    if(!d.active) return;
    Group *g = SK.group.FindByIdNoOops(d.pr.group);
    PoseReshape pr = d.pr;
    if(g && !d.cleared && d.pin < (int)g->posePins.size()) {
        MakePinRows(g, &pr);
        pr.budget = 0;
        if(!StepPoseReshape(&pr)) {
            ProdBlockedBy(pr);
            g = SK.GetGroup(d.pr.group);
            g->posePins[d.pin].at = d.held;
            pr = d.good;
        }
    }
    d = {};
    if(pr.now != pr.from) prodPushed = DescribePoseReshape(pr);
    TeachFromStart(pr);
    SayProdResult();
    ScheduleShowTW();
}

// Of what was found broken last, the poses at the ends of the moves where it
// is, and where what's hard is off, or a pin: of those, the ones locked, or
// with nothing soft, or pins, or what's locked against drags there; and the
// pins; as said, each pose with why.
void SolveSpaceUI::ProdBlockedBy(const PoseReshape &pr) {
    prodBlocked = {};
    prodPushed.clear();
    SayProdResult();
    Group *g = SK.group.FindByIdNoOops(pr.group);
    if(!g) return;
    prodBlocked.group = pr.group;
    int n = g->PoseCount();
    std::vector<int> ends;
    auto add = [&](int i) {
        if(i < 0 || i >= n) return;
        int root = g->PoseRoot(i);
        if(std::find(ends.begin(), ends.end(), root) == ends.end()) ends.push_back(root);
    };
    for(int move : pr.brokenMoves) {
        add(move);
        add(move + 1);
    }
    for(int pose : pr.brokenPoses) add(pose);
    std::sort(ends.begin(), ends.end());
    std::string said;
    for(int pose : ends) {
        bool locked = g->PoseLocked(pose), soft = false;
        for(const PoseReshape::Soft &s : pr.soft) soft = soft || s.pose == pose;
        std::vector<int> pins;
        for(const PoseReshape::PinRow &row : pr.pinRows) {
            if(row.pose != pose || std::find(pins.begin(), pins.end(), row.pin) != pins.end()) {
                continue;
            }
            pins.push_back(row.pin);
        }
        // What's locked against drags, and so against prods, that would be
        // soft there but for that; or with no value at each pose, as a plain
        // angle, kept there only for it, the pose not locked. By name, as a
        // pin is.
        std::vector<std::string> kept;
        for(const Constraint &c : SK.constraint) {
            if(c.group != pr.group || !c.LockedAgainstProds()) continue;
            bool held = false;
            if(c.HasAllPoses()) {
                Constraint unlocked = c;
                unlocked.poseLocked = 0;
                held = unlocked.SoftAtPose(pose);
            } else if(!locked) {
                for(const PoseReshape::Hard &h : pr.hard) {
                    held = held || (h.c.v == c.h.v && h.pose == pose);
                }
            }
            if(held) kept.push_back(c.DescriptionString());
        }
        if(!locked && soft && pins.empty() && kept.empty()) continue;
        prodBlocked.poses.push_back(pose);
        std::string why = locked ? "locked" : !soft ? "nothing soft" : "";
        std::string names;
        for(int i : pins) {
            prodBlocked.pins.push_back(i);
            if(i < (int)g->posePins.size()) {
                names += (names.empty() ? "" : ", ") + PosePinName(g->posePins[i]);
            }
        }
        if(!names.empty()) why += (why.empty() ? "pinned: " : "; pinned: ") + names;
        if(!kept.empty()) {
            why += why.empty() ? "" : "; ";
            why += (kept.size() == 1) ? "locked dimension: " : "locked dimensions: ";
            for(size_t i = 0; i < kept.size(); i++) why += (i ? ", " : "") + kept[i];
        }
        said += ssprintf("%s%s (%s)", said.empty() ? "" : ", ", g->PoseTitle(pose).c_str(),
                         why.c_str());
    }
    prodBlocked.said = said.empty() ? std::string("what's soft can't keep it") : "held by " + said;
    SayProdResult();
}

void SolveSpaceUI::SayProdResult() {
    std::string said;
    if(!prodBlocked.said.empty()) {
        said = "push stopped: " + prodBlocked.said;
    } else if(!prodPushed.empty()) {
        said = "pushed: " + prodPushed;
    }
    SetStatus("prod", said);
}

} // namespace SolveSpace
