//-----------------------------------------------------------------------------
// The moves between a group's poses in time. Each move, from rest to rest,
// takes the time typed for it, or else as little as the limits on the speeds
// and accelerations of its dimensions allow, with S going from pose to pose
// along a trapezoidal profile: speeding up evenly, then steady, then slowing
// down evenly, the same way; or along an S-curve, its acceleration going up
// and down evenly, so that it never jumps. Those driving the move all start
// and stop together, each in proportion; those free in it go as the sketch
// takes them,
// found by walking the move, and are kept to their limits too, if they have
// any, by taking longer. In a move with its time typed, how long it speeds up
// for can instead be found from the top speed or the acceleration wanted of
// one of those driving it. What the dimensions that drive any move do, all the
// way through all of the moves, can be sampled in time, and exported, as a
// table and as plots.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

// The fraction of a move's time that it speeds up for, and slows down for,
// unless given; and without a limit on acceleration, when timed by speed.
static const double DEFAULT_ACCEL = 0.25;

// What it measures now, as the sketch is, whatever it holds its value to; a
// joint angle counting its turns. So measured as if it held its own value,
// not one from its poses, or that of a joint angle that it follows.
double Constraint::MeasuredValue() const {
    if(IsJointAngle()) return JointAngleValue();
    Constraint c = *this;
    c.poseTaught = 0;
    c.jointLeader = {};
    c.ModifyToSatisfy();
    return c.valA;
}

// A profile for S, from 0 to 1 in time T: speeding up for ta to the top speed
// vmax, going steadily, then slowing down for ta at the end, the same way. A
// trapezoid speeds up evenly, the acceleration jumping to a where it starts
// and back where it stops; an S-curve goes to it and back evenly instead, for
// tj at each end of speeding up, a fraction of ta, so that the acceleration
// never jumps, only how fast it changes, the jerk, which is j. Speeding up the
// same either side of half way, it covers the same ground for the same top
// speed whatever the shape, so how long a move takes, and speeds up for, are
// as for the trapezoid; but it speeds up harder, at most, by 1 / (1 - r/2),
// for r of the time spent changing how hard, twice as hard for all of it.
// Or by one of the cam laws, each a shape of its own for all of the move, as
// below; then it speeds up for half of it, slows down for the rest, and vmax
// and a are the most it goes and speeds up.
struct Profile {
    double T, ta, vmax, a, tj, j;
    int    law;
};

// The cam laws, rest to rest: how far, f, as a fraction of the move, at u, as
// a fraction of its time; and how fast that changes with u, f1, and changes
// again, f2. Each the same either side of half way, turned about it.
static void LawAt(int law, double u, double *f, double *f1, double *f2) {
    u = max(0.0, min(1.0, u));
    bool second = (u > 0.5);
    if(second) u = 1 - u;
    switch(law) {
        case Group::LAW_CYCLOIDAL:
            *f = u - sin(2 * PI * u) / (2 * PI);
            *f1 = 1 - cos(2 * PI * u);
            *f2 = 2 * PI * sin(2 * PI * u);
            break;
        case Group::LAW_HARMONIC:
            *f = (1 - cos(PI * u)) / 2;
            *f1 = PI / 2 * sin(PI * u);
            *f2 = PI * PI / 2 * cos(PI * u);
            break;
        case Group::LAW_MODIFIED_SINE: {
            // A quarter of a fast sine of acceleration, then half of a slow
            // one, then the last quarter of the fast one.
            double k = 4 + PI;
            if(u <= 1.0 / 8) {
                *f = (PI * u - sin(4 * PI * u) / 4) / k;
                *f1 = PI * (1 - cos(4 * PI * u)) / k;
                *f2 = 4 * PI * PI * sin(4 * PI * u) / k;
            } else {
                double w = PI / 3 + 4 * PI * u / 3;
                *f = (2 + PI * u - 9 * sin(w) / 4) / k;
                *f1 = PI * (1 - 3 * cos(w)) / k;
                *f2 = 4 * PI * PI * sin(w) / k;
            }
            break;
        }
        case Group::LAW_MODIFIED_TRAPEZOID: {
            // Acceleration up as a sine for an eighth, steady for a quarter,
            // and down as a sine for an eighth.
            double A = 8 * PI / (PI + 2), w = 4 * PI;
            double v1 = A / w, p1 = A * (1 / (8 * w) - 1 / (w * w));
            double v2 = v1 + A / 4, p2 = p1 + v1 / 4 + A / 32;
            if(u <= 1.0 / 8) {
                *f = A * (u / w - sin(w * u) / (w * w));
                *f1 = A * (1 - cos(w * u)) / w;
                *f2 = A * sin(w * u);
            } else if(u <= 3.0 / 8) {
                double t = u - 1.0 / 8;
                *f = p1 + v1 * t + A * t * t / 2;
                *f1 = v1 + A * t;
                *f2 = A;
            } else {
                double t = u - 3.0 / 8;
                *f = p2 + v2 * t + A * (1 - cos(w * t)) / (w * w);
                *f1 = v2 + A * sin(w * t) / w;
                *f2 = A * cos(w * t);
            }
            break;
        }
        case Group::LAW_345:
            *f = u * u * u * (10 - 15 * u + 6 * u * u);
            *f1 = 30 * u * u * (1 - 2 * u + u * u);
            *f2 = 60 * u * (1 - 3 * u + 2 * u * u);
            break;
        case Group::LAW_4567:
            *f = u * u * u * u * (35 - 84 * u + 70 * u * u - 20 * u * u * u);
            *f1 = 140 * u * u * u * (1 - 3 * u + 3 * u * u - u * u * u);
            *f2 = 420 * u * u * (1 - 4 * u + 5 * u * u - 2 * u * u * u);
            break;
        default:
            *f = u;
            *f1 = 1;
            *f2 = 0;
            break;
    }
    if(second) {
        *f = 1 - *f;
        *f2 = -*f2;
    }
}
// The most that each law goes, and speeds up, over the move, as fractions of
// it per its time; found once, finely.
static void LawPeaks(int law, double *cv, double *ca) {
    static double v[Group::LAW_COUNT], a[Group::LAW_COUNT];
    static bool found[Group::LAW_COUNT];
    if(law <= 0 || law >= Group::LAW_COUNT) {
        *cv = 1;
        *ca = 0;
        return;
    }
    if(!found[law]) {
        const int N = 20000;
        for(int i = 0; i <= N; i++) {
            double f, f1, f2;
            LawAt(law, 0.5 * i / N, &f, &f1, &f2);
            v[law] = max(v[law], fabs(f1));
            a[law] = max(a[law], fabs(f2));
        }
        found[law] = true;
    }
    *cv = v[law];
    *ca = a[law];
}
const char *Group::PoseLawName(int law) {
    switch(law) {
        case LAW_CYCLOIDAL:          return "cycloidal";
        case LAW_HARMONIC:           return "harmonic";
        case LAW_MODIFIED_SINE:      return "modified sine";
        case LAW_MODIFIED_TRAPEZOID: return "modified trapezoid";
        case LAW_345:                return "3-4-5";
        case LAW_4567:               return "4-5-6-7";
        default:                     return "trapezoid";
    }
}

std::string Group::PoseShapeName(int to) const {
    int law = (to >= 0 && to < MAX_POSES) ? poseLaw[to] : 0;
    if(law > 0 && law < LAW_COUNT) return PoseLawName(law);
    double r = (to >= 0 && to < MAX_POSES) ? max(0.0, min(1.0, poseJerk[to])) : 0;
    if(r <= 0) return "trapezoid";
    if(r >= 1) return "S-curve";
    return ssprintf("S-curve %.2g", r);
}

static int LawOf(const Group *g, int to) {
    int law = g->poseLaw[to];
    return (law > 0 && law < Group::LAW_COUNT) ? law : Group::LAW_TRAPEZOID;
}
// How much harder an S-curve speeds up, at most, than the trapezoid does in
// the same time, spending r of the time it speeds up for changing how hard.
static double JerkFactor(double r) {
    return 1 / (1 - max(0.0, min(1.0, r)) / 2);
}
static Profile ProfileOf(double T, double ta, double r = 0, int law = 0) {
    Profile p;
    p.T = T;
    p.law = (law > 0 && law < Group::LAW_COUNT) ? law : Group::LAW_TRAPEZOID;
    if(p.law != Group::LAW_TRAPEZOID) {
        double cv, ca;
        LawPeaks(p.law, &cv, &ca);
        p.ta = T / 2;
        p.vmax = cv / T;
        p.a = ca / (T * T);
        p.tj = p.j = 0;
        return p;
    }
    p.ta = max(0.0, min(ta, T / 2));
    p.vmax = 1 / (T - p.ta);
    r = max(0.0, min(1.0, r));
    p.tj = r * p.ta / 2;
    p.a = (p.ta > 0) ? p.vmax / (p.ta - p.tj) : 0;
    p.j = (p.tj > 0) ? p.a / p.tj : 0;
    return p;
}
// The profile of a move, as it's timed.
static Profile ProfileOfMove(const SolveSpaceUI::PoseMoveTiming &m) {
    return ProfileOf(m.time, m.accel, m.jerk, m.law);
}
// Speeding up from rest, tau into it: how far, how fast, how hard.
static void SpeedingUp(const Profile &p, double tau, double *s, double *sd, double *sdd) {
    if(p.tj > 0 && tau < p.tj) {
        *sdd = p.j * tau;
        *sd = p.j * tau * tau / 2;
        *s = p.j * tau * tau * tau / 6;
    } else if(tau <= p.ta - p.tj) {
        double v1 = p.a * p.tj / 2, s1 = p.a * p.tj * p.tj / 6, u = tau - p.tj;
        *sdd = p.a;
        *sd = v1 + p.a * u;
        *s = s1 + v1 * u + p.a * u * u / 2;
    } else {
        // As it would slow to rest at ta from the top speed, the other way.
        double u = p.ta - tau;
        *sdd = p.j * u;
        *sd = p.vmax - p.j * u * u / 2;
        *s = p.vmax * p.ta / 2 - (p.vmax * u - p.j * u * u * u / 6);
    }
}
static void ProfileAt(const Profile &p, double tau, double *s, double *sd, double *sdd) {
    tau = max(0.0, min(p.T, tau));
    if(p.law != Group::LAW_TRAPEZOID) {
        double f1, f2;
        LawAt(p.law, (p.T > 0) ? tau / p.T : 0, s, &f1, &f2);
        *sd = (p.T > 0) ? f1 / p.T : 0;
        *sdd = (p.T > 0) ? f2 / (p.T * p.T) : 0;
        return;
    }
    if(tau < p.ta) {
        SpeedingUp(p, tau, s, sd, sdd);
    } else if(tau <= p.T - p.ta) {
        *s = p.vmax * p.ta / 2 + p.vmax * (tau - p.ta);
        *sd = p.vmax;
        *sdd = 0;
    } else {
        SpeedingUp(p, p.T - tau, s, sd, sdd);
        *s = 1 - *s;
        *sdd = -*sdd;
    }
}
// The time at which S is at s; found, where it speeds up or slows down, by
// halving the time either side, as S only goes on.
static double ProfileTimeAtS(const Profile &p, double s) {
    s = max(0.0, min(1.0, s));
    // By a law, all the way.
    if(p.law != Group::LAW_TRAPEZOID) {
        double lo = 0, hi = p.T;
        for(int i = 0; i < 60; i++) {
            double mid = (lo + hi) / 2, at, sd, sdd;
            ProfileAt(p, mid, &at, &sd, &sdd);
            if(at < s) lo = mid; else hi = mid;
        }
        return (lo + hi) / 2;
    }
    double sa = p.vmax * p.ta / 2;
    if(p.ta > 0 && (s < sa || s > 1 - sa)) {
        double lo = (s < sa) ? 0 : p.T - p.ta, hi = (s < sa) ? p.ta : p.T;
        for(int i = 0; i < 60; i++) {
            double mid = (lo + hi) / 2, at, sd, sdd;
            ProfileAt(p, mid, &at, &sd, &sdd);
            if(at < s) lo = mid; else hi = mid;
        }
        return (lo + hi) / 2;
    }
    return p.ta + (s - sa) / p.vmax;
}
// How fast S goes where it's at s, and speeds up there.
static void ProfileAtS(const Profile &p, double s, double *sd, double *sdd) {
    double at;
    ProfileAt(p, ProfileTimeAtS(p, s), &at, sd, sdd);
}

// Alphanumerically, as people count: JT2 before JT10, and whatever the case.
static bool NaturalLess(const std::string &a, const std::string &b) {
    size_t i = 0, j = 0;
    while(i < a.size() && j < b.size()) {
        if(isdigit((unsigned char)a[i]) && isdigit((unsigned char)b[j])) {
            size_t ie = i, je = j;
            while(ie < a.size() && isdigit((unsigned char)a[ie])) ie++;
            while(je < b.size() && isdigit((unsigned char)b[je])) je++;
            std::string na = a.substr(i, ie - i), nb = b.substr(j, je - j);
            na.erase(0, std::min(na.find_first_not_of('0'), na.size() - 1));
            nb.erase(0, std::min(nb.find_first_not_of('0'), nb.size() - 1));
            if(na.size() != nb.size()) return na.size() < nb.size();
            if(na != nb) return na < nb;
            i = ie;
            j = je;
        } else {
            int ca = tolower((unsigned char)a[i]), cb = tolower((unsigned char)b[j]);
            if(ca != cb) return ca < cb;
            i++;
            j++;
        }
    }
    return (a.size() - i) < (b.size() - j);
}

// The dimensions that drive any of the group's moves, and those watched: those
// with aliases first, alphanumerically, then the rest, as they were made. Everything
// listed by them is in this order: the motion window's tables and plots, and
// what's exported.
static std::vector<hConstraint> CapturedAsMade(hGroup hg);
std::vector<hConstraint> SolveSpaceUI::PoseCapturedDimensions(hGroup hg) {
    std::vector<hConstraint> dims = CapturedAsMade(hg);
    std::stable_sort(dims.begin(), dims.end(), [](hConstraint a, hConstraint b) {
        const std::string &aa = SK.GetConstraint(a)->alias, &ba = SK.GetConstraint(b)->alias;
        if(aa.empty() || ba.empty()) return !aa.empty() && ba.empty();
        return NaturalLess(aa, ba);
    });
    return dims;
}

static std::vector<hConstraint> CapturedAsMade(hGroup hg) {
    std::vector<hConstraint> dims;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || g->PoseCount() < 2) return dims;
    int n = g->PoseCount();
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        // And those watched, though they drive none.
        bool any = c.watched && c.CanBeWatched();
        for(int to = 1; to < n && !any && c.HasAllPoses(); to++) {
            any = (c.TimedStateIn(to) == Constraint::POSE_DRIVES);
        }
        if(any) dims.push_back(c.h);
    }
    return dims;
}

// The points of the group that two or more of those dimensions place, as x
// and y place the tip of an arm, each of which goes along a path of its own,
// at a speed of its own; and which of them place each.
std::vector<hEntity> SolveSpaceUI::PoseCapturedPoints(hGroup hg,
                                                      const std::vector<hConstraint> &dims,
                                                      std::vector<std::vector<hConstraint>> *placedBy) {
    std::vector<hEntity> points;
    std::vector<std::vector<hConstraint>> by;
    for(hConstraint hc : dims) {
        Constraint *c = SK.constraint.FindByIdNoOops(hc);
        if(!c) continue;
        std::vector<hEntity> of;
        switch(c->type) {
            case Constraint::Type::PT_PT_DISTANCE:
            case Constraint::Type::PROJ_PT_DISTANCE:
                of = { c->ptA, c->ptB };
                break;
            case Constraint::Type::PT_PLANE_DISTANCE:
            case Constraint::Type::PT_LINE_DISTANCE:
            case Constraint::Type::PT_FACE_DISTANCE:
                of = { c->ptA };
                break;
            default:
                break;
        }
        for(hEntity he : of) {
            Entity *e = SK.entity.FindByIdNoOops(he);
            if(!e || !e->IsPoint() || e->group != hg) continue;
            auto at = std::find(points.begin(), points.end(), he);
            if(at == points.end()) {
                points.push_back(he);
                by.push_back({ hc });
            } else {
                by[at - points.begin()].push_back(hc);
            }
        }
    }
    std::vector<hEntity> placed;
    if(placedBy) placedBy->clear();
    for(size_t i = 0; i < points.size(); i++) {
        if(by[i].size() < 2) continue;
        placed.push_back(points[i]);
        if(placedBy) placedBy->push_back(by[i]);
    }
    // And those of the group followed by choice, which nothing may place.
    Group *g = SK.group.FindByIdNoOops(hg);
    for(int i = 0; g && i < Group::MAX_POINT_MOTIONS; i++) {
        const Group::PointMotion &pm = g->pointMotion[i];
        if(!pm.point.v || !pm.follow) continue;
        Entity *e = SK.entity.FindByIdNoOops(pm.point);
        if(!e || !e->IsPoint() || e->group != hg) continue;
        if(std::find(placed.begin(), placed.end(), pm.point) != placed.end()) continue;
        placed.push_back(pm.point);
        if(placedBy) placedBy->push_back({});
    }
    return placed;
}

// Such a point, by the dimensions that place it, if any; or else by which of
// the points of its request, or group, it is.
std::string SolveSpaceUI::PosePointName(hEntity he, const std::vector<hConstraint> &placedBy) {
    if(placedBy.empty()) {
        if(he.isFromRequest()) {
            return ssprintf("point %d of r%03x", (int)(he.v & 0xffff), he.request().v);
        }
        // Of its own group, which a handle past the first 0xffff of a group's
        // doesn't say.
        Entity *e = SK.entity.FindByIdNoOops(he);
        hGroup hg = e ? e->group : he.group();
        return ssprintf("point %d of g%03x", (int)(he.v - hg.entity(0).v), hg.v);
    }
    std::string name = "point ";
    for(size_t i = 0; i < placedBy.size(); i++) {
        name += ssprintf("%s%s", (i > 0) ? "+" : "", Constraint::NameOf(placedBy[i]).c_str());
    }
    return name;
}

// A point's slot, for following it, and for limits on it.
const Group::PointMotion *Group::PointMotionOf(hEntity he) const {
    for(const PointMotion &pm : pointMotion) {
        if(he.v && pm.point == he) return &pm;
    }
    return NULL;
}
Group::PointMotion *Group::AddPointMotion(hEntity he) {
    for(PointMotion &pm : pointMotion) {
        if(pm.point == he) return &pm;
    }
    for(PointMotion &pm : pointMotion) {
        if(pm.point.v) continue;
        pm = {};
        pm.point = he;
        return &pm;
    }
    return NULL;
}
// Emptying those neither followed nor limited.
void Group::TidyPointMotions() {
    for(PointMotion &pm : pointMotion) {
        if(pm.point.v && !pm.follow && pm.maxSpeed <= 0 && pm.maxAccel <= 0) pm = {};
    }
}

static bool Finite(Vector v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// How fast a point goes along S, and how fast that changes, at each step of
// move k, from where it is at the steps either side, as for a dimension free
// in the move; not finite where it couldn't be solved.
struct PointRates {
    std::vector<Vector> d1, d2;
};
static PointRates RatesAlong(const std::vector<Vector> &y, int k, int steps) {
    PointRates r;
    const double h = 1.0 / steps;
    r.d1.assign(steps + 1, Vector::From(NAN, NAN, NAN));
    r.d2.assign(steps + 1, Vector::From(NAN, NAN, NAN));
    for(int j = 0; j <= steps; j++) {
        int at = k * steps + j,
            lo = max(k * steps, at - 1), hi = min((k + 1) * steps, at + 1);
        if(hi >= (int)y.size() || !Finite(y[lo]) || !Finite(y[at]) || !Finite(y[hi])) continue;
        r.d1[j] = y[hi].Minus(y[lo]).ScaledBy(1.0 / ((hi - lo) * h));
        r.d2[j] = (lo < at && at < hi)
                      ? y[hi].Minus(y[at].ScaledBy(2)).Plus(y[lo]).ScaledBy(1.0 / (h * h))
                      : Vector::From(0, 0, 0);
    }
    return r;
}
// The most that it goes, and speeds up, in whatever direction, over the move
// with that profile.
static void PointPeaks(const PointRates &r, const Profile &p, double *pv, double *pa) {
    *pv = *pa = 0;
    int steps = (int)r.d1.size() - 1;
    for(int j = 0; j <= steps; j++) {
        if(!Finite(r.d1[j])) continue;
        double sd, sdd;
        ProfileAtS(p, (double)j / steps, &sd, &sdd);
        *pv = max(*pv, r.d1[j].ScaledBy(sd).Magnitude());
        *pa = max(*pa, r.d2[j].ScaledBy(sd * sd).Plus(r.d1[j].ScaledBy(sdd)).Magnitude());
    }
}
// And the most it goes along S; for a straight line, how far it goes.
static double MostAlong(const PointRates &r) {
    double most = 0;
    for(const Vector &v : r.d1) {
        if(Finite(v)) most = max(most, v.Magnitude());
    }
    return most;
}

// Time the moves, and find the peaks of the dimensions that drive any, from
// their values at each of the steps of the walk along the moves, which has
// just been done: the steps of each move, and each dimension's values at
// each step from the first pose to the last; and of the points that they
// place, from where each is at each step.
void SolveSpaceUI::UpdatePoseTiming(hGroup hg, int steps,
                                    const std::vector<std::vector<double>> &values,
                                    const std::vector<std::vector<Vector>> &pointValues) {
    poseTiming.group = hg;
    poseTiming.moves.clear();
    poseTiming.dims = PoseCapturedDimensions(hg);
    poseTiming.peakSpeed.assign(poseTiming.dims.size(), 0);
    poseTiming.peakAccel.assign(poseTiming.dims.size(), 0);
    poseTiming.steps = steps;
    poseTiming.values = values;
    poseTiming.points = PoseCapturedPoints(hg, poseTiming.dims, &poseTiming.pointDims);
    poseTiming.pointPeakSpeed.assign(poseTiming.points.size(), 0);
    poseTiming.pointPeakAccel.assign(poseTiming.points.size(), 0);
    poseTiming.pointValues = pointValues;
    Group *g = SK.GetGroup(hg);
    int n = g->PoseCount();
    const double h = 1.0 / steps;
    size_t points = min(poseTiming.points.size(), pointValues.size());

    for(int k = 0; k + 1 < n; k++) {
        int to = k + 1;
        PoseMoveTiming m = {};
        // How the points go along it, and the limits on them, if any.
        std::vector<PointRates> rates(points);
        std::vector<const Group::PointMotion *> motion(points, NULL);
        for(size_t i = 0; i < points; i++) {
            rates[i] = RatesAlong(pointValues[i], k, steps);
            motion[i] = g->PointMotionOf(poseTiming.points[i]);
        }
        // Those driving it limit it in proportion to how far each goes: as a
        // fraction of the move, to V of it per second, and A per second per
        // second. And the points with limits, as if each drove it as far as it
        // goes along it at the most; which, in a straight line, it does.
        double V = INFINITY, A = INFINITY;
        hConstraint byV = {}, byA = {};
        hEntity byVPoint = {}, byAPoint = {};
        for(hConstraint hc : poseTiming.dims) {
            Constraint *c = SK.GetConstraint(hc);
            if(c->TimedStateIn(to) != Constraint::POSE_DRIVES) continue;
            double d = fabs(c->poseValue[to] - c->poseValue[k]);
            if(d < 1e-12) continue;
            if(c->maxSpeed > 0 && c->maxSpeed / d < V) {
                V = c->maxSpeed / d;
                byV = hc;
            }
            if(c->maxAccel > 0 && c->maxAccel / d < A) {
                A = c->maxAccel / d;
                byA = hc;
            }
        }
        for(size_t i = 0; i < points; i++) {
            const Group::PointMotion *pm = motion[i];
            double d = MostAlong(rates[i]);
            if(!pm || d < 1e-12) continue;
            if(pm->maxSpeed > 0 && pm->maxSpeed / d < V) {
                V = pm->maxSpeed / d;
                byV = {};
                byVPoint = poseTiming.points[i];
            }
            if(pm->maxAccel > 0 && pm->maxAccel / d < A) {
                A = pm->maxAccel / d;
                byA = {};
                byAPoint = poseTiming.points[i];
            }
        }
        // As an S-curve, if it is one, which speeds up harder at most than
        // the trapezoid in the same time, so as if limited by less.
        m.law = LawOf(g, to);
        m.jerk = (m.law == Group::LAW_TRAPEZOID) ? max(0.0, min(1.0, g->poseJerk[to])) : 0;
        A /= JerkFactor(m.jerk);
        bool typed = (g->poseTime[to] > 0);
        if(m.law != Group::LAW_TRAPEZOID) {
            // By a law, which goes at most cv of the move per its time, and
            // speeds up at most ca per its time squared: as quick as both
            // allow, speeding up for half of it and slowing down for the rest.
            double cv, ca;
            LawPeaks(m.law, &cv, &ca);
            double bySpeed = std::isfinite(V) ? cv / V : 0,
                   byAccel = std::isfinite(A) ? sqrt(ca / A) : 0;
            if(typed) {
                m.time = g->poseTime[to];
                m.why = MOVE_TIME_TYPED;
            } else if(bySpeed <= 0 && byAccel <= 0) {
                m.time = 1;
                m.why = MOVE_TIME_DEFAULT;
            } else if(bySpeed >= byAccel) {
                m.time = bySpeed;
                m.why = MOVE_TIME_SPEED;
                m.limitedBy = byV;
                m.limitedByPoint = byVPoint;
            } else {
                m.time = byAccel;
                m.why = MOVE_TIME_ACCEL;
                m.limitedBy = byA;
                m.limitedByPoint = byAPoint;
            }
            m.accel = m.time / 2;
        } else if(typed) {
            m.time = g->poseTime[to];
            double f = (g->poseAccel[to] > 0) ? g->poseAccel[to] : DEFAULT_ACCEL;
            m.accel = min(0.5, f) * m.time;
            m.why = MOVE_TIME_TYPED;
        } else if(std::isfinite(V) && std::isfinite(A)) {
            // As fast as they allow: at top speed for a while, unless it's
            // reached only at half way, or not at all.
            if(V * V / A >= 1) {
                m.accel = 1 / sqrt(A);
                m.time = 2 * m.accel;
                m.why = MOVE_TIME_ACCEL;
                m.limitedBy = byA;
                m.limitedByPoint = byAPoint;
            } else {
                m.accel = V / A;
                m.time = 1 / V + V / A;
                m.why = MOVE_TIME_SPEED;
                m.limitedBy = byV;
                m.limitedByPoint = byVPoint;
            }
        } else if(std::isfinite(V)) {
            m.time = 1 / (V * (1 - DEFAULT_ACCEL));
            m.accel = DEFAULT_ACCEL * m.time;
            m.why = MOVE_TIME_SPEED;
            m.limitedBy = byV;
            m.limitedByPoint = byVPoint;
        } else if(std::isfinite(A)) {
            m.accel = 1 / sqrt(A);
            m.time = 2 * m.accel;
            m.why = MOVE_TIME_ACCEL;
            m.limitedBy = byA;
            m.limitedByPoint = byAPoint;
        } else {
            m.time = 1;
            m.accel = DEFAULT_ACCEL;
            m.why = MOVE_TIME_DEFAULT;
        }

        // The peaks of each over the move: for those driving it, in
        // proportion; for those free in it, from how their values change along
        // it, and how fast S goes along it and speeds up.
        auto peaks = [&](size_t i, double *pv, double *pa) {
            *pv = *pa = 0;
            Constraint *c = SK.GetConstraint(poseTiming.dims[i]);
            int state = c->TimedStateIn(to);
            Profile p = ProfileOfMove(m);
            if(state == Constraint::POSE_DRIVES) {
                double d = fabs(c->poseValue[to] - c->poseValue[k]);
                *pv = d * p.vmax;
                *pa = d * p.a;
                return;
            }
            if(state == Constraint::POSE_HELD || i >= values.size()) return;
            const std::vector<double> &y = values[i];
            for(int j = 0; j <= steps; j++) {
                int at = k * steps + j;
                if(at >= (int)y.size() || !std::isfinite(y[at])) continue;
                int lo = max(k * steps, at - 1), hi = min(to * steps, at + 1);
                if(hi >= (int)y.size() || !std::isfinite(y[lo]) || !std::isfinite(y[hi])) continue;
                double d1 = (y[hi] - y[lo]) / ((hi - lo) * h), d2 = 0;
                if(lo < at && at < hi) d2 = (y[hi] - 2 * y[at] + y[lo]) / (h * h);
                double sd, sdd;
                ProfileAtS(p, j * h, &sd, &sdd);
                *pv = max(*pv, fabs(d1 * sd));
                *pa = max(*pa, fabs(d2 * sd * sd + d1 * sdd));
            }
        };
        // And unless typed, as quick as all of the limits allow, of those
        // free in it, and of the points, whose paths may bend, as well as of
        // those driving it: with the profile's shape as it is, speeds go as
        // 1 / time, and accelerations as 1 / time squared; so its time is
        // scaled by as much as the one furthest from its limit, either way, is
        // from it, which then meets it, and none go past. Unless that's as the
        // time already is, as those driving it set it.
        if(!typed) {
            double scale = 0;
            int why = m.why;
            hConstraint by = {};
            hEntity byPoint = {};
            auto against = [&](double pv, double pa, double maxSpeed, double maxAccel,
                               hConstraint hc, hEntity he) {
                if(maxSpeed > 0 && pv / maxSpeed > scale) {
                    scale = pv / maxSpeed;
                    why = MOVE_TIME_SPEED;
                    by = hc;
                    byPoint = he;
                }
                if(maxAccel > 0 && sqrt(pa / maxAccel) > scale) {
                    scale = sqrt(pa / maxAccel);
                    why = MOVE_TIME_ACCEL;
                    by = hc;
                    byPoint = he;
                }
            };
            for(size_t i = 0; i < poseTiming.dims.size(); i++) {
                Constraint *c = SK.GetConstraint(poseTiming.dims[i]);
                double pv, pa;
                peaks(i, &pv, &pa);
                against(pv, pa, c->maxSpeed, c->maxAccel, c->h, {});
            }
            Profile p = ProfileOfMove(m);
            for(size_t i = 0; i < points; i++) {
                if(!motion[i]) continue;
                double pv, pa;
                PointPeaks(rates[i], p, &pv, &pa);
                against(pv, pa, motion[i]->maxSpeed, motion[i]->maxAccel, {}, poseTiming.points[i]);
            }
            if(scale > 0 && fabs(scale - 1) > 1e-9) {
                m.time *= scale;
                m.accel *= scale;
                m.why = why;
                m.limitedBy = by;
                m.limitedByPoint = byPoint;
            }
        }
        m.peakSpeed.assign(poseTiming.dims.size(), 0);
        m.peakAccel.assign(poseTiming.dims.size(), 0);
        for(size_t i = 0; i < poseTiming.dims.size(); i++) {
            peaks(i, &m.peakSpeed[i], &m.peakAccel[i]);
            poseTiming.peakSpeed[i] = max(poseTiming.peakSpeed[i], m.peakSpeed[i]);
            poseTiming.peakAccel[i] = max(poseTiming.peakAccel[i], m.peakAccel[i]);
        }
        // And of the points, as for those free in it, but going in any
        // direction: how fast each goes, and speeds up, is the size of how
        // fast it changes where it is.
        Profile p = ProfileOfMove(m);
        m.pointPeakSpeed.assign(poseTiming.points.size(), 0);
        m.pointPeakAccel.assign(poseTiming.points.size(), 0);
        for(size_t i = 0; i < points; i++) {
            PointPeaks(rates[i], p, &m.pointPeakSpeed[i], &m.pointPeakAccel[i]);
            poseTiming.pointPeakSpeed[i] = max(poseTiming.pointPeakSpeed[i], m.pointPeakSpeed[i]);
            poseTiming.pointPeakAccel[i] = max(poseTiming.pointPeakAccel[i], m.pointPeakAccel[i]);
        }
        m.blendPeakSpeed.assign(poseTiming.dims.size(), 0);
        m.blendPeakAccel.assign(poseTiming.dims.size(), 0);
        m.blendPointPeakSpeed.assign(poseTiming.points.size(), 0);
        m.blendPointPeakAccel.assign(poseTiming.points.size(), 0);
        poseTiming.moves.push_back(m);
    }
    TimePoseBlends(g);
}

// Whether a dimension places a point that's followed, with another, as x and
// y place the tip of an arm: which is how a move along a line is made.
static bool PlacesAPoint(hConstraint hc) {
    for(const auto &by : SS.poseTiming.pointDims) {
        if(by.size() >= 2 && std::find(by.begin(), by.end(), hc) != by.end()) return true;
    }
    return false;
}

// Whether the move to the pose at index is made by the joints, as most are:
// by dimensions that don't place a point that's followed.
static bool IsJointMove(int to) {
    bool any = false;
    for(hConstraint hc : SS.poseTiming.dims) {
        Constraint *c = SK.GetConstraint(hc);
        if(c->TimedStateIn(to) != Constraint::POSE_DRIVES) continue;
        if(PlacesAPoint(hc)) return false;
        any = true;
    }
    return any;
}

// How long a move would speed up for, made by the joints, each going from its
// value in the pose before to that in the pose after in proportion, as in a
// move by the joints, as quick as their limits allow; or as typed.
static double JointRampOf(const Group *g, int to) {
    int law = LawOf(g, to);
    if(law != Group::LAW_TRAPEZOID) {
        // By a law, half of its time.
        if(g->poseTime[to] > 0) return g->poseTime[to] / 2;
        double cv, ca, T = 0;
        LawPeaks(law, &cv, &ca);
        for(hConstraint hc : SS.poseTiming.joints) {
            Constraint *c = SK.GetConstraint(hc);
            double d = fabs(c->poseValue[to] - c->poseValue[to - 1]);
            if(d < 1e-12) continue;
            if(c->maxSpeed > 0) T = max(T, cv * d / c->maxSpeed);
            if(c->maxAccel > 0) T = max(T, sqrt(ca * d / c->maxAccel));
        }
        return ((T > 0) ? T : 1) / 2;
    }
    if(g->poseTime[to] > 0) {
        double f = (g->poseAccel[to] > 0) ? g->poseAccel[to] : DEFAULT_ACCEL;
        return min(0.5, f) * g->poseTime[to];
    }
    double V = INFINITY, A = INFINITY;
    for(hConstraint hc : SS.poseTiming.joints) {
        Constraint *c = SK.GetConstraint(hc);
        double d = fabs(c->poseValue[to] - c->poseValue[to - 1]);
        if(d < 1e-12) continue;
        if(c->maxSpeed > 0) V = min(V, c->maxSpeed / d);
        if(c->maxAccel > 0) A = min(A, c->maxAccel / d);
    }
    // As an S-curve, if the move is one, as for the move itself.
    A /= JerkFactor(g->poseJerk[to]);
    if(std::isfinite(V) && std::isfinite(A)) return (V * V / A >= 1) ? 1 / sqrt(A) : V / A;
    if(std::isfinite(V)) return DEFAULT_ACCEL / (V * (1 - DEFAULT_ACCEL));
    if(std::isfinite(A)) return 1 / sqrt(A);
    return DEFAULT_ACCEL;
}

// The blends at the poses between two moves, Lloyd and Hayward's: the move
// from a pose starts while the one to it is still slowing down, both go on at
// once for a while, each at its own time, and the joints go from where the one
// would have them to where the other would, smoothly. They're blended in the
// joints, which is how the controller blends them, however the moves are made:
// those that drive the moves made by the joints, or if none are, the
// dimensions that don't place points. How long they overlap is a fraction of
// the shorter of the time the one slows down for and the other speeds up for,
// or more, into where they go steadily, but at most half of either move, so
// that neither is blended at both ends at once; and of a move along a line,
// the time that it
// would speed up for, made by the joints instead. So it's the same whichever
// way the moves go, from first to last or back, and the path is the same.
void SolveSpaceUI::TimePoseBlends(Group *g) {
    auto &tm = poseTiming;
    int n = g->PoseCount();
    tm.joints.clear();
    for(int to = 1; to < n; to++) {
        if(!IsJointMove(to)) continue;
        for(hConstraint hc : tm.dims) {
            if(SK.GetConstraint(hc)->TimedStateIn(to) != Constraint::POSE_DRIVES) continue;
            if(std::find(tm.joints.begin(), tm.joints.end(), hc) == tm.joints.end()) {
                tm.joints.push_back(hc);
            }
        }
    }
    if(tm.joints.empty()) {
        for(hConstraint hc : tm.dims) {
            if(!PlacesAPoint(hc)) tm.joints.push_back(hc);
        }
    }
    tm.blend.assign(n, 0);
    tm.blendMiss.assign(n, std::vector<double>());
    tm.blendWindows.assign(n, PoseBlendWindow{});
    for(int at = 1; at + 1 < n && (int)tm.moves.size() == n - 1; at++) {
        double f = max(0.0, g->poseBlend[at]);
        if(f <= 0 || tm.joints.empty()) continue;
        double into = IsJointMove(at) ? tm.moves[at - 1].accel : JointRampOf(g, at),
               from = IsJointMove(at + 1) ? tm.moves[at].accel : JointRampOf(g, at + 1);
        double most = 0.5 * min(tm.moves[at - 1].time, tm.moves[at].time);
        tm.blend[at] = min(most, f * min(into, from));
    }
    tm.start.assign(tm.moves.size(), 0);
    for(size_t k = 1; k < tm.moves.size(); k++) {
        tm.start[k] = tm.start[k - 1] + tm.moves[k - 1].time - tm.blend[k];
    }
}

// Whether the top speed and acceleration of a point in a move can be set: if
// the move's time is typed, and the point goes anywhere in it.
bool SolveSpaceUI::PosePointPeakCanBeSet(hGroup hg, int to, hEntity point) {
    Group *g = SK.group.FindByIdNoOops(hg);
    const auto &tm = poseTiming;
    if(!g || tm.group != hg || to < 1 || to >= g->PoseCount() || g->poseTime[to] <= 0) {
        return false;
    }
    // Not by a law, which has no time to speed up for of its own to set.
    if(LawOf(g, to) != Group::LAW_TRAPEZOID) return false;
    auto at = std::find(tm.points.begin(), tm.points.end(), point);
    size_t i = at - tm.points.begin();
    if(at == tm.points.end() || i >= tm.pointValues.size()) return false;
    return MostAlong(RatesAlong(tm.pointValues[i], to - 1, tm.steps)) > 1e-9;
}

// How long a move with its time typed must speed up for, and slow down for,
// for a point to go at this top speed, or to speed up at this most, in
// whatever direction; or -1 if it can't in that time, with the least and the
// most that it could, from lo to hi. Unless the point goes in a straight line
// that doesn't follow from a formula, so it's found by trying: first over all
// that the move could speed up for, from very nearly none to half its time,
// spread evenly by ratio, then halving the way between the two either side of
// what's wanted that are nearest to how long it speeds up for now. Each try is
// only the profile at the steps of the walk along the move, with how the point
// goes there; nothing is solved.
double SolveSpaceUI::PoseRampForPointPeak(hGroup hg, int to, hEntity point, bool accel,
                                          double want, double *lo, double *hi) {
    *lo = *hi = 0;
    if(!PosePointPeakCanBeSet(hg, to, point)) return -1;
    Group *g = SK.GetGroup(hg);
    const auto &tm = poseTiming;
    size_t i = std::find(tm.points.begin(), tm.points.end(), point) - tm.points.begin();
    PointRates r = RatesAlong(tm.pointValues[i], to - 1, tm.steps);
    const double T = g->poseTime[to];
    auto peak = [&](double ta) {
        double pv, pa;
        PointPeaks(r, ProfileOf(T, ta, g->poseJerk[to]), &pv, &pa);
        return accel ? pa : pv;
    };

    const int TRIES = 64;
    const double least = 1e-4 * T, most = T / 2;
    std::vector<double> tas(TRIES), peaks(TRIES);
    *lo = INFINITY;
    for(int t = 0; t < TRIES; t++) {
        tas[t] = least * pow(most / least, (double)t / (TRIES - 1));
        peaks[t] = peak(tas[t]);
        *lo = min(*lo, peaks[t]);
        *hi = max(*hi, peaks[t]);
    }
    // What's typed may be a value as shown, rounded, so just past what can be
    // had is taken as that. Harder than it can go even speeding up in the
    // least that's tried, sooner still, as in no time it would go without
    // limit, and it goes nearly as one over how long.
    const double ROUNDED = 1e-3;
    if(want < *lo) {
        if(want < *lo * (1 - ROUNDED)) return -1;
        want = *lo;
    }
    if(want > *hi) {
        if(accel) {
            if(peaks[0] >= *hi * (1 - ROUNDED)) {
                *hi = INFINITY;
                return max(1e-9 * T, least * peaks[0] / want);
            }
            return -1;
        }
        if(want > *hi * (1 + ROUNDED)) return -1;
        want = *hi;
    }
    if(accel && peaks[0] >= *hi * (1 - ROUNDED)) *hi = INFINITY;

    // Of the tries either side of it, the two nearest how long it speeds up
    // for now.
    double now = T * ((g->poseAccel[to] > 0) ? min(0.5, g->poseAccel[to]) : DEFAULT_ACCEL);
    int best = -1;
    for(int t = 0; t + 1 < TRIES; t++) {
        double a = peaks[t] - want, b = peaks[t + 1] - want;
        if((a > 0 && b > 0) || (a < 0 && b < 0)) continue;
        if(best < 0 || fabs(log(sqrt(tas[t] * tas[t + 1]) / now)) <
                       fabs(log(sqrt(tas[best] * tas[best + 1]) / now))) {
            best = t;
        }
    }
    if(best < 0) return -1;
    double a = tas[best], b = tas[best + 1], va = peaks[best] - want;
    if(fabs(va) <= 1e-12 * max(1.0, want)) return a;
    for(int it = 0; it < 60 && b - a > 1e-12 * T; it++) {
        double mid = sqrt(a * b), vm = peak(mid) - want;
        if((vm > 0) == (va > 0)) {
            a = mid;
            va = vm;
        } else {
            b = mid;
        }
    }
    return sqrt(a * b);
}

// Whether the top speed and acceleration of a dimension in a move can be set:
// if it drives the move, and changes in it, and the move's time is typed, by
// how long the move speeds up for, and slows down for, in that time.
bool SolveSpaceUI::PosePeakCanBeSet(hGroup hg, int to, hConstraint hc) {
    Group *g = SK.group.FindByIdNoOops(hg);
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!g || !c || c->group != hg || to < 1 || to >= g->PoseCount()) return false;
    if(g->poseTime[to] <= 0 || !c->HasAllPoses()) return false;
    if(LawOf(g, to) != Group::LAW_TRAPEZOID) return false;
    if(c->TimedStateIn(to) != Constraint::POSE_DRIVES) return false;
    // As taught, one that didn't change may differ by as little as solving
    // leaves.
    double from = c->poseValue[to - 1];
    return fabs(c->poseValue[to] - from) > 1e-9 * max(1.0, fabs(from));
}

// How long a move must speed up for, and slow down for, in the time typed for
// it, for a dimension that drives it to go at this top speed, or to speed up
// and slow down at this acceleration; or -1 if it can't in that time, with the
// most and least that it could, from lo to hi. Going D in time T, speeding up
// for ta, its top speed is D / (T - ta): from just over D / T, speeding up in
// no time, to 2 D / T, speeding up to half way and slowing down from there.
// And its acceleration D / (ta (T - ta)): from 4 D / T^2, at half way, up.
double SolveSpaceUI::PoseRampForPeak(hGroup hg, int to, hConstraint hc, bool accel,
                                     double want, double *lo, double *hi) {
    *lo = *hi = 0;
    if(!PosePeakCanBeSet(hg, to, hc)) return -1;
    Group *g = SK.GetGroup(hg);
    Constraint *c = SK.GetConstraint(hc);
    double T = g->poseTime[to], d = fabs(c->poseValue[to] - c->poseValue[to - 1]), ta;
    // What's typed may be a value as shown, rounded, so just past the end
    // that can be reached is taken as that end.
    const double ROUNDED = 1e-3;
    if(!accel) {
        *lo = d / T;
        *hi = 2 * d / T;
        if(!(want > *lo) || want > *hi * (1 + ROUNDED)) return -1;
        ta = T - d / min(want, *hi);
    } else {
        // An S-curve speeds up harder at most, as if going further.
        d *= JerkFactor(g->poseJerk[to]);
        *lo = 4 * d / (T * T);
        *hi = INFINITY;
        if(!(want >= *lo * (1 - ROUNDED))) return -1;
        // The smaller root of ta^2 - T ta + D / a, as the larger one divides
        // their product, which keeps it exact however hard the acceleration.
        double a = max(want, *lo);
        ta = 2 * d / (a * (T + sqrt(max(0.0, T * T - 4 * d / a))));
    }
    // Speeding up in no time at all is a time of zero, which means the
    // default; so for as good as that, very nearly none.
    return max(1e-6 * T, min(ta, T / 2));
}

// What was found walking the moves names the dimensions and points that it was
// found for; once any of those, or the group, is deleted, it's to be found
// again, and forgotten till then, as is the preview of the paths, and where
// any group is held blended by joints that are gone.
void SolveSpaceUI::ForgetStalePoseTiming() {
    auto &tm = poseTiming;
    bool stale = tm.group.v && !SK.group.FindByIdNoOops(tm.group);
    auto gone = [](hConstraint hc) { return !SK.constraint.FindByIdNoOops(hc); };
    for(hConstraint hc : tm.dims) stale = stale || gone(hc);
    for(hConstraint hc : tm.joints) stale = stale || gone(hc);
    for(const auto &by : tm.pointDims) {
        for(hConstraint hc : by) stale = stale || gone(hc);
    }
    for(hEntity he : tm.points) stale = stale || !SK.entity.FindByIdNoOops(he);
    if(stale) {
        tm = {};
        poseWalk.dirty = true;
    }
    for(Group &g : SK.group) {
        for(const auto &joint : g.poseBlendJoints) {
            if(gone(joint.first)) g.poseBlendAt = 0;
        }
    }
    bool previewGone = false;
    for(hEntity he : posePreview.points) {
        previewGone = previewGone || !SK.entity.FindByIdNoOops(he);
    }
    if(stale || previewGone) {
        std::vector<hEntity> points;
        for(hEntity he : posePreview.points) {
            if(SK.entity.FindByIdNoOops(he)) points.push_back(he);
        }
        posePreview.points = points;
        posePreview.paths.clear();
        posePreview.flags.clear();
        posePreview.frames.clear();
        posePreview.curvePieces.clear();
        posePreview.curves.clear();
        posePreview.blendPaths.clear();
        poseWalk.dirty = true;
        GW.previewDirty = true;
    }
}

// Whether the moves of the group are timed as they now are; if not, and it's
// the active group, walk them now, to time them.
bool SolveSpaceUI::PoseTimingReady(hGroup hg) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || !g->PoseModeActive()) return false;
    int n = g->PoseCount();
    // While a walk is put off till the sketch is drawn, what the last one
    // found does, if it's for these moves.
    if(poseWalk.deferred && poseTiming.group == hg && (int)poseTiming.moves.size() == n - 1) {
        return true;
    }
    if(poseTiming.group != hg || (int)poseTiming.moves.size() != n - 1 || poseWalk.dirty) {
        if(hg != GW.activeGroup) return false;
        poseWalk.dirty = true;
        UpdatePoseWalk();
    }
    return poseTiming.group == hg && (int)poseTiming.moves.size() == n - 1;
}

// From the start of the first move to the end of the last, less how long they
// overlap where they're blended.
double SolveSpaceUI::PoseTimelineLength(hGroup hg) {
    if(!PoseTimingReady(hg)) return 0;
    const auto &tm = poseTiming;
    if(tm.start.size() != tm.moves.size() || tm.moves.empty()) return 0;
    return tm.start.back() + tm.moves.back().time;
}

// Where the moves are at time t, from the first pose: as poseTiming has them,
// timed or not.
static SolveSpaceUI::PoseWhen WhenAt(double t) {
    const auto &tm = SS.poseTiming;
    SolveSpaceUI::PoseWhen w = {};
    w.next = -1;
    int n = (int)tm.moves.size();
    if(n == 0 || (int)tm.start.size() != n) return w;
    t = max(0.0, min(tm.start.back() + tm.moves.back().time, t));
    int k = 0;
    while(k < n - 1 && t > tm.start[k + 1] + tm.blend[k + 1]) k++;
    // Where the move to pose k + 1 and the one from it overlap; or else in
    // move k, or the move from pose k, where it has overlapped the one before.
    if(k + 1 < n && tm.blend[k + 1] > 0 && t >= tm.start[k + 1]) {
        w.move = k;
        w.local = t - tm.start[k];
        w.next = k + 1;
        w.nextLocal = t - tm.start[k + 1];
        double T = tm.blend[k + 1], x = max(0.0, min(1.0, w.nextLocal / T));
        // Smoothly, an S-curve, from not changing and not starting to, to the
        // same: so the blend adds nothing to the joints' speeds where it
        // starts and ends, nor to how fast those change, which would jump.
        w.blend = x * x * x * (10 + x * (-15 + 6 * x));
        w.blendRate = 30 * x * x * (1 - x) * (1 - x) / T;
        w.blendAccel = 60 * x * (1 - x) * (1 - 2 * x) / (T * T);
    } else {
        w.move = k;
        w.local = t - tm.start[k];
    }
    double s, sd, sdd;
    int counts = (w.next >= 0 && w.blend >= 0.5) ? w.next : w.move;
    double local = (counts == w.move) ? w.local : w.nextLocal;
    ProfileAt(ProfileOfMove(tm.moves[counts]), local, &s, &sd, &sdd);
    w.s = counts + s;
    return w;
}

SolveSpaceUI::PoseWhen SolveSpaceUI::PoseWhenAt(hGroup hg, double t) {
    if(!PoseTimingReady(hg)) {
        PoseWhen w = {};
        w.next = -1;
        return w;
    }
    return WhenAt(t);
}

// S at time t, from the first pose, and how fast it goes, and speeds up: of
// the move that counts more there, where two are blended.
double SolveSpaceUI::PoseSAtTime(hGroup hg, double t, double *sDot, double *sDotDot) {
    double sd = 0, sdd = 0, s = 0;
    if(PoseTimingReady(hg)) {
        PoseWhen w = WhenAt(t);
        int k = (int)floor(w.s);
        k = max(0, min((int)poseTiming.moves.size() - 1, k));
        if(w.next >= 0) k = (w.blend >= 0.5) ? w.next : w.move;
        double local = (k == w.move) ? w.local : w.nextLocal;
        Profile p = ProfileOfMove(poseTiming.moves[k]);
        ProfileAt(p, local, &s, &sd, &sdd);
        s += k;
    }
    if(sDot) *sDot = sd;
    if(sDotDot) *sDotDot = sdd;
    return s;
}

// A dimension that drives any move, along move k at s, from 0 to 1 along it:
// in proportion, if it drives the move, or else as the walk found it.
static double ValueAlong(size_t i, int k, double s) {
    const auto &tm = SS.poseTiming;
    Constraint *c = SK.GetConstraint(tm.dims[i]);
    if(c->TimedStateIn(k + 1) == Constraint::POSE_DRIVES) {
        return c->poseValue[k] + s * (c->poseValue[k + 1] - c->poseValue[k]);
    }
    if(i >= tm.values.size()) return NAN;
    const std::vector<double> &y = tm.values[i];
    double u = max(0.0, min(1.0, s)) * tm.steps;
    int j = max(0, min(tm.steps - 1, (int)floor(u)));
    int a = k * tm.steps + j;
    if(a + 1 >= (int)y.size()) return NAN;
    return y[a] + (u - j) * (y[a + 1] - y[a]);
}

// S along move k at time tau into it, as it's timed.
double SolveSpaceUI::PoseSAlong(int k, double tau) {
    const auto &m = poseTiming.moves[k];
    double s, sd, sdd;
    ProfileAt(ProfileOfMove(m), tau, &s, &sd, &sdd);
    return k + s;
}

// At u, in steps, from samples at each whole step: a cubic spline through
// them, so that how fast it changes, and how fast that does, go on without a
// jump, bending at its ends as the nearest samples there do. Its value, and
// how fast it changes per step, and how fast that does.
static void Smoothly(const std::vector<double> &y, double u,
                     double *value, double *d1 = NULL, double *d2 = NULL) {
    int n = (int)y.size();
    double v = NAN, a = 0, b = 0;
    if(n == 1) v = y[0];
    if(n == 2 || n == 3) {
        u = max(0.0, min((double)(n - 1), u));
        int j = min(n - 2, (int)floor(u));
        v = y[j] + (u - j) * (y[j + 1] - y[j]);
        a = y[j + 1] - y[j];
    }
    if(n >= 4) {
        // How it bends at each sample: at the ends, as the four nearest have
        // it; in between, as makes it go on smoothly, found by going along
        // the samples and back.
        std::vector<double> m(n), c(n), r(n);
        m[0] = 2 * y[0] - 5 * y[1] + 4 * y[2] - y[3];
        m[n - 1] = 2 * y[n - 1] - 5 * y[n - 2] + 4 * y[n - 3] - y[n - 4];
        for(int i = 1; i < n - 1; i++) {
            double rhs = 6 * (y[i + 1] - 2 * y[i] + y[i - 1]);
            if(i == 1) rhs -= m[0];
            if(i == n - 2) rhs -= m[n - 1];
            double diag = 4 - ((i > 1) ? c[i - 1] : 0);
            c[i] = 1 / diag;
            r[i] = (rhs - ((i > 1) ? r[i - 1] : 0)) / diag;
        }
        for(int i = n - 2; i >= 1; i--) m[i] = r[i] - ((i < n - 2) ? c[i] * m[i + 1] : 0);
        u = max(0.0, min((double)(n - 1), u));
        int j = min(n - 2, (int)floor(u));
        double f = u - j, g = 1 - f;
        v = g * y[j] + f * y[j + 1] + ((g * g * g - g) * m[j] + (f * f * f - f) * m[j + 1]) / 6;
        a = y[j + 1] - y[j] - (3 * g * g - 1) * m[j] / 6 + (3 * f * f - 1) * m[j + 1] / 6;
        b = g * m[j] + f * m[j + 1];
    }
    *value = v;
    if(d1) *d1 = a;
    if(d2) *d2 = b;
}
static double Smoothly(const std::vector<double> &y, double u) {
    double v;
    Smoothly(y, u, &v);
    return v;
}

// How fast samples at even steps of h change at sample i, and how fast that
// does: from those either side, or at the ends, from the nearest few, as many
// as keep it as near, which the ends need, where a blend changes fastest.
static void RatesOf(const std::vector<double> &y, int i, double h, double *v, double *a) {
    int n = (int)y.size();
    *v = *a = 0;
    if(n < 3) {
        if(n == 2) *v = (y[1] - y[0]) / h;
        return;
    }
    if(n >= 4 && (i <= 0 || i >= n - 1)) {
        double s = (i <= 0) ? 1 : -1;
        int o = (i <= 0) ? 0 : n - 1;
        auto at = [&](int k) { return y[o + (int)s * k]; };
        *v = s * (-11 * at(0) + 18 * at(1) - 9 * at(2) + 2 * at(3)) / (6 * h);
        *a = (2 * at(0) - 5 * at(1) + 4 * at(2) - at(3)) / (h * h);
    } else if(i <= 0) {
        *v = (-3 * y[0] + 4 * y[1] - y[2]) / (2 * h);
        *a = (y[0] - 2 * y[1] + y[2]) / (h * h);
    } else if(i >= n - 1) {
        *v = (3 * y[n - 1] - 4 * y[n - 2] + y[n - 3]) / (2 * h);
        *a = (y[n - 1] - 2 * y[n - 2] + y[n - 3]) / (h * h);
    } else {
        *v = (y[i + 1] - y[i - 1]) / (2 * h);
        *a = (y[i + 1] - 2 * y[i] + y[i - 1]) / (h * h);
    }
}
static bool BlendedJoints(const SolveSpaceUI::PoseWhen &w, std::vector<double> *value,
                          std::vector<double> *speed, std::vector<double> *accel);

// Likewise for a point, each of x, y and z.
static void PointRatesOf(const std::vector<Vector> &y, int i, double h, Vector *v, Vector *a) {
    double cv[3], ca[3];
    for(int axis = 0; axis < 3; axis++) {
        std::vector<double> c;
        for(const Vector &p : y) c.push_back(p.Element(axis));
        RatesOf(c, i, h, &cv[axis], &ca[axis]);
    }
    *v = Vector::From(cv[0], cv[1], cv[2]);
    *a = Vector::From(ca[0], ca[1], ca[2]);
}

// Through a blend that's solved, at time t, as w has it: of each dimension
// that drives any move, its value, how fast it changes, and how fast that
// does; and of each point, where it is, and likewise. Of the joints blended,
// exactly, as they're blended; of the rest, as solved at the steps of the
// blend, smoothly between them, and how fast from the steps either side. The
// most of each in the blend is found from these, and they're plotted, and
// exported, so that all three are the same.
namespace {
struct BlendAt {
    std::vector<double> value, speed, accel;
    std::vector<Vector> where, velocity, acceleration;
};
}
static BlendAt BlendRatesAt(const SolveSpaceUI::PoseBlendWindow &bw,
                            const SolveSpaceUI::PoseWhen &w, double t) {
    const auto &tm = SS.poseTiming;
    size_t dims = bw.value.size(), points = bw.where.size();
    BlendAt at;
    at.value.assign(dims, NAN);
    at.speed.assign(dims, NAN);
    at.accel.assign(dims, NAN);
    at.where.assign(points, Vector::From(NAN, NAN, NAN));
    at.velocity.assign(points, Vector::From(NAN, NAN, NAN));
    at.acceleration.assign(points, Vector::From(NAN, NAN, NAN));
    std::vector<char> exact(dims, 0);
    std::vector<double> jv, js, ja;
    if(BlendedJoints(w, &jv, &js, &ja)) {
        for(size_t ji = 0; ji < tm.joints.size() && ji < jv.size(); ji++) {
            if(ji < bw.blended.size() && !bw.blended[ji]) continue;
            size_t d = std::find(tm.dims.begin(), tm.dims.end(), tm.joints[ji]) -
                       tm.dims.begin();
            if(d >= dims || !std::isfinite(js[ji]) || !std::isfinite(ja[ji])) continue;
            at.value[d] = jv[ji];
            at.speed[d] = js[ji];
            at.accel[d] = ja[ji];
            exact[d] = 1;
        }
    }
    int last = (dims > 0) ? (int)bw.value[0].size() - 1
                          : (points > 0) ? (int)bw.where[0].size() - 1 : 0;
    if(last < 1 || !(bw.h > 0)) return at;
    double u = max(0.0, min((double)last, (t - bw.t0) / bw.h));
    int j = min(last - 1, (int)floor(u));
    double f = u - j;
    for(size_t d = 0; d < dims; d++) {
        if(exact[d]) continue;
        double v0, a0, v1, a1;
        RatesOf(bw.value[d], j, bw.h, &v0, &a0);
        RatesOf(bw.value[d], j + 1, bw.h, &v1, &a1);
        at.value[d] = Smoothly(bw.value[d], u);
        at.speed[d] = v0 + f * (v1 - v0);
        at.accel[d] = a0 + f * (a1 - a0);
    }
    for(size_t d = 0; d < points; d++) {
        const std::vector<Vector> &y = bw.where[d];
        Vector v0, a0, v1, a1;
        PointRatesOf(y, j, bw.h, &v0, &a0);
        PointRatesOf(y, j + 1, bw.h, &v1, &a1);
        at.where[d] = y[j].Plus(y[j + 1].Minus(y[j]).ScaledBy(f));
        at.velocity[d] = v0.Plus(v1.Minus(v0).ScaledBy(f));
        at.acceleration[d] = a0.Plus(a1.Minus(a0).ScaledBy(f));
    }
    return at;
}

// Solve through each blend: first along each of the two moves, at even steps
// in time through where they overlap, for the joints, each step from the last,
// from the pose outward; then the blend itself, held by those joints blended,
// for everything, from where it starts. Then everything as it was. From these
// the blend is made, and plotted, and the most that each dimension and point
// goes, and speeds up, in it found, and how far each point misses the pose,
// and the paths of those previewed through it. Each from where the walk found
// everything at the pose, if that's given; and as it was found before, if all
// that it's found from is as it was then, rather than solved for again.
bool SolveSpaceUI::SolvePoseBlends(hGroup hg, const std::vector<hEntity> &previewed,
                                   const std::vector<PoseBlendFrom> &walked, bool putOff) {
    auto &tm = poseTiming;
    bool putOffAny = false;
    Group *g = SK.GetGroup(hg);
    int n = g->PoseCount(), steps = tm.steps;
    // Steps along each move through the overlap, and through the blend.
    const int STEPS = 32, WINDOW = 64;
    std::vector<double> saved;
    for(const Param &p : SK.param) saved.push_back(p.val);
    auto restore = [&]() {
        size_t i = 0;
        for(Param &p : SK.param) p.val = saved[i++];
    };
    size_t dims = tm.dims.size(), points = tm.points.size();
    // The most of each in any move, as the moves themselves have it, which
    // the blends then add to; and none yet in the blends at either end of
    // each move. Found again so each time the blends are, as the moves are
    // slowed for them.
    tm.peakSpeed.assign(dims, 0);
    tm.peakAccel.assign(dims, 0);
    tm.pointPeakSpeed.assign(points, 0);
    tm.pointPeakAccel.assign(points, 0);
    for(PoseMoveTiming &m : tm.moves) {
        for(size_t d = 0; d < dims && d < m.peakSpeed.size(); d++) {
            tm.peakSpeed[d] = max(tm.peakSpeed[d], m.peakSpeed[d]);
            tm.peakAccel[d] = max(tm.peakAccel[d], m.peakAccel[d]);
        }
        for(size_t d = 0; d < points && d < m.pointPeakSpeed.size(); d++) {
            tm.pointPeakSpeed[d] = max(tm.pointPeakSpeed[d], m.pointPeakSpeed[d]);
            tm.pointPeakAccel[d] = max(tm.pointPeakAccel[d], m.pointPeakAccel[d]);
        }
        m.blendPeakSpeed.assign(dims, 0);
        m.blendPeakAccel.assign(dims, 0);
        m.blendPointPeakSpeed.assign(points, 0);
        m.blendPointPeakAccel.assign(points, 0);
    }
    // Kept, one for each pose, if what each is found from is given.
    if(!walked.empty()) poseBlendsSolved.resize(n);
    poseWalk.blendsSolved = 0;
    for(int at = 1; at + 1 < n && at < (int)tm.blend.size(); at++) {
        if(tm.blend[at] <= 0 || at >= (int)tm.blendWindows.size()) continue;
        PoseBlendWindow &bw = tm.blendWindows[at];
        double T = tm.blend[at];
        // All that it's found from: what the walk found the steps of both
        // moves from, and everything at the pose; and how they're timed,
        // which says where along each move it is when, with the joints and
        // the rest that it finds, and where each point is at the pose; and
        // what's previewed.
        const PoseBlendFrom *from = (at < (int)walked.size()) ? &walked[at] : NULL;
        // And of that, what the walk found, as it does again, only to within
        // how closely it's solved: as when it's walked again, all of it, once
        // a pose is done with, found just as it was.
        std::vector<double> key, found;
        if(from) {
            key = from->key;
            auto add = [&](double v) { key.push_back(v); };
            auto addFound = [&](double v) { found.push_back(v); };
            found = from->values;
            if(from->start) found.insert(found.end(), from->start->begin(), from->start->end());
            add(at); add(n); add(steps); add(sys.jacobianByAD); add(poseWalk.quickly);
            for(int k : { at - 1, at }) {
                const PoseMoveTiming &m = tm.moves[k];
                addFound(m.time); addFound(m.accel); addFound(m.jerk); add(m.law);
                addFound(tm.start[k]);
            }
            // And of the move after, which the last step of the blend may
            // be found just into, as it's rounded.
            for(int k = at - 1; k <= at + 1; k++) {
                addFound((k < (int)tm.blend.size()) ? tm.blend[k] : -1);
            }
            addFound((at + 1 < (int)tm.start.size()) ? tm.start[at + 1] : -1);
            for(const std::vector<hConstraint> *list : { &tm.dims, &tm.joints }) {
                add((double)list->size());
                for(hConstraint hc : *list) add(hc.v);
            }
            const std::vector<hEntity> &timed = tm.points;
            for(const std::vector<hEntity> *list : { &timed, &previewed }) {
                add((double)list->size());
                for(hEntity he : *list) add(he.v);
            }
            for(const std::vector<double> &y : tm.values) {
                add((double)y.size());
                for(int k = (at - 1) * steps; k <= (at + 1) * steps; k++) {
                    addFound((k < (int)y.size()) ? y[k] : -1);
                }
            }
            for(const std::vector<Vector> &y : tm.pointValues) {
                Vector v = (at * steps < (int)y.size()) ? y[at * steps] : Vector::From(-1, -1, -1);
                addFound(v.x); addFound(v.y); addFound(v.z);
            }
        }
        PoseBlendSolved once, *kept = from ? &poseBlendsSolved[at] : &once;
        if(!from || kept->key.empty() || !SameValues(kept->key, key) ||
           !NearlySameValues(kept->found, found)) {
            if(putOff) {
                putOffAny = true;
                continue;
            }
            PoseBlendSolved solved = {};
            solved.key = key;
            solved.found = found;
            poseWalk.blendsSolved++;
            // Each move from the pose, as the walk found everything there.
            auto startAt = [&]() {
                if(!from || !from->start || from->start->size() != (size_t)SK.param.n) {
                    restore();
                    return;
                }
                size_t i = 0;
                for(Param &p : SK.param) p.val = (*from->start)[i++];
            };
            bw.t0 = tm.start[at];
            bw.h = T / WINDOW;
            bw.solved = true;
            bw.tried = true;
            // Along move k, from S of k + from at sample 0 to k + to at the
            // last, solved from the end of it nearest the pose: each step after
            // one solved well, as the walk solves along a move, only by
            // Newton's method, with the equations as that one wrote them.
            auto along = [&](int k, double from, double to, bool fromEnd,
                             std::vector<std::vector<double>> *y) {
                y->assign(tm.joints.size(), std::vector<double>(STEPS + 1, NAN));
                bool again = false;
                for(int j = 0; j <= STEPS; j++) {
                    int i = fromEnd ? STEPS - j : j;
                    Group *gg = SK.GetGroup(hg);
                    gg->poseBlendAt = 0;
                    gg->poseSegmentOverride = k + 1;
                    double s = k + from + (to - from) * i / STEPS;
                    if(!(again && poseWalk.quickly && SolveGroupAgain(hg, s))) {
                        gg->poseS = s;
                        SolveGroup(hg, /*andFindFree=*/false);
                    }
                    gg = SK.GetGroup(hg);
                    again = gg->IsSolvedOkay() && sys.canSolveAgain;
                    gg->poseSegmentOverride = 0;
                    if(!gg->IsSolvedOkay()) {
                        bw.solved = false;
                        continue;
                    }
                    for(size_t ji = 0; ji < tm.joints.size(); ji++) {
                        (*y)[ji][i] = SK.GetConstraint(tm.joints[ji])->MeasuredValue();
                    }
                }
            };
            // Where along each move it is, by S, through the overlap.
            bw.beforeFrom = PoseSAlong(at - 1, tm.moves[at - 1].time - T) - (at - 1);
            bw.beforeTo = 1;
            bw.afterFrom = 0;
            bw.afterTo = PoseSAlong(at, T) - at;
            // Which joints are blended: those that drive the move to the
            // pose, which are as many as it takes; and of the rest, if any,
            // each that takes a freedom that those before it don't, at the
            // pose, as the walk found it there.
            startAt();
            bw.blended.assign(tm.joints.size(), 1);
            std::vector<size_t> into, rest;
            for(size_t ji = 0; ji < tm.joints.size(); ji++) {
                bool drives = SK.GetConstraint(tm.joints[ji])->TimedStateIn(at) ==
                              Constraint::POSE_DRIVES;
                (drives ? into : rest).push_back(ji);
            }
            if(!rest.empty()) {
                Group *gg = SK.GetGroup(hg);
                gg->poseS = at;
                gg->poseBlendAt = at;
                gg->poseBlendJoints.clear();
                for(size_t ji : into) {
                    hConstraint hc = tm.joints[ji];
                    gg->poseBlendJoints.push_back({ hc, SK.GetConstraint(hc)->MeasuredValue() });
                }
                int rank = 0;
                SolveResult was = TestRankForGroup(hg, &rank);
                for(size_t ji : rest) {
                    hConstraint hc = tm.joints[ji];
                    gg = SK.GetGroup(hg);
                    gg->poseBlendJoints.push_back({ hc, SK.GetConstraint(hc)->MeasuredValue() });
                    int after = 0;
                    SolveResult result = TestRankForGroup(hg, &after);
                    if(result == SolveResult::REDUNDANT_OKAY &&
                       (was == SolveResult::OKAY || after == rank)) {
                        SK.GetGroup(hg)->poseBlendJoints.pop_back();
                        bw.blended[ji] = 0;
                        continue;
                    }
                    was = result;
                    rank = after;
                }
                gg = SK.GetGroup(hg);
                gg->poseBlendAt = 0;
                gg->poseBlendJoints.clear();
            }
            startAt();
            along(at, bw.afterFrom, bw.afterTo, /*fromEnd=*/false, &bw.after);
            startAt();
            along(at - 1, bw.beforeFrom, bw.beforeTo, /*fromEnd=*/true, &bw.before);
            if(bw.solved) {
                // Then the blend, from where it starts, where the move to the
                // pose just solved for left everything.
                bw.value.assign(dims, std::vector<double>(WINDOW + 1, NAN));
                bw.where.assign(points, std::vector<Vector>(WINDOW + 1, Vector::From(NAN, NAN, NAN)));
                solved.pathsAdded = true;
                solved.paths.resize(previewed.size());
                // And the overlap rules, an obstacle's too, and the limits of
                // what has them, checked all through the blend, as they are
                // along the moves.
                std::vector<hConstraint> rules, limited;
                for(const Constraint &c : SK.constraint) {
                    if(c.group != hg) continue;
                    if(c.IsOverlapRule()) rules.push_back(c.h);
                    if(c.limits != 0 && c.CanBeLimited()) limited.push_back(c.h);
                }
                uint64_t stamp = rules.empty() ? 0 : OverlapStructureStamp();
                for(int j = 0; j <= WINDOW && bw.solved; j++) {
                    double t = bw.t0 + j * bw.h;
                    PoseWhen w = PoseWhenAt(hg, t);
                    std::vector<std::pair<hConstraint, double>> joints;
                    if(w.next < 0 || !PoseBlendedJoints(hg, w, &joints)) {
                        bw.solved = false;
                        break;
                    }
                    HoldPoseBlended(hg, w, t, joints);
                    SolveGroup(hg, /*andFindFree=*/false);
                    if(!SK.GetGroup(hg)->IsSolvedOkay()) {
                        bw.solved = false;
                        break;
                    }
                    for(size_t d = 0; d < dims; d++) {
                        bw.value[d][j] = SK.GetConstraint(tm.dims[d])->MeasuredValue();
                    }
                    for(size_t d = 0; d < points; d++) {
                        bw.where[d][j] = SK.GetEntity(tm.points[d])->PointGetNum();
                    }
                    for(size_t d = 0; d < previewed.size(); d++) {
                        solved.paths[d].push_back(SK.GetEntity(previewed[d])->PointGetNum());
                    }
                    std::vector<hConstraint> &broken = solved.broken;
                    for(hConstraint hc : rules) {
                        if(std::find(broken.begin(), broken.end(), hc) != broken.end()) continue;
                        if(OverlapBrokenNow(*SK.GetConstraint(hc), stamp)) broken.push_back(hc);
                    }
                    for(hConstraint hc : limited) {
                        if(std::find(broken.begin(), broken.end(), hc) != broken.end()) continue;
                        const Constraint *c = SK.GetConstraint(hc);
                        if(!c->LimitsAllow(c->MeasuredValue())) broken.push_back(hc);
                    }
                }
                SK.GetGroup(hg)->poseBlendAt = 0;
            }
            if(bw.solved) {
                // The most each goes, and speeds up, in the blend; and how far
                // each point misses the pose.
                bw.peakSpeed.assign(dims, 0);
                bw.peakAccel.assign(dims, 0);
                bw.pointPeakSpeed.assign(points, 0);
                bw.pointPeakAccel.assign(points, 0);
                // As each goes through it, as plotted and exported: at finer
                // steps than the blend's, which the joints, exact, need; the
                // rest, between its own steps, go no further than at them.
                const int FINE = 4 * STEPS;
                for(int j = 0; j <= FINE; j++) {
                    double t = bw.t0 + T * j / FINE;
                    BlendAt b = BlendRatesAt(bw, WhenAt(t), t);
                    for(size_t d = 0; d < dims; d++) {
                        bw.peakSpeed[d] = max(bw.peakSpeed[d], fabs(b.speed[d]));
                        bw.peakAccel[d] = max(bw.peakAccel[d], fabs(b.accel[d]));
                    }
                    for(size_t d = 0; d < points; d++) {
                        Vector v = b.velocity[d], a = b.acceleration[d];
                        bw.pointPeakSpeed[d] = max(bw.pointPeakSpeed[d], v.Magnitude());
                        bw.pointPeakAccel[d] = max(bw.pointPeakAccel[d], a.Magnitude());
                    }
                }
                solved.miss.assign(points, 0);
                for(size_t d = 0; d < points; d++) {
                    Vector pose = Vector::From(NAN, NAN, NAN);
                    if(d < tm.pointValues.size() && at * steps < (int)tm.pointValues[d].size()) {
                        pose = tm.pointValues[d][at * steps];
                    }
                    for(int j = 0; j <= WINDOW; j++) {
                        if(Finite(pose)) {
                            solved.miss[d] = max(solved.miss[d],
                                                 bw.where[d][j].Minus(pose).Magnitude());
                        }
                    }
                }
            }
            solved.window = bw;
            *kept = std::move(solved);
        } else {
            bw = kept->window;
        }
        // What it breaks, the move to the pose does, as listed, and drawn.
        if(at - 1 < (int)poseWalk.pastLimits.size()) {
            std::vector<hConstraint> &past = poseWalk.pastLimits[at - 1];
            for(hConstraint hc : kept->broken) {
                if(std::find(past.begin(), past.end(), hc) == past.end()) past.push_back(hc);
            }
        }

        // And what it found, with the rest: the paths of those previewed, the
        // most each goes and speeds up, and how far each point misses the
        // pose.
        if(kept->pathsAdded) {
            posePreview.blendPaths.insert(posePreview.blendPaths.end(),
                                          kept->paths.begin(), kept->paths.end());
        }
        if(!bw.solved) continue;
        for(size_t d = 0; d < dims && d < tm.peakSpeed.size(); d++) {
            tm.peakSpeed[d] = max(tm.peakSpeed[d], bw.peakSpeed[d]);
            tm.peakAccel[d] = max(tm.peakAccel[d], bw.peakAccel[d]);
        }
        tm.blendMiss[at] = kept->miss;
        for(size_t d = 0; d < points && d < tm.pointPeakSpeed.size(); d++) {
            tm.pointPeakSpeed[d] = max(tm.pointPeakSpeed[d], bw.pointPeakSpeed[d]);
            tm.pointPeakAccel[d] = max(tm.pointPeakAccel[d], bw.pointPeakAccel[d]);
        }
        // And of each of the two moves blended, which both go on through it.
        for(int k : { at - 1, at }) {
            PoseMoveTiming &m = tm.moves[k];
            for(size_t d = 0; d < dims && d < m.blendPeakSpeed.size(); d++) {
                m.blendPeakSpeed[d] = max(m.blendPeakSpeed[d], bw.peakSpeed[d]);
                m.blendPeakAccel[d] = max(m.blendPeakAccel[d], bw.peakAccel[d]);
            }
            for(size_t d = 0; d < points && d < m.blendPointPeakSpeed.size(); d++) {
                m.blendPointPeakSpeed[d] = max(m.blendPointPeakSpeed[d], bw.pointPeakSpeed[d]);
                m.blendPointPeakAccel[d] = max(m.blendPointPeakAccel[d], bw.pointPeakAccel[d]);
            }
        }
    }
    restore();
    SK.GetGroup(hg)->poseBlendAt = 0;
    return putOffAny;
}

// A move made slower, as a move timed auto is for its own limits: its time,
// and how long it speeds up for, scaled together, so that it goes along the
// same profile, and whatever goes in it goes as fast as one over that, and
// speeds up as one over its square.
void SolveSpaceUI::SlowPoseMove(int k, const PoseMoveSlowed &by) {
    PoseMoveTiming &m = poseTiming.moves[k];
    double s = by.scale;
    m.time *= s;
    m.accel *= s;
    for(std::vector<double> *v : { &m.peakSpeed, &m.pointPeakSpeed }) {
        for(double &x : *v) x /= s;
    }
    for(std::vector<double> *v : { &m.peakAccel, &m.pointPeakAccel }) {
        for(double &x : *v) x /= s * s;
    }
    m.why = by.why;
    m.limitedBy = by.by;
    m.limitedByPoint = by.byPoint;
    m.blendAt = by.blendAt;
}

// The moves timed auto either side of each blend that goes past a speed or
// acceleration limit, of a dimension or of a point, made slower: by as much
// as what in the blend goes furthest past, which slows the blend as much, if
// both are, and meets it. Each by the most that either blend at its ends asks
// for; a move typed isn't, and the blend's still past its limit, as said.
// Returns whether any was, adding how to slowed.
bool SolveSpaceUI::SlowPoseMovesForBlends(Group *g, std::vector<PoseMoveSlowed> *slowed) {
    auto &tm = poseTiming;
    int n = g->PoseCount();
    if((int)tm.moves.size() != n - 1) return false;
    std::vector<PoseMoveSlowed> now(tm.moves.size(), PoseMoveSlowed{ 1, 0, {}, {}, 0 });
    for(int at = 1; at + 1 < n && at < (int)tm.blend.size() &&
                    at < (int)tm.blendWindows.size(); at++) {
        const PoseBlendWindow &bw = tm.blendWindows[at];
        if(tm.blend[at] <= 0 || !bw.solved) continue;
        PoseMoveSlowed most = { 1, 0, {}, {}, at };
        auto against = [&](double v, double limit, bool accel, hConstraint hc, hEntity he) {
            if(limit <= 0 || !(v > limit * (1 + 1e-6))) return;
            double r = accel ? sqrt(v / limit) : v / limit;
            if(r <= most.scale) return;
            most.scale = r;
            most.why = accel ? MOVE_TIME_BLEND_ACCEL : MOVE_TIME_BLEND_SPEED;
            most.by = hc;
            most.byPoint = he;
        };
        for(size_t d = 0; d < tm.dims.size() && d < bw.peakSpeed.size(); d++) {
            const Constraint *c = SK.GetConstraint(tm.dims[d]);
            against(bw.peakSpeed[d], c->maxSpeed, /*accel=*/false, c->h, {});
            against(bw.peakAccel[d], c->maxAccel, /*accel=*/true, c->h, {});
        }
        for(size_t d = 0; d < tm.points.size() && d < bw.pointPeakSpeed.size(); d++) {
            const Group::PointMotion *pm = g->PointMotionOf(tm.points[d]);
            if(!pm) continue;
            against(bw.pointPeakSpeed[d], pm->maxSpeed, /*accel=*/false, {}, tm.points[d]);
            against(bw.pointPeakAccel[d], pm->maxAccel, /*accel=*/true, {}, tm.points[d]);
        }
        if(most.why == 0) continue;
        for(int k : { at - 1, at }) {
            if(tm.moves[k].why == MOVE_TIME_TYPED || most.scale <= now[k].scale) continue;
            now[k] = most;
        }
    }
    bool any = false;
    for(size_t k = 0; k < now.size(); k++) {
        if(now[k].why == 0) continue;
        // A little more, a thousandth, so that what met it isn't past it as
        // the blend's solved again, only so closely, nor as the moves either
        // side of another blend are slowed apart.
        now[k].scale *= 1 + 1e-3;
        SlowPoseMove((int)k, now[k]);
        PoseMoveSlowed &was = (*slowed)[k];
        was = { was.scale * now[k].scale, now[k].why, now[k].by, now[k].byPoint, now[k].blendAt };
        any = true;
    }
    return any;
}

bool SolveSpaceUI::SolvePoseBlendsInLimits(hGroup hg, const std::vector<hEntity> &previewed,
                                           const std::vector<PoseBlendFrom> &from,
                                           bool putOff) {
    auto &tm = poseTiming;
    Group *g = SK.GetGroup(hg);
    // Only blends, of moves with limits on how fast anything goes or speeds
    // up, can slow them.
    bool limits = false, blends = false;
    for(hConstraint hc : tm.dims) {
        const Constraint *c = SK.GetConstraint(hc);
        if(c->maxSpeed > 0 || c->maxAccel > 0) limits = true;
    }
    for(hEntity he : tm.points) {
        const Group::PointMotion *pm = g->PointMotionOf(he);
        if(pm && (pm->maxSpeed > 0 || pm->maxAccel > 0)) limits = true;
    }
    for(double b : tm.blend) {
        if(b > 0) blends = true;
    }
    if(!limits || !blends || (int)tm.moves.size() != g->PoseCount() - 1) {
        poseBlendsSlowed = {};
        return SolvePoseBlends(hg, previewed, from, putOff);
    }

    // All that the slowing is found from: how the moves are timed for their
    // own limits, and the blends, the limits, and all that each blend is found
    // from, as the walk found it.
    std::vector<double> key, found;
    auto add = [&](double v) { key.push_back(v); };
    add(hg.v); add((double)tm.moves.size());
    for(const PoseMoveTiming &m : tm.moves) {
        add(m.law); add(m.why);
        found.push_back(m.time); found.push_back(m.accel); found.push_back(m.jerk);
    }
    for(int i = 0; i < g->PoseCount(); i++) add(g->poseBlend[i]);
    for(hConstraint hc : tm.dims) {
        const Constraint *c = SK.GetConstraint(hc);
        add(hc.v); add(c->maxSpeed); add(c->maxAccel);
    }
    for(hEntity he : tm.points) {
        const Group::PointMotion *pm = g->PointMotionOf(he);
        add(he.v); add(pm ? pm->maxSpeed : -1); add(pm ? pm->maxAccel : -1);
    }
    for(const PoseBlendFrom &f : from) {
        add((double)f.key.size());
        key.insert(key.end(), f.key.begin(), f.key.end());
        found.insert(found.end(), f.values.begin(), f.values.end());
        if(f.start) found.insert(found.end(), f.start->begin(), f.start->end());
    }

    // As slowed before, at once, if that's all the same.
    std::vector<PoseMoveSlowed> slowed(tm.moves.size(), PoseMoveSlowed{ 1, 0, {}, {}, 0 });
    auto &was = poseBlendsSlowed;
    if(was.slowed.size() == tm.moves.size() && SameValues(was.key, key) &&
       NearlySameValues(was.found, found)) {
        slowed = was.slowed;
        for(size_t k = 0; k < slowed.size(); k++) {
            if(slowed[k].why != 0) SlowPoseMove((int)k, slowed[k]);
        }
        TimePoseBlends(g);
    }
    // Then till nothing's past a limit that a move could be slowed for, each
    // time found again, as if for the first, all but how many were solved.
    const std::vector<std::vector<hConstraint>> pastLimits = poseWalk.pastLimits;
    const size_t paths = posePreview.blendPaths.size();
    bool putOffAny = SolvePoseBlends(hg, previewed, from, putOff);
    int solved = poseWalk.blendsSolved;
    const int MOST_TIMES = 8;
    for(int i = 0; i < MOST_TIMES && !putOffAny && SlowPoseMovesForBlends(g, &slowed); i++) {
        TimePoseBlends(g);
        poseWalk.pastLimits = pastLimits;
        posePreview.blendPaths.resize(paths);
        putOffAny = SolvePoseBlends(hg, previewed, from, putOff);
        solved += poseWalk.blendsSolved;
    }
    poseWalk.blendsSolved = solved;
    if(putOffAny) {
        was = {};
    } else {
        was.key = std::move(key);
        was.found = std::move(found);
        was.slowed = std::move(slowed);
    }
    return putOffAny;
}

void SolveSpaceUI::PoseMovePeaks(const PoseMoveTiming &m, size_t i, bool point, double *speed,
                                 double *accel) {
    const std::vector<double> &v = point ? m.pointPeakSpeed : m.peakSpeed,
                              &a = point ? m.pointPeakAccel : m.peakAccel,
                              &bv = point ? m.blendPointPeakSpeed : m.blendPeakSpeed,
                              &ba = point ? m.blendPointPeakAccel : m.blendPeakAccel;
    *speed = (i < v.size()) ? v[i] : 0;
    *accel = (i < a.size()) ? a[i] : 0;
    if(i < bv.size()) *speed = max(*speed, bv[i]);
    if(i < ba.size()) *accel = max(*accel, ba[i]);
}

// Over its limit, which only a move with its time typed can be, or a blend;
// not by how closely it's solved, at the limit.
bool SolveSpaceUI::PosePeakOver(double v, double limit) {
    return limit > 0 && v > limit * (1 + 1e-6);
}

std::vector<SolveSpaceUI::PoseRateOver> SolveSpaceUI::PoseMoveRatesOver(
        hGroup hg, const PoseMoveTiming &m, const std::vector<hConstraint> &dims,
        const std::vector<hEntity> &points) {
    std::vector<PoseRateOver> over;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return over;
    auto check = [&](size_t i, bool point, hConstraint hc, hEntity he, double maxSpeed,
                     double maxAccel) {
        double v, a;
        PoseMovePeaks(m, i, point, &v, &a);
        if(PosePeakOver(v, maxSpeed)) over.push_back({ hc, he, /*accel=*/false, v, maxSpeed });
        if(PosePeakOver(a, maxAccel)) over.push_back({ hc, he, /*accel=*/true, a, maxAccel });
    };
    for(size_t i = 0; i < dims.size(); i++) {
        const Constraint *c = SK.constraint.FindByIdNoOops(dims[i]);
        if(c) check(i, /*point=*/false, c->h, {}, c->maxSpeed, c->maxAccel);
    }
    for(size_t i = 0; i < points.size(); i++) {
        const Group::PointMotion *pm = g->PointMotionOf(points[i]);
        if(pm) check(i, /*point=*/true, {}, points[i], pm->maxSpeed, pm->maxAccel);
    }
    return over;
}

int SolveSpaceUI::PoseBlendUnsolved(int at) {
    const auto &tm = poseTiming;
    if(at <= 0 || at >= (int)tm.blend.size() || at >= (int)tm.blendWindows.size() ||
       tm.blend[at] <= 0) {
        return 0;
    }
    const PoseBlendWindow &bw = tm.blendWindows[at];
    if(bw.solved) return 0;
    return bw.tried ? 1 : 2;
}

// The joints where two moves are blended: each from where the one move would
// have it to where the other would, each at its own time.
// A joint, the one at ji of the joints, along move k at time tau into it: its
// value, and how fast that changes, and how fast that does. In proportion to
// how far S is along the move, if it drives the move; or else as solved for
// along the move at even steps of S through the blend, from..to of the move,
// smoothly between them, and as fast as S goes there; or without those, as the
// walk found it.
static void JointAlong(size_t ji, int k, double tau, const std::vector<double> *samples,
                       double from, double to, double *v, double *v1, double *v2) {
    const auto &tm = SS.poseTiming;
    const auto &m = tm.moves[k];
    double s, sd, sdd;
    ProfileAt(ProfileOfMove(m), tau, &s, &sd, &sdd);
    hConstraint hc = tm.joints[ji];
    Constraint *c = SK.GetConstraint(hc);
    if(c->TimedStateIn(k + 1) == Constraint::POSE_DRIVES) {
        double delta = c->poseValue[k + 1] - c->poseValue[k];
        *v = c->poseValue[k] + delta * s;
        *v1 = delta * sd;
        *v2 = delta * sdd;
        return;
    }
    if(samples && samples->size() >= 2 && to > from) {
        // Per step, and so per unit of S.
        double steps = (double)(samples->size() - 1), per = steps / (to - from), g1, g2;
        Smoothly(*samples, (s - from) * per, v, &g1, &g2);
        g1 *= per;
        g2 *= per * per;
        *v1 = g1 * sd;
        *v2 = g2 * sd * sd + g1 * sdd;
        return;
    }
    size_t i = std::find(tm.dims.begin(), tm.dims.end(), hc) - tm.dims.begin();
    *v = ValueAlong(i, k, s);
    *v1 = *v2 = NAN;
}

// The joints where two moves are blended: each from where the one move would
// have it to where the other would, each at its own time; their values, and
// how fast those change, and how fast that does, as the blend goes.
static bool BlendedJoints(const SolveSpaceUI::PoseWhen &w, std::vector<double> *value,
                          std::vector<double> *speed, std::vector<double> *accel) {
    const auto &tm = SS.poseTiming;
    size_t n = tm.joints.size();
    value->assign(n, NAN);
    speed->assign(n, NAN);
    accel->assign(n, NAN);
    if(w.next < 0) return false;
    // As solved for along each move through the blend, if it has been.
    const SolveSpaceUI::PoseBlendWindow *bw =
        (w.next < (int)tm.blendWindows.size() && tm.blendWindows[w.next].solved)
            ? &tm.blendWindows[w.next] : NULL;
    for(size_t ji = 0; ji < n; ji++) {
        double a, a1, a2, b, b1, b2;
        JointAlong(ji, w.move, w.local, bw ? &bw->before[ji] : NULL,
                   bw ? bw->beforeFrom : 0, bw ? bw->beforeTo : 0, &a, &a1, &a2);
        JointAlong(ji, w.next, w.nextLocal, bw ? &bw->after[ji] : NULL,
                   bw ? bw->afterFrom : 0, bw ? bw->afterTo : 0, &b, &b1, &b2);
        if(!std::isfinite(a) || !std::isfinite(b)) return false;
        double l = w.blend, dl = w.blendRate, ddl = w.blendAccel;
        (*value)[ji] = a + l * (b - a);
        (*speed)[ji] = a1 + l * (b1 - a1) + dl * (b - a);
        (*accel)[ji] = a2 + l * (b2 - a2) + 2 * dl * (b1 - a1) + ddl * (b - a);
    }
    return true;
}

bool SolveSpaceUI::PoseBlendedJoints(hGroup hg, const PoseWhen &w,
                                     std::vector<std::pair<hConstraint, double>> *joints) {
    joints->clear();
    if(w.next < 0 || poseTiming.group != hg) return false;
    std::vector<double> value, speed, accel;
    if(!BlendedJoints(w, &value, &speed, &accel)) return false;
    // But those that only measure here, as they follow the rest.
    const std::vector<char> *blended = NULL;
    if(w.next < (int)poseTiming.blendWindows.size()) {
        blended = &poseTiming.blendWindows[w.next].blended;
    }
    for(size_t ji = 0; ji < value.size(); ji++) {
        if(blended && ji < blended->size() && !(*blended)[ji]) continue;
        joints->push_back({ poseTiming.joints[ji], value[ji] });
    }
    return true;
}

// The time at which S is at s, from the first pose; beyond the poses, at
// the first or the last. Unless walking the moves again, if they need it, as
// they were timed when last walked.
double SolveSpaceUI::PoseTimeAtS(hGroup hg, double s, bool walk) {
    if(walk && !PoseTimingReady(hg)) return 0;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || poseTiming.group != hg || (int)poseTiming.moves.size() != g->PoseCount() - 1 ||
       poseTiming.moves.empty()) {
        return 0;
    }
    int n = (int)poseTiming.moves.size();
    if((int)poseTiming.start.size() != n) return 0;
    s = max(0.0, min((double)n, s));
    int k = min(n - 1, (int)floor(s));
    Profile p = ProfileOfMove(poseTiming.moves[k]);
    double t = poseTiming.start[k] + ProfileTimeAtS(p, s - k);
    // But where the move is blended with the one after, or before, S isn't
    // there at any time: through the blend, it's of the move that counts
    // more, which goes on from the one to the other half way through. So the
    // time there, half way, as near as any is; as a pose is timed.
    const std::vector<double> &blend = poseTiming.blend;
    if((int)blend.size() == n + 1) {
        if(k + 1 < n && blend[k + 1] > 0) {
            t = min(t, poseTiming.start[k + 1] + blend[k + 1] / 2);
        }
        if(k > 0 && blend[k] > 0) t = max(t, poseTiming.start[k] + blend[k] / 2);
    }
    return t;
}

// The time that the group is at now: where it's held, blended, if it is.
double SolveSpaceUI::PoseTimeNow(hGroup hg) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return 0;
    if(g->poseBlendAt > 0) return g->poseBlendTime;
    return PoseTimeAtS(hg, g->poseS, /*walk=*/false);
}

// Sample what the dimensions that drive any move do, through all of them,
// at rate samples a second, or at least ten in each: by solving the group at
// each, from the one nearest where it is outward, each from the last, as the
// moves would be made; then putting everything back as it was. The speeds and
// accelerations of those driving the move are as the profile says; of the
// others, from their values at the samples either side.
SolveSpaceUI::PoseTrajectory SolveSpaceUI::SamplePoseTrajectory(hGroup hg, double rate) {
    if(!PoseTimingReady(hg)) {
        PoseTrajectory tr = {};
        tr.solved = false;
        return tr;
    }
    // Each move, from where it starts, but where it's blended with the one
    // before, from where that one has stopped, which the samples of that one
    // go to.
    const std::vector<PoseMoveTiming> &moves = poseTiming.moves;
    std::vector<double> times;
    for(size_t k = 0; k < moves.size(); k++) {
        int count = max(10, (int)ceil(moves[k].time * rate));
        double overlap = (k > 0) ? poseTiming.blend[k] : 0;
        for(int j = (k == 0) ? 0 : 1; j <= count; j++) {
            double tau = moves[k].time * j / count;
            if(k > 0 && tau <= overlap) continue;
            times.push_back(poseTiming.start[k] + tau);
        }
    }
    return SolvePoseTrajectoryAt(hg, times, {});
}

// Or every dt, evenly, from the first pose to the last, as a controller
// that's given a position at each tick of its clock wants it.
SolveSpaceUI::PoseTrajectory SolveSpaceUI::SamplePoseTrajectoryEvery(
        hGroup hg, double dt, const std::vector<hEntity> &tracked) {
    if(!PoseTimingReady(hg) || !(dt > 0)) {
        PoseTrajectory tr = {};
        tr.solved = false;
        return tr;
    }
    double total = PoseTimelineLength(hg);
    int count = (int)floor(total / dt + 1e-9);
    std::vector<double> times;
    for(int i = 0; i <= count; i++) times.push_back(i * dt);
    // Ending where the moves do.
    if(total - count * dt > 1e-9 * max(1.0, total)) times.push_back(total);
    return SolvePoseTrajectoryAt(hg, times, tracked);
}

// Solved at each of these times: from the one nearest where the group is,
// outward, each from the last, as the moves would be made; then everything
// put back as it was. The speeds and accelerations of those driving the move
// are as the profile says; where two moves are blended, as the motion window
// has them; of the others, from their values at the samples either side. And
// where each of the points tracked is, at each.
SolveSpaceUI::PoseTrajectory SolveSpaceUI::SolvePoseTrajectoryAt(
        hGroup hg, const std::vector<double> &times, const std::vector<hEntity> &tracked) {
    PoseTrajectory tr = {};
    tr.solved = true;
    if(!PoseTimingReady(hg)) {
        tr.solved = false;
        return tr;
    }
    tr.dims = poseTiming.dims;
    std::vector<PoseWhen> when;
    for(double t : times) {
        PoseWhen w = WhenAt(t);
        tr.time.push_back(t);
        tr.s.push_back(w.s);
        tr.move.push_back((w.next >= 0 && w.blend >= 0.5) ? w.next : w.move);
        when.push_back(w);
    }
    tr.tracked = tracked;
    tr.trackedWhere.assign(tracked.size(), std::vector<Vector>(tr.time.size()));
    size_t count = tr.time.size(), dims = tr.dims.size();
    tr.value.assign(dims, std::vector<double>(count, 0));
    tr.speed.assign(dims, std::vector<double>(count, 0));
    tr.accel.assign(dims, std::vector<double>(count, 0));
    tr.points = poseTiming.points;
    size_t points = tr.points.size();
    std::vector<std::vector<Vector>> where(points, std::vector<Vector>(count));

    Group *g = SK.GetGroup(hg);
    const double s0 = g->poseS;
    const int editing = g->poseEditing;
    g->poseEditing = 0;
    // Where it's held, blended, if it is, to go back to.
    const int blendAt = g->poseBlendAt;
    const double blendTime = g->poseBlendTime;
    const std::vector<std::pair<hConstraint, double>> blendJoints = g->poseBlendJoints;
    std::vector<double> saved;
    for(const Param &p : SK.param) saved.push_back(p.val);
    auto restore = [&]() {
        size_t i = 0;
        for(Param &p : SK.param) p.val = saved[i++];
    };
    auto solveAt = [&](size_t i) {
        std::vector<std::pair<hConstraint, double>> joints;
        if(when[i].next >= 0 && PoseBlendedJoints(hg, when[i], &joints)) {
            HoldPoseBlended(hg, when[i], tr.time[i], joints);
        } else {
            SK.GetGroup(hg)->poseBlendAt = 0;
        }
        SK.GetGroup(hg)->poseS = tr.s[i];
        SolveGroup(hg, /*andFindFree=*/false);
        if(!SK.GetGroup(hg)->IsSolvedOkay()) tr.solved = false;
        for(size_t d = 0; d < dims; d++) {
            tr.value[d][i] = SK.GetConstraint(tr.dims[d])->MeasuredValue();
        }
        for(size_t d = 0; d < points; d++) {
            where[d][i] = SK.GetEntity(tr.points[d])->PointGetNum();
        }
        for(size_t d = 0; d < tr.tracked.size(); d++) {
            Entity *e = SK.entity.FindByIdNoOops(tr.tracked[d]);
            tr.trackedWhere[d][i] = e ? e->PointGetNum() : Vector::From(NAN, NAN, NAN);
        }
    };
    size_t nearest = 0;
    for(size_t i = 0; i < count; i++) {
        if(fabs(tr.s[i] - s0) < fabs(tr.s[nearest] - s0)) nearest = i;
    }
    for(size_t i = nearest + 1; i-- > 0;) solveAt(i);
    restore();
    for(size_t i = nearest + 1; i < count; i++) solveAt(i);
    restore();
    g = SK.GetGroup(hg);
    g->poseS = s0;
    g->poseEditing = editing;
    g->poseBlendAt = blendAt;
    g->poseBlendTime = blendTime;
    g->poseBlendJoints = blendJoints;
    SolveGroup(hg, /*andFindFree=*/false);
    restore();

    // Where two moves are blended, as the blend is solved for, if it is: as
    // the most of each in it is found, and plotted.
    std::vector<BlendAt> blended(count);
    std::vector<char> inBlend(count, 0);
    for(size_t i = 0; i < count; i++) {
        int at = when[i].next;
        if(at < 0 || at >= (int)poseTiming.blendWindows.size()) continue;
        const PoseBlendWindow &bw = poseTiming.blendWindows[at];
        if(!bw.solved || bw.value.size() != dims || bw.where.size() != points) continue;
        blended[i] = BlendRatesAt(bw, when[i], tr.time[i]);
        inBlend[i] = 1;
    }
    // Those driving the move are as its profile says; but where two moves are
    // blended, as above, or from the samples either side if the blend isn't
    // solved, as of the rest.
    for(size_t d = 0; d < dims; d++) {
        Constraint *c = SK.GetConstraint(tr.dims[d]);
        auto drives = [&](size_t i) {
            return when[i].next < 0 && c->TimedStateIn(tr.move[i] + 1) == Constraint::POSE_DRIVES;
        };
        for(size_t i = 0; i < count; i++) {
            int k = tr.move[i], to = k + 1;
            if(inBlend[i]) {
                tr.speed[d][i] = blended[i].speed[d];
                tr.accel[d][i] = blended[i].accel[d];
            } else if(drives(i)) {
                double sd, sdd, delta = c->poseValue[to] - c->poseValue[k];
                PoseSAtTime(hg, tr.time[i], &sd, &sdd);
                // At the end of a move, at rest.
                if(tr.time[i] > 0 && fabs(tr.s[i] - to) < 1e-12) sd = 0;
                tr.speed[d][i] = delta * sd;
                tr.accel[d][i] = delta * sdd;
            } else {
                size_t lo = (i > 0) ? i - 1 : i, hi = (i + 1 < count) ? i + 1 : i;
                double dt = tr.time[hi] - tr.time[lo];
                tr.speed[d][i] = (dt > 0) ? (tr.value[d][hi] - tr.value[d][lo]) / dt : 0;
            }
        }
        // Those not driving, how fast their speeds change, likewise.
        for(size_t i = 0; i < count; i++) {
            if(inBlend[i] || drives(i)) continue;
            size_t lo = (i > 0) ? i - 1 : i, hi = (i + 1 < count) ? i + 1 : i;
            double dt = tr.time[hi] - tr.time[lo];
            tr.accel[d][i] = (dt > 0) ? (tr.speed[d][hi] - tr.speed[d][lo]) / dt : 0;
        }
    }
    // And the points: how far each has gone along its path, and how fast it
    // goes, and speeds up, in whatever direction, from the samples either
    // side; or in a blend, as above.
    tr.pointTravel.assign(points, std::vector<double>(count, 0));
    tr.pointSpeed.assign(points, std::vector<double>(count, 0));
    tr.pointAccel.assign(points, std::vector<double>(count, 0));
    for(size_t d = 0; d < points; d++) {
        std::vector<Vector> velocity(count);
        for(size_t i = 0; i < count; i++) {
            if(i > 0) {
                tr.pointTravel[d][i] = tr.pointTravel[d][i - 1] +
                                       where[d][i].Minus(where[d][i - 1]).Magnitude();
            }
            size_t lo = (i > 0) ? i - 1 : i, hi = (i + 1 < count) ? i + 1 : i;
            double dt = tr.time[hi] - tr.time[lo];
            velocity[i] = (dt > 0) ? where[d][hi].Minus(where[d][lo]).ScaledBy(1 / dt)
                                   : Vector::From(0, 0, 0);
            tr.pointSpeed[d][i] = velocity[i].Magnitude();
        }
        for(size_t i = 0; i < count; i++) {
            size_t lo = (i > 0) ? i - 1 : i, hi = (i + 1 < count) ? i + 1 : i;
            double dt = tr.time[hi] - tr.time[lo];
            tr.pointAccel[d][i] =
                (dt > 0) ? velocity[hi].Minus(velocity[lo]).ScaledBy(1 / dt).Magnitude() : 0;
        }
        for(size_t i = 0; i < count; i++) {
            if(!inBlend[i]) continue;
            tr.pointSpeed[d][i] = blended[i].velocity[d].Magnitude();
            tr.pointAccel[d][i] = blended[i].acceleration[d].Magnitude();
        }
    }
    return tr;
}

// What the dimensions that drive any move do at each of these times, from the
// first pose, without solving again: from the walk, which has just been done.
// Those driving the move that a time is in go in proportion to how far S is
// along it, at the speed and acceleration of S there; the rest as their values
// at the walk's steps take them, with their rates of change along S found at
// each step from the steps either side, and in between from those.
SolveSpaceUI::PoseTrajectory SolveSpaceUI::PoseCurves(hGroup hg, const std::vector<double> &times) {
    PoseTrajectory tr = {};
    const auto &tm = poseTiming;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || g->PoseCount() < 2 || tm.group != hg ||
       (int)tm.moves.size() != g->PoseCount() - 1 || tm.steps < 1 ||
       tm.start.size() != tm.moves.size()) {
        return tr;
    }
    tr.solved = true;
    tr.dims = tm.dims;
    size_t dims = tr.dims.size(), count = times.size();
    tr.value.assign(dims, std::vector<double>(count, NAN));
    tr.speed.assign(dims, std::vector<double>(count, NAN));
    tr.accel.assign(dims, std::vector<double>(count, NAN));
    int steps = tm.steps;
    const double h = 1.0 / steps;
    // And the points: how far each has gone at each step of the walk, along
    // the path from one step to the next.
    tr.points = tm.points;
    size_t points = min(tr.points.size(), tm.pointValues.size());
    tr.points.resize(points);
    tr.pointTravel.assign(points, std::vector<double>(count, NAN));
    tr.pointSpeed.assign(points, std::vector<double>(count, NAN));
    tr.pointAccel.assign(points, std::vector<double>(count, NAN));
    std::vector<std::vector<double>> gone(points);
    for(size_t d = 0; d < points; d++) {
        const std::vector<Vector> &y = tm.pointValues[d];
        gone[d].assign(y.size(), 0);
        for(size_t a = 1; a < y.size(); a++) {
            double step = (Finite(y[a]) && Finite(y[a - 1])) ? y[a].Minus(y[a - 1]).Magnitude() : 0;
            gone[d][a] = gone[d][a - 1] + step;
        }
    }
    // Each at time tau into move k: their values, how fast they change, and
    // how fast that does; and of the points, how far each has gone, where it
    // is, and how fast that changes, and how fast that does.
    struct At {
        std::vector<double> value, speed, accel, travel;
        std::vector<Vector> where, velocity, acceleration;
    };
    auto evaluate = [&](int k, double tau) {
        At at;
        at.value.assign(dims, NAN);
        at.speed.assign(dims, NAN);
        at.accel.assign(dims, NAN);
        at.travel.assign(points, NAN);
        at.where.assign(points, Vector::From(NAN, NAN, NAN));
        at.velocity.assign(points, Vector::From(NAN, NAN, NAN));
        at.acceleration.assign(points, Vector::From(NAN, NAN, NAN));
        Profile p = ProfileOfMove(tm.moves[k]);
        double s, sd, sdd;
        ProfileAt(p, tau, &s, &sd, &sdd);
        int to = k + 1;
        for(size_t d = 0; d < dims; d++) {
            Constraint *c = SK.constraint.FindByIdNoOops(tr.dims[d]);
            if(!c) continue;
            if(c->TimedStateIn(to) == Constraint::POSE_DRIVES) {
                double from = c->poseValue[k], delta = c->poseValue[to] - from;
                at.value[d] = from + delta * s;
                at.speed[d] = delta * sd;
                at.accel[d] = delta * sdd;
                continue;
            }
            if(d >= tm.values.size()) continue;
            const std::vector<double> &y = tm.values[d];
            // Its value at step j of the move, and how fast that changes along
            // S there, and how fast that does.
            auto value = [&](int j) {
                int a = k * steps + j;
                return (a >= 0 && a < (int)y.size()) ? y[a] : NAN;
            };
            auto d1 = [&](int j) {
                int lo = max(0, j - 1), hi = min(steps, j + 1);
                return (value(hi) - value(lo)) / ((hi - lo) * h);
            };
            auto d2 = [&](int j) {
                if(steps < 2) return 0.0;
                j = max(1, min(steps - 1, j));
                return (value(j + 1) - 2 * value(j) + value(j - 1)) / (h * h);
            };
            double u = s * steps;
            int j = max(0, min(steps - 1, (int)floor(u)));
            double f = u - j,
                   dy = d1(j) + f * (d1(j + 1) - d1(j)),
                   ddy = d2(j) + f * (d2(j + 1) - d2(j));
            at.value[d] = value(j) + f * (value(j + 1) - value(j));
            at.speed[d] = dy * sd;
            at.accel[d] = ddy * sd * sd + dy * sdd;
        }
        // Likewise for the points, going in any direction.
        for(size_t d = 0; d < points; d++) {
            const std::vector<Vector> &y = tm.pointValues[d];
            auto where = [&](int j) {
                int a = k * steps + j;
                return (a >= 0 && a < (int)y.size()) ? y[a] : Vector::From(NAN, NAN, NAN);
            };
            auto d1 = [&](int j) {
                int lo = max(0, j - 1), hi = min(steps, j + 1);
                return where(hi).Minus(where(lo)).ScaledBy(1.0 / ((hi - lo) * h));
            };
            auto d2 = [&](int j) {
                if(steps < 2) return Vector::From(0, 0, 0);
                j = max(1, min(steps - 1, j));
                return where(j + 1).Minus(where(j).ScaledBy(2)).Plus(where(j - 1))
                    .ScaledBy(1.0 / (h * h));
            };
            double u = s * steps;
            int j = max(0, min(steps - 1, (int)floor(u)));
            double f = u - j;
            Vector dy = d1(j).Plus(d1(j + 1).Minus(d1(j)).ScaledBy(f)),
                   ddy = d2(j).Plus(d2(j + 1).Minus(d2(j)).ScaledBy(f));
            int a = k * steps + j;
            if(a + 1 < (int)gone[d].size()) {
                at.travel[d] = gone[d][a] + f * (gone[d][a + 1] - gone[d][a]);
            }
            at.where[d] = where(j).Plus(where(j + 1).Minus(where(j)).ScaledBy(f));
            at.velocity[d] = dy.ScaledBy(sd);
            at.acceleration[d] = ddy.ScaledBy(sd * sd).Plus(dy.ScaledBy(sdd));
        }
        return at;
    };
    for(size_t i = 0; i < count; i++) {
        PoseWhen w = WhenAt(times[i]);
        tr.time.push_back(times[i]);
        tr.s.push_back(w.s);
        tr.move.push_back((w.next >= 0 && w.blend >= 0.5) ? w.next : w.move);
        At at = evaluate(w.move, w.local);
        const PoseBlendWindow *bw = (w.next >= 0 && w.next < (int)tm.blendWindows.size() &&
                                     tm.blendWindows[w.next].solved)
                                        ? &tm.blendWindows[w.next] : NULL;
        if(bw) {
            // Where two moves are blended, as solved for through the blend,
            // as the most of each in it is found.
            BlendAt b = BlendRatesAt(*bw, w, times[i]);
            for(size_t d = 0; d < dims && d < b.value.size(); d++) {
                at.value[d] = b.value[d];
                at.speed[d] = b.speed[d];
                at.accel[d] = b.accel[d];
            }
            double u = (times[i] - bw->t0) / bw->h;
            int last = (int)bw->value[0].size() - 1;
            if(dims == 0) last = (int)bw->where[0].size() - 1;
            u = max(0.0, min((double)last, u));
            int j = min(last - 1, (int)floor(u));
            double f = u - j;
            // And how far each point has gone: to where the blend starts,
            // along the move to the pose, then along the blend.
            At from = evaluate(w.move, tm.moves[w.move].time - tm.blend[w.next]);
            for(size_t d = 0; d < points; d++) {
                const std::vector<Vector> &y = bw->where[d];
                if(d < b.velocity.size()) {
                    at.velocity[d] = b.velocity[d];
                    at.acceleration[d] = b.acceleration[d];
                }
                double gone = from.travel[d];
                for(int k = 1; k <= j; k++) gone += y[k].Minus(y[k - 1]).Magnitude();
                gone += f * y[j + 1].Minus(y[j]).Magnitude();
                at.travel[d] = gone;
            }
        } else if(w.next >= 0) {
            // Where two moves are blended, from the one to the other: their
            // values, and so how fast those change, and how fast that does,
            // as the blend goes.
            At b = evaluate(w.next, w.nextLocal);
            double l = w.blend, dl = w.blendRate, ddl = w.blendAccel;
            for(size_t d = 0; d < dims; d++) {
                double dv = b.value[d] - at.value[d], ds = b.speed[d] - at.speed[d],
                       da = b.accel[d] - at.accel[d];
                at.accel[d] += l * da + 2 * dl * ds + ddl * dv;
                at.speed[d] += l * ds + dl * dv;
                at.value[d] += l * dv;
            }
            for(size_t d = 0; d < points; d++) {
                Vector dv = b.where[d].Minus(at.where[d]),
                       ds = b.velocity[d].Minus(at.velocity[d]),
                       da = b.acceleration[d].Minus(at.acceleration[d]);
                at.acceleration[d] = at.acceleration[d].Plus(da.ScaledBy(l))
                    .Plus(ds.ScaledBy(2 * dl)).Plus(dv.ScaledBy(ddl));
                at.velocity[d] = at.velocity[d].Plus(ds.ScaledBy(l)).Plus(dv.ScaledBy(dl));
                at.travel[d] += l * (b.travel[d] - at.travel[d]);
            }
        }
        for(size_t d = 0; d < dims; d++) {
            tr.value[d][i] = at.value[d];
            tr.speed[d][i] = at.speed[d];
            tr.accel[d][i] = at.accel[d];
        }
        for(size_t d = 0; d < points; d++) {
            tr.pointTravel[d][i] = at.travel[d];
            if(Finite(at.velocity[d]) && Finite(at.acceleration[d])) {
                tr.pointSpeed[d][i] = at.velocity[d].Magnitude();
                tr.pointAccel[d][i] = at.acceleration[d].Magnitude();
            }
        }
    }
    return tr;
}

// A dimension's units, and the factor from its internal ones, in which it
// is shown and exported: degrees for angles, the units of the sketch for
// distances, and none for ratios.
static std::string UnitOf(const Constraint &c, double *scale) {
    *scale = 1;
    if(c.type == Constraint::Type::ANGLE) return "deg";
    if(c.ValueIsDistance()) {
        *scale = 1 / SS.MmPerUnit();
        return SS.UnitName();
    }
    return "";
}

// Export what the dimensions that drive any move do through all of them: a
// table, as comma separated values, of the time, S, the move, and each one's
// value, speed and acceleration; and plots of those, as an SVG, each against
// time, with the poses marked, and the limits. And likewise of the points
// that they place, how far each has gone along its path, and how fast it
// goes, and speeds up.
bool SolveSpaceUI::ExportPoseTrajectory(hGroup hg, const Platform::Path &csv,
                                        const Platform::Path &svg, std::string *whyNot) {
    std::string why;
    if(!PoseMovesArriveAsDefined(hg, &why)) {
        Error(_("The moves don't arrive at their poses as they're defined, so they "
                "weren't exported:%s"), why.c_str());
        return false;
    }
    PoseTrajectory tr = SamplePoseTrajectory(hg, 100);
    // Nor where the sketch can't be solved, as no other format is; said, or
    // told why.
    if(!tr.solved || tr.time.empty()) {
        why = tr.time.empty()
            ? "the moves aren't timed: turn on pose mode, with two poses or more"
            : "the moves can't be solved all the way";
        if(whyNot) {
            *whyNot = why;
        } else {
            Error(_("Couldn't export the moves: %s."), why.c_str());
        }
        return false;
    }
    size_t count = tr.time.size();

    // Of each, its name and units, and three series.
    struct Panel {
        std::string                 name, unit;
        double                      scale;
        const std::vector<double>   *series[3];
        const char                  *labels[3];
        double                      limits[3];
    };
    std::vector<Panel> panels;
    for(size_t d = 0; d < tr.dims.size(); d++) {
        Constraint *c = SK.GetConstraint(tr.dims[d]);
        Panel p = {};
        p.unit = UnitOf(*c, &p.scale);
        p.name = c->DescriptionString();
        p.series[0] = &tr.value[d];
        p.series[1] = &tr.speed[d];
        p.series[2] = &tr.accel[d];
        p.labels[0] = "value";
        p.labels[1] = "speed";
        p.labels[2] = "accel";
        p.limits[1] = c->maxSpeed;
        p.limits[2] = c->maxAccel;
        panels.push_back(p);
    }
    for(size_t d = 0; d < tr.points.size() && d < poseTiming.pointDims.size(); d++) {
        Panel p = {};
        p.unit = SS.UnitName();
        p.scale = 1 / SS.MmPerUnit();
        p.name = PosePointName(tr.points[d], poseTiming.pointDims[d]);
        if(const Group::PointMotion *pm = SK.GetGroup(hg)->PointMotionOf(tr.points[d])) {
            p.limits[1] = pm->maxSpeed;
            p.limits[2] = pm->maxAccel;
        }
        p.series[0] = &tr.pointTravel[d];
        p.series[1] = &tr.pointSpeed[d];
        p.series[2] = &tr.pointAccel[d];
        p.labels[0] = "travelled";
        p.labels[1] = "speed";
        p.labels[2] = "accel";
        panels.push_back(p);
    }
    size_t dims = panels.size();

    std::string out = "time (s),S,move";
    for(const Panel &p : panels) {
        std::string u = p.unit.empty() ? "" : " (" + p.unit + ")",
                    us = p.unit.empty() ? " (/s)" : " (" + p.unit + "/s)",
                    uss = p.unit.empty() ? " (/s^2)" : " (" + p.unit + "/s^2)",
                    first = (std::string(p.labels[0]) == "value") ? "" : std::string(" ") + p.labels[0];
        out += "," + p.name + first + u + "," + p.name + " speed" + us + "," +
               p.name + " accel" + uss;
    }
    out += "\n";
    for(size_t i = 0; i < count; i++) {
        int k = tr.move[i];
        out += ssprintf("%.6f,%.9g,%s-%s", tr.time[i], tr.s[i],
                        SK.GetGroup(hg)->PoseTitle(k).c_str(),
                        SK.GetGroup(hg)->PoseTitle(k + 1).c_str());
        for(const Panel &p : panels) {
            // Adding zero makes any negative zero plain zero.
            out += ssprintf(",%.9g,%.9g,%.9g", (*p.series[0])[i] * p.scale + 0.0,
                            (*p.series[1])[i] * p.scale + 0.0, (*p.series[2])[i] * p.scale + 0.0);
        }
        out += "\n";
    }
    if(!Platform::WriteFile(csv, out)) return false;

    // For each, a panel of three plots, one above the next.
    const double W = 900, plotW = 760, plotH = 120, left = 110, gap = 40, titleH = 30;
    const double panelH = titleH + 3 * (plotH + gap);
    double total = tr.time.back();
    std::string s = ssprintf("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%.0f\" "
                             "height=\"%.0f\" font-family=\"sans-serif\" font-size=\"12\">\n"
                             "<rect width=\"100%%\" height=\"100%%\" fill=\"white\"/>\n",
                             W, panelH * dims + 20);
    std::vector<double> boundaries = { 0 };
    for(size_t i = 0; i < count; i++) {
        if(i + 1 < count && tr.move[i + 1] != tr.move[i]) boundaries.push_back(tr.time[i]);
    }
    boundaries.push_back(total);
    for(size_t d = 0; d < dims; d++) {
        const Panel &panel = panels[d];
        double top = d * panelH + 10;
        s += ssprintf("<text x=\"10\" y=\"%.1f\" font-size=\"15\" font-weight=\"bold\">%s</text>\n",
                      top + 18, panel.name.c_str());
        const std::vector<double> *const *series = panel.series;
        const char *const *labels = panel.labels;
        const double *limits = panel.limits;
        for(int q = 0; q < 3; q++) {
            double y0 = top + titleH + q * (plotH + gap);
            double lo = INFINITY, hi = -INFINITY;
            for(double v : *series[q]) {
                lo = min(lo, v * panel.scale);
                hi = max(hi, v * panel.scale);
            }
            if(limits[q] > 0) {
                lo = min(lo, -limits[q] * panel.scale);
                hi = max(hi, limits[q] * panel.scale);
            }
            if(!(hi > lo)) {
                lo -= 1;
                hi += 1;
            }
            auto X = [&](double t) { return left + plotW * t / max(total, 1e-9); };
            auto Y = [&](double v) { return y0 + plotH * (hi - v) / (hi - lo); };
            std::string u = panel.unit + (q == 1 ? "/s" : q == 2 ? "/s^2" : "");
            s += ssprintf("<rect x=\"%.1f\" y=\"%.1f\" width=\"%.1f\" height=\"%.1f\" "
                          "fill=\"none\" stroke=\"#999\"/>\n", left, y0, plotW, plotH);
            s += ssprintf("<text x=\"10\" y=\"%.1f\">%s</text>\n", y0 + plotH / 2, labels[q]);
            s += ssprintf("<text x=\"10\" y=\"%.1f\" fill=\"#666\">%s</text>\n",
                          y0 + plotH / 2 + 15, u.c_str());
            s += ssprintf("<text x=\"%.1f\" y=\"%.1f\" text-anchor=\"end\" fill=\"#666\">%.4g</text>\n",
                          left - 5, y0 + 10, hi);
            s += ssprintf("<text x=\"%.1f\" y=\"%.1f\" text-anchor=\"end\" fill=\"#666\">%.4g</text>\n",
                          left - 5, y0 + plotH, lo);
            // The poses, with the time of each.
            for(size_t b = 0; b < boundaries.size(); b++) {
                s += ssprintf("<line x1=\"%.1f\" y1=\"%.1f\" x2=\"%.1f\" y2=\"%.1f\" "
                              "stroke=\"#bbb\" stroke-dasharray=\"4 3\"/>\n",
                              X(boundaries[b]), y0, X(boundaries[b]), y0 + plotH);
                if(q == 2) {
                    s += ssprintf("<text x=\"%.1f\" y=\"%.1f\" text-anchor=\"middle\" "
                                  "fill=\"#666\">%c %.3g s</text>\n", X(boundaries[b]),
                                  y0 + plotH + 15, Group::PoseName((int)b), boundaries[b]);
                }
            }
            if(lo < 0 && hi > 0) {
                s += ssprintf("<line x1=\"%.1f\" y1=\"%.1f\" x2=\"%.1f\" y2=\"%.1f\" "
                              "stroke=\"#ddd\"/>\n", left, Y(0), left + plotW, Y(0));
            }
            if(limits[q] > 0) {
                for(double sign : { 1.0, -1.0 }) {
                    double v = sign * limits[q] * panel.scale;
                    s += ssprintf("<line x1=\"%.1f\" y1=\"%.1f\" x2=\"%.1f\" y2=\"%.1f\" "
                                  "stroke=\"#d33\" stroke-dasharray=\"6 3\"/>\n",
                                  left, Y(v), left + plotW, Y(v));
                }
            }
            std::string points;
            for(size_t i = 0; i < count; i++) {
                points += ssprintf("%.2f,%.2f ", X(tr.time[i]), Y((*series[q])[i] * panel.scale));
            }
            s += "<polyline fill=\"none\" stroke=\"#1565c0\" stroke-width=\"1.5\" points=\"" +
                 points + "\"/>\n";
        }
    }
    s += "</svg>\n";
    return Platform::WriteFile(svg, s);
}

} // namespace SolveSpace
