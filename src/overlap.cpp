//-----------------------------------------------------------------------------
// Overlap rules: between two things, each a point or a curve, or what it's
// part of, a closed loop, filled, or a rigid body; that the first is always
// all inside the second, always overlaps it, never overlaps it, or is never
// all inside it. Measured from the curves as they are, finely, then exactly;
// and where a solve breaks one, held where the two touch, as a stop, as a
// limit is: there, the place on each, held so far apart along the way across,
// as an equation, and solved again; till none is broken, or it can't be.
//-----------------------------------------------------------------------------
#include <functional>
#include <tuple>
#include "solvespace.h"

namespace SolveSpace {

namespace {

// What it's all measured in: a workplane, flattened onto it, where what's
// closed is filled; or 3d, where nothing is.
struct Frame {
    bool   flat = false;
    Vector o, n, u, v;
    Vector Flat(Vector p) const {
        if(!flat) return p;
        return p.Minus(n.ScaledBy(p.Minus(o).Dot(n)));
    }
    Point2d In2d(Vector p) const {
        Vector d = p.Minus(o);
        return Point2d::From(d.Dot(u), d.Dot(v));
    }
};

// A point, or a curve, as a way along it: on a line, 0 to 1; on a circle or
// an arc, the angle; on a cubic, its own t. And places along it, as close
// together as finds what's nearest, flattened.
struct Curve {
    hEntity             h;
    int                 type = 0;   // 0 point, 1 line, 2 circle or arc, 3 cubic
    bool                closed = false;
    double              t0 = 0, t1 = 0;
    Vector              p, c, u, v;
    double              r = 0;
    std::vector<double> ts;
    std::vector<Vector> at;
    Vector              lo, hi;

    Vector At3d(double t) const {
        switch(type) {
            case 0: return p;
            case 1: return SK.GetEntity(SK.GetEntity(h)->point[0])->PointGetNum().Plus(
                        SK.GetEntity(SK.GetEntity(h)->point[1])->PointGetNum().Minus(
                            SK.GetEntity(SK.GetEntity(h)->point[0])->PointGetNum()).ScaledBy(t));
            case 2: return c.Plus(u.ScaledBy(r * cos(t))).Plus(v.ScaledBy(r * sin(t)));
            default: return SK.GetEntity(h)->CubicAtNum(t, 0);
        }
    }
    double Wrap(double t) const {
        if(!closed || type != 2) return max(t0, min(t1, t));
        double span = t1 - t0;
        while(t < t0) t += span;
        while(t > t1) t -= span;
        return t;
    }
    ConstraintBase::OverlapWitness Witness(double t) const {
        ConstraintBase::OverlapWitness w = {};
        w.entity = h;
        w.t = t;
        if(type == 2) w.dir = At3d(t).Minus(c).WithMagnitude(1);
        return w;
    }
};

struct Shape {
    std::vector<Curve>                  curves;
    bool                                region = false;
    std::vector<std::vector<Point2d>>   loops;
    Vector                              lo, hi;
    double Size() const { return max(hi.Minus(lo).Magnitude(), 1e3 * LENGTH_EPS); }
};

bool IsCurveType(const Entity *e) {
    switch(e->type) {
        case Entity::Type::LINE_SEGMENT:
        case Entity::Type::CIRCLE:
        case Entity::Type::ARC_OF_CIRCLE:
        case Entity::Type::CUBIC:
        case Entity::Type::CUBIC_PERIODIC:
            return true;
        default:
            return false;
    }
}

// Its places, flattened, and the box round them.
bool MakeCurve(hEntity he, const Frame &f, Curve *cv) {
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(!e) return false;
    cv->h = he;
    if(e->IsPoint()) {
        cv->type = 0;
        cv->p = e->PointGetNum();
        cv->ts = { 0 };
    } else if(e->type == Entity::Type::LINE_SEGMENT) {
        cv->type = 1;
        cv->t0 = 0;
        cv->t1 = 1;
        cv->ts = { 0, 1 };
    } else if(e->type == Entity::Type::CIRCLE || e->type == Entity::Type::ARC_OF_CIRCLE) {
        cv->type = 2;
        Quaternion q = e->Normal()->NormalGetNum();
        cv->u = q.RotationU();
        cv->v = q.RotationV();
        cv->c = SK.GetEntity(e->point[0])->PointGetNum();
        cv->r = e->CircleGetRadiusNum();
        double dtheta = 2 * PI;
        if(e->type == Entity::Type::ARC_OF_CIRCLE) {
            double ta, tb;
            e->ArcGetAngles(&ta, &tb, &dtheta);
            cv->t0 = ta;
        } else {
            cv->t0 = 0;
            cv->closed = true;
        }
        cv->t1 = cv->t0 + dtheta;
        int n = max(4, (int)ceil(96 * dtheta / (2 * PI)));
        for(int i = 0; i <= n; i++) cv->ts.push_back(cv->t0 + dtheta * i / n);
    } else if(e->type == Entity::Type::CUBIC || e->type == Entity::Type::CUBIC_PERIODIC) {
        cv->type = 3;
        cv->closed = (e->type == Entity::Type::CUBIC_PERIODIC);
        int segments = e->CubicSegments();
        cv->t0 = 0;
        cv->t1 = segments;
        int n = 24 * segments;
        for(int i = 0; i <= n; i++) cv->ts.push_back((double)segments * i / n);
    } else {
        return false;
    }
    cv->lo = Vector::From(VERY_POSITIVE, VERY_POSITIVE, VERY_POSITIVE);
    cv->hi = cv->lo.ScaledBy(-1);
    for(double t : cv->ts) {
        Vector p = f.Flat(cv->At3d(t));
        cv->at.push_back(p);
        cv->lo = Vector::From(min(cv->lo.x, p.x), min(cv->lo.y, p.y), min(cv->lo.z, p.z));
        cv->hi = Vector::From(max(cv->hi.x, p.x), max(cv->hi.y, p.y), max(cv->hi.z, p.z));
    }
    return true;
}

double BoxGap(const Vector &alo, const Vector &ahi, const Vector &blo, const Vector &bhi) {
    double dx = max(0.0, max(alo.x - bhi.x, blo.x - ahi.x)),
           dy = max(0.0, max(alo.y - bhi.y, blo.y - ahi.y)),
           dz = max(0.0, max(alo.z - bhi.z, blo.z - ahi.z));
    return sqrt(dx * dx + dy * dy + dz * dz);
}

// The nearest places on two short lines, as how far along each.
double SegmentGap(Vector p1, Vector q1, Vector p2, Vector q2, double *s, double *t) {
    Vector d1 = q1.Minus(p1), d2 = q2.Minus(p2), r = p1.Minus(p2);
    double a = d1.Dot(d1), e = d2.Dot(d2), ff = d2.Dot(r);
    if(a <= 1e-30 && e <= 1e-30) {
        *s = *t = 0;
        return r.Magnitude();
    }
    if(a <= 1e-30) {
        *s = 0;
        *t = max(0.0, min(1.0, ff / e));
    } else {
        double c = d1.Dot(r);
        if(e <= 1e-30) {
            *t = 0;
            *s = max(0.0, min(1.0, -c / a));
        } else {
            double b = d1.Dot(d2), den = a * e - b * b;
            *s = (den > 1e-30) ? max(0.0, min(1.0, (b * ff - c * e) / den)) : 0;
            *t = (b * *s + ff) / e;
            if(*t < 0) {
                *t = 0;
                *s = max(0.0, min(1.0, -c / a));
            } else if(*t > 1) {
                *t = 1;
                *s = max(0.0, min(1.0, (b - c) / a));
            }
        }
    }
    return p1.Plus(d1.ScaledBy(*s)).Minus(p2.Plus(d2.ScaledBy(*t))).Magnitude();
}

// Least of f between lo and hi, near where it's least: by golden sections.
double Golden(const std::function<double(double)> &f, double lo, double hi, double *best) {
    const double g = (sqrt(5.0) - 1) / 2;
    double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = f(x1), f2 = f(x2);
    for(int i = 0; i < 40 && hi - lo > 1e-12; i++) {
        if(f1 < f2) {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - g * (hi - lo);
            f1 = f(x1);
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + g * (hi - lo);
            f2 = f(x2);
        }
    }
    double x = (f1 < f2) ? x1 : x2;
    *best = min(f1, f2);
    return x;
}

// Between the places either side of the one at i.
void Bracket(const Curve &cv, int i, double *lo, double *hi) {
    int n = (int)cv.ts.size();
    *lo = cv.ts[max(0, i - 1)];
    *hi = cv.ts[min(n - 1, i + 1)];
    if(cv.closed && cv.type == 2) {
        double step = (cv.t1 - cv.t0) / (n - 1);
        *lo = cv.ts[i] - step;
        *hi = cv.ts[i] + step;
    }
}

// The nearest place on any of a shape's curves to p: which, where along it,
// and how far.
struct Near {
    int    curve = -1;
    double t = 0, d = VERY_POSITIVE;
    Vector at;
};
Near NearestTo(const Shape &s, Vector p, const Frame &f) {
    Near best;
    for(size_t i = 0; i < s.curves.size(); i++) {
        const Curve &cv = s.curves[i];
        if(BoxGap(cv.lo, cv.hi, p, p) > best.d) continue;
        if(cv.type == 0) {
            double d = cv.at[0].Minus(p).Magnitude();
            if(d < best.d) {
                best.curve = (int)i;
                best.d = d;
                best.at = cv.at[0];
            }
            continue;
        }
        int bi = -1;
        double bs = 0, bd = VERY_POSITIVE, dummy;
        for(size_t k = 0; k + 1 < cv.at.size(); k++) {
            double s1;
            double d = SegmentGap(cv.at[k], cv.at[k + 1], p, p, &s1, &dummy);
            if(d < bd) {
                bd = d;
                bi = (int)k;
                bs = s1;
            }
        }
        if(bi < 0 || bd > best.d + 1e-9) continue;
        // Then exactly, along the curve itself.
        int ki = (bs < 0.5) ? bi : bi + 1;
        double lo, hi, fbest;
        Bracket(cv, ki, &lo, &hi);
        double t = Golden([&](double x) {
            return f.Flat(cv.At3d(cv.Wrap(x))).Minus(p).MagSquared();
        }, lo, hi, &fbest);
        t = cv.Wrap(t);
        Vector at = f.Flat(cv.At3d(t));
        double d = at.Minus(p).Magnitude();
        if(d < best.d) {
            best.curve = (int)i;
            best.t = t;
            best.d = d;
            best.at = at;
        }
    }
    return best;
}

// The nearest places on two shapes' curves, exactly, and how far apart.
struct Pair {
    Near a, b;
    double d = VERY_POSITIVE;
};
Pair NearestPair(const Shape &A, const Shape &B, const Frame &f) {
    Pair best;
    int ia = -1, ib = -1, ka = 0, kb = 0;
    double sa = 0, sb = 0;
    for(size_t i = 0; i < A.curves.size(); i++) {
        const Curve &ca = A.curves[i];
        for(size_t j = 0; j < B.curves.size(); j++) {
            const Curve &cb = B.curves[j];
            if(BoxGap(ca.lo, ca.hi, cb.lo, cb.hi) > best.d) continue;
            size_t na = max((size_t)1, ca.at.size() - 1), nb = max((size_t)1, cb.at.size() - 1);
            for(size_t k = 0; k < na; k++) {
                Vector a0 = ca.at[k], a1 = ca.at[min(k + 1, ca.at.size() - 1)];
                for(size_t m = 0; m < nb; m++) {
                    Vector b0 = cb.at[m], b1 = cb.at[min(m + 1, cb.at.size() - 1)];
                    double s, t, d = SegmentGap(a0, a1, b0, b1, &s, &t);
                    if(d < best.d) {
                        best.d = d;
                        ia = (int)i;
                        ib = (int)j;
                        ka = (int)k;
                        kb = (int)m;
                        sa = s;
                        sb = t;
                    }
                }
            }
        }
    }
    if(ia < 0) return best;
    const Curve &ca = A.curves[ia], &cb = B.curves[ib];
    auto start = [](const Curve &cv, int k, double s) {
        if(cv.type == 0) return 0.0;
        int n = (int)cv.ts.size();
        double t0 = cv.ts[k], t1 = cv.ts[min(k + 1, n - 1)];
        return t0 + (t1 - t0) * s;
    };
    double ta = start(ca, ka, sa), tb = start(cb, kb, sb);
    // Nearer, each along its curve in turn, from where the other is.
    // Within two places either way of where it is.
    auto along = [&](const Curve &cv, double t, Vector to) {
        if(cv.type == 0) return 0.0;
        double step = (cv.t1 - cv.t0) / max(1, (int)cv.ts.size() - 1), fbest;
        double x = Golden([&](double y) {
            return f.Flat(cv.At3d(cv.Wrap(y))).Minus(to).MagSquared();
        }, t - 2 * step, t + 2 * step, &fbest);
        return cv.Wrap(x);
    };
    for(int it = 0; it < 8; it++) {
        Vector pb = f.Flat(cb.At3d(tb));
        ta = along(ca, ta, pb);
        Vector pa = f.Flat(ca.At3d(ta));
        tb = along(cb, tb, pa);
    }
    best.a.curve = ia;
    best.a.t = ta;
    best.a.at = f.Flat(ca.At3d(ta));
    best.b.curve = ib;
    best.b.t = tb;
    best.b.at = f.Flat(cb.At3d(tb));
    best.d = best.a.at.Minus(best.b.at).Magnitude();
    return best;
}

bool InLoops(const Shape &s, const Frame &f, Vector p) {
    Point2d q = f.In2d(p);
    bool in = false;
    for(const std::vector<Point2d> &loop : s.loops) {
        size_t n = loop.size();
        for(size_t i = 0, j = n - 1; i < n; j = i++) {
            const Point2d &a = loop[i], &b = loop[j];
            if((a.y > q.y) != (b.y > q.y) &&
               q.x < (b.x - a.x) * (q.y - a.y) / (b.y - a.y) + a.x) {
                in = !in;
            }
        }
    }
    return in;
}

// The way out of a region from a place on its edge: square to the curve
// there, in the plane, away from inside.
Vector OutwardAt(const Shape &s, const Frame &f, const Near &at) {
    const Curve &cv = s.curves[at.curve];
    double h = max(1e-7, 1e-6 * (cv.t1 - cv.t0));
    Vector tangent = f.Flat(cv.At3d(cv.Wrap(at.t + h))).Minus(f.Flat(cv.At3d(cv.Wrap(at.t - h))));
    Vector n = tangent.Cross(f.n);
    if(n.Magnitude() < 1e-30) return Vector::From(0, 0, 0);
    n = n.WithMagnitude(1);
    double probe = max(1e2 * LENGTH_EPS, 1e-3 * s.Size());
    if(InLoops(s, f, at.at.Plus(n.ScaledBy(probe)))) n = n.ScaledBy(-1);
    return n;
}

// How far p is outside a region, or as negative, inside; with the nearest
// place on its edge, and the way out there.
double SignedGap(const Shape &s, const Frame &f, Vector p, Near *edge, Vector *out) {
    *edge = NearestTo(s, p, f);
    *out = OutwardAt(s, f, *edge);
    double band = max(1e2 * LENGTH_EPS, 2e-3 * s.Size());
    bool outside = (edge->d > band) ? !InLoops(s, f, p) : (p.Minus(edge->at).Dot(*out) >= 0);
    return outside ? edge->d : -edge->d;
}

// Of a shape's places, the one furthest out of a region, or deepest in, and
// how far; exactly, along its curve.
struct Extreme {
    int    curve = -1;
    double t = 0, gap = 0;
    Vector at;
    Near   edge;
    Vector out;
};
Extreme ExtremeGap(const Shape &A, const Shape &B, const Frame &f, bool outermost) {
    Extreme best;
    double sign = outermost ? -1 : 1;
    double bestKey = VERY_POSITIVE;
    int bestK = 0;
    for(size_t i = 0; i < A.curves.size(); i++) {
        const Curve &ca = A.curves[i];
        for(size_t k = 0; k < ca.at.size(); k++) {
            Near e;
            Vector out;
            double g = SignedGap(B, f, ca.at[k], &e, &out);
            if(sign * g < bestKey) {
                bestKey = sign * g;
                best.curve = (int)i;
                bestK = (int)k;
                best.t = ca.ts[k];
            }
        }
    }
    if(best.curve < 0) return best;
    const Curve &ca = A.curves[best.curve];
    if(ca.type != 0) {
        double lo, hi, fbest;
        Bracket(ca, bestK, &lo, &hi);
        best.t = ca.Wrap(Golden([&](double x) {
            Near e;
            Vector out;
            return sign * SignedGap(B, f, f.Flat(ca.At3d(ca.Wrap(x))), &e, &out);
        }, lo, hi, &fbest));
    }
    best.at = f.Flat(ca.At3d(best.t));
    best.gap = SignedGap(B, f, best.at, &best.edge, &best.out);
    return best;
}

// The curves of a group, and where their ends are, to find those joined end
// to end into loops.
struct Ends {
    hEntity h;
    bool    closed;
    Vector  a, b;
};
bool EndsOf(const Entity *e, Ends *ends) {
    ends->h = e->h;
    ends->closed = false;
    switch(e->type) {
        case Entity::Type::LINE_SEGMENT:
            ends->a = SK.GetEntity(e->point[0])->PointGetNum();
            ends->b = SK.GetEntity(e->point[1])->PointGetNum();
            return true;
        case Entity::Type::ARC_OF_CIRCLE:
            ends->a = SK.GetEntity(e->point[1])->PointGetNum();
            ends->b = SK.GetEntity(e->point[2])->PointGetNum();
            return true;
        case Entity::Type::CUBIC:
            ends->a = e->CubicAtNum(0, 0);
            ends->b = e->CubicAtNum(e->CubicSegments(), 0);
            return true;
        case Entity::Type::CIRCLE:
        case Entity::Type::CUBIC_PERIODIC:
            ends->closed = true;
            return true;
        default:
            return false;
    }
}

// The open curves joined end to end with he, if they make a closed loop, all
// of them, each end meeting just one other; or none.
std::vector<hEntity> LoopThrough(hEntity he) {
    Entity *e = SK.GetEntity(he);
    std::vector<Ends> all;
    for(const Entity &o : SK.entity) {
        if(o.group != e->group || o.construction != e->construction) continue;
        Ends ends;
        if(!EndsOf(&o, &ends) || ends.closed) continue;
        all.push_back(ends);
    }
    const double eps = 1e3 * LENGTH_EPS;
    auto same = [&](Vector p, Vector q) { return p.Minus(q).MagSquared() < eps * eps; };
    // Grid cells of the ends, to find those that meet quickly.
    std::map<std::tuple<long long, long long, long long>, std::vector<int>> cells;
    auto cell = [&](Vector p) {
        return std::make_tuple((long long)floor(p.x / eps), (long long)floor(p.y / eps),
                               (long long)floor(p.z / eps));
    };
    for(size_t i = 0; i < all.size(); i++) {
        cells[cell(all[i].a)].push_back((int)i);
        cells[cell(all[i].b)].push_back((int)i);
    }
    auto meeting = [&](Vector p, int not_) {
        std::vector<int> found;
        auto c = cell(p);
        for(long long dx = -1; dx <= 1; dx++) for(long long dy = -1; dy <= 1; dy++)
        for(long long dz = -1; dz <= 1; dz++) {
            auto it = cells.find(std::make_tuple(std::get<0>(c) + dx, std::get<1>(c) + dy,
                                                 std::get<2>(c) + dz));
            if(it == cells.end()) continue;
            for(int j : it->second) {
                if(j == not_ || std::find(found.begin(), found.end(), j) != found.end()) continue;
                if(same(all[j].a, p) || same(all[j].b, p)) found.push_back(j);
            }
        }
        return found;
    };
    int first = -1;
    for(size_t i = 0; i < all.size(); i++) if(all[i].h == he) first = (int)i;
    if(first < 0) return {};
    // Around it, from its end, each meeting just one other, back to its start.
    std::vector<hEntity> loop = { he };
    int at = first;
    Vector end = all[first].b;
    for(size_t steps = 0; steps < all.size(); steps++) {
        std::vector<int> next = meeting(end, at);
        if(next.size() != 1) return {};
        int j = next[0];
        if(j == first) {
            if(!same(end, all[first].a)) return {};
            return loop;
        }
        loop.push_back(all[j].h);
        end = same(all[j].a, end) ? all[j].b : all[j].a;
        at = j;
    }
    return {};
}

// The loops of a shape's curves, as polygons, flattened: each closed curve,
// and each run of open ones joined end to end round to where it started.
void FindLoops(Shape *s, const Frame &f) {
    if(!f.flat) return;
    const double eps = 1e3 * LENGTH_EPS;
    std::vector<int> open;
    for(size_t i = 0; i < s->curves.size(); i++) {
        const Curve &cv = s->curves[i];
        if(cv.type == 0) continue;
        if(cv.closed) {
            std::vector<Point2d> loop;
            for(const Vector &p : cv.at) loop.push_back(f.In2d(p));
            s->loops.push_back(loop);
        } else {
            open.push_back((int)i);
        }
    }
    std::vector<char> used(s->curves.size(), 0);
    for(int start : open) {
        if(used[start]) continue;
        std::vector<Point2d> loop;
        std::vector<int> taken;
        int at = start;
        bool forward = true, closed = false;
        Vector begin = s->curves[start].at.front();
        for(size_t steps = 0; steps <= open.size(); steps++) {
            const Curve &cv = s->curves[at];
            taken.push_back(at);
            if(forward) {
                for(const Vector &p : cv.at) loop.push_back(f.In2d(p));
            } else {
                for(size_t k = cv.at.size(); k-- > 0;) loop.push_back(f.In2d(cv.at[k]));
            }
            Vector end = forward ? cv.at.back() : cv.at.front();
            if(end.Minus(begin).Magnitude() < eps && steps > 0) {
                closed = true;
                break;
            }
            int next = -1;
            for(int j : open) {
                if(used[j] || std::find(taken.begin(), taken.end(), j) != taken.end()) continue;
                const Curve &o = s->curves[j];
                if(o.at.front().Minus(end).Magnitude() < eps) {
                    next = j;
                    forward = true;
                    break;
                }
                if(o.at.back().Minus(end).Magnitude() < eps) {
                    next = j;
                    forward = false;
                    break;
                }
            }
            if(next < 0) break;
            at = next;
        }
        if(!closed) continue;
        for(int j : taken) used[j] = 1;
        s->loops.push_back(loop);
    }
    s->region = !s->loops.empty();
}

// What a thing is to a rule: the point; or the curve, just it, if asked; or
// else what it's part of: the rigid body it's of, all its curves; or the
// closed loop of curves joined end to end that it's in; and what's closed of
// those filled, in a workplane.
bool ResolveShape(hEntity he, bool curveOnly, const Frame &f, Shape *s) {
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(!e || !(e->IsPoint() || IsCurveType(e))) return false;
    std::vector<hEntity> curves = { he };
    if(!e->IsPoint() && !curveOnly) {
        bool inBody = false;
        if(e->group.v != 0) {
            for(const SolveSpaceUI::RigidBody &body : SolveSpaceUI::RigidBodiesOf(e->group)) {
                auto ofBody = [&](const Entity *x) {
                    int n = ConstraintBase::CurvePoints(x);
                    if(n <= 0) return false;
                    for(int i = 0; i < n; i++) {
                        if(std::find(body.points.begin(), body.points.end(), x->point[i]) ==
                           body.points.end()) {
                            return false;
                        }
                    }
                    return true;
                };
                if(!ofBody(e)) continue;
                curves.clear();
                for(const Entity &o : SK.entity) {
                    if(o.group == e->group && IsCurveType(&o) && ofBody(&o)) curves.push_back(o.h);
                }
                inBody = true;
                break;
            }
        }
        if(!inBody && e->type != Entity::Type::CIRCLE &&
           e->type != Entity::Type::CUBIC_PERIODIC) {
            std::vector<hEntity> loop = LoopThrough(he);
            if(!loop.empty()) curves = loop;
        }
    }
    s->lo = Vector::From(VERY_POSITIVE, VERY_POSITIVE, VERY_POSITIVE);
    s->hi = s->lo.ScaledBy(-1);
    for(hEntity h : curves) {
        Curve cv;
        if(!MakeCurve(h, f, &cv)) continue;
        s->lo = Vector::From(min(s->lo.x, cv.lo.x), min(s->lo.y, cv.lo.y), min(s->lo.z, cv.lo.z));
        s->hi = Vector::From(max(s->hi.x, cv.hi.x), max(s->hi.y, cv.hi.y), max(s->hi.z, cv.hi.z));
        s->curves.push_back(cv);
    }
    if(s->curves.empty()) return false;
    if(!curveOnly) FindLoops(s, f);
    return true;
}

Frame FrameOf(const Constraint &c) {
    Frame f;
    Entity *w = SK.entity.FindByIdNoOops(c.workplane);
    if(w && w->IsWorkplane()) {
        f.flat = true;
        f.o = w->WorkplaneGetOffset();
        f.n = w->Normal()->NormalN();
        f.u = w->Normal()->NormalU();
        f.v = w->Normal()->NormalV();
    }
    return f;
}

// Where it was last held, unbroken, by the nearest places on the two, for a
// rule that they stay apart: to tell where they've crossed since, and to
// hold them apart there again.
struct Remembered {
    ConstraintBase::OverlapWitness a, b;
    Vector                         n, rel;
};
std::map<uint32_t, Remembered> remembered;

}

// How it is now: whether it's broken, by how much, where it's shown; and if
// it's broken, where to hold the two, as touching, to mend it.
struct SolveSpaceUI::OverlapVerdict {
    bool                            measured = false;
    bool                            broken = false;
    double                          by = 0;
    Vector                          at, to;
    bool                            hold = false;
    ConstraintBase::OverlapContact  contact = {};
    // And, unbroken, how much more it keeps to than it must, held where it's
    // nearest to being broken: where a curve curves away from where it was
    // held, as when sliding round it, to be held again there.
    double                          slack = 0;
};

bool SolveSpaceUI::OverlapNeedsRegion(Constraint::Type type) {
    return type == Constraint::Type::OVERLAP_INSIDE || type == Constraint::Type::OVERLAP_NOT_INSIDE;
}

// What a side of a rule is, in words.
std::string SolveSpaceUI::OverlapSideName(const Constraint &c, bool second) {
    Shape s;
    Frame f = FrameOf(c);
    hEntity he = second ? c.entityB : c.entityA;
    bool curveOnly = second ? c.other2 : c.other;
    if(!ResolveShape(he, curveOnly, f, &s)) return "(missing)";
    Entity *e = SK.GetEntity(he);
    if(e->IsPoint()) return ssprintf("the point %s", e->DescriptionString().c_str());
    if(s.curves.size() == 1) {
        return ssprintf("%s%s", e->DescriptionString().c_str(),
                        s.region ? ", filled" : "");
    }
    return ssprintf("%d curves with %s%s", (int)s.curves.size(),
                    e->DescriptionString().c_str(),
                    s.region ? ssprintf(", %d closed, filled", (int)s.loops.size()).c_str() : "");
}

bool SolveSpaceUI::OverlapSideIsRegion(const Constraint &c, bool second) {
    Shape s;
    return ResolveShape(second ? c.entityB : c.entityA, second ? c.other2 : c.other,
                        FrameOf(c), &s) && s.region;
}

void SolveSpaceUI::ForgetOverlapRule(hConstraint hc) {
    remembered.erase(hc.v);
}

SolveSpaceUI::OverlapVerdict SolveSpaceUI::JudgeOverlap(const Constraint &c, bool remember,
                                                        bool dragging) {
    OverlapVerdict v;
    Frame f = FrameOf(c);
    Shape A, B;
    if(!ResolveShape(c.entityA, c.other, f, &A) || !ResolveShape(c.entityB, c.other2, f, &B)) {
        return v;
    }
    Pair pair = NearestPair(A, B, f);
    if(pair.a.curve < 0 || pair.b.curve < 0) return v;
    v.measured = true;
    const double tol = 1e2 * LENGTH_EPS;
    double g = max(0.0, c.valA);
    auto contact = [&](const Shape &S1, const Near &w1, const Shape &S2, const Near &w2,
                       Vector n, double offset) {
        v.hold = n.Magnitude() > 0.5;
        v.contact.a = S1.curves[w1.curve].Witness(w1.t);
        v.contact.b = S2.curves[w2.curve].Witness(w2.t);
        v.contact.n = n;
        v.contact.offset = offset;
    };
    auto nearOf = [&](const Extreme &x) {
        Near n;
        n.curve = x.curve;
        n.t = x.t;
        n.at = x.at;
        return n;
    };
    v.at = pair.a.at;
    v.to = pair.b.at;

    switch(c.type) {
        case Constraint::Type::OVERLAP_APART: {
            Extreme ab, ba;
            if(B.region) ab = ExtremeGap(A, B, f, /*outermost=*/false);
            if(A.region) ba = ExtremeGap(B, A, f, /*outermost=*/false);
            bool abIn = B.region && ab.curve >= 0 && ab.gap < -tol,
                 baIn = A.region && ba.curve >= 0 && ba.gap < -tol;
            bool crossing = pair.d < tol;
            // Apart at least just, since touching is overlapping.
            g = max(g, 10 * tol);
            v.broken = crossing || pair.d < g - tol || abIn || baIn;
            v.by = (abIn || baIn) ? g + max(abIn ? -ab.gap : 0.0, baIn ? -ba.gap : 0.0)
                                  : g - pair.d;
            // Where they've crossed since they were last held apart, there,
            // as they were.
            auto it = remembered.find(c.h.v);
            bool known = it != remembered.end() &&
                         SK.entity.FindByIdNoOops(it->second.a.entity) &&
                         SK.entity.FindByIdNoOops(it->second.b.entity);
            if(known) {
                const Remembered &r = it->second;
                Vector a1 = f.Flat(ConstraintBase::OverlapWitnessNum(r.a)),
                       b1 = f.Flat(ConstraintBase::OverlapWitnessNum(r.b));
                double s = a1.Minus(b1).Dot(r.n);
                // Dragged through, though it's apart again: where it went,
                // as B sees it, crosses B.
                bool through = false;
                if(dragging && !v.broken && s < -tol) {
                    Vector from = b1.Plus(r.rel), to = a1;
                    for(const Curve &cb : B.curves) {
                        if(cb.type == 0) continue;
                        for(size_t k = 0; k + 1 < cb.at.size() && !through; k++) {
                            double x, y;
                            if(SegmentGap(from, to, cb.at[k], cb.at[k + 1], &x, &y) < tol) {
                                through = true;
                            }
                        }
                    }
                }
                if(through) {
                    v.broken = true;
                    v.by = g - s;
                }
                // Held as they were apart, only where how they are now can't
                // tell which way to part them: gone through, or crossing.
                if((through || (crossing && !abIn && !baIn)) && s < g - tol) {
                    v.hold = true;
                    v.contact.a = r.a;
                    v.contact.b = r.b;
                    v.contact.n = r.n;
                    v.contact.offset = g;
                    break;
                }
            }
            if(!v.broken) {
                // Where they're nearest, as it would be held there, and how much
                // further apart than they must be.
                if(!crossing) {
                    contact(A, pair.a, B, pair.b, pair.a.at.Minus(pair.b.at).WithMagnitude(1), g);
                    v.slack = pair.d - g;
                }
                break;
            }
            if(abIn && (!baIn || -ab.gap >= -ba.gap)) {
                contact(A, nearOf(ab), B, ab.edge, ab.out, g);
                v.at = ab.at;
                v.to = ab.edge.at;
            } else if(baIn) {
                contact(B, nearOf(ba), A, ba.edge, ba.out, g);
                v.at = ba.edge.at;
                v.to = ba.at;
            } else if(!crossing) {
                contact(A, pair.a, B, pair.b, pair.a.at.Minus(pair.b.at).WithMagnitude(1), g);
            } else {
                // Crossing, with nothing to go by: square to the second there,
                // toward the first, as most of it is.
                const Curve &cb = B.curves[pair.b.curve];
                double h = max(1e-7, 1e-6 * (cb.t1 - cb.t0));
                Vector tangent = f.Flat(cb.At3d(cb.Wrap(pair.b.t + h))).Minus(
                                 f.Flat(cb.At3d(cb.Wrap(pair.b.t - h))));
                Vector n = f.flat ? tangent.Cross(f.n) : Vector::From(0, 0, 0);
                if(n.Magnitude() > 1e-30) {
                    n = n.WithMagnitude(1);
                    Vector mid = A.lo.Plus(A.hi).ScaledBy(0.5);
                    if(mid.Minus(pair.b.at).Dot(n) < 0) n = n.ScaledBy(-1);
                    contact(A, pair.a, B, pair.b, n, g);
                }
            }
            break;
        }

        case Constraint::Type::OVERLAP_OVERLAPS: {
            bool touching = pair.d <= tol;
            Extreme ab, ba;
            if(B.region) ab = ExtremeGap(A, B, f, /*outermost=*/false);
            if(A.region) ba = ExtremeGap(B, A, f, /*outermost=*/false);
            double depth = 0;
            if(B.region && ab.curve >= 0) depth = max(depth, -ab.gap);
            if(A.region && ba.curve >= 0) depth = max(depth, -ba.gap);
            bool regions = A.region || B.region;
            if(g <= tol || !regions) {
                v.broken = !(touching || depth > tol);
                v.by = pair.d;
            } else {
                v.broken = depth < g - tol;
                v.by = g - depth;
            }
            if(!v.broken) break;
            if(!touching && depth <= tol) {
                if(B.region) {
                    contact(A, pair.a, B, pair.b, OutwardAt(B, f, pair.b), regions ? -g : 0);
                } else if(A.region) {
                    contact(B, pair.b, A, pair.a, OutwardAt(A, f, pair.a), -g);
                } else {
                    contact(A, pair.a, B, pair.b, pair.a.at.Minus(pair.b.at).WithMagnitude(1), 0);
                }
            } else if(B.region && ab.curve >= 0) {
                contact(A, nearOf(ab), B, ab.edge, ab.out, -g);
                v.at = ab.at;
                v.to = ab.edge.at;
            } else if(A.region && ba.curve >= 0) {
                contact(B, nearOf(ba), A, ba.edge, ba.out, -g);
                v.at = ba.edge.at;
                v.to = ba.at;
            }
            break;
        }

        case Constraint::Type::OVERLAP_INSIDE:
        case Constraint::Type::OVERLAP_NOT_INSIDE: {
            if(!B.region) {
                v.measured = false;
                break;
            }
            Extreme out = ExtremeGap(A, B, f, /*outermost=*/true);
            if(out.curve < 0) break;
            v.at = out.at;
            v.to = out.edge.at;
            // Held where it's furthest out, either way; with how much more
            // it keeps to, unbroken, than it must.
            if(c.type == Constraint::Type::OVERLAP_INSIDE) {
                v.broken = out.gap > -g + tol;
                v.by = out.gap + g;
                v.slack = -g - out.gap;
                contact(A, nearOf(out), B, out.edge, out.out, -g);
            } else {
                v.broken = out.gap < g - tol;
                v.by = g - out.gap;
                v.slack = out.gap - g;
                contact(A, nearOf(out), B, out.edge, out.out, g);
            }
            break;
        }

        default:
            v.measured = false;
            break;
    }
    // Remembered as held apart, as the nearest places, for when they cross.
    if(remember && c.type == Constraint::Type::OVERLAP_APART && !v.broken && pair.d > tol) {
        Remembered r;
        r.a = A.curves[pair.a.curve].Witness(pair.a.t);
        r.b = B.curves[pair.b.curve].Witness(pair.b.t);
        r.n = pair.a.at.Minus(pair.b.at).WithMagnitude(1);
        r.rel = pair.a.at.Minus(pair.b.at);
        remembered[c.h.v] = r;
    }
    // What it would hold must be where the places are, or it's not held.
    if(v.hold) {
        Vector a = f.Flat(ConstraintBase::OverlapWitnessNum(v.contact.a)),
               b = f.Flat(ConstraintBase::OverlapWitnessNum(v.contact.b));
        if(!std::isfinite(a.x + b.x) || !std::isfinite(v.contact.n.x)) v.hold = false;
    }
    return v;
}

// Shown as each is now, for every rule; after it's all solved.
void SolveSpaceUI::UpdateOverlapRules() {
    for(Constraint &c : SK.constraint) {
        if(!c.IsOverlapRule()) continue;
        OverlapVerdict v = JudgeOverlap(c, /*remember=*/true, /*dragging=*/false);
        c.overlapBroken = v.measured && v.broken;
        c.overlapBy = v.by;
        c.overlapAt = v.at;
        c.overlapTo = v.to;
    }
}

// Whether a rule is broken as it is now, along the moves.
bool SolveSpaceUI::OverlapBrokenNow(const Constraint &c) {
    OverlapVerdict v = JudgeOverlap(c, /*remember=*/false, /*dragging=*/false);
    return v.measured && v.broken;
}

// Held, as a stop, wherever a solve breaks one: a place on each where they'd
// touch, held there, and solved again, in rounds, as many as it takes, up to
// so many. Where that can't be solved, or still breaks one, while dragging,
// back where it all last held; otherwise as it is, shown broken.
void SolveSpaceUI::EnforceOverlapRules(hGroup hg, bool andFindFree) {
    std::vector<hConstraint> rules;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !c.IsOverlapRule() || c.reference) continue;
        // Only one that something of this group is of, which can move.
        Frame f = FrameOf(c);
        Shape A, B;
        if(!ResolveShape(c.entityA, c.other, f, &A) || !ResolveShape(c.entityB, c.other2, f, &B)) {
            continue;
        }
        bool moves = false;
        for(const Shape *s : { &A, &B }) {
            for(const Curve &cv : s->curves) {
                Entity *e = SK.GetEntity(cv.h);
                if(e->group == hg) moves = true;
                if(e->IsPoint()) continue;
                for(int i = 0; i < ConstraintBase::CurvePoints(e); i++) {
                    Entity *p = SK.entity.FindByIdNoOops(e->point[i]);
                    if(p && p->group == hg) moves = true;
                }
            }
        }
        if(moves) rules.push_back(c.h);
    }
    if(rules.empty()) return;
    if(!SK.GetGroup(hg)->IsSolvedOkay()) return;

    bool dragging = !sys.dragged.empty();
    bool failed = false;
    const int MOST = 8, ROUNDS = 16;
    const double tol = 1e2 * LENGTH_EPS;
    auto same = [](const ConstraintBase::OverlapContact &x,
                   const ConstraintBase::OverlapContact &y) {
        return x.a.entity == y.a.entity && x.b.entity == y.b.entity &&
               fabs(x.a.t - y.a.t) < 1e-9 && fabs(x.b.t - y.b.t) < 1e-9 &&
               x.a.dir.Equals(y.a.dir, 1e-12) && x.b.dir.Equals(y.b.dir, 1e-12) &&
               x.n.Equals(y.n, 1e-12) && fabs(x.offset - y.offset) < 1e-12;
    };
    for(int round = 0; round < ROUNDS; round++) {
        std::vector<std::pair<hConstraint, std::vector<ConstraintBase::OverlapContact>>> was;
        for(hConstraint hc : rules) {
            Constraint *c = SK.GetConstraint(hc);
            OverlapVerdict v = JudgeOverlap(*c, /*remember=*/false, dragging);
            if(!v.measured || !v.hold) continue;
            // Broken, or held but more than it must be, as where what's held
            // curves away: held as it is now, where it's held already, the
            // way across much the same, or else held there too.
            bool loose = !v.broken && v.slack > tol && !c->overlapContacts.empty();
            if(!v.broken && !loose) continue;
            int at = -1;
            for(size_t i = 0; i < c->overlapContacts.size(); i++) {
                const ConstraintBase::OverlapContact &oc = c->overlapContacts[i];
                if(oc.b.entity == v.contact.b.entity && oc.n.Dot(v.contact.n) > 0.9) at = (int)i;
            }
            if(at < 0 && (!v.broken || c->overlapContacts.size() >= (size_t)MOST)) continue;
            if(at >= 0 && same(c->overlapContacts[at], v.contact)) continue;
            was.push_back({ hc, c->overlapContacts });
            if(at >= 0) {
                c->overlapContacts[at] = v.contact;
            } else {
                c->overlapContacts.push_back(v.contact);
            }
        }
        if(was.empty()) break;
        std::vector<double> before;
        for(const Param &p : SK.param) before.push_back(p.val);
        SolveGroupFreely(hg, andFindFree);
        if(!SK.GetGroup(hg)->IsSolvedOkay()) {
            // Held so, it can't be: as it was, before.
            for(auto &w : was) SK.GetConstraint(w.first)->overlapContacts = w.second;
            size_t i = 0;
            for(Param &p : SK.param) p.val = before[i++];
            SK.GetGroup(hg)->solved.how = SolveResult::OKAY;
            failed = true;
            break;
        }
    }

    bool broken = failed;
    for(hConstraint hc : rules) {
        OverlapVerdict v = JudgeOverlap(*SK.GetConstraint(hc), /*remember=*/!failed, dragging);
        if(v.measured && v.broken) broken = true;
    }
    auto &good = overlapGood[hg.v];
    if(!broken) {
        // Where it all held, to go back to.
        good.clear();
        for(const Param &p : sys.param) {
            if(Param *q = SK.param.FindByIdNoOops(p.h)) good.push_back({ p.h, q->val });
        }
        return;
    }
    if(dragging && !good.empty()) {
        for(const auto &pv : good) {
            if(Param *p = SK.param.FindByIdNoOops(pv.first)) p->val = pv.second;
        }
        for(hConstraint hc : rules) SK.GetConstraint(hc)->overlapContacts.clear();
        SK.GetGroup(hg)->solved.how = SolveResult::OKAY;
    }
}

} // namespace SolveSpace
