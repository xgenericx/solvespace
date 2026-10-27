//-----------------------------------------------------------------------------
// The geometry that overlap rules are measured with: pieces of curves, a tree
// of boxes round them, and the measures, nearest places, inside or out, and
// furthest out or deepest in. See overlapgeom.h.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "overlapgeom.h"

namespace SolveSpace {
namespace OverlapGeom {

namespace {

const int LEAF = 4;

Vector Bezier(const Vector q[4], double s, int derivative) {
    double w = 1 - s;
    if(derivative == 0) {
        return q[0].ScaledBy(w*w*w).Plus(q[1].ScaledBy(3*w*w*s))
            .Plus(q[2].ScaledBy(3*w*s*s)).Plus(q[3].ScaledBy(s*s*s));
    } else if(derivative == 1) {
        return q[1].Minus(q[0]).ScaledBy(3*w*w).Plus(q[2].Minus(q[1]).ScaledBy(6*w*s))
            .Plus(q[3].Minus(q[2]).ScaledBy(3*s*s));
    }
    return q[2].Minus(q[1].ScaledBy(2)).Plus(q[0]).ScaledBy(6*w)
        .Plus(q[3].Minus(q[2].ScaledBy(2)).Plus(q[1]).ScaledBy(6*s));
}

Vector Least(Vector a, Vector b) {
    return Vector::From(min(a.x, b.x), min(a.y, b.y), min(a.z, b.z));
}
Vector Most(Vector a, Vector b) {
    return Vector::From(max(a.x, b.x), max(a.y, b.y), max(a.z, b.z));
}

double BoxToPoint(const Vector &lo, const Vector &hi, const Vector &p) {
    double dx = max(0.0, max(lo.x - p.x, p.x - hi.x)),
           dy = max(0.0, max(lo.y - p.y, p.y - hi.y)),
           dz = max(0.0, max(lo.z - p.z, p.z - hi.z));
    return sqrt(dx * dx + dy * dy + dz * dz);
}

double BoxToBox(const Vector &alo, const Vector &ahi, const Vector &blo, const Vector &bhi) {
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
template<class F>
double Golden(const F &f, double lo, double hi, double *best) {
    const double g = (sqrt(5.0) - 1) / 2;
    double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = f(x1), f2 = f(x2);
    for(int i = 0; i < 48 && hi - lo > 1e-13; i++) {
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
    *best = min(f1, f2);
    return (f1 < f2) ? x1 : x2;
}

// A polynomial of degree 5 on an interval, as its Bernstein coefficients
// there; its value so far along it, by de Casteljau's.
double Bernstein5At(const double c[6], double u) {
    double b[6] = { c[0], c[1], c[2], c[3], c[4], c[5] };
    for(int r = 1; r < 6; r++) {
        for(int i = 0; i < 6 - r; i++) b[i] += u * (b[i + 1] - b[i]);
    }
    return b[0];
}

// The same, split at the middle: the coefficients on each half.
void Bernstein5Split(const double c[6], double left[6], double right[6]) {
    double b[6] = { c[0], c[1], c[2], c[3], c[4], c[5] };
    left[0] = b[0];
    right[5] = b[5];
    for(int r = 1; r < 6; r++) {
        for(int i = 0; i < 6 - r; i++) b[i] = (b[i] + b[i + 1]) / 2;
        left[r] = b[0];
        right[5 - r] = b[5 - r];
    }
}

// How many times they change sign, zeroes passed over: as many as it has
// roots in the open interval, or more by an even number.
int Bernstein5SignChanges(const double c[6]) {
    int n = 0;
    double last = 0;
    for(int i = 0; i < 6; i++) {
        if(c[i] == 0) continue;
        if(last != 0 && (c[i] > 0) != (last > 0)) n++;
        last = c[i];
    }
    return n;
}

// Places along, between 0 and 1, so few that they're kept by value.
struct Places {
    double at[32];
    int    n = 0;
    void Add(double s) {
        if(n < 32) at[n++] = s;
    }
};

// Where a polynomial of degree 5 is 0, between lo and hi, given its Bernstein
// coefficients there: nowhere, where they don't change sign; where they
// change it once, exactly once, closed in on from both sides; and where more
// often, in either half, split at its middle, which is told too, as a root
// may be just there. Down to where so many are all at one place, that.
void Bernstein5Roots(const double c[6], double lo, double hi, int depth, Places *roots) {
    int changes = Bernstein5SignChanges(c);
    if(changes == 0) return;
    if(changes == 1) {
        // Closed in on till it's known to within a few of the smallest steps
        // a number near 1 can take, or can't be closed in on further.
        double a = 0, b = 1, fa = c[0], fb = c[5], close = 1e-15 / (hi - lo);
        if(fa == 0 || fb == 0) {
            // A root at an end, which is told already, and one between: by
            // halving, on the signs either side of it.
            int i = 0;
            while(c[i] == 0) i++;
            bool left = c[i] > 0;
            for(int it = 0; it < 60 && b - a > close; it++) {
                double m = (a + b) / 2, fm = Bernstein5At(c, m);
                if(fm == 0 || m <= a || m >= b) {
                    a = b = m;
                    break;
                }
                if((fm > 0) == left) {
                    a = m;
                } else {
                    b = m;
                }
            }
        } else {
            // Regula falsi, the end that's stayed halved each time it does,
            // so that both close in (Illinois).
            int kept = 0;
            for(int it = 0; it < 60 && b - a > close; it++) {
                double m = (a * fb - b * fa) / (fb - fa);
                if(!(m > a && m < b)) m = (a + b) / 2;
                if(m <= a || m >= b) break;
                double fm = Bernstein5At(c, m);
                if(fm == 0) {
                    a = b = m;
                    break;
                }
                if((fm > 0) == (fb > 0)) {
                    b = m;
                    fb = fm;
                    if(kept == -1) fa /= 2;
                    kept = -1;
                } else {
                    a = m;
                    fa = fm;
                    if(kept == 1) fb /= 2;
                    kept = 1;
                }
            }
        }
        roots->Add(lo + (hi - lo) * (a + b) / 2);
        return;
    }
    double mid = (lo + hi) / 2;
    roots->Add(mid);
    if(depth >= 48 || hi - lo < 1e-13) return;
    double left[6], right[6];
    Bernstein5Split(c, left, right);
    Bernstein5Roots(left, lo, mid, depth + 1, roots);
    Bernstein5Roots(right, mid, hi, depth + 1, roots);
}

// How fast a piece goes along as t does, or how fast that changes.
Vector Derivative(const Piece &pc, double t, int order) {
    Vector zero = Vector::From(0, 0, 0);
    switch(pc.kind) {
        case Piece::Kind::POINT:
            return zero;
        case Piece::Kind::SEGMENT:
            return (order == 1) ? pc.p[1].Minus(pc.p[0]).ScaledBy(1 / (pc.t1 - pc.t0)) : zero;
        case Piece::Kind::ARC:
            return (order == 1) ? pc.u.ScaledBy(-pc.r * sin(t)).Plus(pc.v.ScaledBy(pc.r * cos(t)))
                                : pc.u.ScaledBy(-pc.r * cos(t)).Plus(pc.v.ScaledBy(-pc.r * sin(t)));
        case Piece::Kind::BEZIER: {
            double w = pc.t1 - pc.t0;
            return Bezier(pc.p, (t - pc.t0) / w, order).ScaledBy(1 / ((order == 1) ? w : w * w));
        }
    }
    return zero;
}

// The most that is, anywhere along it.
double MostSpeed(const Piece &pc) {
    switch(pc.kind) {
        case Piece::Kind::POINT:   return 0;
        case Piece::Kind::SEGMENT: return pc.p[1].Minus(pc.p[0]).Magnitude() / (pc.t1 - pc.t0);
        case Piece::Kind::ARC:     return pc.r;
        case Piece::Kind::BEZIER: {
            double most = 0;
            for(int i = 0; i < 3; i++) most = max(most, pc.p[i + 1].Minus(pc.p[i]).Magnitude());
            return 3 * most / (pc.t1 - pc.t0);
        }
    }
    return 0;
}

// Places along a piece to start from, as many as it curves.
int StepsAlong(const Piece &pc) {
    switch(pc.kind) {
        case Piece::Kind::POINT:   return 0;
        case Piece::Kind::SEGMENT: return 2;
        case Piece::Kind::ARC:     return max(2, (int)ceil((pc.t1 - pc.t0) / (PI / 8)));
        case Piece::Kind::BEZIER:  return 8;
    }
    return 2;
}

double ParamAt(const Piece &pc, int i, int steps) {
    return (steps == 0) ? pc.t0 : pc.t0 + (pc.t1 - pc.t0) * i / steps;
}

// The nearest places on two pieces, exactly on lines, closely otherwise:
// from the nearest of places along each to the other, nearer by turns.
double PieceGap(const Piece &a, const Piece &b, Hit *ha, Hit *hb) {
    using K = Piece::Kind;
    if(a.kind == K::POINT || b.kind == K::POINT) {
        if(a.kind == K::POINT) {
            ha->t = a.t0;
            ha->at = a.p[0];
            hb->t = NearestOn(b, a.p[0], &hb->at);
        } else {
            hb->t = b.t0;
            hb->at = b.p[0];
            ha->t = NearestOn(a, b.p[0], &ha->at);
        }
        return ha->at.Minus(hb->at).Magnitude();
    }
    if(a.kind == K::SEGMENT && b.kind == K::SEGMENT) {
        double s, t, d = SegmentGap(a.p[0], a.p[1], b.p[0], b.p[1], &s, &t);
        ha->t = a.t0 + (a.t1 - a.t0) * s;
        hb->t = b.t0 + (b.t1 - b.t0) * t;
        ha->at = a.At(ha->t);
        hb->at = b.At(hb->t);
        return d;
    }
    double best = VERY_POSITIVE, ta = a.t0, tb = b.t0;
    for(int side = 0; side < 2; side++) {
        const Piece &from = side ? b : a, &to = side ? a : b;
        int steps = StepsAlong(from);
        for(int i = 0; i <= steps; i++) {
            double tf = ParamAt(from, i, steps);
            Vector pf = from.At(tf), pt;
            double tt = NearestOn(to, pf, &pt), d = pf.Minus(pt).Magnitude();
            if(d < best) {
                best = d;
                ta = side ? tt : tf;
                tb = side ? tf : tt;
            }
        }
    }
    for(int it = 0; it < 32; it++) {
        Vector pa = a.At(ta), pb;
        double nb = NearestOn(b, pa, &pb), na = NearestOn(a, pb, &pa),
               d = pa.Minus(pb).Magnitude();
        if(d >= best - 1e-15) break;
        best = d;
        ta = na;
        tb = nb;
    }
    // Then along both at once, to where it's square to both, or they cross:
    // which by turns only gets slowly, where they nearly run together.
    for(int it = 0; it < 12; it++) {
        Vector d = a.At(ta).Minus(b.At(tb)),
               da = Derivative(a, ta, 1), db = Derivative(b, tb, 1),
               dda = Derivative(a, ta, 2), ddb = Derivative(b, tb, 2);
        double ga = d.Dot(da), gb = -d.Dot(db),
               haa = da.Dot(da) + d.Dot(dda), hbb = db.Dot(db) - d.Dot(ddb), hab = -da.Dot(db),
               det = haa * hbb - hab * hab;
        if(fabs(det) < 1e-30) break;
        double na = max(a.t0, min(a.t1, ta - (hbb * ga - hab * gb) / det)),
               nb = max(b.t0, min(b.t1, tb - (haa * gb - hab * ga) / det)),
               dn = a.At(na).Minus(b.At(nb)).Magnitude();
        if(dn >= best) break;
        best = dn;
        ta = na;
        tb = nb;
    }
    ha->t = ta;
    hb->t = tb;
    ha->at = a.At(ta);
    hb->at = b.At(tb);
    return ha->at.Minus(hb->at).Magnitude();
}

// How many times a line from p, toward +x, crosses a piece: only ever once
// where it goes from one side of it to the other, below or not; from where it
// starts and ends as one place with what it meets there.
int Crossings(const Piece &pc, Vector p) {
    using K = Piece::Kind;
    auto across = [&](Vector a, Vector b) {
        if((a.y > p.y) == (b.y > p.y)) return 0;
        // Where it crosses is along it, however near level it is.
        double x = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
        x = max(min(a.x, b.x), min(max(a.x, b.x), x));
        return (p.x < x) ? 1 : 0;
    };
    switch(pc.kind) {
        case K::POINT:
            return 0;
        case K::SEGMENT:
            return across(pc.j0, pc.j1);
        case K::BEZIER: {
            // Also in parts that only go up, or down: split where it turns,
            // where how fast it goes up, a quadratic, is nothing.
            double a = pc.p[1].y - pc.p[0].y, b = pc.p[2].y - pc.p[1].y, c = pc.p[3].y - pc.p[2].y;
            double qa = a - 2 * b + c, qb = 2 * (b - a), qc = a;
            std::vector<double> at = { 0 };
            if(fabs(qa) > 1e-30) {
                double disc = qb * qb - 4 * qa * qc;
                if(disc > 0) {
                    double r = sqrt(disc);
                    at.push_back((-qb - r) / (2 * qa));
                    at.push_back((-qb + r) / (2 * qa));
                }
            } else if(fabs(qb) > 1e-30) {
                at.push_back(-qc / qb);
            }
            at.push_back(1);
            std::sort(at.begin(), at.end());
            int n = 0;
            for(size_t i = 0; i + 1 < at.size(); i++) {
                double lo = max(0.0, at[i]), hi = min(1.0, at[i + 1]);
                if(hi <= lo) continue;
                Vector ya = (lo <= 0) ? pc.j0 : Bezier(pc.p, lo, 0),
                       yb = (hi >= 1) ? pc.j1 : Bezier(pc.p, hi, 0);
                if((ya.y > p.y) == (yb.y > p.y)) continue;
                bool up = yb.y > ya.y;
                for(int it = 0; it < 60; it++) {
                    double mid = (lo + hi) / 2;
                    if((Bezier(pc.p, mid, 0).y > p.y) == up) {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                if(Bezier(pc.p, (lo + hi) / 2, 0).x > p.x) n++;
            }
            return n;
        }
        case K::ARC: {
            // A whole circle, round its centre in the plane: crossed an odd
            // number of times from inside it, and an even number from
            // outside it, however it's crossed.
            if(pc.t1 - pc.t0 >= 2 * PI - 1e-12) {
                double dx = p.x - pc.c.x, dy = p.y - pc.c.y;
                return (dx * dx + dy * dy < pc.r * pc.r) ? 1 : 0;
            }
            // In parts that only go up, or down: split where it turns.
            std::vector<double> at = { pc.t0 };
            double turn = atan2(pc.v.y, pc.u.y);
            for(int k = -2; k <= 4; k++) {
                double th = turn + k * PI, on;
                if(pc.OnArc(th, &on) && on > pc.t0 + 1e-12 && on < pc.t1 - 1e-12) at.push_back(on);
            }
            at.push_back(pc.t1);
            std::sort(at.begin(), at.end());
            int n = 0;
            for(size_t i = 0; i + 1 < at.size(); i++) {
                double lo = at[i], hi = at[i + 1];
                Vector a = (i == 0) ? pc.j0 : pc.At(lo),
                       b = (i + 2 == at.size()) ? pc.j1 : pc.At(hi);
                if((a.y > p.y) == (b.y > p.y)) continue;
                bool up = b.y > a.y;
                for(int it = 0; it < 60; it++) {
                    double mid = (lo + hi) / 2;
                    if((pc.At(mid).y > p.y) == up) {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                if(pc.At((lo + hi) / 2).x > p.x) n++;
            }
            return n;
        }
    }
    return 0;
}

}

Vector Piece::At(double t) const {
    switch(kind) {
        case Kind::POINT:
            return p[0];
        case Kind::SEGMENT: {
            double s = (t1 > t0) ? (t - t0) / (t1 - t0) : 0;
            return p[0].Plus(p[1].Minus(p[0]).ScaledBy(s));
        }
        case Kind::ARC:
            return c.Plus(u.ScaledBy(r * cos(t))).Plus(v.ScaledBy(r * sin(t)));
        case Kind::BEZIER:
            return Bezier(p, (t - t0) / (t1 - t0), 0);
    }
    return p[0];
}

Vector Piece::Tangent(double t) const {
    Vector d = Vector::From(0, 0, 0);
    switch(kind) {
        case Kind::POINT:   return d;
        case Kind::SEGMENT: d = p[1].Minus(p[0]); break;
        case Kind::ARC:     d = u.ScaledBy(-r * sin(t)).Plus(v.ScaledBy(r * cos(t))); break;
        case Kind::BEZIER:  d = Bezier(p, (t - t0) / (t1 - t0), 1); break;
    }
    if(d.MagSquared() > 1e-24) return d;
    // Where it stops, as a cubic can at its end: the way it goes from there.
    double e = 1e-6 * (t1 - t0);
    return At(min(t1, t + e)).Minus(At(max(t0, t - e)));
}

bool Piece::OnArc(double theta, double *at) const {
    if(t1 - t0 >= 2 * PI - 1e-12) {
        double x = t0 + fmod(theta - t0, 2 * PI);
        if(x < t0) x += 2 * PI;
        *at = x;
        return true;
    }
    double x = t0 + fmod(theta - t0, 2 * PI);
    if(x < t0) x += 2 * PI;
    if(x > t1 + 1e-12) return false;
    *at = min(x, t1);
    return true;
}

void Piece::MakeBox() {
    switch(kind) {
        case Kind::POINT:
            lo = hi = p[0];
            break;
        case Kind::SEGMENT:
            lo = Least(p[0], p[1]);
            hi = Most(p[0], p[1]);
            break;
        case Kind::BEZIER:
            lo = Least(Least(p[0], p[1]), Least(p[2], p[3]));
            hi = Most(Most(p[0], p[1]), Most(p[2], p[3]));
            break;
        case Kind::ARC: {
            Vector a = At(t0), b = At(t1);
            lo = Least(a, b);
            hi = Most(a, b);
            // And where it's furthest along each axis, if it gets there.
            for(int i = 0; i < 3; i++) {
                double ui = u.Element(i), vi = v.Element(i);
                if(ui * ui + vi * vi < 1e-24) continue;
                double turn = atan2(vi, ui);
                for(double th : { turn, turn + PI }) {
                    double on;
                    if(!OnArc(th, &on)) continue;
                    Vector x = At(on);
                    lo = Least(lo, x);
                    hi = Most(hi, x);
                }
            }
            break;
        }
    }
}

double NearestOn(const Piece &pc, Vector p, Vector *at) {
    using K = Piece::Kind;
    switch(pc.kind) {
        case K::POINT:
            *at = pc.p[0];
            return pc.t0;
        case K::SEGMENT: {
            Vector d = pc.p[1].Minus(pc.p[0]);
            double dd = d.Dot(d);
            double s = (dd > 1e-30) ? max(0.0, min(1.0, p.Minus(pc.p[0]).Dot(d) / dd)) : 0;
            *at = pc.p[0].Plus(d.ScaledBy(s));
            return pc.t0 + (pc.t1 - pc.t0) * s;
        }
        case K::ARC: {
            Vector q = p.Minus(pc.c);
            double x = q.Dot(pc.u), y = q.Dot(pc.v), on;
            if(x * x + y * y > 1e-30 && pc.OnArc(atan2(y, x), &on)) {
                *at = pc.At(on);
                return on;
            }
            // Off its ends, the nearer end.
            Vector a = pc.At(pc.t0), b = pc.At(pc.t1);
            if(a.Minus(p).MagSquared() <= b.Minus(p).MagSquared()) {
                *at = a;
                return pc.t0;
            }
            *at = b;
            return pc.t1;
        }
        case K::BEZIER: {
            // Where it's square to the way from p, (B - p).B' = 0, which is of
            // degree 5: as its Bernstein coefficients, the products of those
            // of B - p and of B'; every root of it found, so that however it
            // curves, none is missed; of those, and the ends, the nearest.
            Vector a[4], b[3];
            for(int i = 0; i < 4; i++) a[i] = pc.p[i].Minus(p);
            for(int j = 0; j < 3; j++) b[j] = pc.p[j + 1].Minus(pc.p[j]).ScaledBy(3);
            double c[6] = {
                a[0].Dot(b[0]),
                (3 * a[1].Dot(b[0]) + 2 * a[0].Dot(b[1])) / 5,
                (3 * a[2].Dot(b[0]) + 6 * a[1].Dot(b[1]) + a[0].Dot(b[2])) / 10,
                (a[3].Dot(b[0]) + 6 * a[2].Dot(b[1]) + 3 * a[1].Dot(b[2])) / 10,
                (2 * a[3].Dot(b[1]) + 3 * a[2].Dot(b[2])) / 5,
                a[3].Dot(b[2]),
            };
            Places places;
            places.Add(0);
            places.Add(1);
            Bernstein5Roots(c, 0, 1, 0, &places);
            double s = 0, best = VERY_POSITIVE;
            for(int i = 0; i < places.n; i++) {
                double si = max(0.0, min(1.0, places.at[i])),
                       fs = Bezier(pc.p, si, 0).Minus(p).MagSquared();
                if(fs < best) {
                    best = fs;
                    s = si;
                }
            }
            *at = Bezier(pc.p, s, 0);
            return pc.t0 + (pc.t1 - pc.t0) * s;
        }
    }
    *at = pc.p[0];
    return pc.t0;
}

void Geometry::Build(std::vector<int> *order) {
    nodes.clear();
    int n = (int)pieces.size();
    if(order) order->assign(n, 0);
    if(n == 0) return;
    for(Piece &pc : pieces) pc.MakeBox();
    std::vector<int> idx(n);
    std::vector<Vector> mid(n);
    for(int i = 0; i < n; i++) {
        idx[i] = i;
        mid[i] = pieces[i].lo.Plus(pieces[i].hi).ScaledBy(0.5);
    }
    nodes.reserve(2 * (n / LEAF + 1));
    // Split in two at the middle of the longest way across, till few are left.
    std::function<int(int, int)> build = [&](int first, int count) {
        int at = (int)nodes.size();
        nodes.push_back({});
        Vector lo = pieces[idx[first]].lo, hi = pieces[idx[first]].hi,
               mlo = mid[idx[first]], mhi = mlo;
        for(int i = first + 1; i < first + count; i++) {
            lo = Least(lo, pieces[idx[i]].lo);
            hi = Most(hi, pieces[idx[i]].hi);
            mlo = Least(mlo, mid[idx[i]]);
            mhi = Most(mhi, mid[idx[i]]);
        }
        nodes[at].lo = lo;
        nodes[at].hi = hi;
        if(count <= LEAF) {
            nodes[at].first = first;
            nodes[at].count = count;
            return at;
        }
        Vector span = mhi.Minus(mlo);
        int axis = (span.x >= span.y && span.x >= span.z) ? 0 : (span.y >= span.z) ? 1 : 2;
        int half = count / 2;
        std::nth_element(idx.begin() + first, idx.begin() + first + half,
                         idx.begin() + first + count, [&](int a, int b) {
            return mid[a].Element(axis) < mid[b].Element(axis);
        });
        int left = build(first, half);
        int right = build(first + half, count - half);
        nodes[at].left = left;
        nodes[at].right = right;
        return at;
    };
    build(0, n);
    std::vector<Piece> ordered(n);
    for(int i = 0; i < n; i++) {
        ordered[i] = pieces[idx[i]];
        if(order) (*order)[idx[i]] = i;
    }
    pieces.swap(ordered);
}

void Geometry::Refit() {
    for(Piece &pc : pieces) pc.MakeBox();
    FitNodes();
}

void Geometry::FitNodes() {
    // Children come after the node they're of, so from the last, back.
    for(int i = (int)nodes.size() - 1; i >= 0; i--) {
        Node &nd = nodes[i];
        if(nd.count > 0) {
            nd.lo = pieces[nd.first].lo;
            nd.hi = pieces[nd.first].hi;
            for(int k = nd.first + 1; k < nd.first + nd.count; k++) {
                nd.lo = Least(nd.lo, pieces[k].lo);
                nd.hi = Most(nd.hi, pieces[k].hi);
            }
        } else {
            nd.lo = Least(nodes[nd.left].lo, nodes[nd.right].lo);
            nd.hi = Most(nodes[nd.left].hi, nodes[nd.right].hi);
        }
    }
}

double Geometry::Size() const {
    return max(Hi().Minus(Lo()).Magnitude(), 1e3 * LENGTH_EPS);
}

void Geometry::FindOutward() {
    for(Piece &pc : pieces) pc.outward = 0;
    region = flat && loops > 0;
    allEdge = region;
    for(Piece &pc : pieces) {
        if(pc.loop < 0) allEdge = false;
        pc.j0 = pc.At(pc.t0);
        pc.j1 = pc.At(pc.t1);
    }
    if(!region) return;
    // Where pieces round it meet, as near as they're taken to, one place.
    const double eps = 1e3 * LENGTH_EPS;
    int n = (int)pieces.size();
    std::vector<char> done(2 * n, 0);
    std::vector<int> near;
    for(int k = 0; k < n; k++) {
        for(int e = 0; e < 2; e++) {
            if(pieces[k].loop < 0 || done[2 * k + e]) continue;
            Vector at = e ? pieces[k].j1 : pieces[k].j0, sum = Vector::From(0, 0, 0);
            Within(at, at, eps, /*edge=*/true, &near);
            std::vector<int> same;
            for(int m : near) {
                for(int f = 0; f < 2; f++) {
                    Vector q = f ? pieces[m].j1 : pieces[m].j0;
                    if(done[2 * m + f] || q.Minus(at).Magnitude() >= eps) continue;
                    same.push_back(2 * m + f);
                    sum = sum.Plus(q);
                }
            }
            if(same.empty()) continue;
            Vector mid = sum.ScaledBy(1.0 / same.size());
            for(int s : same) {
                (s % 2 ? pieces[s / 2].j1 : pieces[s / 2].j0) = mid;
                done[s] = 1;
            }
        }
    }
    // And each box round where it meets the others too, so a line that's
    // found to cross it there is never passed by, as outside its box.
    for(Piece &pc : pieces) {
        if(pc.loop < 0) continue;
        pc.lo = Least(pc.lo, Least(pc.j0, pc.j1));
        pc.hi = Most(pc.hi, Most(pc.j0, pc.j1));
    }
    FitNodes();
    // Which way round each loop goes, by the area it goes round, as it's gone
    // along; and a place on it, to tell how many others it's inside.
    std::vector<double> area(loops, 0);
    std::vector<Vector> on(loops);
    std::vector<char>   seen(loops, 0);
    for(const Piece &pc : pieces) {
        if(pc.loop < 0) continue;
        int steps = max(1, StepsAlong(pc));
        double a = 0;
        Vector prev = pc.At(pc.t0);
        for(int i = 1; i <= steps; i++) {
            Vector next = pc.At(ParamAt(pc, i, steps));
            a += prev.x * next.y - next.x * prev.y;
            prev = next;
        }
        area[pc.loop] += a / 2 * pc.along;
        if(!seen[pc.loop]) {
            seen[pc.loop] = 1;
            on[pc.loop] = pc.At((pc.t0 + pc.t1) / 2);
        }
    }
    std::vector<int> depth(loops, 0);
    std::vector<char> in;
    for(int l = 0; l < loops && !anyLoop; l++) {
        if(!seen[l]) continue;
        Inside(on[l], &in);
        for(int m = 0; m < loops; m++) if(m != l && in[m]) depth[l]++;
    }
    // Going round the way that area's more than nothing, out's to the right;
    // and the other way, of what's in another, as a hole is, unless each is
    // filled on its own.
    for(Piece &pc : pieces) {
        if(pc.loop < 0) continue;
        double a = area[pc.loop];
        if(fabs(a) < 1e-24) continue;
        int way = ((a > 0) ? 1 : -1) * pc.along;
        if(depth[pc.loop] % 2 == 1) way = -way;
        pc.outward = way;
    }
}

Hit Geometry::Nearest(Vector p, bool edge) const {
    Hit best;
    if(nodes.empty()) return best;
    edge = edge && region;
    int stack[128], top = 0;
    stack[top++] = 0;
    while(top > 0) {
        const Node &nd = nodes[stack[--top]];
        if(BoxToPoint(nd.lo, nd.hi, p) >= best.d) continue;
        if(nd.count > 0) {
            for(int k = nd.first; k < nd.first + nd.count; k++) {
                const Piece &pc = pieces[k];
                if(edge && pc.loop < 0) continue;
                if(BoxToPoint(pc.lo, pc.hi, p) >= best.d) continue;
                Vector at;
                double t = NearestOn(pc, p, &at), d = at.Minus(p).Magnitude();
                if(d < best.d) {
                    best.piece = k;
                    best.t = t;
                    best.at = at;
                    best.d = d;
                }
            }
            continue;
        }
        double dl = BoxToPoint(nodes[nd.left].lo, nodes[nd.left].hi, p),
               dr = BoxToPoint(nodes[nd.right].lo, nodes[nd.right].hi, p);
        // The nearer looked in first, so the further's more likely passed by.
        if(top + 2 > 128) continue;
        if(dl <= dr) {
            stack[top++] = nd.right;
            stack[top++] = nd.left;
        } else {
            stack[top++] = nd.left;
            stack[top++] = nd.right;
        }
    }
    if(edge && best.piece < 0) return Nearest(p, false);
    return best;
}

bool Geometry::Inside(Vector p, std::vector<char> *inLoop) const {
    if(inLoop) inLoop->assign(loops, 0);
    if(!flat || nodes.empty()) return false;
    bool in = false;
    // Of each filled on its own, those crossed an odd number of times so
    // far: as few as a line crosses, kept as a list, the first of them here.
    int few[16], nFew = 0;
    std::vector<int> more;
    auto flip = [&](int l) {
        for(int i = 0; i < nFew; i++) {
            if(few[i] != l) continue;
            few[i] = few[--nFew];
            return;
        }
        for(size_t i = 0; i < more.size(); i++) {
            if(more[i] != l) continue;
            more[i] = more.back();
            more.pop_back();
            return;
        }
        if(nFew < 16) {
            few[nFew++] = l;
        } else {
            more.push_back(l);
        }
    };
    int stack[128], top = 0;
    stack[top++] = 0;
    while(top > 0) {
        const Node &nd = nodes[stack[--top]];
        if(p.y < nd.lo.y || p.y > nd.hi.y || nd.hi.x < p.x) continue;
        if(nd.count > 0) {
            for(int k = nd.first; k < nd.first + nd.count; k++) {
                const Piece &pc = pieces[k];
                if(pc.loop < 0) continue;
                if(p.y < pc.lo.y || p.y > pc.hi.y || pc.hi.x < p.x) continue;
                if(Crossings(pc, p) % 2 == 1) {
                    in = !in;
                    if(inLoop) (*inLoop)[pc.loop] ^= 1;
                    if(anyLoop) flip(pc.loop);
                }
            }
            continue;
        }
        if(top + 2 > 128) continue;
        stack[top++] = nd.left;
        stack[top++] = nd.right;
    }
    return anyLoop ? (nFew > 0 || !more.empty()) : in;
}

Vector Geometry::OutwardAt(const Hit &h) const {
    Vector zero = Vector::From(0, 0, 0);
    if(!flat || h.piece < 0) return zero;
    const Piece &pc = pieces[h.piece];
    Vector t = pc.Tangent(h.t);
    Vector n = Vector::From(t.y, -t.x, 0);
    if(n.Magnitude() < 1e-30) return zero;
    n = n.WithMagnitude(1);
    if(pc.outward != 0) return n.ScaledBy(pc.outward);
    // Not round the region: away from what's in it, a little way off.
    double probe = max(1e2 * LENGTH_EPS, 1e-3 * Size());
    if(Inside(h.at.Plus(n.ScaledBy(probe)))) n = n.ScaledBy(-1);
    return n;
}

double Geometry::SignedGap(Vector p, Hit *edge, Vector *out) const {
    *edge = Nearest(p, /*edge=*/true);
    if(edge->piece < 0) {
        *out = Vector::From(0, 0, 0);
        return VERY_POSITIVE;
    }
    *out = OutwardAt(*edge);
    const Piece &pc = pieces[edge->piece];
    // Off the edge, by which side it's on; right by it, so near that which
    // side can't be told that way, by the way out.
    double band = 1e-9 * Size();
    bool outside;
    if(edge->d > band) {
        outside = !Inside(p);
    } else {
        Vector n = *out;
        // At a corner, the way out of it between all the pieces that meet
        // there, which tells in from out wherever's nearest it.
        const double eps = 1e3 * LENGTH_EPS;
        if(pc.kind != Piece::Kind::POINT &&
           (edge->at.Minus(pc.At(pc.t0)).Magnitude() < eps ||
            edge->at.Minus(pc.At(pc.t1)).Magnitude() < eps)) {
            std::vector<int> meet;
            Within(edge->at, edge->at, eps, /*edge=*/true, &meet);
            Vector sum = Vector::From(0, 0, 0);
            for(int k : meet) {
                const Piece &o = pieces[k];
                for(double t : { o.t0, o.t1 }) {
                    if(o.At(t).Minus(edge->at).Magnitude() >= eps) continue;
                    Hit at;
                    at.piece = k;
                    at.t = t;
                    at.at = o.At(t);
                    sum = sum.Plus(OutwardAt(at));
                }
            }
            if(sum.Magnitude() > 1e-9) n = sum;
        }
        outside = p.Minus(edge->at).Dot(n) >= 0;
    }
    return outside ? edge->d : -edge->d;
}

void Geometry::Within(Vector lo, Vector hi, double d, bool edge,
                      std::vector<int> *found) const {
    found->clear();
    if(nodes.empty()) return;
    int stack[128], top = 0;
    stack[top++] = 0;
    while(top > 0) {
        const Node &nd = nodes[stack[--top]];
        if(BoxToBox(nd.lo, nd.hi, lo, hi) > d) continue;
        if(nd.count > 0) {
            for(int k = nd.first; k < nd.first + nd.count; k++) {
                const Piece &pc = pieces[k];
                if(edge && pc.loop < 0) continue;
                if(BoxToBox(pc.lo, pc.hi, lo, hi) <= d) found->push_back(k);
            }
            continue;
        }
        if(top + 2 > 128) continue;
        stack[top++] = nd.left;
        stack[top++] = nd.right;
    }
}

PairHit NearestPair(const Geometry &A, const Geometry &B, bool bEdge, double stopBelow) {
    PairHit best;
    if(A.nodes.empty() || B.nodes.empty()) return best;
    bEdge = bEdge && B.region;
    struct Item {
        int    a, b;
        double d;
    };
    std::vector<Item> stack;
    stack.reserve(128);
    stack.push_back({ 0, 0, BoxToBox(A.nodes[0].lo, A.nodes[0].hi, B.nodes[0].lo, B.nodes[0].hi) });
    while(!stack.empty()) {
        Item it = stack.back();
        stack.pop_back();
        if(it.d >= best.d) continue;
        const Geometry::Node &na = A.nodes[it.a], &nb = B.nodes[it.b];
        bool la = na.count > 0, lb = nb.count > 0;
        if(la && lb) {
            for(int ka = na.first; ka < na.first + na.count; ka++) {
                const Piece &pa = A.pieces[ka];
                for(int kb = nb.first; kb < nb.first + nb.count; kb++) {
                    const Piece &pb = B.pieces[kb];
                    if(bEdge && pb.loop < 0) continue;
                    if(BoxToBox(pa.lo, pa.hi, pb.lo, pb.hi) >= best.d) continue;
                    Hit ha, hb;
                    double d = PieceGap(pa, pb, &ha, &hb);
                    if(d < best.d) {
                        ha.piece = ka;
                        hb.piece = kb;
                        ha.d = hb.d = d;
                        best.a = ha;
                        best.b = hb;
                        best.d = d;
                        if(d <= stopBelow) return best;
                    }
                }
            }
            continue;
        }
        // Into whichever's bigger, or isn't just pieces.
        bool intoA = !la && (lb || na.hi.Minus(na.lo).MagSquared() >= nb.hi.Minus(nb.lo).MagSquared());
        Item one, two;
        if(intoA) {
            const Geometry::Node &l = A.nodes[na.left], &r = A.nodes[na.right];
            one = { na.left, it.b, BoxToBox(l.lo, l.hi, nb.lo, nb.hi) };
            two = { na.right, it.b, BoxToBox(r.lo, r.hi, nb.lo, nb.hi) };
        } else {
            const Geometry::Node &l = B.nodes[nb.left], &r = B.nodes[nb.right];
            one = { it.a, nb.left, BoxToBox(na.lo, na.hi, l.lo, l.hi) };
            two = { it.a, nb.right, BoxToBox(na.lo, na.hi, r.lo, r.hi) };
        }
        if(one.d > two.d) std::swap(one, two);
        if(two.d < best.d) stack.push_back(two);
        if(one.d < best.d) stack.push_back(one);
    }
    if(bEdge && best.a.piece < 0) return NearestPair(A, B, false, stopBelow);
    return best;
}

Extreme ExtremeGap(const Geometry &A, const Geometry &B, bool outermost, double tol,
                   const PairHit *known) {
    Extreme ex;
    if(!B.region || A.pieces.empty()) return ex;
    auto across = [&](Extreme *x, const Vector &out) {
        Vector d = x->at.at.Minus(x->edge.at);
        x->out = (d.Magnitude() > 1e-9 * B.Size()) ? d.WithMagnitude(x->gap >= 0 ? 1 : -1) : out;
    };
    // Clear of B's edge, A's all in it, or all out; and if that's the way
    // that's asked, it's where A comes nearest the edge, exactly.
    PairHit pr = (known && B.allEdge) ? *known : NearestPair(A, B, /*bEdge=*/true);
    if(pr.a.piece < 0) return ex;
    if(pr.d > tol) {
        Hit e;
        Vector out;
        bool in = B.SignedGap(pr.a.at, &e, &out) < 0;
        if(in == outermost) {
            ex.found = true;
            ex.at = pr.a;
            ex.edge = pr.b;
            ex.gap = in ? -pr.d : pr.d;
            across(&ex, B.OutwardAt(pr.b));
            return ex;
        }
    }
    // Otherwise, the furthest, or deepest, of all of A, by halves: each part
    // of a piece measured at its middle, with the least it could come to
    // anywhere along it, by how fast that can change, no faster than the
    // piece goes; or, along a line, measured from a line, no less than at
    // either end, as it's no further from that line anywhere between. The
    // part that could come to least split again, till none could come to
    // less than what's been found, as nearly as matters; then that exactly,
    // along its piece, by golden sections.
    double sign = outermost ? -1 : 1;
    struct Part {
        int    piece;
        double a, b, key, least;
        int    edge;
    };
    auto keyAt = [&](int piece, double t, int *edge) {
        Hit e;
        Vector out;
        double g = B.SignedGap(A.pieces[piece].At(t), &e, &out);
        if(edge) *edge = e.piece;
        return sign * g;
    };
    auto leastOf = [&](const Part &pt) {
        const Piece &pc = A.pieces[pt.piece];
        double least = pt.key - MostSpeed(pc) * (pt.b - pt.a) / 2;
        if(pc.kind == Piece::Kind::SEGMENT && pt.edge >= 0) {
            const Piece &e = B.pieces[pt.edge];
            Vector pa = pc.At(pt.a), pb = pc.At(pt.b), x;
            if(e.kind == Piece::Kind::SEGMENT) {
                NearestOn(e, pa, &x);
                double da = x.Minus(pa).Magnitude();
                NearestOn(e, pb, &x);
                double db = x.Minus(pb).Magnitude();
                least = max(least, -max(da, db));
            } else if(e.kind == Piece::Kind::ARC && B.flat && e.t1 - e.t0 >= 2 * PI - 1e-12) {
                // Measured from a whole circle, in the plane, as far from it
                // as from its centre, but its radius: along a line, that's
                // least where it's nearest the centre, and most at an end.
                Vector d = pb.Minus(pa);
                double dd = d.Dot(d),
                       s = (dd > 1e-30) ? max(0.0, min(1.0, e.c.Minus(pa).Dot(d) / dd)) : 0,
                       near = pa.Plus(d.ScaledBy(s)).Minus(e.c).Magnitude(),
                       far = max(pa.Minus(e.c).Magnitude(), pb.Minus(e.c).Magnitude());
                least = max(least, -max(e.r - near, far - e.r));
            }
        }
        return least;
    };
    std::vector<Part> parts;
    for(int k = 0; k < (int)A.pieces.size(); k++) {
        const Piece &pc = A.pieces[k];
        int steps = (pc.kind == Piece::Kind::POINT) ? 1 : max(1, StepsAlong(pc));
        for(int i = 0; i < steps; i++) {
            parts.push_back({ k, ParamAt(pc, i, steps), ParamAt(pc, i + 1, steps), 0, 0, -1 });
        }
    }
    // Each on its own, so on as many threads as there are, where there are
    // enough to be worth it; and each piece's ends, as they're most often it.
    int n = (int)parts.size(), m = (int)A.pieces.size();
    std::vector<double> ends(2 * m);
#ifdef _OPENMP
#pragma omp parallel for if(n >= 512) schedule(static)
#endif
    for(int i = 0; i < n; i++) {
        Part &pt = parts[i];
        pt.key = keyAt(pt.piece, (pt.a + pt.b) / 2, &pt.edge);
        pt.least = leastOf(pt);
    }
#ifdef _OPENMP
#pragma omp parallel for if(m >= 256) schedule(static)
#endif
    for(int i = 0; i < 2 * m; i++) {
        const Piece &pc = A.pieces[i / 2];
        ends[i] = keyAt(i / 2, (i % 2) ? pc.t1 : pc.t0, NULL);
    }
    int bestPiece = -1;
    double bestKey = VERY_POSITIVE, bestT = 0, bestWidth = 0;
    auto consider = [&](int piece, double t, double key, double width) {
        if(key >= bestKey) return;
        bestKey = key;
        bestPiece = piece;
        bestT = t;
        bestWidth = width;
    };
    for(const Part &pt : parts) consider(pt.piece, (pt.a + pt.b) / 2, pt.key, pt.b - pt.a);
    for(int i = 0; i < 2 * m; i++) {
        const Piece &pc = A.pieces[i / 2];
        int steps = (pc.kind == Piece::Kind::POINT) ? 1 : max(1, StepsAlong(pc));
        consider(i / 2, (i % 2) ? pc.t1 : pc.t0, ends[i], (pc.t1 - pc.t0) / steps);
    }
    auto later = [](const Part &x, const Part &y) { return x.least > y.least; };
    std::make_heap(parts.begin(), parts.end(), later);
    const double eps = 1e-9 * max(A.Size(), B.Size());
    const int most = 256 + 64 * m;
    for(int evals = 0; !parts.empty() && evals < most; evals += 2) {
        std::pop_heap(parts.begin(), parts.end(), later);
        Part pt = parts.back();
        parts.pop_back();
        if(pt.least >= bestKey - eps) break;
        double mid = (pt.a + pt.b) / 2;
        for(int half = 0; half < 2; half++) {
            Part h = pt;
            if(half == 0) {
                h.b = mid;
            } else {
                h.a = mid;
            }
            h.key = keyAt(h.piece, (h.a + h.b) / 2, &h.edge);
            h.least = leastOf(h);
            consider(h.piece, (h.a + h.b) / 2, h.key, h.b - h.a);
            parts.push_back(h);
            std::push_heap(parts.begin(), parts.end(), later);
        }
    }
    const Piece &pc = A.pieces[bestPiece];
    if(pc.kind != Piece::Kind::POINT) {
        double from = bestT, lo = max(pc.t0, from - bestWidth), hi = min(pc.t1, from + bestWidth);
        for(int side = 0; side < 2; side++) {
            double a = side ? from : lo, b = side ? hi : from, f;
            if(b - a < 1e-13) continue;
            double t = Golden([&](double x) { return keyAt(bestPiece, x, NULL); }, a, b, &f);
            if(f < bestKey) {
                bestKey = f;
                bestT = t;
            }
        }
    }
    ex.found = true;
    ex.at.piece = bestPiece;
    ex.at.t = bestT;
    ex.at.at = pc.At(bestT);
    Vector out;
    ex.gap = B.SignedGap(ex.at.at, &ex.edge, &out);
    across(&ex, out);
    return ex;
}

}
}
