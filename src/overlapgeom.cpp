//-----------------------------------------------------------------------------
// The geometry that overlap rules are measured with: pieces of curves, a tree
// of boxes round them, and the measures, nearest places, inside or out, and
// furthest out or deepest in. See overlapgeom.h.
//-----------------------------------------------------------------------------
#include <complex>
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

// The nearest places on two short lines, as how far along each. Inline, as
// so much is of lines alone.
inline double SegmentGap(const Vector &p1, const Vector &q1, const Vector &p2, const Vector &q2,
                         double *s, double *t) {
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

// A polynomial of degree N on an interval, as its Bernstein coefficients
// there; its value so far along it, by de Casteljau's.
template<int N>
double BernsteinAt(const double *c, double u) {
    double b[N + 1];
    for(int i = 0; i <= N; i++) b[i] = c[i];
    for(int r = 1; r <= N; r++) {
        for(int i = 0; i <= N - r; i++) b[i] += u * (b[i + 1] - b[i]);
    }
    return b[0];
}

// The same, split at the middle: the coefficients on each half.
template<int N>
void BernsteinSplit(const double *c, double *left, double *right) {
    double b[N + 1];
    for(int i = 0; i <= N; i++) b[i] = c[i];
    left[0] = b[0];
    right[N] = b[N];
    for(int r = 1; r <= N; r++) {
        for(int i = 0; i <= N - r; i++) b[i] = (b[i] + b[i + 1]) / 2;
        left[r] = b[0];
        right[N - r] = b[N - r];
    }
}

// How many times they change sign, zeroes passed over: as many as it has
// roots in the open interval, or more by an even number.
template<int N>
int BernsteinSignChanges(const double *c) {
    int n = 0;
    double last = 0;
    for(int i = 0; i <= N; i++) {
        if(c[i] == 0) continue;
        if(last != 0 && (c[i] > 0) != (last > 0)) n++;
        last = c[i];
    }
    return n;
}

// Places along, so few that they're kept by value.
struct Places {
    double at[64];
    int    n = 0;
    void Add(double s) {
        if(n < 64) at[n++] = s;
    }
};

// Where a polynomial of degree N is 0, between lo and hi, given its Bernstein
// coefficients there: nowhere, where they don't change sign; where they
// change it once, exactly once, closed in on from both sides; and where more
// often, in either half, split at its middle, which is told too, as a root
// may be just there. Down to where so many are all at one place, that.
template<int N>
void BernsteinRoots(const double *c, double lo, double hi, int depth, Places *roots) {
    int changes = BernsteinSignChanges<N>(c);
    if(changes == 0) return;
    if(changes == 1) {
        // Closed in on till it's known to within a few of the smallest steps
        // a number near 1 can take, or can't be closed in on further.
        double a = 0, b = 1, fa = c[0], fb = c[N], close = 1e-15 / (hi - lo);
        if(fa == 0 || fb == 0) {
            // A root at an end, which is told already, and one between: by
            // halving, on the signs either side of it.
            int i = 0;
            while(c[i] == 0) i++;
            bool left = c[i] > 0;
            for(int it = 0; it < 60 && b - a > close; it++) {
                double m = (a + b) / 2, fm = BernsteinAt<N>(c, m);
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
                double fm = BernsteinAt<N>(c, m);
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
    double left[N + 1], right[N + 1];
    BernsteinSplit<N>(c, left, right);
    BernsteinRoots<N>(left, lo, mid, depth + 1, roots);
    BernsteinRoots<N>(right, mid, hi, depth + 1, roots);
}

// Of a cubic with control points q, where q.q' is 0, which is of degree 5: as
// its Bernstein coefficients, the products of those of q and of q'. So where
// it's nearest or furthest from where q is measured from, or it turns.
void SquareTo(const Vector q[4], double c[6]) {
    Vector b[3];
    for(int j = 0; j < 3; j++) b[j] = q[j + 1].Minus(q[j]).ScaledBy(3);
    c[0] = q[0].Dot(b[0]);
    c[1] = (3 * q[1].Dot(b[0]) + 2 * q[0].Dot(b[1])) / 5;
    c[2] = (3 * q[2].Dot(b[0]) + 6 * q[1].Dot(b[1]) + q[0].Dot(b[2])) / 10;
    c[3] = (q[3].Dot(b[0]) + 6 * q[2].Dot(b[1]) + 3 * q[1].Dot(b[2])) / 10;
    c[4] = (2 * q[3].Dot(b[1]) + 3 * q[2].Dot(b[2])) / 5;
    c[5] = q[3].Dot(b[2]);
}

// And where q.q is r^2, which is of degree 6: so where it crosses a circle of
// radius r round where q's measured from.
void RoundTo(const Vector q[4], double r, double c[7]) {
    c[0] = q[0].Dot(q[0]);
    c[1] = q[0].Dot(q[1]);
    c[2] = (6 * q[0].Dot(q[2]) + 9 * q[1].Dot(q[1])) / 15;
    c[3] = (2 * q[0].Dot(q[3]) + 18 * q[1].Dot(q[2])) / 20;
    c[4] = (6 * q[1].Dot(q[3]) + 9 * q[2].Dot(q[2])) / 15;
    c[5] = q[2].Dot(q[3]);
    c[6] = q[3].Dot(q[3]);
    for(int i = 0; i < 7; i++) c[i] -= r * r;
}

// How many ways to choose k of n, for n to 32, made once.
double Choose(int n, int k) {
    static const std::vector<double> table = [] {
        std::vector<double> t(33 * 33, 0);
        for(int m = 0; m <= 32; m++) {
            t[33 * m] = 1;
            for(int j = 1; j <= m; j++) t[33 * m + j] = t[33 * (m - 1) + j - 1] + t[33 * (m - 1) + j];
        }
        return t;
    }();
    return table[33 * n + k];
}

// Of polynomials of degrees m and n, as Bernstein coefficients, the product's;
// so, by the m + n coefficients of 1, all 1, a polynomial's to a higher degree.
void BernsteinProduct(const double *f, int m, const double *g, int n, double *h) {
    for(int k = 0; k <= m + n; k++) h[k] = 0;
    for(int i = 0; i <= m; i++) {
        for(int j = 0; j <= n; j++) h[i + j] += Choose(m, i) * Choose(n, j) * f[i] * g[j];
    }
    for(int k = 0; k <= m + n; k++) h[k] /= Choose(m + n, k);
}

// A polynomial of degree N on 0 to 1, from its coefficients of each power of
// x to its Bernstein coefficients.
template<int N>
void PowerToBernstein(const double *q, double *b) {
    for(int k = 0; k <= N; k++) {
        b[k] = 0;
        for(int i = 0; i <= k; i++) b[k] += Choose(k, i) / Choose(N, i) * q[i];
    }
}

typedef std::complex<double> Complex;

// A polynomial in cos t and sin t of degree M, as how much of e^(ikt) there
// is in it, for each k from -M to M, at M + k: each the other's conjugate.
template<int M>
struct Trig {
    Complex c[2 * M + 1];
};

// a0 + a1 cos t + b1 sin t + a2 cos 2t + b2 sin 2t, as that.
Trig<2> TrigOf(double a0, double a1, double b1, double a2, double b2) {
    Trig<2> t;
    t.c[2] = a0;
    t.c[3] = Complex(a1, -b1) / 2.0;
    t.c[1] = std::conj(t.c[3]);
    t.c[4] = Complex(a2, -b2) / 2.0;
    t.c[0] = std::conj(t.c[4]);
    return t;
}

template<int A, int B>
Trig<A + B> TrigProduct(const Trig<A> &x, const Trig<B> &y) {
    Trig<A + B> z;
    for(int i = 0; i <= 2 * A; i++) {
        for(int j = 0; j <= 2 * B; j++) z.c[i + j] += x.c[i] * y.c[j];
    }
    return z;
}

// Of k + cos t x + sin t y, as it goes round, its dot with how fast it goes,
// and with itself: each of degree 2.
Trig<2> TrigSquareTo(Vector k, Vector x, Vector y) {
    return TrigOf(0, k.Dot(y), -k.Dot(x), x.Dot(y), (y.Dot(y) - x.Dot(x)) / 2);
}
Trig<2> TrigRound(Vector k, Vector x, Vector y) {
    return TrigOf(k.Dot(k) + (x.Dot(x) + y.Dot(y)) / 2, 2 * k.Dot(x), 2 * k.Dot(y),
                  (x.Dot(x) - y.Dot(y)) / 2, x.Dot(y));
}

// Where a polynomial in cos t and sin t of degree M is 0, from t0 to t1: in
// parts no wider than a quarter turn, each by its half angle from its middle,
// w = tan((t - middle)/2), as e^(it) there is (1 + iw)/(1 - iw), so as a
// polynomial of degree 2M in w, times (1 + w^2)^M, which is never 0.
template<int M>
void TrigRoots(const Trig<M> &g, double t0, double t1, Places *roots) {
    // (1 + iw)^(M + k) (1 - iw)^(M - k), for each k from 0 to M, by powers of w.
    static const std::vector<std::vector<Complex>> basis = [] {
        std::vector<std::vector<Complex>> all;
        for(int k = 0; k <= M; k++) {
            std::vector<Complex> p(2 * M + 1, Complex(0, 0));
            p[0] = 1;
            for(int f = 0; f < 2 * M; f++) {
                Complex by = (f < M + k) ? Complex(0, 1) : Complex(0, -1);
                for(int e = f + 1; e >= 1; e--) p[e] += by * p[e - 1];
            }
            all.push_back(p);
        }
        return all;
    }();
    const int N = 2 * M;
    int parts = max(1, (int)ceil((t1 - t0) / (PI / 2)));
    for(int i = 0; i < parts; i++) {
        double lo = t0 + (t1 - t0) * i / parts, hi = t0 + (t1 - t0) * (i + 1) / parts,
               m = (lo + hi) / 2, w = tan((hi - lo) / 4);
        // From the middle: e^(ikt) is e^(ikm) e^(ikp).
        double p[N + 1] = {};
        for(int k = 0; k <= M; k++) {
            Complex ck = g.c[M + k] * std::polar(1.0, k * m);
            for(int e = 0; e <= N; e++) p[e] += (k == 0 ? 1 : 2) * (ck * basis[k][e]).real();
        }
        // As w goes from -w to w, x from 0 to 1, by Horner's.
        double q[N + 1] = {};
        q[0] = p[N];
        for(int j = N - 1; j >= 0; j--) {
            for(int e = N; e >= 1; e--) q[e] = -w * q[e] + 2 * w * q[e - 1];
            q[0] = -w * q[0] + p[j];
        }
        double c[N + 1];
        PowerToBernstein<N>(q, c);
        Places xs;
        BernsteinRoots<N>(c, 0, 1, 0, &xs);
        for(int j = 0; j < xs.n; j++) {
            roots->Add(max(lo, min(hi, m + 2 * atan(-w + 2 * w * xs.at[j]))));
        }
    }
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

// Of a piece, the part from t0 to t1 of its own, as a piece, with its box: of
// a cubic, its control points just that part's, from where it starts and
// ends there and the way it goes.
Piece PartOf(const Piece &pc, double t0, double t1) {
    Piece q = pc;
    q.t0 = t0;
    q.t1 = t1;
    if(pc.kind == Piece::Kind::BEZIER) {
        double w = pc.t1 - pc.t0, s0 = (t0 - pc.t0) / w, s1 = (t1 - pc.t0) / w, h = (s1 - s0) / 3;
        q.p[0] = Bezier(pc.p, s0, 0);
        q.p[3] = Bezier(pc.p, s1, 0);
        q.p[1] = q.p[0].Plus(Bezier(pc.p, s0, 1).ScaledBy(h));
        q.p[2] = q.p[3].Minus(Bezier(pc.p, s1, 1).ScaledBy(h));
    }
    q.MakeBox();
    return q;
}

// Whether a part's about straight: an arc of no more than a sixteenth of a
// turn, or a cubic whose control legs, and so all the ways it goes, are as
// near the same way as that.
bool Straightish(const Piece &pc) {
    if(pc.kind == Piece::Kind::ARC) return pc.t1 - pc.t0 <= PI / 8 + 1e-12;
    if(pc.kind != Piece::Kind::BEZIER) return true;
    Vector l[3] = { pc.p[1].Minus(pc.p[0]), pc.p[2].Minus(pc.p[1]), pc.p[3].Minus(pc.p[2]) };
    const double within = cos(PI / 8);
    for(int i = 0; i < 3; i++) {
        for(int j = i + 1; j < 3; j++) {
            double m = l[i].Magnitude() * l[j].Magnitude();
            if(m > 1e-30 && l[i].Dot(l[j]) < within * m) return false;
        }
    }
    return true;
}

// From s along a and t along b, nearer, kept between these: by Newton's,
// along both, or along the one not pressed against an end; where it doesn't
// curve up both ways, as in a saddle, as if it did, so it still goes down;
// each step halved till it's nearer, until none is, or it's too small to tell.
void Descend(const Piece &a, const Piece &b, double alo, double ahi, double blo, double bhi,
             double *s, double *t) {
    Vector pa = a.At(*s), pb = b.At(*t);
    double f = pa.Minus(pb).MagSquared();
    for(int it = 0; it < 40 && f > 0; it++) {
        Vector d = pa.Minus(pb), da = Derivative(a, *s, 1), db = Derivative(b, *t, 1);
        double ga = d.Dot(da), gb = -d.Dot(db);
        bool fa = ahi > alo && !((*s <= alo && ga > 0) || (*s >= ahi && ga < 0)),
             fb = bhi > blo && !((*t <= blo && gb > 0) || (*t >= bhi && gb < 0));
        if(!fa && !fb) break;
        double haa = da.Dot(da) + d.Dot(Derivative(a, *s, 2)),
               hbb = db.Dot(db) - d.Dot(Derivative(b, *t, 2)), hab = -da.Dot(db);
        double ss = 0, st = 0;
        if(fa && fb) {
            // Along each of the two ways it curves most and least, by how
            // much it does, whichever way.
            double m = (haa + hbb) / 2, h = sqrt((haa - hbb) * (haa - hbb) / 4 + hab * hab),
                   l[2] = { m + h, m - h }, most = max(fabs(l[0]), fabs(l[1]));
            if(!(most > 0)) break;
            for(int i = 0; i < 2; i++) {
                double x = hab, y = l[i] - haa;
                if(fabs(l[i] - hbb) > fabs(y)) {
                    x = l[i] - hbb;
                    y = hab;
                }
                double len = sqrt(x * x + y * y);
                if(len < 1e-300) {
                    x = (i == 0) ? 1 : 0;
                    y = (i == 0) ? 0 : 1;
                    len = 1;
                }
                double g = (x * ga + y * gb) / (len * len * max(fabs(l[i]), 1e-12 * most));
                ss -= g * x;
                st -= g * y;
            }
        } else if(fa) {
            ss = -ga / max(fabs(haa), 1e-12 * da.Dot(da) + 1e-300);
        } else {
            st = -gb / max(fabs(hbb), 1e-12 * db.Dot(db) + 1e-300);
        }
        if(fabs(ss) <= 1e-15 * (ahi - alo) && fabs(st) <= 1e-15 * (bhi - blo)) break;
        // No further than across what it's kept to, the same way.
        double scale = 1;
        if(fabs(ss) > ahi - alo) scale = min(scale, (ahi - alo) / fabs(ss));
        if(fabs(st) > bhi - blo) scale = min(scale, (bhi - blo) / fabs(st));
        ss *= scale;
        st *= scale;
        double was = f;
        bool nearer = false;
        for(int k = 0; k < 20 && !nearer; k++) {
            double ns = max(alo, min(ahi, *s + ss)), nt = max(blo, min(bhi, *t + st));
            Vector qa = a.At(ns), qb = b.At(nt);
            double fn = qa.Minus(qb).MagSquared();
            if(fn < f) {
                *s = ns;
                *t = nt;
                pa = qa;
                pb = qb;
                f = fn;
                nearer = true;
            }
            ss /= 2;
            st /= 2;
        }
        if(!nearer || was - f <= 1e-16 * was) break;
    }
}

// The nearest two places on two pieces found so far, as how far along each,
// and the square of how far apart.
struct Closest {
    const Piece &a, &b;
    double d2 = VERY_POSITIVE, ta, tb;
    Closest(const Piece &pa, const Piece &pb) : a(pa), b(pb), ta(pa.t0), tb(pb.t0) {}
    void Try(double s, double t) {
        double d = a.At(s).Minus(b.At(t)).MagSquared();
        if(d < d2) {
            d2 = d;
            ta = s;
            tb = t;
        }
    }
    // A place on one, with the nearest on the other to it.
    void FromA(double s) {
        Vector at;
        Try(s, NearestOn(b, a.At(s), &at));
    }
    void FromB(double t) {
        Vector at;
        Try(NearestOn(a, b.At(t), &at), t);
    }
};

// Of two cubics, where the line between them is square to both: where f =
// (a - b).a' and g = (a - b).b' are both 0, as polynomials in how far along
// each, s and t, by their Bernstein coefficients, f's of degree 5 in s and 3
// in t, and g's 3 and 5. Where all of either's are of one sign, over some
// part of each, the line between is square to both nowhere there; and so
// they don't cross there either.
struct Normals {
    double f[6][4], g[4][6];
};

Normals NormalsOf(const Piece &a, const Piece &b) {
    // From where a starts, as it's the same from anywhere.
    Vector P[4], Q[4], L[3], M[3];
    for(int i = 0; i < 4; i++) {
        P[i] = a.p[i].Minus(a.p[0]);
        Q[i] = b.p[i].Minus(a.p[0]);
    }
    for(int k = 0; k < 3; k++) {
        L[k] = P[k + 1].Minus(P[k]).ScaledBy(3);
        M[k] = Q[k + 1].Minus(Q[k]).ScaledBy(3);
    }
    double aa[6], bb[6];
    SquareTo(P, aa);
    SquareTo(Q, bb);
    // Of degree 2, as of degree 5.
    auto up = [](int k, int i) {
        return (i - k < 0 || i - k > 3) ? 0.0 : Choose(2, k) * Choose(3, i - k) / Choose(5, i);
    };
    Normals n;
    for(int i = 0; i < 6; i++) {
        for(int j = 0; j < 4; j++) {
            double ba = 0;
            for(int k = 0; k < 3; k++) ba += up(k, i) * Q[j].Dot(L[k]);
            n.f[i][j] = aa[i] - ba;
        }
    }
    for(int i = 0; i < 4; i++) {
        for(int j = 0; j < 6; j++) {
            double ab = 0;
            for(int k = 0; k < 3; k++) ab += up(k, j) * P[i].Dot(M[k]);
            n.g[i][j] = ab - bb[j];
        }
    }
    return n;
}

// Of coefficients so many apart, N + 1 of them, split at the middle.
template<int N>
void SplitAlong(const double *c, int apart, double *left, double *right) {
    double x[N + 1], l[N + 1], r[N + 1];
    for(int k = 0; k <= N; k++) x[k] = c[k * apart];
    BernsteinSplit<N>(x, l, r);
    for(int k = 0; k <= N; k++) {
        left[k * apart] = l[k];
        right[k * apart] = r[k];
    }
}

bool OneSign(const double *c, int n) {
    bool pos = true, neg = true;
    for(int k = 0; k < n; k++) {
        pos = pos && c[k] > 0;
        neg = neg && c[k] < 0;
    }
    return pos || neg;
}

// Nor, so, where how fast the square of how far apart changes, as both go
// along together, u of the way along a's part for each v along b's, is of one
// sign: so where they run near the same way, and it gets nearer that way
// throughout, as it would where it's square to both, along each, and so any
// way. Of f and g both to degree 5 in each.
bool NowhereAlong(const Normals &n, double u, double v) {
    const double one[3] = { 1, 1, 1 };
    double f[6][6], g[6][6], c[36];
    for(int i = 0; i < 6; i++) BernsteinProduct(n.f[i], 3, one, 2, f[i]);
    for(int j = 0; j < 6; j++) {
        double col[4], up[6];
        for(int i = 0; i < 4; i++) col[i] = n.g[i][j];
        BernsteinProduct(col, 3, one, 2, up);
        for(int i = 0; i < 6; i++) g[i][j] = up[i];
    }
    for(int i = 0; i < 6; i++) {
        for(int j = 0; j < 6; j++) c[6 * i + j] = u * f[i][j] - v * g[i][j];
    }
    return OneSign(c, 36);
}

// Of two cubics, by halves of each, and halves of those, and so on: those
// that could be nearest looked in first, by their boxes, or by their chords
// less how far each is off its own, till none left could be nearer than
// what's been found; passed by where it's nowhere square to both, so not
// nearest there, unless at an end, which is told already. Once they're
// sixteenths of each, or less, and about straight: where they go near the
// same way, along one, as below; otherwise from where their chords are
// nearest, by Newton's, kept to those parts. Where they turn too much for
// that, as round a loop, halves again, to a thousandth or so of each. Till
// they're found to cross.
void SearchCubics(Closest *cl) {
    const Piece &a = cl->a, &b = cl->b;
    const int LEAST = 4, MOST = 10;
    struct Box {
        double s0, s1, t0, t1;
        int    ds, dt;
        bool   sa, sb;
        // No nearer than d anywhere in it; and where along each part their
        // chords, from a0 to a1 and b0 to b1, are nearest.
        double d, cs, ct, chords;
        Vector a0, a1, b0, b1;
        Normals n;
    };
    auto along = [](const Piece &pc, double u) { return pc.t0 + (pc.t1 - pc.t0) * u; };
    // How far a cubic's off its chord, at most: as far as its control points
    // between, as it's in their hull.
    auto off = [](const Piece &q) {
        double s, t;
        return max(SegmentGap(q.p[1], q.p[1], q.p[0], q.p[3], &s, &t),
                   SegmentGap(q.p[2], q.p[2], q.p[0], q.p[3], &s, &t));
    };
    // By their boxes, or by their chords, less how far each is off its own.
    auto far = [&](Box *x) {
        Piece pa = PartOf(a, along(a, x->s0), along(a, x->s1)),
              pb = PartOf(b, along(b, x->t0), along(b, x->t1));
        x->a0 = pa.p[0];
        x->a1 = pa.p[3];
        x->b0 = pb.p[0];
        x->b1 = pb.p[3];
        x->chords = SegmentGap(x->a0, x->a1, x->b0, x->b1, &x->cs, &x->ct);
        x->d = max(BoxToBox(pa.lo, pa.hi, pb.lo, pb.hi), x->chords - off(pa) - off(pb));
        x->sa = Straightish(pa);
        x->sb = Straightish(pb);
    };
    // Those still to look in, the nearest first, by how near they could be,
    // then by their chords.
    std::vector<Box> boxes;
    std::vector<int> heap;
    boxes.reserve(256);
    heap.reserve(256);
    auto later = [&](int i, int j) {
        const Box &x = boxes[i], &y = boxes[j];
        return x.d > y.d || (x.d == y.d && x.chords > y.chords);
    };
    auto add = [&](const Box &x) {
        boxes.push_back(x);
        heap.push_back((int)boxes.size() - 1);
        std::push_heap(heap.begin(), heap.end(), later);
    };
    Box whole;
    whole.s0 = whole.t0 = 0;
    whole.s1 = whole.t1 = 1;
    whole.ds = whole.dt = 0;
    whole.n = NormalsOf(a, b);
    far(&whole);
    add(whole);
    Piece wa = PartOf(a, a.t0, a.t1), wb = PartOf(b, b.t0, b.t1);
    double close = 1e-14 * max(wa.hi.Minus(wa.lo).Magnitude(), wb.hi.Minus(wb.lo).Magnitude());
    while(!heap.empty()) {
        std::pop_heap(heap.begin(), heap.end(), later);
        Box x = boxes[heap.back()];
        heap.pop_back();
        // None left could be nearer.
        if(x.d * x.d >= cl->d2) return;
        if(OneSign(&x.n.f[0][0], 24) || OneSign(&x.n.g[0][0], 24)) continue;
        // Going near the same way, they may come nearest at more than one
        // place along, so smaller still; unless it gets nearer that way
        // throughout.
        Vector ca = x.a1.Minus(x.a0), cb = x.b1.Minus(x.b0);
        double la = ca.Magnitude(), lb = cb.Magnitude();
        bool same = fabs(ca.Dot(cb)) >= cos(PI / 6) * la * lb;
        if(same && la > 1e-30 && lb > 1e-30) {
            double u = (x.s1 - x.s0) / la, v = (x.t1 - x.t0) / lb;
            if(NowhereAlong(x.n, u, ca.Dot(cb) > 0 ? v : -v)) continue;
        }
        bool valley = same && x.sa && x.sb && x.ds >= LEAST && x.dt >= LEAST;
        bool intoA = !valley && x.ds < MOST && (x.ds < LEAST || !x.sa),
             intoB = !valley && x.dt < MOST && (x.dt < LEAST || !x.sb);
        if(!intoA && !intoB) {
            double as = along(a, x.s0), ae = along(a, x.s1), bs = along(b, x.t0), be = along(b, x.t1),
                   s = as + (ae - as) * x.cs, t = bs + (be - bs) * x.ct;
            if(valley) {
                // Going near the same way, they may come nearest at more than
                // one place along. So at so many places along a's part, the
                // nearest of b's part to each, by Newton's along b from the
                // last, and which way that's getting nearer, as a goes along:
                // from each that's nearer than either side, and from either
                // side of where it stops getting nearer and starts getting
                // further, as it does past somewhere between.
                const int n = 32;
                double ss[n + 1], ts[n + 1], ds[n + 1], gs[n + 1];
                for(int i = 0; i <= n; i++) {
                    ss[i] = as + (ae - as) * i / n;
                    Vector p = a.At(ss[i]), q = b.At(t);
                    for(int k = 0; k < 8; k++) {
                        Vector d1 = Derivative(b, t, 1), d2 = Derivative(b, t, 2), e = q.Minus(p);
                        double h = e.Dot(d1), hp = d1.Dot(d1) + e.Dot(d2),
                               nt = max(bs, min(be, (hp > 0) ? t - h / hp : (h > 0 ? bs : be)));
                        bool still = fabs(nt - t) <= 1e-15 * (be - bs);
                        t = nt;
                        q = b.At(t);
                        if(still) break;
                    }
                    ts[i] = t;
                    Vector e = p.Minus(q);
                    ds[i] = e.MagSquared();
                    gs[i] = e.Dot(Derivative(a, ss[i], 1));
                }
                for(int i = 0; i <= n; i++) {
                    bool least = (i == 0 || ds[i] <= ds[i - 1]) && (i == n || ds[i] <= ds[i + 1]),
                         turns = (i > 0 && gs[i - 1] < 0 && gs[i] > 0) ||
                                 (i < n && gs[i] < 0 && gs[i + 1] > 0);
                    if(!least && !turns) continue;
                    double si = ss[i], ti = ts[i];
                    Descend(a, b, as, ae, bs, be, &si, &ti);
                    cl->Try(si, ti);
                }
                if(cl->d2 <= close * close) return;
                continue;
            }
            Descend(a, b, as, ae, bs, be, &s, &t);
            cl->Try(s, t);
            if(cl->d2 <= close * close) return;
            // Come only to its edge, where it's nearer still past that, it may
            // still be nearer somewhere in it, the other side of where it
            // started, if it could be by its chords: from its middle, and
            // from as far the other side.
            bool edge = (s <= as && as > a.t0) || (s >= ae && ae < a.t1) ||
                        (t <= bs && bs > b.t0) || (t >= be && be < b.t1);
            if(edge && x.d * x.d < cl->d2) {
                double from[2][2] = { { (as + ae) / 2, (bs + be) / 2 }, { as + ae - s, bs + be - t } };
                for(int k = 0; k < 2; k++) {
                    double sk = from[k][0], tk = from[k][1];
                    Descend(a, b, as, ae, bs, be, &sk, &tk);
                    cl->Try(sk, tk);
                }
                if(cl->d2 <= close * close) return;
            }
            continue;
        }
        Box one = x, two = x;
        if(intoA && (!intoB || x.ds <= x.dt)) {
            double m = (x.s0 + x.s1) / 2;
            one.s1 = two.s0 = m;
            one.ds = two.ds = x.ds + 1;
            for(int j = 0; j < 4; j++) SplitAlong<5>(&x.n.f[0][j], 4, &one.n.f[0][j], &two.n.f[0][j]);
            for(int j = 0; j < 6; j++) SplitAlong<3>(&x.n.g[0][j], 6, &one.n.g[0][j], &two.n.g[0][j]);
        } else {
            double m = (x.t0 + x.t1) / 2;
            one.t1 = two.t0 = m;
            one.dt = two.dt = x.dt + 1;
            for(int i = 0; i < 6; i++) SplitAlong<3>(&x.n.f[i][0], 1, &one.n.f[i][0], &two.n.f[i][0]);
            for(int i = 0; i < 4; i++) SplitAlong<5>(&x.n.g[i][0], 1, &one.n.g[i][0], &two.n.g[i][0]);
        }
        far(&one);
        far(&two);
        add(one);
        add(two);
    }
}

// Of two cubics in the plane, z = 0, every place they cross, as the roots of
// one polynomial: b's curve as the polynomial in x and y of degree 3 that's
// 0 just on it (Sederberg's), the determinant of a 3 by 3 matrix of l_ij(X) =
// C(3,i) C(3,j) |X b_i b_j|, each of which is linear in X; so along a, of
// degree 9. Where a's on the curve b's part of, but not on b, it's not near.
void CubicsCross(Closest *cl) {
    const Piece &a = cl->a, &b = cl->b;
    // From where b starts, so they're no bigger than they need be.
    double ax[4], ay[4], bx[4], by[4];
    for(int i = 0; i < 4; i++) {
        ax[i] = a.p[i].x - b.p[0].x;
        ay[i] = a.p[i].y - b.p[0].y;
        bx[i] = b.p[i].x - b.p[0].x;
        by[i] = b.p[i].y - b.p[0].y;
    }
    // Along a, as a's control points are, as it's linear.
    auto l = [&](int i, int j, double *c) {
        double k = Choose(3, i) * Choose(3, j), ex = by[i] - by[j], ey = bx[i] - bx[j],
               e0 = bx[i] * by[j] - bx[j] * by[i];
        for(int m = 0; m < 4; m++) c[m] = k * (ax[m] * ex - ay[m] * ey + e0);
    };
    double l32[4], l31[4], l30[4], l21[4], l20[4], l10[4], m22[4];
    l(3, 2, l32);
    l(3, 1, l31);
    l(3, 0, l30);
    l(2, 1, l21);
    l(2, 0, l20);
    l(1, 0, l10);
    for(int m = 0; m < 4; m++) m22[m] = l30[m] + l21[m];
    // | l32 l31 l30 ; l31 m22 l20 ; l30 l20 l10 |, by its first row.
    auto minor = [](const double *w, const double *x, const double *y, const double *z, double *out) {
        double u[7], v[7];
        BernsteinProduct(w, 3, x, 3, u);
        BernsteinProduct(y, 3, z, 3, v);
        for(int k = 0; k < 7; k++) out[k] = u[k] - v[k];
    };
    double p[7], q[7], r[7], t1[10], t2[10], t3[10], g[10];
    minor(m22, l10, l20, l20, p);
    minor(l31, l10, l20, l30, q);
    minor(l31, l20, m22, l30, r);
    BernsteinProduct(l32, 3, p, 6, t1);
    BernsteinProduct(l31, 3, q, 6, t2);
    BernsteinProduct(l30, 3, r, 6, t3);
    for(int k = 0; k < 10; k++) g[k] = t1[k] - t2[k] + t3[k];
    Places at;
    BernsteinRoots<9>(g, 0, 1, 0, &at);
    for(int i = 0; i < at.n; i++) cl->FromA(a.t0 + (a.t1 - a.t0) * at.at[i]);
}

// Whether two cubics are both in the plane z = 0, as in a workplane.
bool BothFlat(const Piece &a, const Piece &b) {
    double size = 0, off = 0;
    for(const Piece *pc : { &a, &b }) {
        for(const Vector &p : pc->p) {
            size = max(size, p.Minus(a.p[0]).Magnitude());
            off = max(off, fabs(p.z));
        }
    }
    return off <= 1e-12 * size;
}

// Whether an arc and another curved piece are in one plane, so nearly that
// what's off it is no more than rounding.
bool InPlaneOf(const Piece &arc, const Piece &o) {
    Vector n = arc.u.Cross(arc.v).WithMagnitude(1);
    double size = arc.r, off = 0;
    if(o.kind == Piece::Kind::ARC) {
        if(n.Cross(o.u.Cross(o.v).WithMagnitude(1)).Magnitude() > 1e-12) return false;
        off = fabs(n.Dot(o.c.Minus(arc.c)));
        size = max(size, o.r + o.c.Minus(arc.c).Magnitude());
    } else {
        for(const Vector &p : o.p) {
            off = max(off, fabs(n.Dot(p.Minus(arc.c))));
            size = max(size, p.Minus(arc.c).Magnitude());
        }
    }
    return off <= 1e-12 * size;
}

double AngleOn(const Piece &arc, Vector p) {
    Vector q = p.Minus(arc.c);
    return atan2(q.Dot(arc.v), q.Dot(arc.u));
}

}

// The nearest places on two pieces, one or both curved: either's ends, with
// the nearest on the other to each; and between, of every pair of kinds but
// two cubics, every place it's square to both, or they cross, as the roots of
// a polynomial, every one found; of two cubics, by parts of each, passed by
// only where that's nowhere, or they're too far apart. Then as near as it can
// be, along both, by Newton's. Not made part of PieceGap, as it's asked of
// lines alone so often, and all this needs to hand would slow it.
double CurvedGap(const Piece &a, const Piece &b, Hit *ha, Hit *hb) {
    using K = Piece::Kind;
    // The other way round, so a's no later a kind than b.
    if(a.kind > b.kind) return CurvedGap(b, a, hb, ha);
    Closest cl(a, b);
    cl.FromA(a.t0);
    cl.FromA(a.t1);
    cl.FromB(b.t0);
    cl.FromB(b.t1);
    Places at;
    if(a.kind == K::SEGMENT) {
        // Where it's square to a line, the nearest on the line is where it's
        // square to that too: so where what's of b across the line, as it's
        // seen along it, is nearest or furthest from it, or turns.
        Vector d = a.p[1].Minus(a.p[0]);
        double dd = d.Dot(d);
        auto across = [&](Vector x) { return x.Minus(d.ScaledBy(x.Dot(d) / dd)); };
        if(dd > 1e-30 && b.kind == K::ARC) {
            // An ellipse, k + r cos t u + r sin t v, as it's seen.
            TrigRoots(TrigSquareTo(across(b.c.Minus(a.p[0])), across(b.u).ScaledBy(b.r),
                                   across(b.v).ScaledBy(b.r)), b.t0, b.t1, &at);
            for(int i = 0; i < at.n; i++) cl.FromB(at.at[i]);
        } else if(dd > 1e-30) {
            // A cubic, as it's seen.
            Vector q[4];
            for(int i = 0; i < 4; i++) q[i] = across(b.p[i].Minus(a.p[0]));
            double c[6];
            SquareTo(q, c);
            BernsteinRoots<5>(c, 0, 1, 0, &at);
            for(int i = 0; i < at.n; i++) cl.FromB(b.t0 + (b.t1 - b.t0) * at.at[i]);
        }
    } else if(a.kind == K::ARC && InPlaneOf(a, b)) {
        if(b.kind == K::ARC) {
            // Two arcs in a plane: where it's square to both, each on the line
            // through both centres; or where they cross.
            Vector e = b.c.Minus(a.c);
            double dc = e.Magnitude();
            if(dc > 1e-12 * max(a.r, b.r)) {
                for(int side = 0; side < 2; side++) {
                    const Piece &p = side ? b : a;
                    Vector w = side ? e.ScaledBy(-1) : e;
                    double th = atan2(w.Dot(p.v), w.Dot(p.u)), on;
                    for(double x : { th, th + PI }) {
                        if(!p.OnArc(x, &on)) continue;
                        if(side) {
                            cl.FromB(on);
                        } else {
                            cl.FromA(on);
                        }
                    }
                }
                double x = (dc * dc + a.r * a.r - b.r * b.r) / (2 * dc), yy = a.r * a.r - x * x;
                if(yy >= 0) {
                    Vector ex = e.ScaledBy(1 / dc), ey = a.u.Cross(a.v).WithMagnitude(1).Cross(ex);
                    for(double y : { -sqrt(yy), sqrt(yy) }) {
                        Vector p = a.c.Plus(ex.ScaledBy(x)).Plus(ey.ScaledBy(y));
                        double sa, sb;
                        if(a.OnArc(AngleOn(a, p), &sa) && b.OnArc(AngleOn(b, p), &sb)) cl.Try(sa, sb);
                    }
                }
            }
        } else {
            // An arc and a cubic in its plane: where the cubic's square to the
            // way from the centre, and so to the circle; or crosses it.
            Vector q[4];
            for(int i = 0; i < 4; i++) q[i] = b.p[i].Minus(a.c);
            double c5[6], c6[7];
            SquareTo(q, c5);
            RoundTo(q, a.r, c6);
            BernsteinRoots<5>(c5, 0, 1, 0, &at);
            BernsteinRoots<6>(c6, 0, 1, 0, &at);
            for(int i = 0; i < at.n; i++) cl.FromB(b.t0 + (b.t1 - b.t0) * at.at[i]);
        }
    } else if(a.kind == K::ARC) {
        // Not in its plane. The nearest on the circle to anywhere is in the
        // circle's plane, the way that is from the centre, w: so how far, as
        // b goes along, q from the centre, is |q|^2 - 2r|w| + r^2, squared,
        // which is least, or most, where q.q' = r w.w'/|w|; so, squared again,
        // where (q.q')^2 |w|^2 = r^2 (w.w')^2, as it is where it's furthest
        // from the circle too.
        Vector n = a.u.Cross(a.v).WithMagnitude(1);
        auto inPlane = [&](Vector x) { return x.Minus(n.ScaledBy(n.Dot(x))); };
        if(b.kind == K::ARC) {
            // Of degree 6 in cos t and sin t.
            Vector k = b.c.Minus(a.c), x = b.u.ScaledBy(b.r), y = b.v.ScaledBy(b.r);
            Trig<2> qq = TrigSquareTo(k, x, y), ww = TrigRound(inPlane(k), inPlane(x), inPlane(y)),
                    wd = TrigSquareTo(inPlane(k), inPlane(x), inPlane(y));
            Trig<6> g = TrigProduct(TrigProduct(qq, qq), ww);
            Trig<4> h = TrigProduct(wd, wd);
            for(int i = 0; i <= 8; i++) g.c[i + 2] -= a.r * a.r * h.c[i];
            TrigRoots(g, b.t0, b.t1, &at);
            for(int i = 0; i < at.n; i++) cl.FromB(at.at[i]);
        } else {
            // Of degree 16.
            Vector q[4], w[4];
            for(int i = 0; i < 4; i++) {
                q[i] = b.p[i].Minus(a.c);
                w[i] = inPlane(q[i]);
            }
            double qq[6], ww[7], wd[6], qq2[11], wd2[11], g[17], h[17],
                   one[7] = { 1, 1, 1, 1, 1, 1, 1 };
            SquareTo(q, qq);
            RoundTo(w, 0, ww);
            SquareTo(w, wd);
            BernsteinProduct(qq, 5, qq, 5, qq2);
            BernsteinProduct(qq2, 10, ww, 6, g);
            BernsteinProduct(wd, 5, wd, 5, wd2);
            BernsteinProduct(wd2, 10, one, 6, h);
            for(int i = 0; i <= 16; i++) g[i] -= a.r * a.r * h[i];
            BernsteinRoots<16>(g, 0, 1, 0, &at);
            for(int i = 0; i < at.n; i++) cl.FromB(b.t0 + (b.t1 - b.t0) * at.at[i]);
        }
    } else {
        // Two cubics: in the plane, where they cross, if they do, as that's
        // nearest; only if they don't, by parts.
        double size = 0;
        for(const Piece *pc : { &a, &b }) {
            for(const Vector &p : pc->p) size = max(size, p.Minus(a.p[0]).Magnitude());
        }
        if(BothFlat(a, b)) CubicsCross(&cl);
        if(cl.d2 > 1e-28 * size * size) SearchCubics(&cl);
    }
    double ta = cl.ta, tb = cl.tb;
    Descend(a, b, a.t0, a.t1, b.t0, b.t1, &ta, &tb);
    ha->t = ta;
    hb->t = tb;
    ha->at = a.At(ta);
    hb->at = b.At(tb);
    return ha->at.Minus(hb->at).Magnitude();
}

namespace {

// The nearest places on two pieces: a point's, and two lines', exactly, here;
// otherwise as above.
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
    return CurvedGap(a, b, ha, hb);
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
            Vector a[4];
            for(int i = 0; i < 4; i++) a[i] = pc.p[i].Minus(p);
            double c[6];
            SquareTo(a, c);
            Places places;
            places.Add(0);
            places.Add(1);
            BernsteinRoots<5>(c, 0, 1, 0, &places);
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
