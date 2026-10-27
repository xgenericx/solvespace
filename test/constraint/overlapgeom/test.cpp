//-----------------------------------------------------------------------------
// The geometry overlap rules are measured with, on its own: each measure as
// the kernel makes it, against the same found by brute force, along pieces
// sampled finely, on shapes made at random, of every kind and either way round.
//-----------------------------------------------------------------------------
#include <chrono>
#include <random>
#include "solvespace.h"
#include "overlapgeom.h"

#include "harness.h"

using namespace SolveSpace::OverlapGeom;
typedef Piece::Kind K;

namespace {

std::mt19937 rng(20261023);

// So many shapes made at random, or a fifth as many, to be quick, unless all
// are asked for, by OVERLAP_GEOM_FULL.
int Reps(int n) {
    return getenv("OVERLAP_GEOM_FULL") ? n : max(1, n / 5);
}

double Uni(double a, double b) {
    return std::uniform_real_distribution<double>(a, b)(rng);
}
int UniInt(int a, int b) {
    return std::uniform_int_distribution<int>(a, b)(rng);
}
Vector V(double x, double y) {
    return Vector::From(x, y, 0);
}

Piece MakePoint(Vector a) {
    Piece p;
    p.kind = K::POINT;
    p.p[0] = a;
    return p;
}

Piece MakeSegment(Vector a, Vector b) {
    Piece p;
    p.kind = K::SEGMENT;
    p.p[0] = a;
    p.p[1] = b;
    p.t0 = 0;
    p.t1 = 1;
    return p;
}

Piece MakeArc(Vector c, double r, Vector u, Vector v, double t0, double t1) {
    Piece p;
    p.kind = K::ARC;
    p.c = c;
    p.r = r;
    p.u = u;
    p.v = v;
    p.t0 = t0;
    p.t1 = t1;
    return p;
}

Piece MakeBezier(Vector a, Vector b, Vector c, Vector d, double t0, double t1) {
    Piece p;
    p.kind = K::BEZIER;
    p.p[0] = a;
    p.p[1] = b;
    p.p[2] = c;
    p.p[3] = d;
    p.t0 = t0;
    p.t1 = t1;
    return p;
}

// Axes for an arc: turned any way, and perhaps mirrored, so its angle goes
// round clockwise, as a circle drawn the other way up does.
void RandomAxes(Vector *u, Vector *v) {
    double phi = Uni(-PI, PI);
    *u = V(cos(phi), sin(phi));
    *v = V(-sin(phi), cos(phi));
    if(UniInt(0, 1)) *v = v->ScaledBy(-1);
}

double AngleOn(const Piece &arc, Vector p) {
    Vector q = p.Minus(arc.c);
    return atan2(q.Dot(arc.v), q.Dot(arc.u));
}

// An edge of a loop from a to b: straight, or bulging to its left by s, or
// right as s is negative; or a cubic. With along set as the loop goes a to b.
Piece Edge(Vector a, Vector b, double s, int kind) {
    if(kind == 2) {
        Vector d = b.Minus(a), n = V(-d.y, d.x);
        Piece p = MakeBezier(a, a.Plus(d.ScaledBy(1.0 / 3)).Plus(n.ScaledBy(s)),
                             a.Plus(d.ScaledBy(2.0 / 3)).Plus(n.ScaledBy(-0.5 * s)), b, 0, 1);
        double shift = UniInt(0, 3);
        p.t0 += shift;
        p.t1 += shift;
        return p;
    }
    if(kind == 0 || fabs(s) < 1e-9) return MakeSegment(a, b);
    Vector d = b.Minus(a);
    double L = d.Magnitude();
    Vector m = a.Plus(b).ScaledBy(0.5), nl = V(-d.y / L, d.x / L);
    double r = (L * L / 4 + s * s) / (2 * fabs(s));
    Vector c = m.Plus(nl.ScaledBy(s - (s > 0 ? r : -r))), apex = m.Plus(nl.ScaledBy(s));
    Vector u, v;
    RandomAxes(&u, &v);
    Piece p = MakeArc(c, r, u, v, 0, 0);
    double ta = AngleOn(p, a), tb = AngleOn(p, b), tm = AngleOn(p, apex);
    double sweep = fmod(tb - ta + 4 * PI, 2 * PI), toApex = fmod(tm - ta + 4 * PI, 2 * PI);
    double k = 2 * PI * UniInt(-2, 2);
    if(toApex < sweep) {
        p.t0 = ta + k;
        p.t1 = p.t0 + sweep;
        p.along = 1;
    } else {
        p.t0 = tb + k;
        p.t1 = p.t0 + (2 * PI - sweep);
        p.along = -1;
    }
    return p;
}

// A loop through these corners, its edges each straight, an arc or a cubic
// as kinds says, bulging by so much; each piece either way along it.
void AddLoop(Geometry *g, std::vector<Vector> corners, int loop, bool reverse,
             const std::vector<int> &kinds, double bulge) {
    if(reverse) std::reverse(corners.begin(), corners.end());
    int n = (int)corners.size();
    for(int i = 0; i < n; i++) {
        Vector a = corners[i], b = corners[(i + 1) % n];
        int kind = kinds.empty() ? 0 : kinds[i % kinds.size()];
        double s = (kind == 0) ? 0 : Uni(-bulge, bulge);
        Piece p;
        if(UniInt(0, 1)) {
            p = Edge(b, a, -s, kind);
            p.along = -p.along;
        } else {
            p = Edge(a, b, s, kind);
        }
        p.loop = loop;
        p.curve = (int)g->pieces.size();
        g->pieces.push_back(p);
    }
    g->loops = max(g->loops, loop + 1);
}

void Finish(Geometry *g) {
    g->flat = true;
    g->Build();
    g->FindOutward();
}

std::vector<Vector> Convex(Vector c, double r, int n) {
    std::vector<double> th;
    for(int i = 0; i < n; i++) th.push_back(Uni(0, 2 * PI));
    std::sort(th.begin(), th.end());
    // Not so close as to make an edge too short to tell.
    for(int i = 1; i < n; i++) th[i] = max(th[i], th[i - 1] + 0.2 / n);
    double sx = Uni(0.6, 1.4), sy = Uni(0.6, 1.4);
    std::vector<Vector> v;
    for(double t : th) v.push_back(c.Plus(V(r * sx * cos(t), r * sy * sin(t))));
    return v;
}

std::vector<Vector> Star(Vector c, double r, int n) {
    std::vector<Vector> v;
    double turn = Uni(0, 2 * PI);
    for(int i = 0; i < 2 * n; i++) {
        double t = turn + PI * i / n + Uni(-0.3, 0.3) * PI / (2 * n),
               rr = (i % 2 == 0) ? r * Uni(0.9, 1.1) : r * Uni(0.3, 0.7);
        v.push_back(c.Plus(V(rr * cos(t), rr * sin(t))));
    }
    return v;
}

std::vector<Vector> Ell(Vector o, double s) {
    return { o, o.Plus(V(10 * s, 0)), o.Plus(V(10 * s, 4 * s)), o.Plus(V(4 * s, 4 * s)),
             o.Plus(V(4 * s, 10 * s)), o.Plus(V(0, 10 * s)) };
}

// By brute force: places along a piece, and the nearest of them to p, then
// nearer, between the places either side, and so on.
template<class F>
double Zoom(const Piece &pc, F f, int n) {
    if(pc.kind == K::POINT) return pc.t0;
    double best = VERY_POSITIVE, bt = pc.t0;
    for(int i = 0; i <= n; i++) {
        double t = pc.t0 + (pc.t1 - pc.t0) * i / n, d = f(t);
        if(d < best) {
            best = d;
            bt = t;
        }
    }
    double h = (pc.t1 - pc.t0) / n;
    for(int level = 0; level < 5; level++) {
        double lo = max(pc.t0, bt - h), hi = min(pc.t1, bt + h);
        for(int i = 0; i <= 100; i++) {
            double t = lo + (hi - lo) * i / 100, d = f(t);
            if(d < best) {
                best = d;
                bt = t;
            }
        }
        h = (hi - lo) / 100;
    }
    return bt;
}

double RefNearestOn(const Piece &pc, Vector p, Vector *at) {
    if(pc.kind == K::SEGMENT) {
        // A line's nearest, as the foot of the square from p, or an end.
        Vector a = pc.p[0], d = pc.p[1].Minus(a);
        double s = max(0.0, min(1.0, p.Minus(a).Dot(d) / d.MagSquared()));
        *at = a.Plus(d.ScaledBy(s));
        return pc.t0 + (pc.t1 - pc.t0) * s;
    }
    double t = Zoom(pc, [&](double x) { return pc.At(x).Minus(p).MagSquared(); }, 2000);
    *at = pc.At(t);
    return t;
}

double RefDistance(const Geometry &g, Vector p, bool edge, int *which = NULL) {
    double best = VERY_POSITIVE;
    edge = edge && g.region;
    for(int k = 0; k < (int)g.pieces.size(); k++) {
        const Piece &pc = g.pieces[k];
        if(edge && pc.loop < 0) continue;
        Vector at;
        RefNearestOn(pc, p, &at);
        double d = at.Minus(p).Magnitude();
        if(d < best) {
            best = d;
            if(which) *which = k;
        }
    }
    return best;
}

// Exactly, for straight edges only.
double SegDist(Vector p, Vector a, Vector b) {
    Vector d = b.Minus(a);
    double s = max(0.0, min(1.0, p.Minus(a).Dot(d) / d.MagSquared()));
    return p.Minus(a.Plus(d.ScaledBy(s))).Magnitude();
}
bool SegsCross(Vector a, Vector b, Vector c, Vector d) {
    auto side = [](Vector p, Vector q, Vector r) {
        return (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    };
    double d1 = side(c, d, a), d2 = side(c, d, b), d3 = side(a, b, c), d4 = side(a, b, d);
    return ((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0));
}
double SegSegDist(Vector a, Vector b, Vector c, Vector d) {
    if(SegsCross(a, b, c, d)) return 0;
    return min(min(SegDist(a, c, d), SegDist(b, c, d)), min(SegDist(c, a, b), SegDist(d, a, b)));
}

// Inside, by brute force: crossings of the edge pieces as fine polylines; so
// only to be believed further from the edge than they're off it.
bool RefInside(const Geometry &g, Vector p, int n = 4000) {
    bool in = false;
    for(const Piece &pc : g.pieces) {
        if(pc.loop < 0) continue;
        int steps = (pc.kind == K::SEGMENT) ? 1 : n;
        Vector a = pc.At(pc.t0);
        for(int i = 1; i <= steps; i++) {
            Vector b = pc.At(pc.t0 + (pc.t1 - pc.t0) * i / steps);
            if((a.y > p.y) != (b.y > p.y) &&
               p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y)) {
                in = !in;
            }
            a = b;
        }
    }
    return in;
}

double RefSignedGap(const Geometry &g, Vector p) {
    double d = RefDistance(g, p, /*edge=*/true);
    return RefInside(g, p) ? -d : d;
}

// Between two pieces, by brute force: a grid of places on each, then finer,
// round the nearest. Lines in the plane, exactly.
double RefPieceGap(const Piece &a, const Piece &b) {
    if(a.kind == K::SEGMENT && b.kind == K::SEGMENT) {
        return SegSegDist(a.p[0], a.p[1], b.p[0], b.p[1]);
    }
    const int N = 160;
    double best = VERY_POSITIVE, ta = a.t0, tb = b.t0;
    for(int x = 0; x <= N; x++) {
        Vector pa = a.At(a.t0 + (a.t1 - a.t0) * x / N);
        for(int y = 0; y <= N; y++) {
            double d = pa.Minus(b.At(b.t0 + (b.t1 - b.t0) * y / N)).MagSquared();
            if(d < best) {
                best = d;
                ta = a.t0 + (a.t1 - a.t0) * x / N;
                tb = b.t0 + (b.t1 - b.t0) * y / N;
            }
        }
    }
    double ha = (a.t1 - a.t0) / N, hb = (b.t1 - b.t0) / N;
    for(int level = 0; level < 7; level++) {
        double alo = max(a.t0, ta - ha), ahi = min(a.t1, ta + ha),
               blo = max(b.t0, tb - hb), bhi = min(b.t1, tb + hb);
        double nta = ta, ntb = tb;
        for(int x = 0; x <= 24; x++) {
            double sa = alo + (ahi - alo) * x / 24;
            Vector pa = a.At(sa);
            for(int y = 0; y <= 24; y++) {
                double sb = blo + (bhi - blo) * y / 24,
                       d = pa.Minus(b.At(sb)).MagSquared();
                if(d < best) {
                    best = d;
                    nta = sa;
                    ntb = sb;
                }
            }
        }
        ta = nta;
        tb = ntb;
        ha = (ahi - alo) / 12;
        hb = (bhi - blo) / 12;
    }
    return sqrt(best);
}

Vector Random3(double s) {
    return Vector::From(Uni(-s, s), Uni(-s, s), Uni(-s, s));
}

// Axes for an arc any way up in 3d.
void RandomAxes3(Vector *u, Vector *v) {
    *u = Random3(1).WithMagnitude(1);
    Vector w = Random3(1);
    *v = w.Minus(u->ScaledBy(w.Dot(*u))).WithMagnitude(1);
}

// A line, an arc or a cubic, as kind is 0, 1 or 2, about c and about so
// big: in the plane, or any way in 3d.
Piece RandomPiece(int kind, Vector c, double s, bool flat) {
    auto off = [&](double m) { return flat ? V(Uni(-m, m), Uni(-m, m)) : Random3(m); };
    if(kind == 0) return MakeSegment(c.Plus(off(s)), c.Plus(off(s)));
    if(kind == 1) {
        Vector u, v;
        if(flat) {
            RandomAxes(&u, &v);
        } else {
            RandomAxes3(&u, &v);
        }
        double t0 = Uni(-7, 7), span = UniInt(0, 4) ? Uni(0.1, 2 * PI) : 2 * PI;
        return MakeArc(c.Plus(off(s / 2)), Uni(0.2, 1) * s, u, v, t0, t0 + span);
    }
    double t0 = UniInt(0, 3);
    return MakeBezier(c.Plus(off(s)), c.Plus(off(s)), c.Plus(off(s)), c.Plus(off(s)), t0, t0 + 1);
}

Piece Moved(Piece pc, Vector d) {
    for(Vector &p : pc.p) p = p.Plus(d);
    pc.c = pc.c.Plus(d);
    return pc;
}

// Two pieces of these kinds, the first no later a kind than the second, made
// as how says: at random, near each other; crossing, the second moved so a
// place on it is a place on the first; nearly touching, so, then moved off
// that a little, any way; or running alongside, a little way off, as near as
// the second's kind can follow the first.
void PiecePair(int ka, int kb, int how, bool flat, Piece *a, Piece *b) {
    auto any = [&](double m) { return flat ? V(Uni(-m, m), Uni(-m, m)) : Random3(m); };
    double little = pow(10, Uni(-6, -1)) * (UniInt(0, 1) ? 1 : -1);
    *a = RandomPiece(ka, V(0, 0), 5, flat);
    *b = RandomPiece(kb, any(3), 5, flat);
    if(how == 1 || how == 2) {
        Vector x = a->At(Uni(a->t0, a->t1)), y = b->At(Uni(b->t0, b->t1));
        Vector off = (how == 2) ? any(1).WithMagnitude(pow(10, Uni(-7, -2))) : V(0, 0);
        *b = Moved(*b, x.Minus(y).Plus(off));
    } else if(how == 3) {
        double s = Uni(a->t0, a->t1);
        if(ka == kb && ka == 1) {
            // Round much the same centre, as big as near as can be, over
            // much the same angles.
            b->c = a->c.Plus(any(1).WithMagnitude(fabs(little) * Uni(0, 1)));
            b->u = a->u;
            b->v = a->v;
            b->r = a->r * (1 + little);
            b->t0 = a->t0 + Uni(-0.5, 0.5);
            b->t1 = b->t0 + min(2 * PI, (a->t1 - a->t0) * Uni(0.5, 1.5));
        } else if(ka == kb && ka == 2) {
            Vector d = any(1).WithMagnitude(fabs(little));
            for(int i = 0; i < 4; i++) b->p[i] = a->p[i].Plus(d).Plus(any(1e-3 * fabs(little)));
            b->t0 = a->t0;
            b->t1 = a->t1;
        } else if(ka == 1 && kb == 2) {
            // A cubic round part of the arc, as cubics are drawn round arcs.
            double phi = Uni(0.2, PI / 2) * (UniInt(0, 1) ? 1 : -1), k = 4.0 / 3 * tan(phi / 4),
                   r = a->r * (1 + little), th[2] = { s, s + phi };
            Vector e[2], de[2];
            for(int i = 0; i < 2; i++) {
                e[i] = a->u.ScaledBy(cos(th[i])).Plus(a->v.ScaledBy(sin(th[i])));
                de[i] = a->u.ScaledBy(-sin(th[i])).Plus(a->v.ScaledBy(cos(th[i])));
            }
            b->p[0] = a->c.Plus(e[0].ScaledBy(r));
            b->p[1] = b->p[0].Plus(de[0].ScaledBy(r * k));
            b->p[3] = a->c.Plus(e[1].ScaledBy(r));
            b->p[2] = b->p[3].Minus(de[1].ScaledBy(r * k));
        } else if(ka == 0) {
            // A line along the curve, off it a little way across.
            double t = Uni(b->t0, b->t1);
            Vector on = b->At(t), way = b->Tangent(t).WithMagnitude(1), across = any(1);
            across = across.Minus(way.ScaledBy(across.Dot(way))).WithMagnitude(fabs(little));
            *a = MakeSegment(on.Plus(across).Minus(way.ScaledBy(Uni(0.1, 4))),
                             on.Plus(across).Plus(way.ScaledBy(Uni(0.1, 4))));
        }
    }
}

Geometry Single(const Piece &pc, bool flat) {
    Geometry g;
    g.flat = flat;
    g.pieces.push_back(pc);
    g.Build();
    return g;
}

int Report(int *fails, const char *what, const std::string &detail) {
    (*fails)++;
    if(*fails <= 12) printf("  FAIL %s: %s\n", what, detail.c_str());
    return *fails;
}

// Whether a region's loops are simple, none crossing itself or another, as
// the way out of them, by which way round each goes, takes them to be: by fine
// polylines of the edge pieces, where only those meeting end to end touch.
bool Simple(const Geometry &g) {
    struct Seg {
        Vector a, b;
    };
    std::vector<Seg> segs;
    for(const Piece &pc : g.pieces) {
        if(pc.loop < 0) continue;
        int steps = (pc.kind == K::SEGMENT) ? 1 : 48;
        Vector a = pc.At(pc.t0);
        for(int i = 1; i <= steps; i++) {
            Vector b = pc.At(pc.t0 + (pc.t1 - pc.t0) * i / steps);
            segs.push_back({ a, b });
            a = b;
        }
    }
    for(size_t i = 0; i < segs.size(); i++) {
        for(size_t j = i + 1; j < segs.size(); j++) {
            const Seg &s = segs[i], &t = segs[j];
            if(s.a.Equals(t.a, 1e-9) || s.a.Equals(t.b, 1e-9) || s.b.Equals(t.a, 1e-9) ||
               s.b.Equals(t.b, 1e-9)) {
                continue;
            }
            if(SegsCross(s.a, s.b, t.a, t.b)) return false;
        }
    }
    return true;
}

Geometry RandomRegion(double *size, int *corners = NULL) {
    Geometry g;
    int shape = UniInt(0, 2), n = UniInt(3, 12);
    std::vector<Vector> outer = (shape == 0) ? Convex(V(0, 0), 10, n)
                              : (shape == 1) ? Star(V(0, 0), 10, n)
                                             : Ell(V(-5, -5), 1);
    std::vector<int> kinds;
    int mix = UniInt(0, 3);
    for(int i = 0; i < (int)outer.size(); i++) {
        kinds.push_back(mix == 0 ? 0 : mix == 1 ? UniInt(0, 1) : mix == 2 ? UniInt(0, 2) : 0);
    }
    AddLoop(&g, outer, 0, UniInt(0, 1) == 1, kinds, (shape == 0) ? 1.5 : 0.4);
    if(corners) *corners = (int)outer.size();
    *size = 20;
    return g;
}

}

TEST_CASE(nearest_on) {
    int fails = 0, tested = 0;
    double worst = 0;
    for(int i = 0; i < Reps(3000); i++) {
        Piece pc;
        int kind = i % 4;
        if(kind == 0) {
            pc = MakeSegment(V(Uni(-10, 10), Uni(-10, 10)), V(Uni(-10, 10), Uni(-10, 10)));
        } else if(kind == 1 || kind == 2) {
            Vector u, v;
            RandomAxes(&u, &v);
            double t0 = Uni(-3 * PI, 3 * PI) + 2 * PI * UniInt(-3, 3);
            double span = (kind == 2) ? ((i % 3 == 0) ? 2 * PI : 2 * PI - Uni(1e-9, 1e-3))
                                      : Uni(0.05, 2 * PI);
            pc = MakeArc(V(Uni(-5, 5), Uni(-5, 5)), Uni(0.5, 8), u, v, t0, t0 + span);
        } else {
            double t0 = UniInt(0, 4);
            pc = MakeBezier(V(Uni(-10, 10), Uni(-10, 10)), V(Uni(-10, 10), Uni(-10, 10)),
                            V(Uni(-10, 10), Uni(-10, 10)), V(Uni(-10, 10), Uni(-10, 10)),
                            t0, t0 + 1);
        }
        Vector p = V(Uni(-15, 15), Uni(-15, 15));
        if(i % 5 == 0) p = pc.At(Uni(pc.t0, pc.t1)).Plus(V(Uni(-1e-3, 1e-3), Uni(-1e-3, 1e-3)));
        if(i % 7 == 0 && pc.kind == K::ARC) p = pc.c.Plus(V(Uni(-1e-6, 1e-6), Uni(-1e-6, 1e-6)));
        Vector at, ref;
        double t = NearestOn(pc, p, &at);
        RefNearestOn(pc, p, &ref);
        double d = at.Minus(p).Magnitude(), dr = ref.Minus(p).Magnitude();
        tested++;
        worst = max(worst, d - dr);
        bool inRange = (pc.kind == K::ARC) ? (t >= pc.t0 - 1e-12 && t <= pc.t1 + 1e-12)
                                           : (t >= pc.t0 - 1e-15 && t <= pc.t1 + 1e-15);
        if(d > dr + 1e-9 || !inRange || !pc.At(t).Equals(at, 1e-9)) {
            Report(&fails, "nearest_on", ssprintf("kind %d, d %.12g vs %.12g, t %.6g in [%.6g, %.6g]",
                                                 (int)pc.kind, d, dr, t, pc.t0, pc.t1));
        }
    }
    printf("  nearest_on: %d tested, %d failed, worst excess %.3g\n", tested, fails, worst);
    CHECK_TRUE(fails == 0);
}

// The nearest place on cubics that turn sharply, or back on themselves, which
// can be near a point twice over between places not far apart along them:
// one that was missed so, found at random; one with a cusp; one with a loop;
// and one the same either side of its middle, where it's nearest exactly
// there. Of points all round each, and on and near each.
TEST_CASE(nearest_on_cubics_that_turn) {
    struct Cubic {
        Vector p[4];
    };
    std::vector<Cubic> cubics = {
        { { V(6.0471309718851316, 1.5086918847766739), V(-6.0349069969219631, -3.5768257550113427),
            V(-8.4177800488571659, -9.2525316713943901), V(3.5320261954680809, 3.5552147576377262) } },
        { { V(0, 0), V(10, 10), V(0, 10), V(10, 0) } },
        { { V(-5, 0), V(10, 10), V(-10, 10), V(5, 0) } },
        { { V(-1, 0), V(-1, 1), V(1, 1), V(1, 0) } },
    };
    int fails = 0, tested = 0;
    double worst = 0;
    for(const Cubic &cu : cubics) {
        Piece pc = MakeBezier(cu.p[0], cu.p[1], cu.p[2], cu.p[3], 4, 5);
        std::vector<Vector> pts;
        for(int i = 0; i <= 40; i++) {
            for(int j = 0; j <= 40; j++) pts.push_back(V(-12 + 0.6 * i, -12 + 0.6 * j));
        }
        for(int i = 0; i <= 400; i++) {
            Vector on = pc.At(4 + i / 400.0), off = V(1e-4 * cos(i), 1e-4 * sin(i));
            pts.push_back(on);
            pts.push_back(on.Plus(off));
        }
        pts.push_back(V(4.0e-3 - 4.3032771152119729, -4.2325230776105478));
        pts.push_back(V(-4.3032771152119729, -4.2325230776105478));
        for(Vector p : pts) {
            Vector at, ref;
            double t = NearestOn(pc, p, &at);
            RefNearestOn(pc, p, &ref);
            double d = at.Minus(p).Magnitude(), dr = ref.Minus(p).Magnitude();
            tested++;
            worst = max(worst, d - dr);
            if(d > dr + 1e-9 || !(t >= 4 && t <= 5) || !pc.At(t).Equals(at, 1e-12)) {
                Report(&fails, "nearest_on_cubics_that_turn",
                       ssprintf("at (%.6g, %.6g): d %.12g vs %.12g, t %.9g", p.x, p.y, d, dr, t));
            }
        }
    }
    // The last, nearest exactly at its middle, above and below it.
    Piece sym = MakeBezier(V(-1, 0), V(-1, 1), V(1, 1), V(1, 0), 0, 1);
    for(double y : { 2.0, 0.75, 0.5 }) {
        Vector at;
        CHECK_EQ_EPS(NearestOn(sym, V(0, y), &at), 0.5);
    }
    printf("  nearest_on_cubics_that_turn: %d tested, %d failed, worst excess %.3g\n", tested, fails,
           worst);
    CHECK_TRUE(fails == 0);
}

// The boxes round pieces hold all of them, and no more than that.
TEST_CASE(boxes) {
    int fails = 0;
    for(int i = 0; i < Reps(2000); i++) {
        Piece pc;
        if(i % 2) {
            Vector u, v;
            RandomAxes(&u, &v);
            double t0 = Uni(-10, 10), span = (i % 10 == 1) ? 2 * PI : Uni(0.01, 2 * PI);
            pc = MakeArc(V(Uni(-5, 5), Uni(-5, 5)), Uni(0.5, 8), u, v, t0, t0 + span);
        } else {
            pc = MakeBezier(V(Uni(-10, 10), Uni(-10, 10)), V(Uni(-10, 10), Uni(-10, 10)),
                            V(Uni(-10, 10), Uni(-10, 10)), V(Uni(-10, 10), Uni(-10, 10)), 0, 1);
        }
        pc.MakeBox();
        Vector lo = Vector::From(VERY_POSITIVE, VERY_POSITIVE, 0), hi = lo.ScaledBy(-1);
        for(int k = 0; k <= 20000; k++) {
            Vector x = pc.At(pc.t0 + (pc.t1 - pc.t0) * k / 20000);
            lo = Vector::From(min(lo.x, x.x), min(lo.y, x.y), 0);
            hi = Vector::From(max(hi.x, x.x), max(hi.y, x.y), 0);
        }
        bool holds = pc.lo.x <= lo.x + 1e-12 && pc.lo.y <= lo.y + 1e-12 &&
                     pc.hi.x >= hi.x - 1e-12 && pc.hi.y >= hi.y - 1e-12;
        // Arcs exactly; cubics by their control points, which is more.
        bool tight = pc.kind != K::ARC ||
                     (pc.lo.Minus(lo).Magnitude() < 1e-6 && pc.hi.Minus(hi).Magnitude() < 1e-6);
        if(!holds || !tight) {
            Report(&fails, "boxes", ssprintf("kind %d holds %d tight %d", (int)pc.kind, holds, tight));
        }
    }
    printf("  boxes: %d failed\n", fails);
    CHECK_TRUE(fails == 0);
}

// Between polygons, exactly, by every pair of their edges.
TEST_CASE(nearest_pair_polygons) {
    int fails = 0, tested = 0;
    for(int i = 0; i < Reps(400); i++) {
        Geometry A, B;
        int na = UniInt(3, 12), nb = UniInt(3, 12);
        double big = (i % 4 == 0) ? 300 : 1;
        int ma = (i % 4 == 0) ? UniInt(100, 400) : na, mb = (i % 4 == 0) ? UniInt(100, 400) : nb;
        Vector ca = V(Uni(-15, 15), Uni(-15, 15)), cb = V(Uni(-15, 15), Uni(-15, 15));
        AddLoop(&A, (i % 2) ? Star(ca, Uni(2, 8) * (big > 1 ? 3 : 1), ma) : Convex(ca, Uni(2, 8), ma),
                0, false, {}, 0);
        AddLoop(&B, (i % 3) ? Star(cb, Uni(2, 8), mb) : Convex(cb, Uni(2, 8), mb), 0, UniInt(0, 1) == 1,
                {}, 0);
        Finish(&A);
        Finish(&B);
        PairHit pr = NearestPair(A, B, false);
        double ref = VERY_POSITIVE;
        for(const Piece &a : A.pieces) {
            for(const Piece &b : B.pieces) {
                ref = min(ref, SegSegDist(a.p[0], a.p[1], b.p[0], b.p[1]));
            }
        }
        tested++;
        bool consistent = pr.a.piece >= 0 && pr.b.piece >= 0 &&
                          A.pieces[pr.a.piece].At(pr.a.t).Equals(pr.a.at, 1e-9) &&
                          B.pieces[pr.b.piece].At(pr.b.t).Equals(pr.b.at, 1e-9) &&
                          fabs(pr.a.at.Minus(pr.b.at).Magnitude() - pr.d) < 1e-9;
        if(fabs(pr.d - ref) > 1e-9 || !consistent) {
            Report(&fails, "nearest_pair_polygons",
                   ssprintf("%d/%d pieces, d %.12g vs %.12g, consistent %d", (int)A.pieces.size(),
                            (int)B.pieces.size(), pr.d, ref, consistent));
        }
    }
    printf("  nearest_pair_polygons: %d tested, %d failed\n", tested, fails);
    CHECK_TRUE(fails == 0);
}

// Between shapes with arcs and cubics, against every pair, finely.
TEST_CASE(nearest_pair_curves) {
    int fails = 0, tested = 0;
    double worst = 0;
    for(int i = 0; i < Reps(80); i++) {
        Geometry A, B;
        Vector ca = V(Uni(-12, 12), Uni(-12, 12)), cb = V(Uni(-12, 12), Uni(-12, 12));
        std::vector<int> ka, kb;
        for(int k = 0; k < 12; k++) {
            ka.push_back(UniInt(0, 2));
            kb.push_back(UniInt(0, 2));
        }
        AddLoop(&A, Convex(ca, Uni(2, 7), UniInt(3, 6)), 0, false, ka, 1.5);
        AddLoop(&B, (i % 2) ? Star(cb, Uni(3, 8), UniInt(3, 5)) : Convex(cb, Uni(2, 7), UniInt(3, 6)),
                0, false, kb, 0.6);
        // And a free point, a whole circle.
        if(i % 3 == 0) A.pieces.push_back(MakePoint(ca.Plus(V(Uni(-9, 9), Uni(-9, 9)))));
        if(i % 4 == 0) {
            Vector u, v;
            RandomAxes(&u, &v);
            double t0 = Uni(-7, 7);
            B.pieces.push_back(MakeArc(cb.Plus(V(Uni(-9, 9), Uni(-9, 9))), Uni(0.5, 3), u, v, t0,
                                       t0 + 2 * PI));
        }
        Finish(&A);
        Finish(&B);
        PairHit pr = NearestPair(A, B, false);
        double ref = VERY_POSITIVE;
        for(const Piece &a : A.pieces) {
            for(const Piece &b : B.pieces) ref = min(ref, RefPieceGap(a, b));
        }
        tested++;
        worst = max(worst, pr.d - ref);
        if(pr.d > ref + 1e-7) {
            Report(&fails, "nearest_pair_curves", ssprintf("d %.12g vs %.12g (kinds %d, %d)", pr.d,
                   ref, (int)A.pieces[pr.a.piece].kind, (int)B.pieces[pr.b.piece].kind));
        }
    }
    printf("  nearest_pair_curves: %d tested, %d failed, worst excess %.3g\n", tested, fails, worst);
    CHECK_TRUE(fails == 0);
}

// Between two pieces, one curved, of each kind against each, in the plane and
// any way in 3d: at random, crossing, nearly touching, and alongside, which
// is where a search from a few places along each can settle somewhere that's
// only nearer than all round it. Against every pair of places, finely; each
// either way round.
TEST_CASE(nearest_pair_of_pieces) {
    const int pairs[5][2] = { { 0, 1 }, { 0, 2 }, { 1, 1 }, { 1, 2 }, { 2, 2 } };
    const char *hows[4] = { "random", "crossing", "touching", "alongside" };
    int fails = 0, tested = 0, failsOf[5][4][2] = {};
    double worst = 0;
    for(int i = 0; i < Reps(8000); i++) {
        int pair = i % 5, how = (i / 5) % 4;
        bool flat = (i / 20) % 2 == 0;
        Piece a, b;
        PiecePair(pairs[pair][0], pairs[pair][1], how, flat, &a, &b);
        if(UniInt(0, 1)) std::swap(a, b);
        Geometry A = Single(a, flat), B = Single(b, flat);
        PairHit pr = NearestPair(A, B, false);
        double ref = RefPieceGap(a, b);
        tested++;
        worst = max(worst, pr.d - ref);
        bool consistent = pr.a.piece == 0 && pr.b.piece == 0 &&
                          pr.a.t >= a.t0 - 1e-12 && pr.a.t <= a.t1 + 1e-12 &&
                          pr.b.t >= b.t0 - 1e-12 && pr.b.t <= b.t1 + 1e-12 &&
                          a.At(pr.a.t).Equals(pr.a.at, 1e-12) && b.At(pr.b.t).Equals(pr.b.at, 1e-12) &&
                          fabs(pr.a.at.Minus(pr.b.at).Magnitude() - pr.d) < 1e-12;
        if(pr.d > ref + 1e-9 || !consistent) {
            failsOf[pair][how][flat ? 0 : 1]++;
            Report(&fails, "nearest_pair_of_pieces",
                   ssprintf("kinds %d, %d %s %s: d %.12g vs %.12g, consistent %d", (int)a.kind,
                            (int)b.kind, hows[how], flat ? "flat" : "3d", pr.d, ref, consistent));
        }
    }
    printf("  nearest_pair_of_pieces: %d tested, %d failed, worst excess %.3g\n", tested, fails, worst);
    for(int p = 0; p < 5; p++) {
        for(int h = 0; h < 4; h++) {
            for(int f = 0; f < 2; f++) {
                if(failsOf[p][h][f] == 0) continue;
                printf("    kinds %d, %d %s %s: %d failed\n", pairs[p][0], pairs[p][1], hows[h],
                       f ? "3d" : "flat", failsOf[p][h][f]);
            }
        }
    }
    CHECK_TRUE(fails == 0);
}

// Pairs where the nearest places were once missed, found at random: two arcs
// in 3d that pass near each other twice, a little way apart along each; and
// cubics that cross, or nearly touch, just beside where they run close
// alongside, in the plane and in 3d, one round a loop. Each as near as the
// nearest on b to so many places along a, finely, or nearer, and nearer than
// it was missed by; either way round.
TEST_CASE(nearest_pair_of_pieces_once_missed) {
    auto P = [](double x, double y, double z) { return Vector::From(x, y, z); };
    struct Case {
        Piece  a, b;
        bool   flat;
        double most;
    };
    std::vector<Case> cases = {
        { MakeArc(P(0.49147865988671047, 1.2412962943443056, -1.6865337530783084), 3.9232078748725141,
                  P(0.29399830658766579, 0.90915682457522373, -0.29495569845636271),
                  P(-0.070806816722680854, -0.28702913093087234, -0.95530135177475217),
                  -5.9582944614410494, -0.92434245819269023),
          MakeArc(P(-1.8475836032613899, 2.7095848959711306, 3.7722957900634873), 3.0466181701831174,
                  P(-0.58693043499885222, -0.75181693285498019, 0.30047290051615017),
                  P(-0.61642747981891222, 0.6555608480156645, 0.4361847506196056),
                  3.9155742902409969, 5.7328952628943908),
          false, 1e-4 },
        { MakeBezier(P(0.15006502427557411, 0.22353900752404599, -0.55214316651170137),
                     P(0.88992846204856502, -3.2539578459785332, -0.81342373809061197),
                     P(2.79484176214297, -1.0499017100854098, 4.2666776301821923),
                     P(3.6233731087500836, 3.7880769565469379, 3.7614414256573543), 1, 2),
          MakeBezier(P(2.7590533313207226, 0.62801608633019157, 3.3637325176671466),
                     P(4.678634789508874, 4.7096318878136056, 4.0097196178962422),
                     P(-0.50411548266022432, 0.85042584490758699, 6.9391597051525489),
                     P(4.9588612704209707, 9.7243307849375515, 2.4749236452484693), 3, 4),
          false, 1e-5 },
        { MakeBezier(P(2.7556725286179216, 3.5775843602022999, 0), P(-0.46584515289590378, -2.4409691149927086, 0),
                     P(-4.7259642764262688, 4.6550274527590307, 0), P(0.69514964795765799, -1.2312038417895566, 0),
                     0, 1),
          MakeBezier(P(-0.1481893231162954, 0.0055742091406996153, 0), P(0.57560043433017105, -1.9673466673726412, 0),
                     P(3.5441852374377634, -2.8584639101994793, 0), P(2.3893008333077157, -2.0653995246059451, 0),
                     1, 2),
          true, 1e-12 },
        { MakeBezier(P(2.4550795301560568, -1.3106655245931378, 0), P(-4.9040577950881437, 4.4869246409627248, 0),
                     P(4.4387376884643297, -1.1736416617915477, 0), P(-1.8218709353797387, -3.8440717117249603, 0),
                     2, 3),
          MakeBezier(P(2.4555580356872824, -1.3106561279858098, 0), P(-4.9035791585757798, 4.4869337051896565, 0),
                     P(4.4392163724170128, -1.17363238147894, 0), P(-1.8213929718915201, -3.844062372592377, 0),
                     2, 3),
          true, 1e-12 },
        { MakeBezier(P(-0.95216440679999614, 3.5198714133522664, 4.8396840104250511),
                     P(2.7765364577140321, 0.013979132727566679, -4.1752620119201449),
                     P(0.44513374063041233, -2.2941933914538843, 0.032448706266375638),
                     P(0.52556223626842336, -3.1222670283800227, -0.01731158144852607), 3, 4),
          MakeBezier(P(8.5442003022780995, 3.1846176489808533, -0.87034168294744241),
                     P(6.8487068154744772, -4.8965131549871828, -3.9157558761334537),
                     P(0.8944420818844816, -3.9456623986436345, -3.3270910525233015),
                     P(1.0378137131221901, 1.3994364726997066, 0.21737182170558), 2, 3),
          false, 1e-6 },
        { MakeBezier(P(-4.8874745286920236, -2.9394214434453785, -2.0942217482386489),
                     P(0.74501111564615385, 6.8307045670442523, -5.3360705200164604),
                     P(-7.6133250829098973, -0.71792985198557613, -3.9637228120523877),
                     P(-3.5746888533130416, 3.8842594558329187, 0.96618974984348949), 3, 4),
          MakeBezier(P(-3.8666935948749757, -1.2686644900632786, -2.5424211753733661),
                     P(-4.0867996751944391, 0.3350428730426156, -4.2392237873854937),
                     P(3.258299680707065, 1.2046340508411895, 3.1405012830284864),
                     P(-2.0550797058427799, -3.9517339174391624, -4.7319852919771339), 1, 2),
          false, 1e-6 },
    };
    int fails = 0;
    for(size_t k = 0; k < cases.size(); k++) {
        const Case &c = cases[k];
        double ref = VERY_POSITIVE;
        for(int x = 0; x <= 20000; x++) {
            Vector p = c.a.At(c.a.t0 + (c.a.t1 - c.a.t0) * x / 20000), at;
            NearestOn(c.b, p, &at);
            ref = min(ref, at.Minus(p).Magnitude());
        }
        for(int way = 0; way < 2; way++) {
            const Piece &a = way ? c.b : c.a, &b = way ? c.a : c.b;
            Geometry A = Single(a, c.flat), B = Single(b, c.flat);
            PairHit pr = NearestPair(A, B, false);
            bool consistent = a.At(pr.a.t).Equals(pr.a.at, 1e-12) && b.At(pr.b.t).Equals(pr.b.at, 1e-12) &&
                              fabs(pr.a.at.Minus(pr.b.at).Magnitude() - pr.d) < 1e-12;
            if(pr.d > ref + 1e-12 || pr.d > c.most || !consistent) {
                Report(&fails, "nearest_pair_of_pieces_once_missed",
                       ssprintf("case %d way %d: d %.12g, along a %.12g, at most %.3g, consistent %d", (int)k,
                                way, pr.d, ref, c.most, consistent));
            }
        }
    }
    printf("  nearest_pair_of_pieces_once_missed: %d failed\n", fails);
    CHECK_TRUE(fails == 0);
}

// Just round B's region, with other curves of it nearer; and stopping as soon
// as it's found anything near enough.
TEST_CASE(nearest_pair_edge_and_stop) {
    int fails = 0;
    for(int i = 0; i < Reps(300); i++) {
        Geometry A, B;
        Vector ca = V(Uni(-12, 12), Uni(-12, 12)), cb = V(0, 0);
        AddLoop(&A, Convex(ca, Uni(1, 4), UniInt(3, 8)), 0, false, {}, 0);
        AddLoop(&B, Star(cb, 8, UniInt(3, 8)), 0, UniInt(0, 1) == 1, {}, 0);
        for(int k = 0; k < 6; k++) {
            Piece p = MakeSegment(V(Uni(-12, 12), Uni(-12, 12)), V(Uni(-12, 12), Uni(-12, 12)));
            B.pieces.push_back(p);
        }
        Finish(&A);
        Finish(&B);
        double refEdge = VERY_POSITIVE, refAll = VERY_POSITIVE;
        for(const Piece &a : A.pieces) {
            for(const Piece &b : B.pieces) {
                double d = SegSegDist(a.p[0], a.p[1], b.p[0], b.p[1]);
                refAll = min(refAll, d);
                if(b.loop >= 0) refEdge = min(refEdge, d);
            }
        }
        PairHit edge = NearestPair(A, B, true), all = NearestPair(A, B, false);
        if(fabs(edge.d - refEdge) > 1e-9 || B.pieces[edge.b.piece].loop < 0) {
            Report(&fails, "edge", ssprintf("%.12g vs %.12g", edge.d, refEdge));
        }
        if(fabs(all.d - refAll) > 1e-9) Report(&fails, "all", ssprintf("%.12g vs %.12g", all.d, refAll));
        double stop = Uni(0, 6);
        PairHit st = NearestPair(A, B, false, stop);
        bool ok = (refAll <= stop) ? (st.d <= stop + 1e-12 && st.d >= refAll - 1e-12)
                                   : fabs(st.d - refAll) < 1e-9;
        if(!ok) Report(&fails, "stop", ssprintf("stop %.6g got %.12g true %.12g", stop, st.d, refAll));
    }
    printf("  nearest_pair_edge_and_stop: %d failed\n", fails);
    CHECK_TRUE(fails == 0);
}

// Inside, for regions of every kind, with holes, either way round, against
// fine polylines, away from the edge; and nearest places on them.
TEST_CASE(inside_and_nearest) {
    int fails = 0, tested = 0;
    for(int i = 0; i < Reps(60); i++) {
        Geometry g;
        double size;
        g = RandomRegion(&size);
        // Holes in it, as loops in what's in it; and one in a hole, solid again.
        if(i % 2 == 0) {
            AddLoop(&g, Convex(V(Uni(-1, 1), Uni(-1, 1)), 1.5, UniInt(3, 7)), 1, UniInt(0, 1) == 1,
                    { UniInt(0, 1) }, 0.3);
            if(i % 4 == 0) {
                AddLoop(&g, Convex(V(0, 0) , 0.4, UniInt(3, 5)), 2, UniInt(0, 1) == 1, {}, 0);
            }
        }
        // And curves of it that aren't round it, which count for nothing.
        g.pieces.push_back(MakeSegment(V(-20, Uni(-5, 5)), V(20, Uni(-5, 5))));
        Finish(&g);
        for(int k = 0; k < 60; k++) {
            Vector p = V(Uni(-14, 14), Uni(-14, 14));
            double dr = RefDistance(g, p, true);
            Hit h = g.Nearest(p, true);
            if(h.piece < 0 || fabs(h.d - dr) > 1e-9 || g.pieces[h.piece].loop < 0) {
                Report(&fails, "nearest", ssprintf("%.12g vs %.12g", h.d, dr));
            }
            Hit any = g.Nearest(p, false);
            double da = RefDistance(g, p, false);
            if(fabs(any.d - da) > 1e-9) Report(&fails, "nearest any", ssprintf("%.12g vs %.12g", any.d, da));
            if(dr < 1e-3) continue;
            tested++;
            bool in = g.Inside(p), ref = RefInside(g, p);
            if(in != ref) {
                Report(&fails, "inside", ssprintf("(%.6f, %.6f) %d vs %d, %.3g from the edge", p.x, p.y,
                                                  in, ref, dr));
            }
        }
    }
    printf("  inside_and_nearest: %d inside tested, %d failed\n", tested, fails);
    CHECK_TRUE(fails == 0);
}

// The way out, for every edge piece: out of what's filled, holes and all.
TEST_CASE(outward) {
    int fails = 0, tested = 0, rejected = 0;
    for(int i = 0; i < Reps(40); i++) {
        double size;
        Geometry g;
        for(;;) {
            g = RandomRegion(&size);
            if(i % 2 == 0) {
                AddLoop(&g, Convex(V(Uni(-1, 1), Uni(-1, 1)), 1.5, UniInt(3, 7)), 1,
                        UniInt(0, 1) == 1, { UniInt(0, 2) }, 0.3);
            }
            if(Simple(g)) break;
            rejected++;
        }
        Finish(&g);
        CHECK_TRUE(g.region);
        for(int k = 0; k < (int)g.pieces.size(); k++) {
            const Piece &pc = g.pieces[k];
            if(pc.loop < 0) continue;
            for(int j = 1; j < 4; j++) {
                Hit h;
                h.piece = k;
                h.t = pc.t0 + (pc.t1 - pc.t0) * j / 4;
                h.at = pc.At(h.t);
                Vector n = g.OutwardAt(h);
                double delta = 2e-3;
                Vector out = h.at.Plus(n.ScaledBy(delta)), in = h.at.Minus(n.ScaledBy(delta));
                // Only where nothing else of the edge is as near.
                if(RefDistance(g, out, true) < 0.9 * delta || RefDistance(g, in, true) < 0.9 * delta) {
                    continue;
                }
                tested++;
                if(fabs(n.Magnitude() - 1) > 1e-9 || RefInside(g, out) || !RefInside(g, in)) {
                    Report(&fails, "outward", ssprintf("piece kind %d loop %d along %d outward %d",
                                                       (int)pc.kind, pc.loop, pc.along, pc.outward));
                }
            }
        }
    }
    printf("  outward: %d tested, %d failed (%d crossing regions made again)\n", tested, fails,
           rejected);
    CHECK_TRUE(fails == 0);
}

// How far in or out, right by the corners of polygons, convex and not, and
// by arcs; exactly, as the polygons are straight.
TEST_CASE(signed_gap) {
    int fails = 0, tested = 0;
    for(int i = 0; i < Reps(150); i++) {
        Geometry g;
        std::vector<Vector> c = (i % 3 == 0) ? Convex(V(0, 0), 10, UniInt(3, 12))
                              : (i % 3 == 1) ? Star(V(0, 0), 10, UniInt(3, 9))
                                             : Ell(V(-5, -5), 1);
        AddLoop(&g, c, 0, UniInt(0, 1) == 1, {}, 0);
        Finish(&g);
        auto exactIn = [&](Vector p) {
            bool in = false;
            for(size_t k = 0; k < c.size(); k++) {
                Vector a = c[k], b = c[(k + 1) % c.size()];
                if((a.y > p.y) != (b.y > p.y) &&
                   p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y)) in = !in;
            }
            return in;
        };
        auto exactDist = [&](Vector p) {
            double d = VERY_POSITIVE;
            for(size_t k = 0; k < c.size(); k++) d = min(d, SegDist(p, c[k], c[(k + 1) % c.size()]));
            return d;
        };
        for(const Vector &corner : c) {
            for(double r : { 1e-9, 1e-8, 1e-7, 1e-6, 1e-5, 1e-4, 1e-3, 1e-1 }) {
                for(int k = 0; k < 12; k++) {
                    double th = Uni(-PI, PI);
                    Vector p = corner.Plus(V(r * cos(th), r * sin(th)));
                    double d = exactDist(p);
                    // On the edge, as near as can be told, either's right.
                    if(d < 1e-12) continue;
                    double ref = exactIn(p) ? -d : d;
                    Hit e;
                    Vector out;
                    double gap = g.SignedGap(p, &e, &out);
                    tested++;
                    if((gap < 0) != (ref < 0) || fabs(fabs(gap) - d) > 1e-12 + 1e-9 * d) {
                        Report(&fails, "signed_gap corner",
                               ssprintf("r %.0e: %.6g vs %.6g", r, gap, ref));
                    }
                }
            }
        }
    }
    // By arcs, and cubics, a little way off, against fine polylines.
    int curveTested = 0;
    for(int i = 0; i < Reps(40); i++) {
        double size;
        Geometry g = RandomRegion(&size);
        Finish(&g);
        for(const Piece &pc : std::vector<Piece>(g.pieces)) {
            if(pc.kind == K::SEGMENT) continue;
            for(int k = 0; k < 6; k++) {
                Vector on = pc.At(Uni(pc.t0, pc.t1));
                double r = (pc.kind == K::ARC) ? pow(10, Uni(-6, -2)) : pow(10, Uni(-2, -1));
                Vector p = on.Plus(V(Uni(-1, 1), Uni(-1, 1)).WithMagnitude(r));
                double ref = RefSignedGap(g, p);
                if(fabs(ref) < 0.5 * r) continue;
                Hit e;
                Vector out;
                double gap = g.SignedGap(p, &e, &out);
                curveTested++;
                if((gap < 0) != (ref < 0) || fabs(gap - ref) > 1e-9) {
                    Report(&fails, "signed_gap curve", ssprintf("kind %d r %.1e: %.9g vs %.9g",
                                                                (int)pc.kind, r, gap, ref));
                }
            }
        }
    }
    printf("  signed_gap: %d at corners, %d by curves tested, %d failed\n", tested, curveTested,
           fails);
    CHECK_TRUE(fails == 0);
}

// Furthest out, or deepest in, of polygons in every way they can be: all in,
// crossing out, all out, an edge across the notch of an L with its ends in,
// round a hole; against fine sampling, exactly measured.
TEST_CASE(extreme_gap) {
    int fails = 0, tested = 0;
    double worst = 0;
    const char *names[] = { "inside", "crossing", "outside", "notch", "round a hole" };
    int counts[5] = {}, failed[5] = {};
    for(int i = 0; i < Reps(250); i++) {
        int config = i % 5;
        Geometry A, B;
        std::vector<std::vector<Vector>> loopsB;
        std::vector<Vector> a;
        if(config == 3) {
            loopsB.push_back(Ell(V(0, 0), 1));
            // From the bottom arm to the top one, across the notch's corner.
            double off = Uni(0.05, 0.6);
            Vector p = V(Uni(5, 8), Uni(0.5, 3.5)), q = V(Uni(0.5, 3.5), Uni(5, 8));
            Vector mid = V(4 + off, 4 + off);
            a = { p, mid.Plus(V(Uni(-0.1, 0.1), 0)), q, V(Uni(1, 2), Uni(1, 2)) };
        } else if(config == 4) {
            loopsB.push_back(Convex(V(0, 0), 10, UniInt(5, 12)));
            loopsB.push_back(Convex(V(0, 0), 1, UniInt(3, 6)));
            a = Convex(V(Uni(-0.3, 0.3), Uni(-0.3, 0.3)), Uni(2.5, 4), UniInt(3, 9));
        } else {
            loopsB.push_back((i % 2) ? Star(V(0, 0), 10, UniInt(3, 9)) : Convex(V(0, 0), 10, UniInt(3, 12)));
            Vector at = (config == 0) ? V(Uni(-1, 1), Uni(-1, 1))
                      : (config == 1) ? V(Uni(-9, 9), Uni(-9, 9))
                                      : V(Uni(-1, 1), Uni(-1, 1)).WithMagnitude(Uni(25, 30));
            double r = (config == 0) ? Uni(0.5, 2.5) : Uni(1, 5);
            a = (i % 3) ? Convex(at, r, UniInt(3, 12)) : Star(at, r, UniInt(3, 7));
        }
        for(int l = 0; l < (int)loopsB.size(); l++) AddLoop(&B, loopsB[l], l, UniInt(0, 1) == 1, {}, 0);
        AddLoop(&A, a, 0, UniInt(0, 1) == 1, {}, 0);
        Finish(&A);
        Finish(&B);
        auto exactIn = [&](Vector p) {
            bool in = false;
            for(const std::vector<Vector> &c : loopsB) {
                for(size_t k = 0; k < c.size(); k++) {
                    Vector s = c[k], t = c[(k + 1) % c.size()];
                    if((s.y > p.y) != (t.y > p.y) &&
                       p.x < s.x + (p.y - s.y) * (t.x - s.x) / (t.y - s.y)) in = !in;
                }
            }
            return in;
        };
        auto exactGap = [&](Vector p) {
            double d = VERY_POSITIVE;
            for(const std::vector<Vector> &c : loopsB) {
                for(size_t k = 0; k < c.size(); k++) d = min(d, SegDist(p, c[k], c[(k + 1) % c.size()]));
            }
            return exactIn(p) ? -d : d;
        };
        for(int outermost = 0; outermost < 2; outermost++) {
            double sign = outermost ? -1 : 1;
            double ref = VERY_POSITIVE;
            for(const Piece &pc : A.pieces) {
                double t = Zoom(pc, [&](double x) { return sign * exactGap(pc.At(x)); }, 1000);
                ref = min(ref, sign * exactGap(pc.At(t)));
            }
            ref *= sign;
            Extreme ex = ExtremeGap(A, B, outermost == 1, 1e-4);
            tested++;
            counts[config]++;
            bool consistent = ex.found && A.pieces[ex.at.piece].At(ex.at.t).Equals(ex.at.at, 1e-9) &&
                              fabs(exactGap(ex.at.at) - ex.gap) < 1e-9;
            double err = fabs(ex.gap - ref);
            worst = max(worst, err);
            if(!consistent || err > 2e-5 || (fabs(ref) > 1e-6 && (ex.gap < 0) != (ref < 0))) {
                failed[config]++;
                Report(&fails, "extreme_gap",
                       ssprintf("%s, %s: %.9g vs %.9g, consistent %d", names[config],
                                outermost ? "outermost" : "innermost", ex.gap, ref, consistent));
            }
        }
    }
    for(int k = 0; k < 5; k++) printf("  extreme_gap %s: %d tested, %d failed\n", names[k], counts[k], failed[k]);
    printf("  extreme_gap: %d tested, %d failed, worst error %.3g\n", tested, fails, worst);
    CHECK_TRUE(fails == 0);
}

// Moved, as a whole, or bent, and the boxes fitted again: still right.
TEST_CASE(refit) {
    int fails = 0;
    for(int i = 0; i < Reps(30); i++) {
        double size;
        Geometry g = RandomRegion(&size);
        for(int k = 0; k < 40; k++) {
            g.pieces.push_back(MakeSegment(V(Uni(-30, 30), Uni(-30, 30)), V(Uni(-30, 30), Uni(-30, 30))));
        }
        Finish(&g);
        double th = Uni(-PI, PI);
        Vector shift = V(Uni(-20, 20), Uni(-20, 20));
        bool rigid = i % 2 == 0;
        auto move = [&](Vector p) {
            if(!rigid) return p.Plus(V(Uni(-0.5, 0.5), Uni(-0.5, 0.5)));
            return V(p.x * cos(th) - p.y * sin(th), p.x * sin(th) + p.y * cos(th)).Plus(shift);
        };
        for(Piece &pc : g.pieces) {
            if(pc.kind == K::ARC) {
                if(!rigid) continue;
                pc.c = move(pc.c);
                Vector u = pc.u, v = pc.v;
                pc.u = V(u.x * cos(th) - u.y * sin(th), u.x * sin(th) + u.y * cos(th));
                pc.v = V(v.x * cos(th) - v.y * sin(th), v.x * sin(th) + v.y * cos(th));
                continue;
            }
            for(int m = 0; m < 4; m++) pc.p[m] = move(pc.p[m]);
        }
        g.Refit();
        g.FindOutward();
        for(int k = 0; k < 60; k++) {
            Vector p = V(Uni(-40, 40), Uni(-40, 40));
            Hit h = g.Nearest(p, false);
            double dr = RefDistance(g, p, false);
            if(fabs(h.d - dr) > 1e-9) Report(&fails, "refit nearest", ssprintf("%.12g vs %.12g", h.d, dr));
            if(RefDistance(g, p, true) > 1e-3 && g.Inside(p) != RefInside(g, p)) {
                Report(&fails, "refit inside", "");
            }
        }
    }
    printf("  refit: %d failed\n", fails);
    CHECK_TRUE(fails == 0);
}

TEST_CASE(within) {
    int fails = 0;
    for(int i = 0; i < Reps(100); i++) {
        Geometry g;
        for(int k = 0; k < 300; k++) {
            Vector a = V(Uni(-50, 50), Uni(-50, 50));
            Piece p = MakeSegment(a, a.Plus(V(Uni(-3, 3), Uni(-3, 3))));
            p.loop = (k % 3 == 0) ? -1 : 0;
            g.pieces.push_back(p);
        }
        g.loops = 1;
        Finish(&g);
        Vector lo = V(Uni(-50, 40), Uni(-50, 40)), hi = lo.Plus(V(Uni(0, 10), Uni(0, 10)));
        double d = Uni(0, 5);
        bool edge = i % 2 == 0;
        std::vector<int> found;
        g.Within(lo, hi, d, edge, &found);
        std::sort(found.begin(), found.end());
        std::vector<int> ref;
        for(int k = 0; k < (int)g.pieces.size(); k++) {
            const Piece &pc = g.pieces[k];
            if(edge && pc.loop < 0) continue;
            double dx = max(0.0, max(pc.lo.x - hi.x, lo.x - pc.hi.x)),
                   dy = max(0.0, max(pc.lo.y - hi.y, lo.y - pc.hi.y));
            if(sqrt(dx * dx + dy * dy) <= d) ref.push_back(k);
        }
        if(found != ref) Report(&fails, "within", ssprintf("%d vs %d", (int)found.size(), (int)ref.size()));
    }
    printf("  within: %d failed\n", fails);
    CHECK_TRUE(fails == 0);
}

// In 3d, as a rule without a workplane is: lines and arcs any way up, the
// nearest of them, against every pair, finely.
TEST_CASE(in_3d) {
    int fails = 0;
    auto random3 = [](double s) { return Vector::From(Uni(-s, s), Uni(-s, s), Uni(-s, s)); };
    for(int i = 0; i < Reps(25); i++) {
        Geometry A, B;
        for(Geometry *g : { &A, &B }) {
            Vector at = random3(10);
            for(int k = 0; k < 4; k++) {
                if(UniInt(0, 1)) {
                    g->pieces.push_back(MakeSegment(at.Plus(random3(4)), at.Plus(random3(4))));
                } else {
                    Vector u = random3(1).WithMagnitude(1), w = random3(1);
                    Vector v = w.Minus(u.ScaledBy(w.Dot(u))).WithMagnitude(1);
                    double t0 = Uni(-7, 7);
                    g->pieces.push_back(MakeArc(at.Plus(random3(3)), Uni(0.5, 4), u, v, t0,
                                                t0 + Uni(0.1, 2 * PI)));
                }
            }
            g->flat = false;
            g->Build();
            g->FindOutward();
        }
        PairHit pr = NearestPair(A, B, false);
        double ref = VERY_POSITIVE;
        for(const Piece &a : A.pieces) {
            for(const Piece &b : B.pieces) {
                // Each place along one, to the other, then finer round the nearest.
                for(int side = 0; side < 2; side++) {
                    const Piece &from = side ? b : a, &to = side ? a : b;
                    double t = Zoom(from, [&](double x) {
                        Vector at;
                        RefNearestOn(to, from.At(x), &at);
                        return at.Minus(from.At(x)).MagSquared();
                    }, 300);
                    Vector at;
                    RefNearestOn(to, from.At(t), &at);
                    ref = min(ref, at.Minus(from.At(t)).Magnitude());
                }
            }
        }
        if(pr.d > ref + 1e-7 || A.Inside(Vector::From(0, 0, 0))) {
            Report(&fails, "in_3d", ssprintf("%.12g vs %.12g", pr.d, ref));
        }
    }
    printf("  in_3d: %d failed\n", fails);
    CHECK_TRUE(fails == 0);
}

// A side that's just a point: furthest out and deepest in are both where it is.
TEST_CASE(point_side) {
    int fails = 0;
    for(int i = 0; i < Reps(300); i++) {
        double size;
        Geometry B = RandomRegion(&size), A;
        Finish(&B);
        A.pieces.push_back(MakePoint(V(Uni(-14, 14), Uni(-14, 14))));
        Finish(&A);
        Hit e;
        Vector out;
        double ref = B.SignedGap(A.pieces[0].p[0], &e, &out);
        for(bool outermost : { true, false }) {
            Extreme ex = ExtremeGap(A, B, outermost, 1e-4);
            if(!ex.found || fabs(ex.gap - ref) > 1e-12) {
                Report(&fails, "point_side", ssprintf("%.12g vs %.12g", ex.gap, ref));
            }
        }
    }
    printf("  point_side: %d failed\n", fails);
    CHECK_TRUE(fails == 0);
}

// How long each takes, as polygons of more and more sides; printed, not
// checked; only asked for, by OVERLAP_TIMING.
TEST_CASE(timing) {
    if(!getenv("OVERLAP_TIMING")) return;
    typedef std::chrono::steady_clock Clock;
    auto regular = [](Vector c, double r, int n) {
        std::vector<Vector> v;
        for(int k = 0; k < n; k++) v.push_back(c.Plus(V(r * cos(2 * PI * k / n), r * sin(2 * PI * k / n))));
        return v;
    };
    auto per = [](Clock::time_point start, int reps) {
        return std::chrono::duration<double, std::micro>(Clock::now() - start).count() / reps;
    };
    printf("  timing, microseconds each:\n");
    printf("  %8s %8s %10s %10s %10s %10s %10s %10s\n", "A sides", "B sides", "build B", "pair",
           "signedgap", "inside", "extr.out", "extr.in");
    for(int nb : { 10, 100, 1000, 10000 }) {
        for(int na : { 10, 200 }) {
            Geometry A, B;
            AddLoop(&A, regular(V(1, 0.5), 3, na), 0, false, {}, 0);
            Finish(&A);
            int reps = max(3, 50000 / (nb + na));
            Clock::time_point t0 = Clock::now();
            for(int r = 0; r < max(1, reps / 50); r++) {
                B = Geometry();
                AddLoop(&B, regular(V(0, 0), 10, nb), 0, false, {}, 0);
                Finish(&B);
            }
            double build = per(t0, max(1, reps / 50));
            volatile double sink = 0;
            t0 = Clock::now();
            for(int r = 0; r < reps; r++) sink = sink + NearestPair(A, B, true).d;
            double pair = per(t0, reps);
            std::vector<Vector> pts;
            for(int r = 0; r < 1000; r++) pts.push_back(V(Uni(-12, 12), Uni(-12, 12)));
            t0 = Clock::now();
            for(int r = 0; r < reps; r++) {
                Hit e;
                Vector out;
                sink = sink + B.SignedGap(pts[r % 1000], &e, &out);
            }
            double sg = per(t0, reps);
            t0 = Clock::now();
            for(int r = 0; r < reps; r++) sink = sink + (B.Inside(pts[r % 1000]) ? 1 : 0);
            double in = per(t0, reps);
            int ereps = max(3, reps / 20);
            t0 = Clock::now();
            for(int r = 0; r < ereps; r++) sink = sink + ExtremeGap(A, B, true, 1e-4).gap;
            double eo = per(t0, ereps);
            t0 = Clock::now();
            for(int r = 0; r < ereps; r++) sink = sink + ExtremeGap(A, B, false, 1e-4).gap;
            double ei = per(t0, ereps);
            (void)sink;
            printf("  %8d %8d %10.2f %10.2f %10.2f %10.2f %10.2f %10.2f\n", na, nb, build, pair, sg, in,
                   eo, ei);
        }
    }
    // The nearest places on two pieces, of each kind against each, curved, as
    // made at random, crossing, nearly touching and alongside, in turn.
    {
        const int pairs[5][2] = { { 0, 1 }, { 0, 2 }, { 1, 1 }, { 1, 2 }, { 2, 2 } };
        const char *names[3] = { "line", "arc", "cubic" };
        printf("  nearest of two pieces, microseconds each:\n");
        printf("  %12s %10s %10s\n", "pieces", "plane", "3d");
        for(int p = 0; p < 5; p++) {
            double us[2];
            for(int f = 0; f < 2; f++) {
                std::vector<Geometry> as, bs;
                for(int i = 0; i < 400; i++) {
                    Piece a, b;
                    PiecePair(pairs[p][0], pairs[p][1], i % 4, f == 0, &a, &b);
                    as.push_back(Single(a, f == 0));
                    bs.push_back(Single(b, f == 0));
                }
                volatile double sink = 0;
                int reps = 40000;
                Clock::time_point t0 = Clock::now();
                for(int r = 0; r < reps; r++) sink = sink + NearestPair(as[r % 400], bs[r % 400], false).d;
                (void)sink;
                us[f] = per(t0, reps);
            }
            printf("  %12s %10.2f %10.2f\n",
                   ssprintf("%s-%s", names[pairs[p][0]], names[pairs[p][1]]).c_str(), us[0], us[1]);
        }
    }
    // The nearest place on a cubic, of a point anywhere about it, or near it.
    {
        std::vector<Piece> cubics;
        std::vector<Vector> pts;
        for(int i = 0; i < 1000; i++) {
            cubics.push_back(MakeBezier(V(Uni(-10, 10), Uni(-10, 10)), V(Uni(-10, 10), Uni(-10, 10)),
                                        V(Uni(-10, 10), Uni(-10, 10)), V(Uni(-10, 10), Uni(-10, 10)),
                                        0, 1));
            pts.push_back((i % 2) ? V(Uni(-15, 15), Uni(-15, 15))
                                  : cubics.back().At(Uni(0, 1)).Plus(V(Uni(-1e-2, 1e-2), Uni(-1e-2, 1e-2))));
        }
        volatile double sink = 0;
        int reps = 200000;
        Clock::time_point t0 = Clock::now();
        for(int r = 0; r < reps; r++) {
            Vector at;
            sink = sink + NearestOn(cubics[r % 1000], pts[r % 1000], &at);
        }
        (void)sink;
        printf("  nearest on a cubic: %.3f microseconds each\n", per(t0, reps));
    }
    CHECK_TRUE(true);
}
