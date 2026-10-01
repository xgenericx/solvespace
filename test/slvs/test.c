/*-----------------------------------------------------------------------------
 * Tests of libslvs, built against the library as any program would use it,
 * through both of its APIs: Slvs_Solve(), given the whole system each time,
 * and the sketch that's kept between calls, built with Slvs_Add*() and the
 * helpers, and solved with Slvs_SolveSketch().
 *
 * Mostly these are of the constraints anywhere along a cubic, which solve for
 * where along it, as parameters of their own. With no arguments, this runs
 * the tests that should pass; with --pending, those of the constraints whose
 * equations are still to come, tangent or normal to a cubic anywhere along
 * it; with --all, both; or else the tests named. It exits nonzero if any of
 * them fail.
 *---------------------------------------------------------------------------*/
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <slvs.h>

/* Near enough, for a solve that's converged; the solver's own tolerance is
 * finer than this. */
#define TOLERANCE 1e-6

static int failures;

#define CHECK(cond) do { \
        if(!(cond)) { \
            printf("    line %d: failed: %s\n", __LINE__, #cond); \
            failures++; \
        } \
    } while(0)

#define CHECK_NEAR(a, b) do { \
        double a_ = (a), b_ = (b); \
        if(!(fabs(a_ - b_) <= TOLERANCE)) { \
            printf("    line %d: %s is %.10g, not %s, %.10g\n", \
                   __LINE__, #a, a_, #b, b_); \
            failures++; \
        } \
    } while(0)

/*-----------------------------------------------------------------------------
 * Vectors, and the cubic Bezier formula, to check the solver against.
 *---------------------------------------------------------------------------*/
typedef struct {
    double x, y, z;
} Vec;

static Vec V(double x, double y, double z) {
    Vec r;
    r.x = x;
    r.y = y;
    r.z = z;
    return r;
}
static Vec Plus(Vec a, Vec b)        { return V(a.x + b.x, a.y + b.y, a.z + b.z); }
static Vec Minus(Vec a, Vec b)       { return V(a.x - b.x, a.y - b.y, a.z - b.z); }
static Vec Scaled(Vec a, double s)   { return V(a.x*s, a.y*s, a.z*s); }
static double Dot(Vec a, Vec b)      { return a.x*b.x + a.y*b.y + a.z*b.z; }
static double Mag(Vec a)             { return sqrt(Dot(a, a)); }
static double Distance(Vec a, Vec b) { return Mag(Minus(a, b)); }
static Vec Cross(Vec a, Vec b) {
    return V(a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x);
}
/* The sine and the cosine of the angle between two directions, either way. */
static double SinBetween(Vec a, Vec b) { return Mag(Cross(a, b))/(Mag(a)*Mag(b)); }
static double CosBetween(Vec a, Vec b) { return fabs(Dot(a, b))/(Mag(a)*Mag(b)); }

/* The cubic Bezier with these control points at t, from 0 at its start to 1
 * at its end, and past either end the same polynomial carried on; and how
 * fast that changes with t. */
static Vec BezierAt(const Vec q[4], double t) {
    double s = 1 - t;
    return Plus(Plus(Scaled(q[0], s*s*s), Scaled(q[1], 3*s*s*t)),
                Plus(Scaled(q[2], 3*s*t*t), Scaled(q[3], t*t*t)));
}
static Vec BezierTangent(const Vec q[4], double t) {
    double s = 1 - t;
    return Plus(Plus(Scaled(Minus(q[1], q[0]), 3*s*s),
                     Scaled(Minus(q[2], q[1]), 6*s*t)),
                Scaled(Minus(q[3], q[2]), 3*t*t));
}

/* What a cubic is measured against, by the functions below of where along
 * it: a point, a line through two, or another cubic. */
typedef struct {
    const Vec *q;
    Vec        a, b;
    const Vec *other;
} Against;

typedef double (*Measure)(double t, const Against *w);

/* Where along the cubic a measure is least, from lo to hi: the least of so
 * many samples, then between the samples either side of that, by golden
 * section. */
static double Least(Measure f, const Against *w, double lo, double hi, int samples) {
    double step = (hi - lo)/samples, best = lo, bestValue = f(lo, w);
    int i;
    for(i = 1; i <= samples; i++) {
        double t = lo + step*i, v = f(t, w);
        if(v < bestValue) {
            best = t;
            bestValue = v;
        }
    }
    double a = (best - step < lo) ? lo : best - step,
           b = (best + step > hi) ? hi : best + step;
    const double g = (sqrt(5.0) - 1)/2;
    double c = b - g*(b - a), d = a + g*(b - a), fc = f(c, w), fd = f(d, w);
    for(i = 0; i < 200 && b - a > 1e-15; i++) {
        if(fc < fd) {
            b = d; d = c; fd = fc;
            c = b - g*(b - a); fc = f(c, w);
        } else {
            a = c; c = d; fc = fd;
            d = a + g*(b - a); fd = f(d, w);
        }
    }
    return (a + b)/2;
}

static double ToPoint(double t, const Against *w) {
    return Distance(BezierAt(w->q, t), w->a);
}
static double ToLine(double t, const Against *w) {
    Vec d = Minus(w->b, w->a);
    return Mag(Cross(Minus(BezierAt(w->q, t), w->a), d))/Mag(d);
}
static double ToCubic(double t, const Against *w) {
    Against o = { w->other, BezierAt(w->q, t), { 0, 0, 0 }, NULL };
    return ToPoint(Least(ToPoint, &o, 0, 1, 200), &o);
}
/* And how far from going along the line, or along the other cubic, where
 * that's nearest. */
static double AlongLine(double t, const Against *w) {
    return SinBetween(BezierTangent(w->q, t), Minus(w->b, w->a));
}
static double AlongCubic(double t, const Against *w) {
    Against o = { w->other, BezierAt(w->q, t), { 0, 0, 0 }, NULL };
    double s = Least(ToPoint, &o, 0, 1, 400);
    return SinBetween(BezierTangent(w->q, t), BezierTangent(w->other, s));
}

/* Where along the cubic, from lo to hi, it's nearest a point. */
static double NearestT(const Vec q[4], Vec p, double lo, double hi) {
    Against w = { q, p, { 0, 0, 0 }, NULL };
    return Least(ToPoint, &w, lo, hi, 2000);
}

/* Where along the cubic, from lo to hi, its x is as given, where x rises all
 * the way from lo to hi. */
static double TAtX(const Vec q[4], double x, double lo, double hi) {
    int i;
    for(i = 0; i < 200; i++) {
        double mid = (lo + hi)/2;
        if(BezierAt(q, mid).x < x) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return (lo + hi)/2;
}

/* A line through a and b is tangent to the cubic: where the cubic goes along
 * it, near where it's nearest it, it touches it. That's found by the angle,
 * which crosses zero there, since a line that's off the cubic by even as
 * little as the solver leaves it is nearest it all along a stretch. */
static void CheckLineTangent(const Vec q[4], Vec a, Vec b) {
    Against w = { q, a, b, NULL };
    double near = Least(ToLine, &w, 0, 1, 2000),
           t = Least(AlongLine, &w, near - 0.05, near + 0.05, 2000);
    CHECK_NEAR(ToLine(t, &w), 0);
    CHECK_NEAR(AlongLine(t, &w), 0);
}

/* A line through a and b is square to the cubic where it crosses it. */
static void CheckLineNormal(const Vec q[4], Vec a, Vec b) {
    Against w = { q, a, b, NULL };
    double t = Least(ToLine, &w, 0, 1, 2000);
    CHECK_NEAR(ToLine(t, &w), 0);
    CHECK_NEAR(CosBetween(BezierTangent(q, t), Minus(b, a)), 0);
}

/* A circle is tangent to the cubic, from outside it: where the cubic is
 * nearest the center, it's on the circle, and square to the radius there. */
static void CheckCircleTangent(const Vec q[4], Vec center, double radius) {
    double t = NearestT(q, center, 0, 1);
    CHECK_NEAR(Distance(BezierAt(q, t), center), radius);
    CHECK_NEAR(CosBetween(BezierTangent(q, t), Minus(BezierAt(q, t), center)), 0);
}

/* Two cubics touch, where they go the same way; found as for a line. */
static void CheckCubicsTangent(const Vec qa[4], const Vec qb[4]) {
    Against w = { qa, { 0, 0, 0 }, { 0, 0, 0 }, qb };
    double near = Least(ToCubic, &w, 0, 1, 400),
           ta = Least(AlongCubic, &w, near - 0.05, near + 0.05, 400),
           tb = NearestT(qb, BezierAt(qa, ta), 0, 1);
    CHECK_NEAR(Distance(BezierAt(qa, ta), BezierAt(qb, tb)), 0);
    CHECK_NEAR(SinBetween(BezierTangent(qa, ta), BezierTangent(qb, tb)), 0);
}

/*-----------------------------------------------------------------------------
 * The shapes of the tests.
 *---------------------------------------------------------------------------*/

/* A workplane: its origin, and its basis vectors. */
typedef struct {
    Vec origin, u, v;
} Plane;

static const Plane XY     = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 } };
static const Plane TILTED = { { 1, 2, 3 }, { 0.6, 0.8, 0 }, { -0.48, 0.36, 0.8 } };

static Vec InPlane(Plane pl, double u, double v) {
    return Plus(pl.origin, Plus(Scaled(pl.u, u), Scaled(pl.v, v)));
}
static Vec NormalOf(Plane pl) {
    return Cross(pl.u, pl.v);
}

/* The cubic of most of the tests, in a workplane: an arch from (0, 0) to
 * (10, 0), 3.75 high at its middle. Along it, x is 9t + 3t^2 - 2t^3, which
 * goes on rising past its end until t is 1.82, and back before its start to
 * -0.82; and y is 15t(1 - t). */
static const double ARCH[4][2] = { { 0, 0 }, { 3, 5 }, { 7, 5 }, { 10, 0 } };

/* Another, below the arch and upside down, but not quite touching it. */
static const double OVER_ARCH[4][2] = { { 1, 7 }, { 4, 3.3 }, { 6, 3.3 }, { 9, 7 } };

/* And one in 3d, which isn't in any plane. */
static const Vec TWISTED[4] = { { 0, 0, 0 }, { 3, 5, 2 }, { 7, 5, -2 }, { 10, 0, 1 } };

static void ArchIn(Plane pl, const double uv[4][2], Vec q[4]) {
    int i;
    for(i = 0; i < 4; i++) q[i] = InPlane(pl, uv[i][0], uv[i][1]);
}

/*-----------------------------------------------------------------------------
 * A system for Slvs_Solve(), written into these, with the parameters
 * numbered from one handle, so far apart, as a test likes.
 *---------------------------------------------------------------------------*/
static Slvs_Param       param[100];
static Slvs_Entity      entity[100];
static Slvs_Constraint  constraint[100];
static Slvs_hConstraint failed[100];
static Slvs_System      sys;
static Slvs_hParam      firstParam, paramSpacing;

static void NewSystem(Slvs_hParam first, Slvs_hParam spacing) {
    memset(&sys, 0, sizeof(sys));
    sys.param      = param;
    sys.entity     = entity;
    sys.constraint = constraint;
    sys.failed     = failed;
    sys.faileds    = 100;
    firstParam     = first;
    paramSpacing   = spacing;
}

static Slvs_hParam AddParam(Slvs_hGroup g, double val) {
    Slvs_hParam h = firstParam + paramSpacing*(Slvs_hParam)sys.params;
    sys.param[sys.params++] = Slvs_MakeParam(h, g, val);
    return h;
}

static Slvs_hEntity NextEntity(void) {
    return 100 + (Slvs_hEntity)sys.entities;
}
static Slvs_hEntity AddEntity(Slvs_Entity e) {
    sys.entity[sys.entities++] = e;
    return e.h;
}

static void Constrain(Slvs_hGroup g, int type, Slvs_hEntity wrkpl,
                      Slvs_hEntity ptA, Slvs_hEntity ptB,
                      Slvs_hEntity entityA, Slvs_hEntity entityB) {
    Slvs_hConstraint h = 1 + (Slvs_hConstraint)sys.constraints;
    sys.constraint[sys.constraints++] =
        Slvs_MakeConstraint(h, g, type, wrkpl, 0, ptA, ptB, entityA, entityB);
}

static double ParamValue(Slvs_hParam h) {
    int i;
    for(i = 0; i < sys.params; i++) {
        if(sys.param[i].h == h) return sys.param[i].val;
    }
    return NAN;
}

static Slvs_hEntity OldPoint3d(Slvs_hGroup g, Vec p) {
    Slvs_hParam x = AddParam(g, p.x), y = AddParam(g, p.y), z = AddParam(g, p.z);
    return AddEntity(Slvs_MakePoint3d(NextEntity(), g, x, y, z));
}

static Slvs_hEntity OldPoint2d(Slvs_hGroup g, Slvs_hEntity wp, double u, double v) {
    Slvs_hParam pu = AddParam(g, u), pv = AddParam(g, v);
    return AddEntity(Slvs_MakePoint2d(NextEntity(), g, wp, pu, pv));
}

static Slvs_hEntity OldWorkplane(Slvs_hGroup g, Plane pl) {
    double qw, qx, qy, qz;
    Slvs_MakeQuaternion(pl.u.x, pl.u.y, pl.u.z, pl.v.x, pl.v.y, pl.v.z, &qw, &qx, &qy, &qz);
    Slvs_hEntity origin = OldPoint3d(g, pl.origin);
    Slvs_hParam w = AddParam(g, qw), x = AddParam(g, qx), y = AddParam(g, qy),
                z = AddParam(g, qz);
    Slvs_hEntity normal = AddEntity(Slvs_MakeNormal3d(NextEntity(), g, w, x, y, z));
    return AddEntity(Slvs_MakeWorkplane(NextEntity(), g, origin, normal));
}

static Slvs_hEntity OldCubicIn(Slvs_hGroup g, Slvs_hEntity wp, const double uv[4][2],
                               Slvs_hEntity pt[4]) {
    int i;
    for(i = 0; i < 4; i++) pt[i] = OldPoint2d(g, wp, uv[i][0], uv[i][1]);
    return AddEntity(Slvs_MakeCubic(NextEntity(), g, wp, pt[0], pt[1], pt[2], pt[3]));
}

static Slvs_hEntity OldCubic3d(Slvs_hGroup g, const Vec q[4], Slvs_hEntity pt[4]) {
    int i;
    for(i = 0; i < 4; i++) pt[i] = OldPoint3d(g, q[i]);
    return AddEntity(Slvs_MakeCubic(NextEntity(), g, SLVS_FREE_IN_3D,
                                    pt[0], pt[1], pt[2], pt[3]));
}

/* Where a point of the system is now, in 3d. */
static Vec OldPointAt(Slvs_hEntity h, Plane pl) {
    int i;
    for(i = 0; i < sys.entities; i++) {
        const Slvs_Entity *e = &sys.entity[i];
        if(e->h != h) continue;
        if(e->type == SLVS_E_POINT_IN_3D) {
            return V(ParamValue(e->param[0]), ParamValue(e->param[1]),
                     ParamValue(e->param[2]));
        }
        return InPlane(pl, ParamValue(e->param[0]), ParamValue(e->param[1]));
    }
    return V(NAN, NAN, NAN);
}

/*-----------------------------------------------------------------------------
 * And for the sketch kept between calls.
 *---------------------------------------------------------------------------*/
static Slvs_Entity NewWorkplane(Slvs_hGroup g, Plane pl, Slvs_Entity *normal) {
    double qw, qx, qy, qz;
    Slvs_MakeQuaternion(pl.u.x, pl.u.y, pl.u.z, pl.v.x, pl.v.y, pl.v.z, &qw, &qx, &qy, &qz);
    Slvs_Entity origin = Slvs_AddPoint3D(g, pl.origin.x, pl.origin.y, pl.origin.z);
    Slvs_Entity nm = Slvs_AddNormal3D(g, qw, qx, qy, qz);
    if(normal) *normal = nm;
    return Slvs_AddWorkplane(g, origin, nm);
}

static Slvs_Entity NewCubicIn(Slvs_hGroup g, Slvs_Entity wp, const double uv[4][2],
                              Slvs_Entity pt[4]) {
    int i;
    for(i = 0; i < 4; i++) pt[i] = Slvs_AddPoint2D(g, uv[i][0], uv[i][1], wp);
    return Slvs_AddCubic(g, pt[0], pt[1], pt[2], pt[3], wp);
}

/* Where a point of the sketch is now, in 3d. */
static Vec NewPointAt(Slvs_Entity p, Plane pl) {
    if(p.type == SLVS_E_POINT_IN_3D) {
        return V(Slvs_GetParamValue(p.param[0]), Slvs_GetParamValue(p.param[1]),
                 Slvs_GetParamValue(p.param[2]));
    }
    return InPlane(pl, Slvs_GetParamValue(p.param[0]), Slvs_GetParamValue(p.param[1]));
}

static void NewCubicNow(const Slvs_Entity pt[4], Plane pl, Vec q[4]) {
    int i;
    for(i = 0; i < 4; i++) q[i] = NewPointAt(pt[i], pl);
}

/*-----------------------------------------------------------------------------
 * A point on a cubic anywhere along it, through Slvs_Solve().
 *---------------------------------------------------------------------------*/

/* In a workplane, the point goes to where the cubic is nearest it, since the
 * solver starts from there, and need move it no farther. */
static void PtOnCubicWorkplaneOld(void) {
    NewSystem(1, 1);
    Slvs_hEntity wp = OldWorkplane(1, XY), pt[4];
    Slvs_hEntity cubic = OldCubicIn(1, wp, ARCH, pt);
    Vec start = V(4, 5, 0);
    Slvs_hEntity p = OldPoint2d(2, wp, start.x, start.y);
    Constrain(2, SLVS_C_PT_ON_CUBIC, wp, p, 0, cubic, 0);

    Slvs_Solve(&sys, 2);
    CHECK(sys.result == SLVS_RESULT_OKAY);
    CHECK(sys.dof == 1);
    Vec q[4];
    ArchIn(XY, ARCH, q);
    CHECK_NEAR(Distance(OldPointAt(p, XY), BezierAt(q, NearestT(q, start, 0, 1))), 0);
}

/* And in 3d, on a cubic that's not in any plane. */
static void PtOnCubic3dOld(void) {
    NewSystem(1, 1);
    Slvs_hEntity pt[4];
    Slvs_hEntity cubic = OldCubic3d(1, TWISTED, pt);
    Vec start = V(6, 4, 2);
    Slvs_hEntity p = OldPoint3d(2, start);
    Constrain(2, SLVS_C_PT_ON_CUBIC, SLVS_FREE_IN_3D, p, 0, cubic, 0);

    Slvs_Solve(&sys, 2);
    CHECK(sys.result == SLVS_RESULT_OKAY);
    CHECK(sys.dof == 1);
    CHECK_NEAR(Distance(OldPointAt(p, XY), BezierAt(TWISTED, NearestT(TWISTED, start, 0, 1))), 0);
}

/* Held where it must be past the end of the cubic, the point is where the
 * cubic would go on to. */
static void PtOnCubicPastEndOld(void) {
    NewSystem(1, 1);
    Slvs_hEntity wp = OldWorkplane(1, XY), pt[4];
    Slvs_hEntity cubic = OldCubicIn(1, wp, ARCH, pt);
    Slvs_hEntity at = OldPoint2d(1, wp, 12, -3);
    Slvs_hEntity p = OldPoint2d(2, wp, 11, 1);
    Constrain(2, SLVS_C_PT_ON_CUBIC, wp, p, 0, cubic, 0);
    Constrain(2, SLVS_C_VERTICAL, wp, p, at, 0, 0);

    Slvs_Solve(&sys, 2);
    CHECK(sys.result == SLVS_RESULT_OKAY);
    CHECK(sys.dof == 0);
    Vec q[4], now = OldPointAt(p, XY);
    ArchIn(XY, ARCH, q);
    double t = TAtX(q, 12, 1, 1.8);
    CHECK(t > 1);
    CHECK_NEAR(now.x, 12);
    CHECK_NEAR(now.y, 15*t*(1 - t));
}

/* With parameters numbered from far up, and not one after the other, and
 * with more than one constraint of its own parameters, each point is where
 * its constraint puts it, and the rest are as they were. */
static void ParamsWrittenBackOld(void) {
    NewSystem(1000, 7);
    Slvs_hEntity wp = OldWorkplane(1, XY), pt[4];
    Slvs_hEntity cubic = OldCubicIn(1, wp, ARCH, pt);
    Slvs_hEntity l0 = OldPoint2d(1, wp, 0, -2), l1 = OldPoint2d(1, wp, 10, -2);
    Slvs_hEntity line = AddEntity(Slvs_MakeLineSegment(NextEntity(), 1, wp, l0, l1));
    Vec startA = V(4, 5, 0), startB = V(8, 1, 0);
    Slvs_hEntity a = OldPoint2d(2, wp, startA.x, startA.y);
    Slvs_hEntity b = OldPoint2d(2, wp, startB.x, startB.y);
    Slvs_hEntity c = OldPoint2d(2, wp, 3, -1);
    Slvs_hEntity free = OldPoint2d(2, wp, 7, 7);
    Constrain(2, SLVS_C_PT_ON_CUBIC, wp, a, 0, cubic, 0);
    Constrain(2, SLVS_C_PT_ON_LINE, wp, c, 0, line, 0);
    Constrain(2, SLVS_C_PT_ON_CUBIC, wp, b, 0, cubic, 0);
    int params = sys.params;
    double before[100];
    int i;
    for(i = 0; i < params; i++) before[i] = sys.param[i].val;

    Slvs_Solve(&sys, 2);
    CHECK(sys.result == SLVS_RESULT_OKAY);
    CHECK(sys.dof == 5);
    CHECK(sys.params == params);
    Vec q[4];
    ArchIn(XY, ARCH, q);
    CHECK_NEAR(Distance(OldPointAt(a, XY), BezierAt(q, NearestT(q, startA, 0, 1))), 0);
    CHECK_NEAR(Distance(OldPointAt(b, XY), BezierAt(q, NearestT(q, startB, 0, 1))), 0);
    CHECK_NEAR(OldPointAt(c, XY).y, -2);
    CHECK_NEAR(OldPointAt(free, XY).x, 7);
    CHECK_NEAR(OldPointAt(free, XY).y, 7);
    for(i = 0; i < params; i++) {
        CHECK(sys.param[i].h == firstParam + paramSpacing*(Slvs_hParam)i);
        if(sys.param[i].group == 1) CHECK(sys.param[i].val == before[i]);
    }
}

/* The parameters of a constraint in a group that's not being solved don't
 * count as freedom in the one that is. */
static void OtherGroupOld(void) {
    NewSystem(1, 1);
    Slvs_hEntity wp = OldWorkplane(1, XY), pt[4];
    Slvs_hEntity cubic = OldCubicIn(1, wp, ARCH, pt);
    Slvs_hEntity on = OldPoint2d(1, wp, 4, 5);
    Constrain(1, SLVS_C_PT_ON_CUBIC, wp, on, 0, cubic, 0);
    Slvs_hEntity p = OldPoint2d(2, wp, 1, 1);
    Slvs_hEntity l0 = OldPoint2d(1, wp, 0, -2), l1 = OldPoint2d(1, wp, 10, -2);
    Slvs_hEntity line = AddEntity(Slvs_MakeLineSegment(NextEntity(), 1, wp, l0, l1));
    Slvs_hEntity onLine = OldPoint2d(1, wp, 3, -1);
    Constrain(1, SLVS_C_PT_ON_LINE, wp, onLine, 0, line, 0);

    Slvs_Solve(&sys, 2);
    CHECK(sys.result == SLVS_RESULT_OKAY);
    CHECK(sys.dof == 2);
    CHECK_NEAR(OldPointAt(on, XY).x, 4);
    CHECK_NEAR(OldPointAt(on, XY).y, 5);
    CHECK_NEAR(OldPointAt(p, XY).x, 1);
}

/*-----------------------------------------------------------------------------
 * A point on a cubic anywhere along it, in the sketch kept between calls.
 *---------------------------------------------------------------------------*/
static void PtOnCubicWorkplaneNew(void) {
    Slvs_Entity wp = Slvs_AddBase2D(1), pt[4];
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Vec start = V(4, 5, 0);
    Slvs_Entity p = Slvs_AddPoint2D(2, start.x, start.y, wp);
    Slvs_Constraint c = Slvs_Coincident(2, p, cubic, wp);
    CHECK(c.type == SLVS_C_PT_ON_CUBIC);
    CHECK(c.ptA == p.h);
    CHECK(c.entityA == cubic.h);
    CHECK(c.wrkpl == wp.h);

    Slvs_SolveResult r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CHECK(r.dof == 1);
    Vec q[4];
    ArchIn(XY, ARCH, q);
    CHECK_NEAR(Distance(NewPointAt(p, XY), BezierAt(q, NearestT(q, start, 0, 1))), 0);
}

/* Solved again and again, as where the point must be is moved: along the
 * cubic, then past its end, then back along it; so where along it goes on
 * from each solve to the next. */
static void PtOnCubicRepeatedNew(void) {
    Slvs_Entity wp = Slvs_AddBase2D(1), pt[4];
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Slvs_Entity p = Slvs_AddPoint2D(2, 4, 5, wp);
    Slvs_Coincident(2, p, cubic, wp);
    Slvs_SolveResult r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CHECK(r.dof == 1);

    Vec q[4];
    ArchIn(XY, ARCH, q);
    Slvs_Entity at = Slvs_AddPoint2D(1, 8, 0, wp);
    Slvs_Vertical(2, p, wp, at);
    const double xs[] = { 8, 12, 5, 9.5 };
    size_t i;
    for(i = 0; i < sizeof(xs)/sizeof(xs[0]); i++) {
        Slvs_SetParamValue(at.param[0], xs[i]);
        r = Slvs_SolveSketch(2, NULL);
        CHECK(r.result == SLVS_RESULT_OKAY);
        CHECK(r.dof == 0);
        Vec now = NewPointAt(p, XY);
        double t = TAtX(q, xs[i], -0.8, 1.8);
        CHECK_NEAR(now.x, xs[i]);
        CHECK_NEAR(now.y, 15*t*(1 - t));
    }
}

/* Held where it must be before the start of the cubic, the point is where
 * the cubic would have come from. */
static void PtOnCubicBeforeStartNew(void) {
    Slvs_Entity wp = Slvs_AddBase2D(1), pt[4];
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Slvs_Entity at = Slvs_AddPoint2D(1, -2, 0, wp);
    Slvs_Entity p = Slvs_AddPoint2D(2, -1, -3, wp);
    Slvs_Coincident(2, p, cubic, wp);
    Slvs_Vertical(2, p, wp, at);

    Slvs_SolveResult r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CHECK(r.dof == 0);
    Vec q[4], now = NewPointAt(p, XY);
    ArchIn(XY, ARCH, q);
    double t = TAtX(q, -2, -0.8, 0);
    CHECK(t < 0);
    CHECK_NEAR(now.x, -2);
    CHECK_NEAR(now.y, 15*t*(1 - t));
}

/* In 3d: a point free in 3d, on a cubic in a workplane that's tilted, and
 * away from the origin. */
static void PtOnCubic3dNew(void) {
    Slvs_Entity pt[4];
    Slvs_Entity wp = NewWorkplane(1, TILTED, NULL);
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Vec start = Plus(InPlane(TILTED, 4, 5), Scaled(NormalOf(TILTED), 2));
    Slvs_Entity p = Slvs_AddPoint3D(2, start.x, start.y, start.z);
    Slvs_Constraint c = Slvs_Coincident(2, p, cubic, SLVS_E_FREE_IN_3D);
    CHECK(c.type == SLVS_C_PT_ON_CUBIC);
    CHECK(c.wrkpl == SLVS_FREE_IN_3D);

    Slvs_SolveResult r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CHECK(r.dof == 1);
    Vec q[4];
    ArchIn(TILTED, ARCH, q);
    CHECK_NEAR(Distance(NewPointAt(p, TILTED), BezierAt(q, NearestT(q, start, 0, 1))), 0);
}

/* A point on a line, solved again once it's held elsewhere along it: its
 * parameter, where along the line, must be free to change on the second
 * solve too. */
static void PtOnLineRepeatedNew(void) {
    Slvs_Entity wp = Slvs_AddBase2D(1);
    Slvs_Entity l0 = Slvs_AddPoint2D(1, 0, 0, wp), l1 = Slvs_AddPoint2D(1, 10, 0, wp);
    Slvs_Entity line = Slvs_AddLine2D(1, l0, l1, wp);
    Slvs_Entity p = Slvs_AddPoint2D(2, 3, 1, wp);
    Slvs_Constraint c = Slvs_Coincident(2, p, line, wp);
    CHECK(c.type == SLVS_C_PT_ON_LINE);
    Slvs_SolveResult r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CHECK_NEAR(NewPointAt(p, XY).y, 0);

    Slvs_Entity at = Slvs_AddPoint2D(1, 7, 5, wp);
    Slvs_Vertical(2, p, wp, at);
    r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CHECK(r.dof == 0);
    CHECK_NEAR(NewPointAt(p, XY).x, 7);
    CHECK_NEAR(NewPointAt(p, XY).y, 0);
}

/* Entities and constraints added after a solve: the new points' parameters
 * must not take the handles of those of constraints still to be generated. */
static void AddAfterSolveNew(void) {
    Slvs_Entity wp = Slvs_AddBase2D(1), pt[4];
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Slvs_Entity a = Slvs_AddPoint2D(2, 4, 5, wp);
    Slvs_Coincident(2, a, cubic, wp);
    Slvs_SolveResult r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);

    Slvs_Entity more[4];
    int i;
    for(i = 0; i < 4; i++) more[i] = Slvs_AddPoint2D(2, 2 + 2*i, 4, wp);
    Slvs_Coincident(2, more[0], cubic, wp);
    r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CHECK(r.dof == 8);
    Vec q[4];
    ArchIn(XY, ARCH, q);
    Vec on = NewPointAt(a, XY);
    CHECK_NEAR(Distance(on, BezierAt(q, NearestT(q, on, 0, 1))), 0);
    on = NewPointAt(more[0], XY);
    CHECK_NEAR(Distance(on, BezierAt(q, NearestT(q, on, 0, 1))), 0);
    CHECK_NEAR(NewPointAt(more[3], XY).x, 8);

    /* And the same for a point on a line, whose parameter is numbered from
     * its constraint's handle too. */
    Slvs_ClearSketch();
    wp = Slvs_AddBase2D(1);
    Slvs_Entity l0 = Slvs_AddPoint2D(1, 0, 0, wp), l1 = Slvs_AddPoint2D(1, 10, 0, wp);
    Slvs_Entity line = Slvs_AddLine2D(1, l0, l1, wp);
    a = Slvs_AddPoint2D(2, 3, 1, wp);
    Slvs_Coincident(2, a, line, wp);
    r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    Slvs_Entity b = Slvs_AddPoint2D(2, 6, -1, wp);
    Slvs_Coincident(2, b, line, wp);
    r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CHECK(r.dof == 2);
    CHECK_NEAR(NewPointAt(a, XY).y, 0);
    CHECK_NEAR(NewPointAt(b, XY).y, 0);
}

/* Each of the helpers makes the constraint it should, of those anywhere
 * along a cubic, or of those at an end of one, where they share it. */
static void HelpersPickTypes(void) {
    Slvs_Entity nm, pt[4], pt2[4], pt3[4];
    Slvs_Entity wp = NewWorkplane(1, XY, &nm);
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Slvs_Entity end = Slvs_AddPoint2D(2, 14, -2, wp);
    Slvs_Entity atEnd = Slvs_AddLine2D(2, pt[3], end, wp);
    Slvs_Entity l0 = Slvs_AddPoint2D(2, 2, 6, wp), l1 = Slvs_AddPoint2D(2, 8, 6, wp);
    Slvs_Entity apart = Slvs_AddLine2D(2, l0, l1, wp);
    Slvs_Entity l2 = Slvs_AddPoint2D(2, 2, -6, wp), l3 = Slvs_AddPoint2D(2, 8, -6, wp);
    Slvs_Entity other = Slvs_AddLine2D(2, l2, l3, wp);
    Slvs_Entity center = Slvs_AddPoint2D(2, 5, 7, wp);
    Slvs_Entity radius = Slvs_AddDistance(2, 2.5, wp);
    Slvs_Entity circle = Slvs_AddCircle(2, nm, center, radius, wp);
    Slvs_Entity a0 = Slvs_AddPoint2D(2, 10, 5, wp);
    Slvs_Entity arcAtEnd = Slvs_AddArc(2, nm, a0, pt[3], Slvs_AddPoint2D(2, 15, 5, wp), wp);
    Slvs_Entity a1 = Slvs_AddPoint2D(2, 5, 7, wp);
    Slvs_Entity arcApart = Slvs_AddArc(2, nm, a1, Slvs_AddPoint2D(2, 2.5, 7, wp),
                                       Slvs_AddPoint2D(2, 7.5, 7, wp), wp);
    const double sharing[4][2] = { { 10, 0 }, { 12, -3 }, { 15, -3 }, { 17, 0 } };
    Slvs_Entity cubicAtEnd = NewCubicIn(2, wp, sharing, pt2);
    Slvs_Entity cubicApart = NewCubicIn(2, wp, OVER_ARCH, pt3);
    Slvs_Entity p = Slvs_AddPoint2D(2, 4, 5, wp);
    Slvs_Constraint c;

    /* Sharing an end, as before: at that end. */
    c = Slvs_Tangent(2, cubic, atEnd, SLVS_E_FREE_IN_3D);
    CHECK(c.type == SLVS_C_CUBIC_LINE_TANGENT);
    CHECK(c.other == 1);
    c = Slvs_Tangent(2, cubic, arcAtEnd, wp);
    CHECK(c.type == SLVS_C_CURVE_CURVE_TANGENT);
    c = Slvs_Tangent(2, cubic, cubicAtEnd, wp);
    CHECK(c.type == SLVS_C_CURVE_CURVE_TANGENT);
    CHECK(c.other == 1 && c.other2 == 0);

    /* Not sharing one: anywhere along the cubic, which comes first. */
    c = Slvs_Tangent(2, cubic, apart, wp);
    CHECK(c.type == SLVS_C_CUBIC_LINE_TANGENT_AT);
    CHECK(c.entityA == cubic.h && c.entityB == apart.h && c.wrkpl == wp.h);
    c = Slvs_Tangent(2, apart, cubic, SLVS_E_FREE_IN_3D);
    CHECK(c.type == SLVS_C_CUBIC_LINE_TANGENT_AT);
    CHECK(c.entityA == cubic.h && c.entityB == apart.h && c.wrkpl == SLVS_FREE_IN_3D);
    c = Slvs_Tangent(2, circle, cubic, wp);
    CHECK(c.type == SLVS_C_CUBIC_CIRCLE_TANGENT);
    CHECK(c.entityA == cubic.h && c.entityB == circle.h);
    c = Slvs_Tangent(2, cubic, arcApart, wp);
    CHECK(c.type == SLVS_C_CUBIC_CIRCLE_TANGENT);
    CHECK(c.entityA == cubic.h && c.entityB == arcApart.h);
    c = Slvs_Tangent(2, cubic, cubicApart, wp);
    CHECK(c.type == SLVS_C_CUBIC_CUBIC_TANGENT);
    CHECK(c.entityA == cubic.h && c.entityB == cubicApart.h);

    /* Anywhere, said so, even where they share an end. */
    c = Slvs_TangentAnywhere(2, cubic, atEnd, wp);
    CHECK(c.type == SLVS_C_CUBIC_LINE_TANGENT_AT);
    c = Slvs_TangentAnywhere(2, atEnd, cubic, wp);
    CHECK(c.type == SLVS_C_CUBIC_LINE_TANGENT_AT);
    CHECK(c.entityA == cubic.h && c.entityB == atEnd.h);
    c = Slvs_TangentAnywhere(2, cubic, arcAtEnd, wp);
    CHECK(c.type == SLVS_C_CUBIC_CIRCLE_TANGENT);
    c = Slvs_TangentAnywhere(2, cubicAtEnd, cubic, SLVS_E_FREE_IN_3D);
    CHECK(c.type == SLVS_C_CUBIC_CUBIC_TANGENT);
    CHECK(c.entityA == cubicAtEnd.h && c.entityB == cubic.h);

    /* Square to a cubic where a line meets it; lines as before. */
    c = Slvs_Perpendicular(2, cubic, apart, wp, 0);
    CHECK(c.type == SLVS_C_CUBIC_LINE_NORMAL);
    CHECK(c.entityA == cubic.h && c.entityB == apart.h);
    c = Slvs_Perpendicular(2, other, cubic, SLVS_E_FREE_IN_3D, 0);
    CHECK(c.type == SLVS_C_CUBIC_LINE_NORMAL);
    CHECK(c.entityA == cubic.h && c.entityB == other.h && c.wrkpl == SLVS_FREE_IN_3D);
    c = Slvs_Perpendicular(2, apart, other, wp, 0);
    CHECK(c.type == SLVS_C_PERPENDICULAR);

    /* And a point on one. */
    c = Slvs_Coincident(2, p, cubic, wp);
    CHECK(c.type == SLVS_C_PT_ON_CUBIC);

    /* And each of the five, made directly. */
    c = Slvs_AddConstraint(2, SLVS_C_CUBIC_LINE_NORMAL, wp, 0, SLVS_E_NONE, SLVS_E_NONE,
                           cubic, apart, SLVS_E_NONE, SLVS_E_NONE, 0, 0);
    CHECK(c.type == SLVS_C_CUBIC_LINE_NORMAL);
}

/*-----------------------------------------------------------------------------
 * Tangent or normal to a cubic anywhere along it. These need the equations
 * that are still to come.
 *---------------------------------------------------------------------------*/

/* A line, free in a workplane, made tangent to a cubic there; then held
 * through a point, so that it must touch the cubic somewhere else. */
static void CubicLineTangentAtWorkplane(void) {
    Slvs_Entity wp = Slvs_AddBase2D(1), pt[4];
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Slvs_Entity a = Slvs_AddPoint2D(2, 2, 4.2, wp), b = Slvs_AddPoint2D(2, 8, 4.4, wp);
    Slvs_Entity line = Slvs_AddLine2D(2, a, b, wp);
    Slvs_Constraint c = Slvs_Tangent(2, cubic, line, wp);
    CHECK(c.type == SLVS_C_CUBIC_LINE_TANGENT_AT);

    Vec q[4];
    ArchIn(XY, ARCH, q);
    Slvs_SolveResult r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CheckLineTangent(q, NewPointAt(a, XY), NewPointAt(b, XY));

    Slvs_Entity through = Slvs_AddPoint2D(1, 1, 6, wp);
    Slvs_Coincident(2, a, through, wp);
    r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CHECK_NEAR(Distance(NewPointAt(a, XY), V(1, 6, 0)), 0);
    CheckLineTangent(q, NewPointAt(a, XY), NewPointAt(b, XY));
}

/* And a line free in 3d, tangent to a cubic in a tilted workplane. */
static void CubicLineTangentAt3d(void) {
    Slvs_Entity pt[4];
    Slvs_Entity wp = NewWorkplane(1, TILTED, NULL);
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Vec n = NormalOf(TILTED);
    Vec sa = Plus(InPlane(TILTED, 2, 4.2), Scaled(n, 0.3)),
        sb = Minus(InPlane(TILTED, 8, 4.4), Scaled(n, 0.2));
    Slvs_Entity a = Slvs_AddPoint3D(2, sa.x, sa.y, sa.z), b = Slvs_AddPoint3D(2, sb.x, sb.y, sb.z);
    Slvs_Entity line = Slvs_AddLine3D(2, a, b);
    Slvs_Constraint c = Slvs_Tangent(2, cubic, line, SLVS_E_FREE_IN_3D);
    CHECK(c.type == SLVS_C_CUBIC_LINE_TANGENT_AT);

    Vec q[4];
    ArchIn(TILTED, ARCH, q);
    Slvs_SolveResult r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CheckLineTangent(q, NewPointAt(a, XY), NewPointAt(b, XY));
}

/* Through Slvs_Solve(), in 3d, to a cubic that's in no plane, with its three
 * parameters. */
static void CubicLineTangentAtOld(void) {
    NewSystem(1, 1);
    Slvs_hEntity pt[4];
    Slvs_hEntity cubic = OldCubic3d(1, TWISTED, pt);
    Vec mid = BezierAt(TWISTED, 0.5), along = Scaled(BezierTangent(TWISTED, 0.5), 0.3);
    Slvs_hEntity a = OldPoint3d(2, Plus(Minus(mid, along), V(0, 0.3, 0.1)));
    Slvs_hEntity b = OldPoint3d(2, Plus(Plus(mid, along), V(0, 0.2, -0.1)));
    Slvs_hEntity line = AddEntity(Slvs_MakeLineSegment(NextEntity(), 2, SLVS_FREE_IN_3D, a, b));
    Constrain(2, SLVS_C_CUBIC_LINE_TANGENT_AT, SLVS_FREE_IN_3D, 0, 0, cubic, line);

    Slvs_Solve(&sys, 2);
    CHECK(sys.result == SLVS_RESULT_OKAY);
    CheckLineTangent(TWISTED, OldPointAt(a, XY), OldPointAt(b, XY));
}

/* A line made square to a cubic where it crosses it; then held through a
 * point, so that it must cross it somewhere else. */
static void CubicLineNormalWorkplane(void) {
    Slvs_Entity wp = Slvs_AddBase2D(1), pt[4];
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Slvs_Entity a = Slvs_AddPoint2D(2, 4.5, 2, wp), b = Slvs_AddPoint2D(2, 5.5, 6, wp);
    Slvs_Entity line = Slvs_AddLine2D(2, a, b, wp);
    Slvs_Constraint c = Slvs_Perpendicular(2, cubic, line, wp, 0);
    CHECK(c.type == SLVS_C_CUBIC_LINE_NORMAL);

    Vec q[4];
    ArchIn(XY, ARCH, q);
    Slvs_SolveResult r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CheckLineNormal(q, NewPointAt(a, XY), NewPointAt(b, XY));

    Slvs_Entity through = Slvs_AddPoint2D(1, 4, 1, wp);
    Slvs_Coincident(2, a, through, wp);
    r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CHECK_NEAR(Distance(NewPointAt(a, XY), V(4, 1, 0)), 0);
    CheckLineNormal(q, NewPointAt(a, XY), NewPointAt(b, XY));
}

/* Through Slvs_Solve(), in 3d, with its two parameters. */
static void CubicLineNormalOld(void) {
    NewSystem(1, 1);
    Slvs_hEntity pt[4];
    Slvs_hEntity cubic = OldCubic3d(1, TWISTED, pt);
    Vec mid = BezierAt(TWISTED, 0.5);
    Slvs_hEntity a = OldPoint3d(2, Plus(mid, V(0.2, -2, 0.1)));
    Slvs_hEntity b = OldPoint3d(2, Plus(mid, V(-0.1, 2, 0.3)));
    Slvs_hEntity line = AddEntity(Slvs_MakeLineSegment(NextEntity(), 2, SLVS_FREE_IN_3D, a, b));
    Constrain(2, SLVS_C_CUBIC_LINE_NORMAL, SLVS_FREE_IN_3D, 0, 0, cubic, line);

    Slvs_Solve(&sys, 2);
    CHECK(sys.result == SLVS_RESULT_OKAY);
    CheckLineNormal(TWISTED, OldPointAt(a, XY), OldPointAt(b, XY));
}

/* A circle of a given size, free to move, made tangent to a cubic; then held
 * to one side, so that it must touch the cubic somewhere else. */
static void CubicCircleTangent(void) {
    Slvs_Entity nm, pt[4];
    Slvs_Entity wp = NewWorkplane(1, XY, &nm);
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Slvs_Entity center = Slvs_AddPoint2D(2, 5, 7, wp);
    Slvs_Entity radius = Slvs_AddDistance(2, 2.5, wp);
    Slvs_Entity circle = Slvs_AddCircle(2, nm, center, radius, wp);
    Slvs_Diameter(2, circle, 5);
    Slvs_Constraint c = Slvs_Tangent(2, cubic, circle, wp);
    CHECK(c.type == SLVS_C_CUBIC_CIRCLE_TANGENT);

    Vec q[4];
    ArchIn(XY, ARCH, q);
    Slvs_SolveResult r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CHECK_NEAR(Slvs_GetParamValue(radius.param[0]), 2.5);
    CheckCircleTangent(q, NewPointAt(center, XY), 2.5);

    Slvs_Entity side = Slvs_AddPoint2D(1, 6.5, 0, wp);
    Slvs_Vertical(2, center, wp, side);
    r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    CHECK_NEAR(NewPointAt(center, XY).x, 6.5);
    CheckCircleTangent(q, NewPointAt(center, XY), 2.5);
}

/* An arc, which is as good as its whole circle. */
static void CubicArcTangent(void) {
    Slvs_Entity nm, pt[4];
    Slvs_Entity wp = NewWorkplane(1, XY, &nm);
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Slvs_Entity center = Slvs_AddPoint2D(2, 5, 7, wp);
    Slvs_Entity start = Slvs_AddPoint2D(2, 2.5, 7, wp), end = Slvs_AddPoint2D(2, 7.5, 7, wp);
    Slvs_Entity arc = Slvs_AddArc(2, nm, center, start, end, wp);
    Slvs_Constraint c = Slvs_Tangent(2, cubic, arc, wp);
    CHECK(c.type == SLVS_C_CUBIC_CIRCLE_TANGENT);

    Vec q[4];
    ArchIn(XY, ARCH, q);
    Slvs_SolveResult r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    Vec at = NewPointAt(center, XY);
    CheckCircleTangent(q, at, Distance(NewPointAt(start, XY), at));
}

/* A cubic, free to move and bend, made tangent to another; then with one end
 * held elsewhere, so that they must touch somewhere else. */
static void CubicCubicTangentWorkplane(void) {
    Slvs_Entity wp = Slvs_AddBase2D(1), pt[4], ptb[4];
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Slvs_Entity over = NewCubicIn(2, wp, OVER_ARCH, ptb);
    Slvs_Constraint c = Slvs_Tangent(2, cubic, over, wp);
    CHECK(c.type == SLVS_C_CUBIC_CUBIC_TANGENT);

    Vec q[4], qb[4];
    ArchIn(XY, ARCH, q);
    Slvs_SolveResult r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    NewCubicNow(ptb, XY, qb);
    CheckCubicsTangent(q, qb);

    Slvs_Entity to = Slvs_AddPoint2D(1, 2, 7.5, wp);
    Slvs_Coincident(2, ptb[0], to, wp);
    r = Slvs_SolveSketch(2, NULL);
    CHECK(r.result == SLVS_RESULT_OKAY);
    NewCubicNow(ptb, XY, qb);
    CHECK_NEAR(Distance(qb[0], V(2, 7.5, 0)), 0);
    CheckCubicsTangent(q, qb);
}

/* Through Slvs_Solve(), in 3d, with its three parameters. */
static void CubicCubicTangentOld(void) {
    NewSystem(1, 1);
    Slvs_hEntity pt[4], ptb[4];
    Slvs_hEntity cubic = OldCubic3d(1, TWISTED, pt);
    const Vec over[4] = { { 1, 7, 0 }, { 4, 3.3, 1 }, { 6, 3.3, -1 }, { 9, 7, 0.5 } };
    Slvs_hEntity other = OldCubic3d(2, over, ptb);
    Constrain(2, SLVS_C_CUBIC_CUBIC_TANGENT, SLVS_FREE_IN_3D, 0, 0, cubic, other);

    Slvs_Solve(&sys, 2);
    CHECK(sys.result == SLVS_RESULT_OKAY);
    Vec qb[4];
    int i;
    for(i = 0; i < 4; i++) qb[i] = OldPointAt(ptb[i], XY);
    CheckCubicsTangent(TWISTED, qb);
}

/* Each of the four, with all of its parameters, solved twice over: the
 * second solve has the same freedom as the first, so none of them was left
 * out of it. This passes before their equations come, too. */
static void ParamsOnSecondSolveNew(void) {
    Slvs_Entity nm, pt[4], ptb[4];
    Slvs_Entity wp = NewWorkplane(1, XY, &nm);
    Slvs_Entity cubic = NewCubicIn(1, wp, ARCH, pt);
    Slvs_Entity a = Slvs_AddPoint3D(2, 2, 4.2, 0.3), b = Slvs_AddPoint3D(2, 8, 4.4, -0.2);
    Slvs_Tangent(2, cubic, Slvs_AddLine3D(2, a, b), SLVS_E_FREE_IN_3D);
    Slvs_Entity c = Slvs_AddPoint3D(2, 4.5, 2, 0.1), d = Slvs_AddPoint3D(2, 5.5, 6, -0.1);
    Slvs_Perpendicular(2, cubic, Slvs_AddLine3D(2, c, d), SLVS_E_FREE_IN_3D, 0);
    Slvs_Entity center = Slvs_AddPoint2D(2, 5, 7, wp);
    Slvs_Entity circle = Slvs_AddCircle(2, nm, center, Slvs_AddDistance(2, 2.5, wp), wp);
    Slvs_Diameter(2, circle, 5);
    Slvs_Tangent(2, cubic, circle, wp);
    Slvs_Tangent(2, cubic, NewCubicIn(2, wp, OVER_ARCH, ptb), wp);

    Slvs_SolveResult first = Slvs_SolveSketch(2, NULL);
    Slvs_SolveResult second = Slvs_SolveSketch(2, NULL);
    CHECK(first.result == SLVS_RESULT_OKAY);
    CHECK(second.result == SLVS_RESULT_OKAY);
    CHECK(first.dof == second.dof);
}

/*-----------------------------------------------------------------------------
 * Which to run, and running them.
 *---------------------------------------------------------------------------*/
typedef struct {
    const char *name;
    void      (*run)(void);
    /* Of a constraint whose equations are still to come, so that it can't
     * pass yet. */
    int         pending;
} Test;

static const Test TESTS[] = {
    { "pt_on_cubic_workplane_old",        PtOnCubicWorkplaneOld,      0 },
    { "pt_on_cubic_3d_old",               PtOnCubic3dOld,             0 },
    { "pt_on_cubic_past_end_old",         PtOnCubicPastEndOld,        0 },
    { "params_written_back_old",          ParamsWrittenBackOld,       0 },
    { "other_group_old",                  OtherGroupOld,              0 },
    { "pt_on_cubic_workplane_new",        PtOnCubicWorkplaneNew,      0 },
    { "pt_on_cubic_repeated_new",         PtOnCubicRepeatedNew,       0 },
    { "pt_on_cubic_before_start_new",     PtOnCubicBeforeStartNew,    0 },
    { "pt_on_cubic_3d_new",               PtOnCubic3dNew,             0 },
    { "pt_on_line_repeated_new",          PtOnLineRepeatedNew,        0 },
    { "add_after_solve_new",              AddAfterSolveNew,           0 },
    { "helpers_pick_types",               HelpersPickTypes,           0 },
    { "params_on_second_solve_new",       ParamsOnSecondSolveNew,     0 },
    { "cubic_line_tangent_at_workplane",  CubicLineTangentAtWorkplane, 1 },
    { "cubic_line_tangent_at_3d",         CubicLineTangentAt3d,       1 },
    { "cubic_line_tangent_at_old",        CubicLineTangentAtOld,      1 },
    { "cubic_line_normal_workplane",      CubicLineNormalWorkplane,   1 },
    { "cubic_line_normal_old",            CubicLineNormalOld,         1 },
    { "cubic_circle_tangent",             CubicCircleTangent,         1 },
    { "cubic_arc_tangent",                CubicArcTangent,            1 },
    { "cubic_cubic_tangent_workplane",    CubicCubicTangentWorkplane, 1 },
    { "cubic_cubic_tangent_old",          CubicCubicTangentOld,       1 },
};

/* With no arguments, the tests that should pass; with --pending, the others;
 * with --all, all; or else those named. */
static int Selected(const Test *t, int argc, char **argv) {
    int i;
    if(argc < 2) return !t->pending;
    for(i = 1; i < argc; i++) {
        if(!strcmp(argv[i], "--all")) return 1;
        if(!strcmp(argv[i], "--pending") && t->pending) return 1;
        if(!strcmp(argv[i], t->name)) return 1;
    }
    return 0;
}

int main(int argc, char **argv) {
    int ran = 0, failedTests = 0;
    size_t i;
    for(i = 0; i < sizeof(TESTS)/sizeof(TESTS[0]); i++) {
        const Test *t = &TESTS[i];
        if(!Selected(t, argc, argv)) continue;
        printf("%s%s\n", t->name, t->pending ? " (pending)" : "");
        fflush(stdout);
        failures = 0;
        Slvs_ClearSketch();
        t->run();
        Slvs_ClearSketch();
        ran++;
        if(failures) {
            printf("    FAILED\n");
            failedTests++;
        }
    }
    if(ran == 0) {
        printf("No tests matched\n");
        return 1;
    }
    if(failedTests) {
        printf("FAILED %d of %d tests\n", failedTests, ran);
        return 1;
    }
    printf("Success! %d tests\n", ran);
    return 0;
}
