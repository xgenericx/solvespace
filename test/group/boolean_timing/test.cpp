#include <chrono>
#if defined(_OPENMP)
#include <omp.h>
#endif
#include "solvespace.h"

#include "harness.h"

// Booleans of shells with many faces: a plate with a grid of holes, less a
// grid of pins that cut across the edges of its holes; and that plate with
// rods through it, across its holes. Made straight from curves, without
// a sketch. With BOOLEAN_TIMING_K, that many holes each way, how long each
// takes, and a fingerprint of what it makes: the same before and after a
// change that should only make it quicker.

namespace {

void Circle(SBezierList *sbl, Vector c, double r,
            Vector u = Vector::From(1, 0, 0), Vector v = Vector::From(0, 1, 0)) {
    for(int i = 0; i < 4; i++) {
        double a0 = i * PI / 2, a1 = (i + 1) * PI / 2;
        Vector p0 = c.Plus(u.ScaledBy(r * cos(a0))).Plus(v.ScaledBy(r * sin(a0))),
               p2 = c.Plus(u.ScaledBy(r * cos(a1))).Plus(v.ScaledBy(r * sin(a1))),
               t0 = u.ScaledBy(-sin(a0)).Plus(v.ScaledBy(cos(a0))),
               t2 = u.ScaledBy(-sin(a1)).Plus(v.ScaledBy(cos(a1)));
        Vector p1 = Vector::AtIntersectionOfLines(p0, p0.Plus(t0), p2, p2.Plus(t2), NULL);
        SBezier sb = SBezier::From(p0, p1, p2);
        sb.weight[1] = cos(PI / 4);
        sbl->l.Add(&sb);
    }
}

void Line(SBezierList *sbl, Vector a, Vector b) {
    SBezier sb = SBezier::From(a, b);
    sbl->l.Add(&sb);
}

// Each loop set of the curves, extruded from t0 to t1, into the shell.
void Extrude(SBezierList *sbl, Vector t0, Vector t1, SShell *sh) {
    SPolygon poly = {};
    SBezierLoopSetSet sblss = {};
    bool allClosed, allCoplanar;
    SEdge errorAt = {};
    Vector notCoplanarAt = {};
    sblss.FindOuterFacesFrom(sbl, &poly, NULL, SS.ChordTolMm(), &allClosed, &errorAt,
                             &allCoplanar, &notCoplanarAt, NULL);
    for(SBezierLoopSet &sbls : sblss.l) {
        sh->MakeFromExtrusionOf(&sbls, t0, t1, RgbaColor::From(100, 100, 100));
    }
    sblss.Clear();
    poly.Clear();
    sbl->Clear();
}

// A square of k by k holes, at pitch p, radius r.
void Plate(int k, double p, double r, SShell *sh) {
    SBezierList sbl = {};
    double w = k * p;
    Line(&sbl, Vector::From(0, 0, 0), Vector::From(w, 0, 0));
    Line(&sbl, Vector::From(w, 0, 0), Vector::From(w, w, 0));
    Line(&sbl, Vector::From(w, w, 0), Vector::From(0, w, 0));
    Line(&sbl, Vector::From(0, w, 0), Vector::From(0, 0, 0));
    for(int i = 0; i < k; i++) {
        for(int j = 0; j < k; j++) {
            Circle(&sbl, Vector::From((i + 0.5) * p, (j + 0.5) * p, 0), r);
        }
    }
    Extrude(&sbl, Vector::From(0, 0, 0), Vector::From(0, 0, 4), sh);
}

// Pins, each across the edge of a hole: centred off it by more than the
// difference of their radii, and less than their sum.
void Pins(int k, double p, double r, SShell *sh) {
    SBezierList sbl = {};
    for(int i = 0; i < k; i++) {
        for(int j = 0; j < k; j++) {
            Circle(&sbl, Vector::From((i + 0.5) * p + 0.9 * r, (j + 0.5) * p + 0.3 * r, 0),
                   0.6 * r);
        }
    }
    Extrude(&sbl, Vector::From(0, 0, -1), Vector::From(0, 0, 2.5), sh);
}

// Rods along x, through the plate's thickness and across its holes, off
// their centres: perpendicular cylinders, with curves of intersection that
// have no exact form.
void Rods(int k, double p, SShell *sh) {
    double w = k * p;
    SBezierList sbl = {};
    for(int j = 0; j < k; j++) {
        Circle(&sbl, Vector::From(-1, (j + 0.5) * p + 1, 2.1), 1.2,
               Vector::From(0, 1, 0), Vector::From(0, 0, 1));
    }
    Extrude(&sbl, Vector::From(0, 0, 0), Vector::From(w + 2, 0, 0), sh);
}

struct Made {
    double ms, triangulatedMs;
    bool failed;
    int surfaces, curves, triangles;
    double volume;
    uint64_t print;
};

Made Combine(SShell *a, SShell *b, SSurface::CombineAs how) {
    Made made = {};
    SShell r = {};
    auto t = std::chrono::steady_clock::now();
    r.MakeFromBoolean(a, b, how);
    made.ms = std::chrono::duration<double, std::milli>(
                  std::chrono::steady_clock::now() - t).count();
    SMesh m = {};
    t = std::chrono::steady_clock::now();
    r.TriangulateInto(&m);
    made.triangulatedMs = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t).count();
    made.failed = r.booleanFailed;
    made.surfaces = r.surface.n;
    made.curves = r.curve.n;
    made.triangles = m.l.n;
    made.volume = m.CalculateVolume();
    uint64_t print = 1469598103934665603ULL;
    auto mix = [&](double d) {
        int64_t q = (int64_t)llround(d * 1e6);
        print = (print ^ (uint64_t)q) * 1099511628211ULL;
    };
    for(const STriangle &tr : m.l) {
        for(const Vector &v : { tr.a, tr.b, tr.c }) {
            mix(v.x); mix(v.y); mix(v.z);
        }
    }
    made.print = print;
    m.Clear();
    r.Clear();
    return made;
}

int Holes() {
    const char *many = getenv("BOOLEAN_TIMING_K");
    return many ? atoi(many) : 3;
}

void Report(const char *what, int k, const Made &m) {
    if(!getenv("BOOLEAN_TIMING_K")) return;
    fprintf(stderr, "%s k=%d: %.1f ms, triangulated in %.1f ms, failed %d, %d surfaces, "
            "%d curves, %d triangles, volume %.6f, print %016llx\n", what, k, m.ms,
            m.triangulatedMs, m.failed, m.surfaces, m.curves, m.triangles, m.volume,
            (unsigned long long)m.print);
}

} // namespace

TEST_CASE(plate_less_pins) {
    SS.chordTolCalculated = 0.02;
    int k = Holes();
    double p = 10, r = 3;
    SShell plate = {}, pins = {};
    Plate(k, p, r, &plate);
    Pins(k, p, r, &pins);
    Made m = Combine(&plate, &pins, SSurface::CombineAs::DIFFERENCE);
    Report("plate less pins", k, m);
    CHECK_FALSE(m.failed);
    // What the pins take is all within the plate's thickness, of their
    // own area outside the holes.
    double plain = k * p * k * p * 4 - k * k * PI * r * r * 4;
    CHECK_TRUE(m.volume < plain && m.volume > plain - k * k * PI * 0.36 * r * r * 4);
    plate.Clear();
    pins.Clear();
}

TEST_CASE(plate_with_rods) {
    SS.chordTolCalculated = 0.02;
    int k = Holes();
    double p = 10, r = 3;
    SShell plate = {}, rods = {};
    Plate(k, p, r, &plate);
    Rods(k, p, &rods);
    Made m = Combine(&plate, &rods, SSurface::CombineAs::UNION);
    Report("plate with rods", k, m);
    CHECK_FALSE(m.failed);
    CHECK_TRUE(m.volume > k * p * k * p * 4 - k * k * PI * r * r * 4);
    plate.Clear();
    rods.Clear();
}

// Made by as many threads as there are, as by one, and again: the same, to the
// last triangle; the curves of intersection, of each surface found at once,
// added in the order they'd be found one by one.
TEST_CASE(same_made_by_any_number_of_threads) {
    SS.chordTolCalculated = 0.02;
    int k = 4;
    double p = 10, r = 3;
    SShell plate = {}, pins = {}, rods = {};
    Plate(k, p, r, &plate);
    Pins(k, p, r, &pins);
    Rods(k, p, &rods);
#if defined(_OPENMP)
    int most = omp_get_max_threads();
    std::vector<int> threads = { 1, 2, most, most };
#else
    std::vector<int> threads = { 1, 1 };
#endif
    std::vector<uint64_t> less, with;
    for(int n : threads) {
#if defined(_OPENMP)
        omp_set_num_threads(n);
#endif
        less.push_back(Combine(&plate, &pins, SSurface::CombineAs::DIFFERENCE).print);
        with.push_back(Combine(&plate, &rods, SSurface::CombineAs::UNION).print);
        Platform::FreeAllTemporary();
    }
#if defined(_OPENMP)
    omp_set_num_threads(most);
#endif
    for(size_t i = 1; i < threads.size(); i++) {
        CHECK_EQ_STR(ssprintf("%016llx", (unsigned long long)less[i]), ssprintf("%016llx", (unsigned long long)less[0]));
        CHECK_EQ_STR(ssprintf("%016llx", (unsigned long long)with[i]), ssprintf("%016llx", (unsigned long long)with[0]));
    }
    plate.Clear();
    pins.Clear();
    rods.Clear();
}
