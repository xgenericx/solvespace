#include <random>
#include "solvespace.h"

#include "harness.h"

// Assembling as it was, looking through every edge for the next.
static bool AssembleLookingAtAll(const SEdgeList &el, SPolygon *dest, SEdge *errorAt,
                                 bool keepDir) {
    dest->Clear();
    bool allClosed = true;
    for(int i = 0; i < el.l.n; i++) {
        if(el.l[i].tag) continue;
        const_cast<SEdge *>(&el.l[i])->tag = 1;
        dest->AddEmptyContour();
        if(!el.AssembleContour(el.l[i].a, el.l[i].b, dest->l.Last(), errorAt, keepDir,
                               i + 1)) {
            allClosed = false;
        }
    }
    return allClosed;
}

static bool SamePolygon(const SPolygon &a, const SPolygon &b) {
    if(a.l.n != b.l.n) return false;
    for(int i = 0; i < a.l.n; i++) {
        const SContour &ca = a.l[i], &cb = b.l[i];
        if(ca.l.n != cb.l.n) return false;
        for(int j = 0; j < ca.l.n; j++) {
            if(!ca.l[j].p.EqualsExactly(cb.l[j].p)) return false;
        }
    }
    return true;
}

// Edges between points of a grid as fine as the cells they're filed in, so
// many fall on a cell's edge, each moved by up to about the tolerance; some
// backwards, some twice, some of no length, and some tagged already. However
// they're assembled, it's into what looking at every edge made.
TEST_CASE(assembled_as_looking_at_all) {
    std::mt19937 rng(7);
    auto jitter = [&]() { return (double)((int)(rng() % 2001) - 1000) * 1.2e-9; };
    for(int round = 0; round < 60; round++) {
        const int side = 3 + (int)(rng() % 6);
        std::vector<Vector> pts;
        for(int x = 0; x < side; x++) {
            for(int y = 0; y < side; y++) {
                pts.push_back(Vector::From(x * 1e-3, y * 1e-3, (rng() % 5 == 0) ? 1e-3 : 0));
            }
        }
        SEdgeList el = {}, ref = {};
        // Walks from point to neighbouring point, some of them coming back
        // to where they started.
        int edges = 64 + (int)(rng() % 400);
        int at = (int)(rng() % pts.size()), from = at;
        for(int k = 0; k < edges; k++) {
            int next;
            if(rng() % 6 == 0) {
                next = from;
            } else {
                int x = at / side + (int)(rng() % 3) - 1, y = at % side + (int)(rng() % 3) - 1;
                x = max(0, min(side - 1, x));
                y = max(0, min(side - 1, y));
                next = x * side + y;
            }
            Vector a = pts[at].Plus(Vector::From(jitter(), jitter(), jitter())),
                   b = pts[next].Plus(Vector::From(jitter(), jitter(), jitter()));
            int tag = (rng() % 20 == 0) ? 1 : 0;
            if(rng() % 4 == 0) {
                el.AddEdge(b, a, 0, 0, tag);
            } else {
                el.AddEdge(a, b, 0, 0, tag);
            }
            if(rng() % 10 == 0) el.AddEdge(a, b);
            if(next == from || rng() % 8 == 0) {
                at = from = (int)(rng() % pts.size());
            } else {
                at = next;
            }
        }
        for(const SEdge &e : el.l) ref.AddEdge(e.a, e.b, e.auxA, e.auxB, e.tag);
        bool keepDir = (round % 2 == 0);
        SPolygon got = {}, want = {};
        SEdge errGot = {}, errWant = {};
        bool closedGot = el.AssemblePolygon(&got, &errGot, keepDir);
        bool closedWant = AssembleLookingAtAll(ref, &want, &errWant, keepDir);
        bool same = SamePolygon(got, want) && closedGot == closedWant &&
                    errGot.a.EqualsExactly(errWant.a) && errGot.b.EqualsExactly(errWant.b);
        for(int i = 0; i < el.l.n; i++) same = same && (el.l[i].tag == ref.l[i].tag);
        if(!same) {
            fprintf(stderr, "  round %d: %d contours, where looking at all made %d\n", round,
                    got.l.n, want.l.n);
        }
        got.Clear();
        want.Clear();
        el.Clear();
        ref.Clear();
        CHECK_TRUE(same);
    }
}

// Assembling curves into loops as it was, one loop at a time, each found by
// looking through every curve left.
static SBezierLoopSet LoopsLookingAtAll(SBezierList *sbl, SPolygon *poly, bool *allClosed,
                                        SEdge *errorAt, SBezierLoopSet *open) {
    SBezierLoopSet ret = {};
    *allClosed = true;
    while(!sbl->l.IsEmpty()) {
        bool thisClosed;
        SBezierLoop loop = SBezierLoop::FromCurves(sbl, &thisClosed, errorAt);
        if(!thisClosed) {
            *allClosed = false;
            open->l.Add(&loop);
        } else {
            ret.l.Add(&loop);
            poly->AddEmptyContour();
            loop.MakePwlInto(poly->l.Last(), 0.01);
        }
    }
    return ret;
}

static bool SameLoops(const SBezierLoopSet &a, const SBezierLoopSet &b) {
    if(a.l.n != b.l.n) return false;
    for(int i = 0; i < a.l.n; i++) {
        const SBezierLoop &la = a.l[i], &lb = b.l[i];
        if(la.l.n != lb.l.n) return false;
        for(int j = 0; j < la.l.n; j++) {
            const SBezier &ca = la.l[j], &cb = lb.l[j];
            if(ca.deg != cb.deg || ca.auxA != cb.auxA) return false;
            for(int k = 0; k <= ca.deg; k++) {
                if(!ca.ctrl[k].EqualsExactly(cb.ctrl[k])) return false;
            }
        }
    }
    return true;
}

// Lines and cubics between points of that grid, in two styles; however
// they're put into loops, it's into the loops that looking at every curve
// made, with the same ones left open.
TEST_CASE(loops_as_looking_at_all) {
    std::mt19937 rng(11);
    auto jitter = [&]() { return (double)((int)(rng() % 2001) - 1000) * 1.2e-9; };
    for(int round = 0; round < 40; round++) {
        const int side = 3 + (int)(rng() % 5);
        auto point = [&](int i) {
            return Vector::From((i / side) * 1e-3 + jitter(), (i % side) * 1e-3 + jitter(),
                                jitter());
        };
        SBezierList sbl = {}, ref = {};
        int curves = 64 + (int)(rng() % 300);
        int at = (int)(rng() % (side * side)), from = at;
        for(int k = 0; k < curves; k++) {
            int x = at / side + (int)(rng() % 3) - 1, y = at % side + (int)(rng() % 3) - 1;
            x = max(0, min(side - 1, x));
            y = max(0, min(side - 1, y));
            int next = (rng() % 5 == 0) ? from : x * side + y;
            Vector a = point(at), b = point(next);
            // Some that come back to where they start, which finish where
            // the loop is as well as starting there.
            if(rng() % 10 == 0) b = a;
            SBezier sb = (rng() % 3 == 0 || b.Equals(a))
                ? SBezier::From(a, a.Plus(Vector::From(3e-4, 0, 0)),
                                b.Plus(Vector::From(0, 3e-4, 0)), b)
                : SBezier::From(a, b);
            if(rng() % 3 == 0) sb.Reverse();
            sb.auxA = (rng() % 6 == 0) ? 2 : 1;
            sbl.l.Add(&sb);
            if(next == from || rng() % 7 == 0) {
                at = from = (int)(rng() % (side * side));
            } else {
                at = next;
            }
        }
        for(const SBezier &sb : sbl.l) ref.l.Add(&sb);
        SPolygon poly = {}, polyRef = {};
        SBezierLoopSet open = {}, openRef = {};
        bool closed, closedRef;
        SEdge err = {}, errRef = {};
        SBezierLoopSet got = SBezierLoopSet::From(&sbl, &poly, 0.01, &closed, &err, &open);
        SBezierLoopSet want = LoopsLookingAtAll(&ref, &polyRef, &closedRef, &errRef, &openRef);
        bool same = SameLoops(got, want) && SameLoops(open, openRef) && closed == closedRef &&
                    err.a.EqualsExactly(errRef.a) && err.b.EqualsExactly(errRef.b) &&
                    sbl.l.IsEmpty() && SamePolygon(poly, polyRef);
        if(!same) {
            fprintf(stderr, "  round %d: %d loops and %d open, where looking at all made %d "
                            "and %d\n", round, got.l.n, open.l.n, want.l.n, openRef.l.n);
        }
        got.Clear();
        want.Clear();
        open.Clear();
        openRef.Clear();
        poly.Clear();
        polyRef.Clear();
        sbl.Clear();
        ref.Clear();
        CHECK_TRUE(same);
    }
}

// Contours of all sizes and shapes, inside and across each other, and points
// on their corners, their edges, level with them and far off: no point that
// a contour contains is passed over as one it couldn't, and the directions
// are fixed as testing every point against every contour did.
TEST_CASE(contour_extents_pass_over_only_what_is_outside) {
    std::mt19937 rng(5);
    auto coord = [&]() { return (double)((int)(rng() % 41) - 20) / 4; };
    for(int round = 0; round < 30; round++) {
        Vector n = (round % 3 == 0) ? Vector::From(0, 0, 1)
                                    : Vector::From(coord(), coord(), 1 + fabs(coord()));
        Vector u = n.Normal(0), v = n.Normal(1);
        SPolygon sp = {};
        sp.normal = n;
        std::vector<Vector> pts;
        int contours = 1 + (int)(rng() % 40);
        for(int c = 0; c < contours; c++) {
            sp.AddEmptyContour();
            int corners = (rng() % 8 == 0) ? (int)(rng() % 2) : 3 + (int)(rng() % 6);
            double cu = coord(), cv = coord(), r = 0.25 + fabs(coord());
            Vector first = {};
            for(int k = 0; k < corners; k++) {
                double a = 2 * PI * k / corners + (double)(rng() % 100) / 100;
                Vector p = u.ScaledBy(cu + r * cos(a)).Plus(v.ScaledBy(cv + r * sin(a)));
                if(rng() % 5 == 0) p = u.ScaledBy(coord()).Plus(v.ScaledBy(coord()));
                if(k == 0) first = p;
                sp.l.Last()->AddPoint(p);
                pts.push_back(p);
            }
            if(corners > 0) sp.l.Last()->AddPoint(first);
        }
        SContourExtents extents = {};
        extents.From(&sp, n);
        // The corners, the middles of edges, and points all round.
        std::vector<Vector> tries = pts;
        for(size_t k = 0; k + 1 < pts.size(); k++) {
            tries.push_back(pts[k].Plus(pts[k + 1]).ScaledBy(0.5));
        }
        for(int k = 0; k < 300; k++) {
            tries.push_back(u.ScaledBy(coord() * 1.5).Plus(v.ScaledBy(coord() * 1.5)));
        }
        bool sound = true;
        for(const Vector &p : tries) {
            for(int i = 0; i < sp.l.n; i++) {
                if(sp.l[i].ContainsPointProjdToNormal(n, p) && !extents.CouldContain(i, p)) {
                    sound = false;
                }
            }
        }
        // Directions fixed as before, on a copy.
        SPolygon ref = {};
        ref.normal = n;
        for(const SContour &sc : sp.l) {
            ref.AddEmptyContour();
            for(const SPoint &pt : sc.l) ref.l.Last()->AddPoint(pt.p);
        }
        ref.l.ClearTags();
        for(int i = 0; i < ref.l.n; i++) {
            SContour *sc = &ref.l[i];
            if(sc->l.n < 2) continue;
            Vector pt = sc->l[0].p.Plus(sc->l[1].p).ScaledBy(0.5);
            sc->timesEnclosed = 0;
            bool outer = true;
            for(int j = 0; j < ref.l.n; j++) {
                if(i == j) continue;
                if(ref.l[j].ContainsPointProjdToNormal(n, pt)) {
                    outer = !outer;
                    sc->timesEnclosed++;
                }
            }
            bool clockwise = sc->IsClockwiseProjdToNormal(n);
            if((clockwise && outer) || (!clockwise && !outer)) {
                sc->Reverse();
                sc->tag = 1;
            }
        }
        sp.FixContourDirections();
        bool same = SamePolygon(sp, ref);
        for(int i = 0; same && i < sp.l.n; i++) {
            same = sp.l[i].tag == ref.l[i].tag &&
                   (sp.l[i].l.n < 2 || sp.l[i].timesEnclosed == ref.l[i].timesEnclosed);
        }
        sp.Clear();
        ref.Clear();
        CHECK_TRUE(sound);
        CHECK_TRUE(same);
    }
}
