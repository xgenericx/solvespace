#include <chrono>
#include <random>
#include "solvespace.h"

#include "harness.h"

static std::string ReadAll(const Platform::Path &path) {
    std::string s;
    if(!ReadFile(path, &s)) return "";
    return s;
}

// The view of a fixture exported as it was when these were written, so the
// export's clean up of its lines, and its assembling of them into loops, can
// be changed without what comes out changing.
static bool ExportedAsBefore(Test::Helper *helper, const char *file, const char *name) {
    Platform::Path out = helper->GetAssetPath(file, name, "out"),
                   ref = helper->GetAssetPath(file, name);
    SS.ExportViewOrWireframeTo(out, /*exportWireframe=*/false);
    SS.exportMode = false;
    std::string made = ReadAll(out), was = ReadAll(ref);
    if(made.empty() || made != was) {
        fprintf(stderr, "  %s differs from %s\n", out.raw.c_str(), ref.raw.c_str());
        return false;
    }
    RemoveFile(out);
    return true;
}

// Those exports with each of the ways of showing what's hidden, and with the
// curves as pieces of line, so the clean up has lines to look at.
static bool ViewsAsBefore(Test::Helper *helper, const char *file, const char *stem) {
    const bool pwl = SS.exportPwlCurves;
    const GraphicsWindow::DrawOccludedAs occluded = SS.GW.drawOccludedAs;
    bool same = true;
    SS.exportPwlCurves = false;
    SS.GW.drawOccludedAs = GraphicsWindow::DrawOccludedAs::INVISIBLE;
    same = ExportedAsBefore(helper, file, (std::string(stem) + ".svg").c_str()) && same;
    SS.exportPwlCurves = true;
    SS.GW.drawOccludedAs = GraphicsWindow::DrawOccludedAs::STIPPLED;
    same = ExportedAsBefore(helper, file, (std::string(stem) + "-pwl.dxf").c_str()) && same;
    SS.exportPwlCurves = pwl;
    SS.GW.drawOccludedAs = occluded;
    return same;
}

TEST_CASE(solid_views_unchanged) {
    bool same = true;
    CHECK_LOAD("../../group/boolean_tangent_fillet/normal.slvs");
    same = ViewsAsBefore(helper, __FILE__, "fillet") && same;
    CHECK_LOAD("../../group/boolean_coplanar_union/normal.slvs");
    same = ViewsAsBefore(helper, __FILE__, "union") && same;
    CHECK_LOAD("../../group/translate_asy/normal.slvs");
    same = ViewsAsBefore(helper, __FILE__, "translate") && same;
    CHECK_TRUE(same);
}

TEST_CASE(sketch_views_unchanged) {
    bool same = true;
    CHECK_LOAD("../../request/ttf_text/normal.slvs");
    same = ViewsAsBefore(helper, __FILE__, "text") && same;
    CHECK_LOAD("../../request/arc_of_circle/normal.slvs");
    same = ViewsAsBefore(helper, __FILE__, "arc") && same;
    // With the cutter's radius made up for, which assembles the lines into
    // loops first.
    CHECK_LOAD("../contour_area/normal.slvs");
    const double offset = SS.exportOffset;
    SS.exportOffset = 0.5;
    same = ViewsAsBefore(helper, __FILE__, "contour-offset") && same;
    SS.exportOffset = offset;
    CHECK_TRUE(same);
}

// The user's own file, if given, exported as its view: how long that takes,
// with its curves exact, and as pieces of line. The output goes where
// EXPORT_TIMING_DIR says, or next to this test.
TEST_CASE(export_timing_given) {
    const char *file = getenv("EXPORT_TIMING_FILE");
    if(!file) return;
    CHECK_TRUE(SS.LoadFromFile(Platform::Path::From(file)));
    SS.AfterNewFile();
    const char *dir = getenv("EXPORT_TIMING_DIR");
    auto outPath = [&](const std::string &name) {
        return dir ? Platform::Path::From(dir).Join(name)
                   : helper->GetAssetPath(__FILE__, name, "out");
    };
    const bool pwl = SS.exportPwlCurves;
    for(bool asPwl : { false, true }) {
        for(std::string name : { "timing.dxf", "timing.svg" }) {
            if(asPwl) name.insert(name.rfind('.'), "-pwl");
            SS.exportPwlCurves = asPwl;
            auto t = std::chrono::steady_clock::now();
            SS.ExportViewOrWireframeTo(outPath(name), /*exportWireframe=*/false);
            double ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t).count();
            SS.exportMode = false;
            fprintf(stderr, "%s, %s: %.0f ms, %d bytes\n", name.c_str(),
                    asPwl ? "as pieces of line" : "curves exact", ms,
                    (int)ReadAll(outPath(name)).size());
        }
    }
    SS.exportPwlCurves = pwl;

    // And its lines assembled into contours, as for the cutter's radius:
    // finding each next line where it is, and looking through all of them.
    SEdgeList sel = {}, all = {};
    auto t = std::chrono::steady_clock::now();
    for(Entity &e : SK.entity) {
        if(e.IsVisible()) e.GenerateEdges(&sel);
    }
    fprintf(stderr, "its lines made in %.0f ms\n", std::chrono::duration<double, std::milli>(
                                                     std::chrono::steady_clock::now() - t).count());
    for(const SEdge &e : sel.l) all.AddEdge(e.a, e.b, e.auxA, e.auxB);
    SPolygon sp = {}, spAll = {};
    t = std::chrono::steady_clock::now();
    sel.AssemblePolygon(&sp, NULL);
    double ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t).count();
    t = std::chrono::steady_clock::now();
    for(int i = 0; i < all.l.n; i++) {
        if(all.l[i].tag) continue;
        all.l[i].tag = 1;
        spAll.AddEmptyContour();
        all.AssembleContour(all.l[i].a, all.l[i].b, spAll.l.Last(), NULL, false, i + 1);
    }
    double msAll = std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t).count();
    bool same = (sp.l.n == spAll.l.n);
    for(int i = 0; same && i < sp.l.n; i++) {
        same = (sp.l[i].l.n == spAll.l[i].l.n);
        for(int j = 0; same && j < sp.l[i].l.n; j++) {
            same = sp.l[i].l[j].p.EqualsExactly(spAll.l[i].l[j].p);
        }
    }
    fprintf(stderr, "%d lines into %d contours: %.0f ms, looking through all %.0f ms\n",
            sel.l.n, sp.l.n, ms, msAll);
    sp.Clear();
    spAll.Clear();
    sel.Clear();
    all.Clear();
    CHECK_TRUE(same);
}

// The clean up as it was, comparing each segment with every later one; but
// finding the segments again after adding one, which may move the list.
static void CleanUpComparingAll(SEdgeList *sel) {
    sel->l.ClearTags();
    for(int i = 0; i < sel->l.n; ++i) {
        SEdge *sei = &sel->l[i];
        hStyle hsi = { (uint32_t)sei->auxA };
        int zi = Style::Get(hsi)->zIndex;
        if(sei->tag != 0) continue;

        Vector ai = sei->a;
        ai.z = 0.0;
        Vector bi = sei->b;
        bi.z = 0.0;
        Vector di = bi.Minus(ai);
        if(fabs(di.x) < LENGTH_EPS && fabs(di.y) < LENGTH_EPS) {
            sei->tag = 1;
            continue;
        }

        for(int j = i + 1; j < sel->l.n; ++j) {
            SEdge *sej = &sel->l[j];
            if(sej->tag != 0) continue;

            bool swapped = false;
            Vector *pAj = &sej->a;
            Vector *pBj = &sej->b;

            Vector aj = sej->a;
            aj.z = 0.0;
            Vector bj = sej->b;
            bj.z = 0.0;
            Vector dj = bj.Minus(aj);
            if(fabs(dj.x) < LENGTH_EPS && fabs(dj.y) < LENGTH_EPS) {
                sej->tag = 1;
                continue;
            }

            const double eps = 1e-6;
            if(aj.DistanceToLine(ai, di) > eps) continue;
            if(bj.DistanceToLine(ai, di) > eps) continue;

            double ta = aj.Minus(ai).Dot(di) / di.Dot(di);
            double tb = bj.Minus(ai).Dot(di) / di.Dot(di);
            if(ta > tb) {
                std::swap(pAj, pBj);
                std::swap(ta, tb);
                swapped = true;
            }

            hStyle hsj = { (uint32_t)sej->auxA };
            int zj = Style::Get(hsj)->zIndex;

            bool canRemoveI = sej->auxA == sei->auxA || zi < zj;
            bool canRemoveJ = sej->auxA == sei->auxA || zj < zi;

            if(canRemoveJ) {
                if(ta > 0.0 - eps && tb < 1.0 + eps) {
                    sej->tag = 1;
                    continue;
                }
                bool aInside = ta > 0.0 - eps && ta < 1.0 + eps;
                if(tb > 1.0 - eps && aInside) {
                    *pAj = sei->b;
                    continue;
                }
                bool bInside = tb > 0.0 - eps && tb < 1.0 + eps;
                if(ta < 0.0 - eps && bInside) {
                    *pBj = sei->a;
                    continue;
                }
                if(ta < 0.0 - eps && tb > 1.0 + eps) {
                    sel->AddEdge(sei->b, *pBj, sej->auxA, sej->auxB);
                    sei = &sel->l[i];
                    sej = &sel->l[j];
                    pBj = swapped ? &sej->a : &sej->b;
                    *pBj = sei->a;
                    continue;
                }
            }

            if(canRemoveI) {
                if(ta < 0.0 + eps && tb > 1.0 - eps) {
                    sei->tag = 1;
                    break;
                }
                bool aInside = ta > 0.0 + eps && ta < 1.0 - eps;
                if(tb > 1.0 - eps && aInside) {
                    sei->b = *pAj;
                    i--;
                    break;
                }
                bool bInside = tb > 0.0 + eps && tb < 1.0 - eps;
                if(ta < 0.0 + eps && bInside) {
                    sei->a = *pBj;
                    i--;
                    break;
                }
                if(ta > 0.0 + eps && tb < 1.0 - eps) {
                    sel->AddEdge(*pBj, sei->b, sei->auxA, sei->auxB);
                    sei = &sel->l[i];
                    sej = &sel->l[j];
                    pAj = swapped ? &sej->b : &sej->a;
                    sei->b = *pAj;
                    i--;
                    break;
                }
            }
        }
    }
    sel->l.RemoveTagged();
}

static bool SameEdges(const SEdgeList &a, const SEdgeList &b) {
    if(a.l.n != b.l.n) return false;
    for(int i = 0; i < a.l.n; i++) {
        const SEdge &ea = a.l[i], &eb = b.l[i];
        if(!ea.a.EqualsExactly(eb.a) || !ea.b.EqualsExactly(eb.b) ||
           ea.auxA != eb.auxA || ea.auxB != eb.auxB) {
            return false;
        }
    }
    return true;
}

// Segments in many styles along a few lines, overlapping, touching, and
// passing within the tolerances of each other, some of no length and some
// long; and the clean up gives what comparing all of them did.
TEST_CASE(clean_up_as_comparing_all) {
    CHECK_LOAD("../contour_area/normal.slvs");
    std::mt19937 rng(42);
    auto uniform = [&](double lo, double hi) {
        return lo + (hi - lo) * (double)(rng() % 1000000) / 1000000.0;
    };
    const uint32_t styles[] = { Style::ACTIVE_GRP, Style::CONSTRUCTION,
                                Style::HIDDEN_EDGE, Style::OUTLINE };
    for(int round = 0; round < 40; round++) {
        SEdgeList sel = {}, ref = {};
        int lines = 1 + (int)(rng() % 6);
        int count = 20 + (int)(rng() % 400);
        for(int k = 0; k < count; k++) {
            // Along one of the lines, at a whole or half number, or near one.
            int line = (int)(rng() % lines);
            Vector o = Vector::From(line * 3.0, line * -2.0, 0),
                   d = Vector::From(cos(line * 0.7), sin(line * 0.7), 0);
            double t0 = (double)(rng() % 40) / 2, t1 = (double)(rng() % 40) / 2;
            if(rng() % 4 == 0) t1 = t0 + uniform(-3e-6, 3e-6);
            if(rng() % 3 == 0) t0 += uniform(-2e-6, 2e-6);
            if(rng() % 10 == 0) t1 = t0 + uniform(50, 500);
            Vector off = d.Cross(Vector::From(0, 0, 1)).ScaledBy(uniform(-2e-6, 2e-6));
            Vector a = o.Plus(d.ScaledBy(t0)).Plus(off),
                   b = o.Plus(d.ScaledBy(t1)).Plus((rng() % 2) ? off : Vector::From(0, 0, 0));
            a.z = uniform(-1, 1);
            sel.AddEdge(a, b, (int)styles[rng() % 4], k);
        }
        for(const SEdge &e : sel.l) ref.AddEdge(e.a, e.b, e.auxA, e.auxB);
        SolveSpaceUI::CleanUpEdgesForExport(&sel);
        CleanUpComparingAll(&ref);
        bool same = SameEdges(sel, ref);
        if(!same) fprintf(stderr, "  round %d: %d edges left, where comparing all left %d\n", round, sel.l.n, ref.l.n);
        sel.Clear();
        ref.Clear();
        CHECK_TRUE(same);
    }
}
