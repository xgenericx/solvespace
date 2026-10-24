#include <chrono>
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
}
