#include <chrono>
#include <functional>
#include "solvespace.h"
#if defined(WIN32)
#   include <windows.h>
#endif

#include "harness.h"

// Which constraints to remove to fix a group that's redundant, and which of
// its parameters are free: found from its Jacobian written once, and found by
// writing it all again for each, as before; the same, for groups as they are
// and with a constraint of each made twice. With FINDTOFIX_SWEEP set, for every
// group of every sketch the tests have, and how long each way took.

namespace {

struct Found {
    int                     how, dof;
    bool                    timeout;
    std::vector<uint32_t>   remove, free;
    double                  ms;

    bool Same(const Found &o) const {
        return how == o.how && dof == o.dof && timeout == o.timeout &&
               remove == o.remove && free == o.free;
    }
    std::string Said() const {
        std::string s = ssprintf("how %d dof %d timeout %d remove", how, dof, timeout);
        for(uint32_t v : remove) s += ssprintf(" %08x", v);
        s += " free";
        for(uint32_t v : free) s += ssprintf(" %08x", v);
        return s;
    }
};

struct Tally {
    int     groups = 0, redundant = 0, withFree = 0, different = 0;
    double  rebuildingMs = 0, onceMs = 0;
};

std::vector<double> ValuesNow() {
    std::vector<double> vals;
    for(const Param &p : SK.param) vals.push_back(p.val);
    return vals;
}

void PutValues(const std::vector<double> &vals) {
    size_t i = 0;
    for(Param &p : SK.param) p.val = vals[i++];
}

// Solved from the values given, and the group's check of its freedoms as it
// was, either way.
Found SolveAs(hGroup hg, bool rebuilding, const std::vector<double> &vals, bool dofCheckOk) {
    PutValues(vals);
    SK.GetGroup(hg)->dofCheckOk = dofCheckOk;
    if(getenv("FINDTOFIX_TRACE")) fprintf(stderr, "    solving %08x %s\n", hg.v, rebuilding ? "rebuilding" : "once");
    System::findingByRebuilding = rebuilding;
    auto t = std::chrono::steady_clock::now();
    SS.SolveGroup(hg, /*andFindFree=*/true);
    Found f = {};
    f.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
    System::findingByRebuilding = false;
    Group *g = SK.GetGroup(hg);
    f.how = (int)g->solved.how;
    f.dof = g->solved.dof;
    f.timeout = g->solved.timeout;
    for(hConstraint hc : g->solved.remove) f.remove.push_back(hc.v);
    for(const Param &p : SK.param) if(p.free) f.free.push_back(p.h.v);
    return f;
}

// Both ways, from the same place; and told if they differ.
bool SameBothWays(hGroup hg, Tally *tally, const std::string &what) {
    std::vector<double> vals = ValuesNow();
    bool dofCheckOk = SK.GetGroup(hg)->dofCheckOk;
    Found before = SolveAs(hg, /*rebuilding=*/true, vals, dofCheckOk);
    Found now = SolveAs(hg, /*rebuilding=*/false, vals, dofCheckOk);
    PutValues(vals);
    SK.GetGroup(hg)->dofCheckOk = dofCheckOk;
    if(getenv("FINDTOFIX_TRACE")) {
        fprintf(stderr, "    %s: %s\n", what.c_str(), before.Said().c_str());
    }
    tally->groups++;
    tally->redundant += !before.remove.empty();
    tally->withFree += !before.free.empty();
    tally->rebuildingMs += before.ms;
    tally->onceMs += now.ms;
    if(before.Same(now)) return true;
    tally->different++;
    fprintf(stderr, "  differs: %s\n    rebuilding: %s\n    once:       %s\n", what.c_str(),
            before.Said().c_str(), now.Said().c_str());
    return false;
}

// Each group as it is, and with each of a few of its constraints made twice:
// the first that isn't of points coincident, which isn't substituted, and the
// first that is, which is.
bool SameForEachGroup(Tally *tally, const std::string &file) {
    bool same = true;
    SS.timeoutRedundantConstr = 1000000;
    std::vector<hGroup> order;
    for(hGroup hg : SK.groupOrder) order.push_back(hg);
    for(hGroup hg : order) {
        if(hg == Group::HGROUP_REFERENCES) continue;
        Group *g = SK.group.FindByIdNoOops(hg);
        if(!g) continue;
        std::string what = ssprintf("%s group %08x", file.c_str(), hg.v);
        same = SameBothWays(hg, tally, what) && same;
        hConstraint twice[2] = {};
        for(const Constraint &c : SK.constraint) {
            if(c.group != hg || c.reference) continue;
            int k = (c.type == Constraint::Type::POINTS_COINCIDENT) ? 1 : 0;
            if(twice[k].v == 0) twice[k] = c.h;
        }
        for(hConstraint hc : twice) {
            if(hc.v == 0) continue;
            Constraint d = *SK.GetConstraint(hc);
            d.h = {};
            d.alias.clear();
            hConstraint hd = SK.constraint.AddAndAssignId(&d);
            // With the parameters of its own that some have, made with it.
            SS.GenerateAll(SolveSpaceUI::Generate::ALL);
            same = SameBothWays(hg, tally, what + ssprintf(" with %08x twice", hc.v)) && same;
            SK.constraint.RemoveById(hd);
            SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        }
    }
    return same;
}

class NullMenuItem : public Platform::MenuItem {
public:
    void SetAccelerator(Platform::KeyboardEvent accel) override {}
    void SetIndicator(Indicator type) override {}
    void SetEnabled(bool enabled) override {}
    void SetActive(bool active) override {}
};

hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

void Report(const char *what, const Tally &t) {
    fprintf(stderr, "%s: %d solves, %d redundant, %d with free parameters, %d differ; "
            "%.1f ms rebuilding, %.1f ms once\n", what, t.groups, t.redundant, t.withFree,
            t.different, t.rebuildingMs, t.onceMs);
}

} // namespace

TEST_CASE(same_found_once_as_by_rebuilding) {
    Tally tally;
    bool same = true;
    for(const char *fixture : { "../../constraint/points_coincident/normal.slvs",
                                "../../constraint/equal_length_lines/normal.slvs",
                                "../../constraint/symmetric/normal.slvs",
                                "../../constraint/pt_on_circle/normal.slvs",
                                "../../constraint/angle/normal.slvs",
                                "../../constraint/parallel/normal.slvs" }) {
        CHECK_LOAD(fixture);
        same = SameForEachGroup(&tally, fixture) && same;
    }
    if(getenv("FINDTOFIX_SWEEP")) Report("constraint fixtures", tally);
    CHECK_TRUE(tally.redundant > 0);
    CHECK_TRUE(tally.withFree > 0);
    CHECK_TRUE(same);
}

TEST_CASE(same_found_once_as_by_rebuilding_every_sketch) {
    if(!getenv("FINDTOFIX_SWEEP")) return;
#if defined(WIN32)
    Platform::Path root = helper->GetAssetPath(__FILE__, "../../");
    Tally tally;
    bool same = true;
    int files = 0, skipped = 0;
    // Every sketch under the tests, but those saved by them, and the biggest.
    std::vector<std::string> paths;
    std::function<void(const std::string &)> look = [&](const std::string &dir) {
        WIN32_FIND_DATAW fd;
        HANDLE h = FindFirstFileW(Platform::Widen(dir + "\\*").c_str(), &fd);
        if(h == INVALID_HANDLE_VALUE) return;
        do {
            std::string name = Platform::Narrow(fd.cFileName);
            if(name == "." || name == "..") continue;
            std::string at = dir + "\\" + name;
            if(fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) {
                look(at);
            } else if(name.size() > 5 && name.substr(name.size() - 5) == ".slvs" &&
                      name.find(".out") == std::string::npos) {
                if(fd.nFileSizeHigh != 0 || fd.nFileSizeLow > 400000) {
                    skipped++;
                } else {
                    paths.push_back(at);
                }
            }
        } while(FindNextFileW(h, &fd));
        FindClose(h);
    };
    look(root.raw);
    std::sort(paths.begin(), paths.end());
    for(const std::string &p : paths) {
        if(!SS.LoadFromFile(Platform::Path::From(p))) {
            skipped++;
            continue;
        }
        SS.AfterNewFile();
        files++;
        double was = tally.rebuildingMs + tally.onceMs;
        same = SameForEachGroup(&tally, p) && same;
        fprintf(stderr, "  %.0f ms %s\n", tally.rebuildingMs + tally.onceMs - was, p.c_str());
    }
    fprintf(stderr, "%d sketches, %d skipped\n", files, skipped);
    Report("every sketch", tally);
    CHECK_TRUE(same);
#endif
}

// An arm of many links, dimensioned as a chain from its base; with some of
// its angles taken off, so free, for its freedoms to be shown; and with one of
// its lengths made twice, so redundant, for which to remove to be found. With
// FINDTOFIX_SWEEP, of thirty links, or as many as FINDTOFIX_LINKS says, and
// how long each way takes.
TEST_CASE(same_found_once_as_by_rebuilding_long_chain) {
    bool timing = getenv("FINDTOFIX_SWEEP") != NULL;
    CHECK_LOAD("../../analysis/dxf_import/workplane.slvs");
    if(!SS.GW.undoMenuItem) SS.GW.undoMenuItem = std::make_shared<NullMenuItem>();
    if(!SS.GW.redoMenuItem) SS.GW.redoMenuItem = std::make_shared<NullMenuItem>();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    const char *links = getenv("FINDTOFIX_LINKS");
    const int LINKS = links ? atoi(links) : timing ? 30 : 20;
    Vector at = Vector::From(0, 0, 0);
    double heading = 0;
    hEntity last = {}, base = {};
    for(int i = 0; i < LINKS; i++) {
        heading += ((i % 3) - 1) * 0.3 + 0.05;
        Vector next = at.Plus(Vector::From(cos(heading), sin(heading), 0).ScaledBy(5 + i % 4));
        hRequest hr = AddLine(at, next);
        if(last.v) Constraint::ConstrainCoincident(last, hr.entity(1));
        if(!base.v) base = hr.entity(1);
        last = hr.entity(2);
        at = next;
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.DimensionAsChain(base));
    hGroup hg = SS.GW.activeGroup;
    SS.timeoutRedundantConstr = 1000000;

    // Free: every fifth angle taken off.
    std::vector<hConstraint> angles;
    for(Constraint &c : SK.constraint) {
        if(c.group == hg && c.type == Constraint::Type::ANGLE) angles.push_back(c.h);
    }
    CHECK_TRUE(angles.size() == (size_t)LINKS);
    for(size_t i = 0; i < angles.size(); i += 5) SK.constraint.RemoveById(angles[i]);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Tally free;
    CHECK_TRUE(SameBothWays(hg, &free, "chain with angles off"));
    CHECK_TRUE(free.withFree == 1);

    // Redundant: a length or angle made twice; the first that, made twice,
    // is found redundant.
    std::vector<hConstraint> tried;
    for(Constraint &c : SK.constraint) {
        if(c.group != hg || c.reference) continue;
        if(c.type == Constraint::Type::PT_PT_DISTANCE || c.type == Constraint::Type::ANGLE) {
            tried.push_back(c.h);
        }
    }
    bool made = false;
    for(size_t i = 0; i < tried.size() && i < 12 && !made; i++) {
        Constraint d = *SK.GetConstraint(tried[i]);
        d.h = {};
        d.alias.clear();
        hConstraint hd = SK.constraint.AddAndAssignId(&d);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        made = SK.GetGroup(hg)->solved.remove.n > 0;
        if(getenv("FINDTOFIX_TRACE")) {
            Group *g = SK.GetGroup(hg);
            fprintf(stderr, "    %08x twice: how %d dof %d remove %d allowRedundant %d "
                    "suppress %d\n", tried[i].v, (int)g->solved.how, g->solved.dof,
                    g->solved.remove.n, g->allowRedundant, g->suppressDofCalculation);
        }
        if(!made) {
            SK.constraint.RemoveById(hd);
            SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        }
    }
    CHECK_TRUE(made);
    Tally redundant;
    CHECK_TRUE(SameBothWays(hg, &redundant, "chain with a dimension twice"));
    CHECK_TRUE(redundant.redundant == 1);
    if(timing) {
        fprintf(stderr, "long chain, %d links, %d constraints:\n", LINKS, (int)SK.constraint.n);
        Report("  free parameters found", free);
        Report("  which to remove found", redundant);
    }
}

// An arm of sixty links, dimensioned as a chain from its base, with fewer
// equations than unknowns: a length made twice, and then an angle, each found
// redundant, with the degrees of freedom it had, and just it and its twin to
// remove. Its rank was found of the Jacobian, as wide as it is, whose QR counted
// two rows the same as two; so it was found solved, with a freedom fewer, and
// when it was found redundant, almost any constraint at all to remove.
TEST_CASE(dimension_twice_on_a_long_chain_found_redundant) {
    CHECK_LOAD("../../analysis/dxf_import/workplane.slvs");
    if(!SS.GW.undoMenuItem) SS.GW.undoMenuItem = std::make_shared<NullMenuItem>();
    if(!SS.GW.redoMenuItem) SS.GW.redoMenuItem = std::make_shared<NullMenuItem>();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    const int LINKS = 60;
    Vector at = Vector::From(0, 0, 0);
    double heading = 0;
    hEntity last = {}, base = {};
    for(int i = 0; i < LINKS; i++) {
        heading += ((i % 3) - 1) * 0.3 + 0.05;
        Vector next = at.Plus(Vector::From(cos(heading), sin(heading), 0).ScaledBy(5 + i % 4));
        hRequest hr = AddLine(at, next);
        if(last.v) Constraint::ConstrainCoincident(last, hr.entity(1));
        if(!base.v) base = hr.entity(1);
        last = hr.entity(2);
        at = next;
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.DimensionAsChain(base));
    hGroup hg = SS.GW.activeGroup;
    SS.timeoutRedundantConstr = 1000000;
    // Some of its angles taken off, so that it has freedoms left.
    std::vector<hConstraint> angles;
    for(Constraint &c : SK.constraint) {
        if(c.group == hg && c.type == Constraint::Type::ANGLE) angles.push_back(c.h);
    }
    for(size_t i = 0; i < angles.size(); i += 5) SK.constraint.RemoveById(angles[i]);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Group *g = SK.GetGroup(hg);
    CHECK_TRUE(g->solved.how == SolveResult::OKAY);
    int dof = g->solved.dof;
    CHECK_TRUE(dof > 0);

    for(Constraint::Type type : { Constraint::Type::PT_PT_DISTANCE, Constraint::Type::ANGLE }) {
        hConstraint orig = {};
        int seen = 0;
        for(Constraint &c : SK.constraint) {
            if(c.group != hg || c.reference || c.type != type) continue;
            // One along the arm, not the first.
            if(++seen == LINKS / 2) {
                orig = c.h;
                break;
            }
        }
        CHECK_TRUE(orig.v != 0);
        Constraint d = *SK.GetConstraint(orig);
        d.h = {};
        d.alias.clear();
        hConstraint twin = SK.constraint.AddAndAssignId(&d);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        g = SK.GetGroup(hg);
        CHECK_TRUE(g->solved.how == SolveResult::REDUNDANT_OKAY);
        CHECK_TRUE(g->solved.dof == dof);
        std::vector<uint32_t> remove;
        for(hConstraint hc : g->solved.remove) remove.push_back(hc.v);
        std::sort(remove.begin(), remove.end());
        CHECK_TRUE(remove == std::vector<uint32_t>({ orig.v, twin.v }));
        SK.constraint.RemoveById(twin);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        CHECK_TRUE(SK.GetGroup(hg)->solved.how == SolveResult::OKAY);
        CHECK_TRUE(SK.GetGroup(hg)->solved.dof == dof);
    }
}
