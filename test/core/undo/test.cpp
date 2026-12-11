#include <algorithm>
#include <chrono>
#include <functional>
#include "solvespace.h"
#include "actions.h"

#include "harness.h"
#if defined(WIN32)
#   include <windows.h>
#   include <psapi.h>
#endif

// Undo and redo: every step restored exactly as it was, motion sets and all,
// however much is shared between the steps remembered; and what a step costs,
// in memory and time, on a large sketch.

class NullMenuItem : public Platform::MenuItem {
public:
    void SetAccelerator(Platform::KeyboardEvent accel) override {}
    void SetIndicator(Indicator type) override {}
    void SetEnabled(bool enabled) override {}
    void SetActive(bool active) override {}
};

static void StubUndoMenus() {
    if(!SS.GW.undoMenuItem) SS.GW.undoMenuItem = std::make_shared<NullMenuItem>();
    if(!SS.GW.redoMenuItem) SS.GW.redoMenuItem = std::make_shared<NullMenuItem>();
}

// The sketch as saved, without what's made from it.
static std::string Saved(const Platform::Path &file) {
    std::string data;
    SS.SaveToFile(file, /*autosave=*/true);
    Platform::ReadFile(file, &data);
    Platform::RemoveFile(file);
    return data;
}

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

static hConstraint AddConstraint(Constraint::Type type, hEntity ptA, hEntity ptB,
                                 hEntity entityA, hEntity entityB, double value) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = type;
    c.ptA = ptA;
    c.ptB = ptB;
    c.entityA = entityA;
    c.entityB = entityB;
    c.valA = value;
    return Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
}

static void SetValue(hConstraint hc, double value) {
    SK.GetConstraint(hc)->ApplyEditedValue(ssprintf("%.17g", value));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static Group *G() {
    return SK.GetGroup(SS.GW.activeGroup);
}

namespace {
// A planar arm, two links from a fixed base, each joint an angle; with two
// motion sets, each of two poses.
struct Arm {
    hConstraint shoulderAngle, elbowAngle, upperLength, lowerLength;
};
}

static Arm ArmWithTwoMotionSets() {
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Arm arm = {};
    hRequest base  = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0));
    hRequest link1 = AddLine(Vector::From(0, 0, 0), Vector::From(7, 7, 0));
    hRequest link2 = AddLine(Vector::From(7, 7, 0), Vector::From(7, 15, 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(base.entity(2), link1.entity(1));
    Constraint::ConstrainCoincident(link1.entity(2), link2.entity(1));
    arm.upperLength = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                    link1.entity(1), link1.entity(2), {}, {}, 10);
    arm.lowerLength = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                    link2.entity(1), link2.entity(2), {}, {}, 8);
    arm.shoulderAngle = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                      base.entity(0), link1.entity(0), 0);
    arm.elbowAngle = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                   link1.entity(0), link2.entity(0), 0);
    SK.GetConstraint(arm.shoulderAngle)->ModifyToSatisfy();
    SK.GetConstraint(arm.elbowAngle)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    hGroup hg = SS.GW.activeGroup;
    SetValue(arm.shoulderAngle, 30);
    SetValue(arm.elbowAngle, 45);
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, -60);
    SS.TeachPose(hg, 1);
    SS.NewMotionSet(hg, /*copy=*/false);
    SS.SetPoseMode(hg, false);
    SetValue(arm.shoulderAngle, -30);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 10);
    SetValue(arm.elbowAngle, 20);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    return arm;
}

// Step after step of changes, to the motion sets and to the rest, and none;
// some undone and others done instead; then all undone, and all redone, twice:
// at each step, the sketch as it was saved there.
TEST_CASE(every_step_restored_exactly) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = ArmWithTwoMotionSets();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(G()->motionSets.size() == 2 && G()->PoseCount() == 2);
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
    Platform::Path file = helper->GetAssetPath(__FILE__, "step.slvs", "out");

    // What's saved with each step there is remembered, as many as there are.
    std::vector<std::string> saved = { Saved(file) };
    auto step = [&](std::function<void()> change) {
        int was = SS.undo.cnt;
        change();
        CHECK_TRUE(SS.undo.cnt == was + 1);
        saved.resize(SS.undo.cnt);
        saved.push_back(Saved(file));
    };
    auto remembered = [&](std::function<void()> change) {
        return [=]() {
            SS.UndoRemember();
            change();
        };
    };
    auto regenerate = []() {
        SS.MarkGroupDirty(SS.GW.activeGroup);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    };

    step([&]() { SS.SwitchMotionSet(hg, 0); });
    step(remembered([&]() { G()->motionSets[1].poseTime[0] = 2.5; }));
    step(remembered([]() {}));
    step([&]() { SS.RenameMotionSet(hg, 1, "reach"); });
    step(remembered([&]() {
        SK.GetConstraint(arm.upperLength)->valA = 11;
        regenerate();
    }));
    step(remembered([&]() { G()->motionSets[0].leftOut = true; }));
    step([&]() { SS.SwitchMotionSet(hg, 1); });
    step([&]() { SS.NewMotionSet(hg, /*copy=*/true); });
    step(remembered([&]() { G()->motionSets[2].dimensions[0].poseValue[1] += 1; }));
    // Undone, and something else done instead.
    SS.UndoUndo();
    CHECK_TRUE(Saved(file) == saved[SS.undo.cnt]);
    step(remembered([&]() { G()->motionSets[0].name = "other"; }));
    step([&]() { SS.DeleteMotionSet(hg, 0); });
    step(remembered([]() {}));
    // Changed by the least there is, and to a zero of the other sign.
    step(remembered([&]() {
        auto &params = G()->motionSets[0].params;
        CHECK_TRUE(!params.empty());
        params[0].second = std::nextafter(params[0].second, 1e300);
    }));
    step(remembered([&]() {
        CHECK_TRUE(G()->motionSets[0].poseBlend[0] == 0);
        G()->motionSets[0].poseBlend[0] = -0.0;
    }));
    step(remembered([&]() { G()->motionSets[0].pointMotion[2].maxSpeed = 3; }));
    step(remembered([&]() {
        SK.GetConstraint(arm.lowerLength)->valA = 9;
        regenerate();
    }));
    step([&]() { SS.SwitchMotionSet(hg, 0); });

    int steps = SS.undo.cnt;
    CHECK_TRUE(steps == (int)saved.size() - 1);
    for(int pass = 0; pass < 2; pass++) {
        while(SS.undo.cnt > 0) {
            SS.UndoUndo();
            CHECK_TRUE(Saved(file) == saved[SS.undo.cnt]);
        }
        while(SS.redo.cnt > 0) {
            SS.UndoRedo();
            CHECK_TRUE(Saved(file) == saved[SS.undo.cnt]);
        }
        CHECK_TRUE(SS.undo.cnt == steps);
    }
    // And forgotten, as a batch forgets what it's done: as it was before.
    SS.UndoRemember();
    G()->motionSets[1].poseTime[1] = 7;
    SS.UndoForget();
    SS.UndoUndo();
    CHECK_TRUE(Saved(file) == saved[SS.undo.cnt]);
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
}

// Each field of a motion set, of its dimensions, pins and points followed,
// changed by itself, is a change: what's remembered after it isn't taken for
// what was before, and shared with it. The same list as beside Same, in
// undoredo.cpp; a field added there is one to add here.
TEST_CASE(motion_set_fields_each_compared) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Group::MotionSet base = {};
    base.name = "set";
    base.posesTaught = 3;
    base.posePins.push_back({ 1, hEntity{ 0x40000 }, Vector::From(1, 2, 3),
                              Vector::From(0, 0, 1), true, hEntity{ 0x50000 } });
    base.pointMotion[0] = { hEntity{ 0x40000 }, 1, 2.5, 4.5 };
    Group::MotionSetDimension d = {};
    d.constraint = 1;
    base.dimensions.push_back(d);
    base.params.push_back({ 1, 0.5 });
    base.values.push_back({ 1, 0.25 });
    base.poseConfig[0].push_back({ 1, 0.5 });
    base.senses.push_back({ 1, 1 });
    typedef std::function<void(Group::MotionSet &)> Change;
    std::vector<std::pair<const char *, Change>> changes = {
        // MotionSet
        { "name",        [](Group::MotionSet &m) { m.name = "other"; } },
        { "posesTaught", [](Group::MotionSet &m) { m.posesTaught = 4; } },
        { "poseS",       [](Group::MotionSet &m) { m.poseS = 0.5; } },
        { "poseTime",    [](Group::MotionSet &m) { m.poseTime[3] = 1; } },
        { "poseAccel",   [](Group::MotionSet &m) { m.poseAccel[3] = 0.25; } },
        { "poseJerk",    [](Group::MotionSet &m) { m.poseJerk[3] = 0.25; } },
        { "poseBlend",   [](Group::MotionSet &m) { m.poseBlend[3] = 0.25; } },
        { "poseLaw",     [](Group::MotionSet &m) { m.poseLaw[3] = 2; } },
        { "poseId",      [](Group::MotionSet &m) { m.poseId[3] = 7; } },
        { "poseLink",    [](Group::MotionSet &m) { m.poseLink[3] = 1; } },
        { "poseAlias",   [](Group::MotionSet &m) { m.poseAlias[3] = "HOME"; } },
        { "poseLockOn",  [](Group::MotionSet &m) { m.poseLockOn = 2; } },
        { "poseLockOff", [](Group::MotionSet &m) { m.poseLockOff = 2; } },
        { "posePins",    [](Group::MotionSet &m) { m.posePins.clear(); } },
        { "pointMotion", [](Group::MotionSet &m) { m.pointMotion[1].follow = 1; } },
        { "dimensions",  [](Group::MotionSet &m) { m.dimensions.clear(); } },
        { "params",      [](Group::MotionSet &m) { m.params[0].second = 0.75; } },
        { "values",      [](Group::MotionSet &m) { m.values[0].first = 2; } },
        { "poseConfig",  [](Group::MotionSet &m) { m.poseConfig[0][0].second = -0.0; } },
        { "senses",      [](Group::MotionSet &m) { m.senses[0].second = -1; } },
        { "leftOut",     [](Group::MotionSet &m) { m.leftOut = true; } },
        // MotionSetDimension
        { "dimension constraint",     [](Group::MotionSet &m) { m.dimensions[0].constraint = 2; } },
        { "dimension poseTaught",     [](Group::MotionSet &m) { m.dimensions[0].poseTaught = 1; } },
        { "dimension poseFree",       [](Group::MotionSet &m) { m.dimensions[0].poseFree = 1; } },
        { "dimension poseHeld",       [](Group::MotionSet &m) { m.dimensions[0].poseHeld = 1; } },
        { "dimension poseValue",      [](Group::MotionSet &m) { m.dimensions[0].poseValue[5] = 1; } },
        { "dimension poseDefinesOn",  [](Group::MotionSet &m) { m.dimensions[0].poseDefinesOn = 1; } },
        { "dimension poseDefinesOff", [](Group::MotionSet &m) { m.dimensions[0].poseDefinesOff = 1; } },
        { "dimension poseSoftOn",     [](Group::MotionSet &m) { m.dimensions[0].poseSoftOn = 1; } },
        { "dimension poseSoftOff",    [](Group::MotionSet &m) { m.dimensions[0].poseSoftOff = 1; } },
        // PosePin
        { "pin poseId", [](Group::MotionSet &m) { m.posePins[0].poseId = 2; } },
        { "pin entity", [](Group::MotionSet &m) { m.posePins[0].entity = hEntity{ 0x50000 }; } },
        { "pin at",     [](Group::MotionSet &m) { m.posePins[0].at.z = 4; } },
        { "pin dir",    [](Group::MotionSet &m) { m.posePins[0].dir.x = 1e-300; } },
        { "pin onLine", [](Group::MotionSet &m) { m.posePins[0].onLine = false; } },
        { "pin line",   [](Group::MotionSet &m) { m.posePins[0].line = hEntity{ 0x40000 }; } },
        // PointMotion
        { "point point",    [](Group::MotionSet &m) { m.pointMotion[0].point = hEntity{ 0x50000 }; } },
        { "point follow",   [](Group::MotionSet &m) { m.pointMotion[0].follow = 0; } },
        { "point maxSpeed", [](Group::MotionSet &m) { m.pointMotion[0].maxSpeed = 3; } },
        { "point maxAccel", [](Group::MotionSet &m) { m.pointMotion[0].maxAccel = 5; } },
    };
    // What's remembered of the group's motion sets, newest.
    auto kept = []() {
        const SolveSpaceUI::UndoState &ut = SS.undo.d[WRAP(SS.undo.write - 1, SolveSpaceUI::MAX_UNDO)];
        return ut.motionSets.empty() ? nullptr : ut.motionSets[0].second;
    };
    auto remembered = [&](Change change) {
        SS.UndoClearStack(&SS.undo);
        SS.UndoClearStack(&SS.redo);
        G()->motionSets = { base };
        SS.UndoRemember();
        auto before = kept();
        if(change) change(G()->motionSets[0]);
        SS.UndoRemember();
        auto after = kept();
        return before && after && before == after;
    };
    // Unchanged, they're shared.
    CHECK_TRUE(remembered(nullptr));
    for(auto &change : changes) {
        if(remembered(change.second)) {
            fprintf(stderr, "  a change to %s isn't compared\n", change.first);
            CHECK_TRUE(false);
        }
    }
    G()->motionSets.clear();
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
}

//-----------------------------------------------------------------------------
// What a remembered step costs on the sketch given by UNDO_TIME, a large one,
// as the user's are: in memory, and the least and the middle of the times.
//-----------------------------------------------------------------------------

static double MsSince(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t)
        .count();
}

static void Report(const char *what, std::vector<double> ms) {
    std::sort(ms.begin(), ms.end());
    fprintf(stderr, "  %-44s least %9.3f  median %9.3f ms  (%d)\n", what, ms.front(),
            ms[ms.size() / 2], (int)ms.size());
}

#if defined(WIN32)
static double PrivateMb() {
    typedef BOOL (WINAPI *Info)(HANDLE, PPROCESS_MEMORY_COUNTERS, DWORD);
    Info info = (Info)(void *)GetProcAddress(GetModuleHandleW(L"kernel32.dll"),
                                             "K32GetProcessMemoryInfo");
    PROCESS_MEMORY_COUNTERS_EX pmc = {};
    if(!info || !info(GetCurrentProcess(), (PPROCESS_MEMORY_COUNTERS)&pmc, sizeof(pmc))) {
        return 0;
    }
    return pmc.PrivateUsage / 1e6;
}
#else
static double PrivateMb() { return 0; }
#endif

TEST_CASE(timed_on_a_large_sketch) {
    const char *name = getenv("UNDO_TIME");
    if(!name) return;
    Platform::Path path = Platform::Path::From(name);
    auto started = std::chrono::steady_clock::now();
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    SS.saveFile = path;
    StubUndoMenus();
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
    size_t numbers = 0, sets = 0;
    Group *most = NULL;
    size_t mostNumbers = 0;
    for(Group &g : SK.group) {
        size_t n = 0;
        for(const Group::MotionSet &m : g.motionSets) {
            n += m.params.size() + m.values.size() + m.dimensions.size();
            for(const Group::Config &c : m.poseConfig) n += c.size();
        }
        numbers += n;
        sets += g.motionSets.size();
        if(n > mostNumbers) {
            mostNumbers = n;
            most = &g;
        }
    }
    hGroup mostGroup = most ? most->h : hGroup{};
    fprintf(stderr, "%s: loaded in %.0f ms; %d groups, %d requests, %d entities, %d "
                    "constraints, %d params; %d motion sets of %d numbers, %d in g:%x\n",
            path.FileName().c_str(), MsSince(started), SK.group.n, SK.request.n,
            SK.entity.n, SK.constraint.n, SK.param.n, (int)sets, (int)numbers,
            (int)mostNumbers, mostGroup.v);
    size_t lists = SK.group.n * sizeof(Group) + SK.request.n * sizeof(Request) +
                   SK.constraint.n * sizeof(Constraint) + SK.param.n * sizeof(Param) +
                   SK.style.n * sizeof(Style);
    fprintf(stderr, "  lists, by their elements' sizes: %.2f MB (Group %d, Request %d, "
                    "Constraint %d, Param %d bytes)\n", lists / 1e6, (int)sizeof(Group),
            (int)sizeof(Request), (int)sizeof(Constraint), (int)sizeof(Param));
    // And what the groups hold beyond that, by what their vectors hold.
    size_t inSets = 0, inConfigs = 0;
    for(Group &g : SK.group) {
        for(const Group::MotionSet &m : g.motionSets) {
            inSets += sizeof(m) + m.posePins.size() * sizeof(Group::PosePin) +
                      m.dimensions.size() * sizeof(Group::MotionSetDimension) +
                      (m.params.size() + m.values.size()) * 16 + m.senses.size() * 8;
            for(const Group::Config &c : m.poseConfig) inSets += c.size() * 16;
        }
        for(const Group::Config &c : g.poseConfig) inConfigs += c.size() * 16;
    }
    fprintf(stderr, "  motion sets hold %.2f MB; the groups' own pose configs %.2f MB\n",
            inSets / 1e6, inConfigs / 1e6);
    // Saved where UNDO_OUT says, a directory, or beside it.
    const char *dir = getenv("UNDO_OUT");
    Platform::Path out = (dir ? Platform::Path::From(dir) : path.Parent()).Join("undo-step.slvs");
    std::string before = Saved(out);

    // Steps remembered, 20 at a time: with nothing changed; with the motion
    // sets of the group with the most changed, each step; and with those of
    // every group changed.
    const int N = 20;
    auto steps = [&](const char *what, std::function<void(int)> change) {
        std::vector<double> ms;
        double was = PrivateMb();
        for(int i = 0; i < N; i++) {
            change(i);
            auto t = std::chrono::steady_clock::now();
            SS.UndoRemember();
            ms.push_back(MsSince(t));
        }
        double mb = PrivateMb() - was;
        fprintf(stderr, "  %s: %.3f MB a step (%d of them, %.1f MB)\n", what, mb / N, N, mb);
        Report("  UndoRemember", ms);
    };
    auto changeSets = [](Group *g, int i) {
        for(Group::MotionSet &m : g->motionSets) m.poseS = 0.5 + i;
    };
    steps("nothing changed", [](int) {});
    steps("the most's motion sets changed", [&](int i) {
        if(Group *g = SK.group.FindByIdNoOops(mostGroup)) changeSets(g, i);
    });
    steps("every group's motion sets changed", [&](int i) {
        for(Group &g : SK.group) changeSets(&g, i);
    });

    // And undone, and redone, a few.
    std::vector<double> undone, redone;
    for(int i = 0; i < 3; i++) {
        auto t = std::chrono::steady_clock::now();
        SS.UndoUndo();
        undone.push_back(MsSince(t));
    }
    for(int i = 0; i < 3; i++) {
        auto t = std::chrono::steady_clock::now();
        SS.UndoRedo();
        redone.push_back(MsSince(t));
    }
    Report("UndoUndo", undone);
    Report("UndoRedo", redone);
    // All of them undone; and what's saved then, and as loaded, written to
    // UNDO_OUT, to compare with another build's. Not what was loaded, as
    // it's solved again.
    started = std::chrono::steady_clock::now();
    while(SS.undo.cnt > 0) SS.UndoUndo();
    fprintf(stderr, "  %d undone in %.0f ms\n", 3 * N, MsSince(started));
    std::string after = Saved(out);
    if(dir) {
        Platform::Path at = Platform::Path::From(dir);
        FILE *f = OpenFile(at.Join("undo-loaded.slvs"), "wb");
        fwrite(before.data(), 1, before.size(), f);
        fclose(f);
        f = OpenFile(at.Join("undo-undone.slvs"), "wb");
        fwrite(after.data(), 1, after.size(), f);
        fclose(f);
    }
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
}

// A group shown or hidden by its own box on the list of groups, as by showing
// them all: saved with the sketch, so a step, undone and redone.
TEST_CASE(group_shown_by_its_box_undone) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
    hGroup hg = SS.GW.activeGroup;
    bool was = SK.GetGroup(hg)->visible;
    TextWindow::ScreenToggleGroupShown(0, hg.v);
    CHECK_TRUE(SK.GetGroup(hg)->visible == !was);
    CHECK_TRUE(SS.undo.cnt == 1);
    SS.UndoUndo();
    CHECK_TRUE(SK.GetGroup(hg)->visible == was);
    SS.UndoRedo();
    CHECK_TRUE(SK.GetGroup(hg)->visible == !was);
    // And all shown, likewise.
    CHECK_TRUE(Act::ShowGroups(Act::GroupsShown::ALL));
    CHECK_TRUE(SS.undo.cnt == 2);
    SS.UndoUndo();
    CHECK_TRUE(SK.GetGroup(hg)->visible == !was);
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
}

// The styles' factory defaults make the background black, which is a setting,
// not the sketch's: put back as that's undone, black again as it's redone, and
// put back still once it's folded into the step before; but not by undoing
// any other step.
TEST_CASE(factory_default_styles_background_undone) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
    RgbaColor mine = RGBi(10, 20, 30), black = RGBi(0, 0, 0);
    SS.backgroundColor = mine;
    CHECK_TRUE(Act::LoadFactoryDefaultStyles());
    CHECK_TRUE(SS.backgroundColor.Equals(black));
    SS.UndoUndo();
    CHECK_TRUE(SS.backgroundColor.Equals(mine));
    SS.UndoRedo();
    CHECK_TRUE(SS.backgroundColor.Equals(black));
    SS.UndoUndo();
    CHECK_TRUE(SS.backgroundColor.Equals(mine));

    // Another step, before it, which doesn't change the background; undone,
    // it doesn't put it back.
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
    SS.UndoRemember();
    RgbaColor other = RGBi(40, 50, 60);
    SS.backgroundColor = other;
    SS.UndoUndo();
    CHECK_TRUE(SS.backgroundColor.Equals(other));

    // Folded into the step before it, as a tool's batch is: undoing that
    // puts it back.
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
    SS.backgroundColor = mine;
    SS.UndoRemember();
    CHECK_TRUE(Act::LoadFactoryDefaultStyles());
    SS.UndoForget();
    CHECK_TRUE(SS.undo.cnt == 1);
    SS.UndoUndo();
    CHECK_TRUE(SS.backgroundColor.Equals(mine));
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
}

// A step begun and let go of with nothing changed, as a style given to
// nothing is: what could be redone before it still can be, the sketch as
// saved as it was, and the steps counted as they were. But a step that
// changed something still clears what could be redone.
TEST_CASE(redo_kept_when_a_step_changes_nothing) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
    hRequest hr = AddLine(Vector::From(0, 0, 0), Vector::From(10, 0, 0));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.UndoRemember();
    SK.GetEntity(hr.entity(2))->PointForceTo(Vector::From(20, 0, 0));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.UndoUndo();
    CHECK_TRUE(SS.redo.cnt == 1);
    SS.unsaved = false;
    uint64_t steps = SS.undoSteps;
    int undone = SS.undo.cnt;

    SS.GW.ClearSelection();
    CHECK_TRUE(Act::AssignStyle(hStyle{ Style::ACTIVE_GRP }));
    CHECK_TRUE(SS.undo.cnt == undone);
    CHECK_TRUE(SS.redo.cnt == 1);
    CHECK_FALSE(SS.unsaved);
    CHECK_TRUE(SS.undoSteps == steps);
    SS.UndoRedo();
    CHECK_TRUE(SK.GetEntity(hr.entity(2))->PointGetNum().Equals(Vector::From(20, 0, 0)));

    // Let go of after an undo, it's not the step last remembered: as if
    // forgotten, what's redone isn't put back from before.
    SS.UndoRemember();
    SS.UndoUndo();
    int redoable = SS.redo.cnt;
    SS.UndoUnremember();
    CHECK_TRUE(SS.redo.cnt == redoable);

    // And a step that changes something clears it.
    SS.UndoRemember();
    CHECK_TRUE(SS.redo.cnt == 0);
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
}
