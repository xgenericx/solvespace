//-----------------------------------------------------------------------------
// The user-visible undo/redo operation; whenever they change something, we
// record our state and push it on a stack, and we pop the stack when they
// select undo.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

void SolveSpaceUI::UndoRemember() {
    SettleFreedomShake();
    bool wasUnsaved = unsaved;
    unsaved = true;
    undoSteps++;
    PushFromCurrentOnto(&undo);
    // What could be redone, set aside, for if this is let go of with nothing
    // changed; else let go of as the next is remembered.
    UndoClearStack(&redoRemembered);
    std::swap(redo, redoRemembered);
    lastRemembered = { true, undo.cnt, undo.write, undoSteps, wasUnsaved };
    UndoEnableMenus();
}

// What was set aside as the last step was remembered, let go of: since it's
// been undone, or redone, or let go of as begun again.
static void ForgetRemembered() {
    SS.UndoClearStack(&SS.redoRemembered);
    SS.lastRemembered = {};
}

void SolveSpaceUI::UndoUndo() {
    if(undo.cnt <= 0) return;
    // A freedom being shaken put back first, so that what's remembered is
    // where it was, and what's put back isn't then moved to where it was.
    SettleFreedomShake();
    ForgetRemembered();
    undoSteps++;

    // The background, of a step that changed it: as it is now, to redo, and
    // as it was, put back.
    UndoState *was = &(undo.d[WRAP(undo.write - 1, MAX_UNDO)]);
    bool background = was->backgroundSet;
    RgbaColor before = was->background;
    PushFromCurrentOnto(&redo);
    if(background) {
        UndoState *now = &(redo.d[WRAP(redo.write - 1, MAX_UNDO)]);
        now->backgroundSet = true;
        now->background = backgroundColor;
    }
    PopOntoCurrentFrom(&undo);
    if(background) PutBackground(before);
    UndoEnableMenus();
}

// The last step undone as cancelled, not as undone: what it changed put back,
// but not to be redone; and if nothing's been remembered since it, what could
// be redone before it can be again, and the sketch is as saved, or not, as
// it was, as if it had never begun.
void SolveSpaceUI::UndoCancel() {
    if(undo.cnt <= 0) return;
    SettleFreedomShake();
    bool same = lastRemembered.valid && lastRemembered.cnt == undo.cnt &&
                lastRemembered.write == undo.write && lastRemembered.steps == undoSteps;
    UndoState *was = &(undo.d[WRAP(undo.write - 1, MAX_UNDO)]);
    bool background = was->backgroundSet;
    RgbaColor before = was->background;
    PopOntoCurrentFrom(&undo);
    if(background) PutBackground(before);
    if(same) {
        UndoClearStack(&redo);
        std::swap(redo, redoRemembered);
        unsaved = lastRemembered.unsaved;
        undoSteps--;
    } else {
        undoSteps++;
    }
    ForgetRemembered();
    UndoEnableMenus();
}

void SolveSpaceUI::UndoRedo() {
    if(redo.cnt <= 0) return;
    // A freedom being shaken put back first, so that what's remembered is
    // where it was, and what's put back isn't then moved to where it was.
    SettleFreedomShake();
    ForgetRemembered();
    undoSteps++;

    UndoState *was = &(redo.d[WRAP(redo.write - 1, MAX_UNDO)]);
    bool background = was->backgroundSet;
    RgbaColor after = was->background;
    PushFromCurrentOnto(&undo);
    if(background) {
        UndoState *now = &(undo.d[WRAP(undo.write - 1, MAX_UNDO)]);
        now->backgroundSet = true;
        now->background = backgroundColor;
    }
    PopOntoCurrentFrom(&redo);
    if(background) PutBackground(after);
    UndoEnableMenus();
}

// The background, as it is, remembered with the step just remembered, which
// changes it: to be put back as it's undone.
void SolveSpaceUI::UndoRememberBackground() {
    if(undo.cnt <= 0) return;
    UndoState *ut = &(undo.d[WRAP(undo.write - 1, MAX_UNDO)]);
    ut->backgroundSet = true;
    ut->background = backgroundColor;
}

// The background put back, as undo or redo of a step that changed it does,
// and drawn so.
void SolveSpaceUI::PutBackground(RgbaColor rgb) {
    backgroundColor = rgb;
    GW.persistentDirty = true;
    GW.previewDirty = true;
    GW.Invalidate();
    ScheduleShowTW();
}

// The last state remembered let go of, the sketch left as it is: of what was
// begun, and in the end changed nothing; or of a step folded into the one
// before it. What it remembered of the background, if anything, then the one
// before's, unless that remembers its own, from before.
static void ForgetLast() {
    auto &undo = SS.undo;
    const int MAX_UNDO = SolveSpaceUI::MAX_UNDO;
    if(undo.cnt <= 0) return;
    SolveSpaceUI::UndoState *last = &(undo.d[WRAP(undo.write - 1, MAX_UNDO)]);
    bool background = last->backgroundSet;
    RgbaColor was = last->background;
    (undo.cnt)--;
    undo.write = WRAP(undo.write - 1, MAX_UNDO);
    SS.UndoClearState(&(undo.d[undo.write]));
    if(background && undo.cnt > 0) {
        SolveSpaceUI::UndoState *before = &(undo.d[WRAP(undo.write - 1, MAX_UNDO)]);
        if(!before->backgroundSet) {
            before->backgroundSet = true;
            before->background = was;
        }
    }
}

void SolveSpaceUI::UndoForget() {
    if(undo.cnt <= 0) return;
    ForgetLast();
    ForgetRemembered();
    UndoEnableMenus();
}

// The last step remembered let go of, nothing having been changed since: as
// if it had never been remembered, what could be redone before it can be
// again, and the sketch is as saved, or not, as it was, with the steps
// counted as they were. Of a step not the last remembered, as UndoForget.
void SolveSpaceUI::UndoUnremember() {
    if(undo.cnt <= 0) return;
    bool same = lastRemembered.valid && lastRemembered.cnt == undo.cnt &&
                lastRemembered.write == undo.write && lastRemembered.steps == undoSteps;
    ForgetLast();
    if(same) {
        UndoClearStack(&redo);
        std::swap(redo, redoRemembered);
        unsaved = lastRemembered.unsaved;
        undoSteps--;
    }
    ForgetRemembered();
    UndoEnableMenus();
}

void SolveSpaceUI::UndoEnableMenus() {
    SS.GW.undoMenuItem->SetEnabled(undo.cnt > 0);
    SS.GW.redoMenuItem->SetEnabled(redo.cnt > 0);
}

// Motion sets the same, exactly: every field, and doubles bit for bit, so that
// one that's -0 isn't taken for 0, nor the least change missed.
static bool Same(double a, double b) {
    return memcmp(&a, &b, sizeof(double)) == 0;
}

static bool Same(int a, int b) { return a == b; }
static bool Same(const std::string &a, const std::string &b) { return a == b; }
template<class T>
static bool Same(const std::vector<T> &a, const std::vector<T> &b);

static bool Same(const std::pair<uint32_t, double> &a, const std::pair<uint32_t, double> &b) {
    return a.first == b.first && Same(a.second, b.second);
}

static bool Same(const std::pair<uint32_t, int> &a, const std::pair<uint32_t, int> &b) {
    return a == b;
}

template<class T>
static bool SameArrays(const T *a, const T *b, int n) {
    for(int i = 0; i < n; i++) {
        if(!Same(a[i], b[i])) return false;
    }
    return true;
}

static bool Same(const Vector &a, const Vector &b) {
    return Same(a.x, b.x) && Same(a.y, b.y) && Same(a.z, b.z);
}

static bool Same(const Group::PosePin &a, const Group::PosePin &b) {
    return a.poseId == b.poseId && a.entity == b.entity && Same(a.at, b.at) &&
           Same(a.dir, b.dir) && a.onLine == b.onLine && a.line == b.line;
}

static bool Same(const Group::PointMotion &a, const Group::PointMotion &b) {
    return a.point == b.point && a.follow == b.follow && Same(a.maxSpeed, b.maxSpeed) &&
           Same(a.maxAccel, b.maxAccel);
}

static bool Same(const Group::MotionSetDimension &a, const Group::MotionSetDimension &b) {
    return a.constraint == b.constraint && a.poseTaught == b.poseTaught &&
           a.poseFree == b.poseFree && a.poseHeld == b.poseHeld &&
           SameArrays(a.poseValue, b.poseValue, Group::MAX_POSES) &&
           a.poseDefinesOn == b.poseDefinesOn && a.poseDefinesOff == b.poseDefinesOff &&
           a.poseSoftOn == b.poseSoftOn && a.poseSoftOff == b.poseSoftOff;
}

template<class T>
static bool Same(const std::vector<T> &a, const std::vector<T> &b) {
    return a.size() == b.size() && SameArrays(a.data(), b.data(), (int)a.size());
}

static bool Same(const Group::MotionSet &a, const Group::MotionSet &b) {
    const int n = Group::MAX_POSES;
    return a.name == b.name && a.posesTaught == b.posesTaught && Same(a.poseS, b.poseS) &&
           SameArrays(a.poseTime, b.poseTime, n) && SameArrays(a.poseAccel, b.poseAccel, n) &&
           SameArrays(a.poseJerk, b.poseJerk, n) && SameArrays(a.poseBlend, b.poseBlend, n) &&
           SameArrays(a.poseLaw, b.poseLaw, n) && SameArrays(a.poseId, b.poseId, n) &&
           SameArrays(a.poseLink, b.poseLink, n) && SameArrays(a.poseAlias, b.poseAlias, n) &&
           a.poseLockOn == b.poseLockOn && a.poseLockOff == b.poseLockOff &&
           Same(a.posePins, b.posePins) &&
           SameArrays(a.pointMotion, b.pointMotion, Group::MAX_POINT_MOTIONS) &&
           Same(a.dimensions, b.dimensions) && Same(a.params, b.params) &&
           Same(a.values, b.values) && SameArrays(a.poseConfig, b.poseConfig, n) &&
           Same(a.senses, b.senses) && a.leftOut == b.leftOut;
}

// Every field of these is compared above, and changed one at a time by the
// test undo/motion_set_fields_each_compared, which has the same list:
//   MotionSet: name, posesTaught, poseS, poseTime, poseAccel, poseJerk,
//     poseBlend, poseLaw, poseId, poseLink, poseAlias, poseLockOn,
//     poseLockOff, posePins, pointMotion, dimensions, params, values,
//     poseConfig, senses, leftOut
//   MotionSetDimension: constraint, poseTaught, poseFree, poseHeld,
//     poseValue, poseDefinesOn, poseDefinesOff, poseSoftOn, poseSoftOff
//   PosePin: poseId, entity, at, dir, onLine, line
//   PointMotion: point, follow, maxSpeed, maxAccel
// A field added is one to add to both. Where the sizes are known, with
// libstdc++'s own strings and vectors, 64 bits: one changed, as by a field
// added, is caught here; and one added beside the gaps after posesTaught,
// after leftOut, and after onLine, which would fit in them, is caught
// unless it's after them, which only the test catches.
#if defined(__GLIBCXX__) && UINTPTR_MAX == 0xffffffffffffffffu && \
    defined(_GLIBCXX_USE_CXX11_ABI) && _GLIBCXX_USE_CXX11_ABI && !defined(_GLIBCXX_DEBUG)
static_assert(sizeof(Group::MotionSet) == 2376 && sizeof(Group::MotionSetDimension) == 192 &&
              sizeof(Group::PosePin) == 64 && sizeof(Group::PointMotion) == 24,
              "every field of a motion set is compared in Same");
static_assert(offsetof(Group::MotionSet, posesTaught) == 32 &&
              offsetof(Group::MotionSet, poseS) == 40 &&
              offsetof(Group::MotionSet, leftOut) == 2368 &&
              offsetof(Group::PosePin, onLine) == 56 &&
              offsetof(Group::PosePin, line) == 60,
              "every field of a motion set is compared in Same");
#endif

// Of the newest states of the histories, the motion sets one has for that
// group, if they're those.
static std::shared_ptr<std::vector<Group::MotionSet>>
    SharedMotionSets(const std::vector<const SolveSpaceUI::UndoState *> &newest, hGroup hg,
                     const std::vector<Group::MotionSet> &sets) {
    for(const SolveSpaceUI::UndoState *ut : newest) {
        auto &kept = ut->motionSets;
        auto it = std::lower_bound(kept.begin(), kept.end(), hg,
            [](const std::pair<hGroup, std::shared_ptr<std::vector<Group::MotionSet>>> &k,
               hGroup h) { return k.first.v < h.v; });
        if(it != kept.end() && it->first == hg && Same(*it->second, sets)) return it->second;
    }
    return std::make_shared<std::vector<Group::MotionSet>>(sets);
}

void SolveSpaceUI::PushFromCurrentOnto(UndoStack *uk) {
    if(uk->cnt == MAX_UNDO) {
        UndoClearState(&(uk->d[uk->write]));
        // And then write in to this one again
    } else {
        (uk->cnt)++;
    }

    // The newest state in each history, and in this one, before this: what
    // the motion sets are most likely the same as, and shared with.
    std::vector<const UndoState *> newest;
    for(const UndoStack *other : { uk, &undo, &redo }) {
        int had = (other == uk) ? other->cnt - 1 : other->cnt;
        if(had <= 0) continue;
        const UndoState *last = &(other->d[WRAP(other->write - 1, MAX_UNDO)]);
        if(std::find(newest.begin(), newest.end(), last) == newest.end()) newest.push_back(last);
    }

    UndoState *ut = &(uk->d[uk->write]);
    *ut = {};
    ut->group.ReserveMore(SK.group.n);
    for(Group &src : SK.group) {
        // Shallow copy; but for what's loaded of a linked file, which isn't
        // remembered, and whose lists would be copied, entity by entity; and
        // the motion sets, kept apart.
        Group dest;
        {
            SetAside<EntityList> impEntity(src.impEntity);
            SetAside<SShell> impShell(src.impShell);
            SetAside<std::vector<Group::MotionSet>> motionSets(src.motionSets);
            dest = src;
        }
        if(!src.motionSets.empty()) {
            ut->motionSets.emplace_back(src.h, SharedMotionSets(newest, src.h, src.motionSets));
        }
        // And then clean up all the stuff that needs to be a deep copy,
        // and zero out all the dynamic stuff that will get regenerated.
        dest.clean = false;
        dest.solved = {};
        dest.polyLoops = {};
        dest.bezierLoops = {};
        dest.bezierOpens = {};
        dest.polyError = {};
        dest.thisMesh = {};
        dest.runningMesh = {};
        dest.thisShell = {};
        dest.runningShell = {};
        dest.runningShellMade = dest.runningShellFrom = 0;
        dest.displayMesh = {};
        dest.displayOutlines = {};
        dest.displayMade = dest.displayFrom = 0;

        // The remap, shared, is copied only if either maps something more.

        dest.impMesh = {};
        dest.impShell = {};
        dest.impEntity = {};
        ut->group.Add(&dest);
    }
    for(auto &src : SK.groupOrder) { ut->groupOrder.Add(&src); }
    ut->request.ReserveMore(SK.request.n);
    for(auto &src : SK.request) { ut->request.Add(&src); }
    ut->constraint.ReserveMore(SK.constraint.n);
    for(auto &src : SK.constraint) {
        // Shallow copy
        Constraint dest(src);
        ut->constraint.Add(&dest);
    }
    ut->param.ReserveMore(SK.param.n);
    for(auto &src : SK.param) { ut->param.Add(&src); }
    ut->style.ReserveMore(SK.style.n);
    for(auto &src : SK.style) { ut->style.Add(&src); }
    ut->activeGroup = SS.GW.activeGroup;

    uk->write = WRAP(uk->write + 1, MAX_UNDO);
}

void SolveSpaceUI::PopOntoCurrentFrom(UndoStack *uk) {
    ssassert(uk->cnt > 0, "Cannot pop from empty undo stack");
    (uk->cnt)--;
    uk->write = WRAP(uk->write - 1, MAX_UNDO);

    UndoState *ut = &(uk->d[uk->write]);

    // Free everything in the main copy of the program before replacing it
    for(hGroup hg : SK.groupOrder) {
        Group *g = SK.GetGroup(hg);
        g->Clear();
    }
    SK.group.Clear();
    SK.groupOrder.Clear();
    SK.request.Clear();
    SK.constraint.Clear();
    SK.param.Clear();
    SK.style.Clear();

    // And then do a shallow copy of the state from the undo list
    ut->group.MoveSelfInto(&(SK.group));
    for(auto &gh : ut->groupOrder) { SK.groupOrder.Add(&gh); }
    ut->request.MoveSelfInto(&(SK.request));
    ut->constraint.MoveSelfInto(&(SK.constraint));
    ut->param.MoveSelfInto(&(SK.param));
    ut->style.MoveSelfInto(&(SK.style));
    // The motion sets, moved, unless another state shares them.
    for(auto &kept : ut->motionSets) {
        Group *g = SK.GetGroup(kept.first);
        if(kept.second.use_count() == 1) {
            g->motionSets = std::move(*kept.second);
        } else {
            g->motionSets = *kept.second;
        }
    }
    SS.GW.activeGroup = ut->activeGroup;

    // No need to free it, since a shallow copy was made above
    *ut = {};

    // And reset the state everywhere else in the program, since the
    // sketch just changed a lot. The text window is shown again before the
    // sketch is generated from what was restored, while its entities are
    // still those from before; so the moves of a pose group, which it may
    // show, are walked only after, and nothing gone is walked for; and its
    // drive sets checked only after, as they're solved for.
    SS.ForgetStalePoseTiming();
    // What last stopped a push, or was pushed, of the sketch as it's no longer.
    SS.prodBlocked = {};
    SS.prodPushed.clear();
    SS.SayProdResult();
    SS.clearances.pushed.clear();
    SS.SetStatus("push", "");
    bool held = SS.poseWalk.hold, checksHeld = SS.driveSetChecks.hold;
    SS.poseWalk.hold = true;
    SS.driveSetChecks.hold = true;
    SS.GW.ClearSuper();
    SS.TW.ClearSuper();
    SS.ReloadAllLinked(SS.saveFile);
    SS.poseWalk.hold = held;
    SS.driveSetChecks.hold = checksHeld;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.ScheduleShowTW();

    // Activate the group that was active before.
    Group *activeGroup = SK.GetGroup(SS.GW.activeGroup);
    activeGroup->Activate();
}

void SolveSpaceUI::UndoClearStack(UndoStack *uk) {
    while(uk->cnt > 0) {
        uk->write = WRAP(uk->write - 1, MAX_UNDO);
        (uk->cnt)--;
        UndoClearState(&(uk->d[uk->write]));
    }
    *uk = {}; // for good measure
}

void SolveSpaceUI::UndoClearState(UndoState *ut) {
    for(auto &g : ut->group) { g.remap.clear(); }
    ut->group.Clear();
    ut->request.Clear();
    ut->constraint.Clear();
    ut->param.Clear();
    ut->style.Clear();
    *ut = {};
}

} // namespace SolveSpace
