//-----------------------------------------------------------------------------
// The bridge: the motion window's actions. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"
#include "actions.h"

namespace SolveSpace {
namespace ForTool {

namespace {

// How an action is asked for, as it's listed.
bool Usage(const char *name, std::string *why) {
    for(size_t i = 0; i < motionActions.n; i++) {
        const Action &a = motionActions.action[i];
        if(strcmp(a.name, name) == 0) *why = std::string("act ") + a.name + " " + a.params;
    }
    return false;
}

// The rest of the arguments, from the ith, as typed, with spaces between.
std::string Rest(const Args &args, size_t i) {
    std::string s;
    for(; i < args.size(); i++) s += (s.empty() ? "" : " ") + args[i];
    return s;
}

bool HandleOf(const std::string &arg, char want, uint32_t *v, std::string *why) {
    char kind;
    if(!ParseHandle(arg, &kind, v) || kind != want) {
        const char *like = (want == 'g') ? "a group's, like g:2" :
                           (want == 'c') ? "a constraint's, like c:1f" : "an entity's, like e:30004";
        *why = "'" + arg + "' isn't " + like;
        return false;
    }
    return true;
}

Group *GroupArg(const std::string &arg, std::string *why) {
    uint32_t v;
    if(!HandleOf(arg, 'g', &v, why)) return NULL;
    Group *g = SK.group.FindByIdNoOops(hGroup{ v });
    if(!g) *why = "there's no " + arg;
    return g;
}

Constraint *ConstraintArg(const std::string &arg, std::string *why) {
    uint32_t v;
    if(!HandleOf(arg, 'c', &v, why)) return NULL;
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) *why = "there's no " + arg;
    return c;
}

Entity *EntityArg(const std::string &arg, std::string *why) {
    uint32_t v;
    if(!HandleOf(arg, 'e', &v, why)) return NULL;
    Entity *e = SK.entity.FindByIdNoOops(hEntity{ v });
    if(!e) *why = "there's no " + arg;
    return e;
}

// Each of the arguments from the ith on, of that kind.
bool Constraints(const Args &args, size_t i, std::vector<hConstraint> *hcs, std::string *why) {
    for(; i < args.size(); i++) {
        Constraint *c = ConstraintArg(args[i], why);
        if(!c) return false;
        hcs->push_back(c->h);
    }
    return true;
}

bool Entities(const Args &args, size_t i, std::vector<hEntity> *hes, std::string *why) {
    for(; i < args.size(); i++) {
        Entity *e = EntityArg(args[i], why);
        if(!e) return false;
        hes->push_back(e->h);
    }
    return true;
}

// A pose, by its letter, as B, or its alias.
bool PoseArg(Group *g, const std::string &arg, int *index, std::string *why) {
    *index = SS.FindPose(g->h, arg);
    if(*index >= 0) return true;
    *why = g->DescriptionString() + " has no pose " + arg + "; a pose is named by its letter, "
           "as B, or by its alias";
    return false;
}

// A move, by the pose it goes to.
bool MoveArg(Group *g, const std::string &arg, int *to, std::string *why) {
    if(!PoseArg(g, arg, to, why)) return false;
    if(*to >= 1) return true;
    *why = "a move is named by the pose it goes to, from B; the moves start at A";
    return false;
}

bool OnOff(const std::string &arg, bool *on, std::string *why) {
    if(arg == "on" || arg == "off") {
        *on = (arg == "on");
        return true;
    }
    *why = "'" + arg + "' is on or off";
    return false;
}

bool Either(const std::string &arg, const char *a, const char *b, bool *isB,
            std::string *why) {
    if(arg == a || arg == b) {
        *isB = (arg == b);
        return true;
    }
    *why = "'" + arg + "' is " + a + " or " + b;
    return false;
}

// A count from 1, up to so many.
bool CountArg(const std::string &arg, int most, int *n, std::string *why) {
    char *end;
    long v = strtol(arg.c_str(), &end, 10);
    if(*end != '\0' || arg.empty() || v < 1 || v > most) {
        *why = (most < 1) ? "there are none" : ssprintf("'%s' is a number from 1 to %d",
                                                         arg.c_str(), most);
        return false;
    }
    *n = (int)v;
    return true;
}

// A motion set, by its name, or its number, from 1; as its place, from 0.
bool MotionSetArg(Group *g, const std::string &arg, int *i, std::string *why) {
    int count = g->MotionSetCount();
    for(int k = 0; k < count; k++) {
        if(g->MotionSetName(k) == arg) {
            *i = k;
            return true;
        }
    }
    int n;
    if(!CountArg(arg, count, &n, why)) {
        *why = g->DescriptionString() + " has no motion set " + arg + "; name it, or give its "
               "number, from 1";
        return false;
    }
    *i = n - 1;
    return true;
}

// A drive set, by its name, or its number, from 1; or, if it may be, the free
// set, as 0.
bool DriveSetArg(Group *g, const std::string &arg, bool free, int *set, std::string *why) {
    int count = (int)g->driveSets.size();
    if(free && arg == "free" && count > 0) {
        *set = 0;
        return true;
    }
    for(int k = 0; k < count; k++) {
        if(g->DriveSetName(k) == arg) {
            *set = k + 1;
            return true;
        }
    }
    if(!CountArg(arg, count, set, why)) {
        *why = g->DescriptionString() + " has no drive set " + arg + "; name it, or give its "
               "number, from 1" + (free ? ", or free" : "");
        return false;
    }
    return true;
}

// The moves of the active group, in pose mode, as the motion window's timing
// tab shows them, with its boxes; or why not.
bool TimingShown(Group *g, std::string *why) {
    if(g->h != SS.GW.activeGroup) {
        *why = g->DescriptionString() + " isn't the active group, whose moves the motion "
               "window shows; activate it first";
        return false;
    }
    if(!g->PoseModeActive()) {
        *why = "the moves are timed in pose mode, with two poses or more";
        return false;
    }
    return true;
}

// A dimension the timing tab shows, with its limits and peaks: one that
// drives any of the active group's moves, or is watched.
Constraint *TimedArg(const std::string &arg, std::string *why) {
    Constraint *c = ConstraintArg(arg, why);
    if(!c || !TimingShown(SK.GetGroup(c->group), why)) return NULL;
    std::vector<hConstraint> dims = SS.PoseCapturedDimensions(c->group);
    if(std::find(dims.begin(), dims.end(), c->h) == dims.end()) {
        *why = arg + " doesn't drive any of the moves, nor is it watched; the limits are of "
               "those that do, or are";
        return NULL;
    }
    return c;
}

// A point the timing tab shows: one that two or more of those place, or
// that's followed.
Entity *TimedPointArg(Group *g, const std::string &arg, std::string *why) {
    Entity *e = EntityArg(arg, why);
    if(!e) return NULL;
    if(!e->IsPoint()) {
        *why = arg + " isn't a point";
        return NULL;
    }
    std::vector<std::vector<hConstraint>> placedBy;
    std::vector<hEntity> points =
        SS.PoseCapturedPoints(g->h, SS.PoseCapturedDimensions(g->h), &placedBy);
    if(std::find(points.begin(), points.end(), e->h) == points.end()) {
        *why = arg + " isn't placed by two or more of the dimensions that drive the moves, "
               "nor followed; follow it first, from its page in the Property Browser";
        return NULL;
    }
    return e;
}

// What an action did shown, as the motion window shows it after an edit;
// or if it wasn't done, why left to what was said, which the answer says.
bool Settle(bool done, std::string *why) {
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
    SS.GW.Invalidate();
    SS.Refresh();
    return done;
}

// And what it was done to, described.
bool Answer(bool done, hGroup hg, std::string *result, std::string *why) {
    if(!Settle(done, why)) return false;
    Group *g = SK.group.FindByIdNoOops(hg);
    *result = g ? Describe(g) : "null";
    return true;
}

bool Answer(bool done, hConstraint hc, std::string *result, std::string *why) {
    if(!Settle(done, why)) return false;
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    *result = c ? Describe(c) : "null";
    return true;
}

bool Answer(bool done, hEntity he, std::string *result, std::string *why) {
    if(!Settle(done, why)) return false;
    Entity *e = SK.entity.FindByIdNoOops(he);
    *result = e ? Describe(e) : "null";
    return true;
}

// Of what has nothing in the sketch to describe, the motion window.
bool AnswerWindow(bool done, std::string *result, std::string *why) {
    if(!Settle(done, why)) return false;
    ShowAgain(&SS.MW);
    *result = WindowIfShown("motion");
    return true;
}

//-----------------------------------------------------------------------------
// Playing and previewing the poses
//-----------------------------------------------------------------------------

bool StepPose(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("step-pose", why);
    Group *g = GroupArg(args[0], why);
    bool forward;
    if(!g || !Either(args[1], "back", "forward", &forward, why)) return false;
    return Answer(Act::StepPose(g->h, forward ? 1 : -1), g->h, result, why);
}

bool Play(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("play", why);
    Group *g = GroupArg(args[0], why);
    bool on;
    if(!g || !OnOff(args[1], &on, why)) return false;
    // Why not, as it's said, as for the link.
    return Answer(Act::PlayPoses(g->h, on), g->h, result, why);
}

bool PreviewPaths(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 2) return Usage("preview-paths", why);
    Group *g = GroupArg(args[0], why);
    bool on;
    std::vector<hEntity> of;
    if(!g || !OnOff(args[1], &on, why) || !Entities(args, 2, &of, why)) return false;
    return Answer(Act::PreviewPaths(g->h, on, of), g->h, result, why);
}

//-----------------------------------------------------------------------------
// The timing tab
//-----------------------------------------------------------------------------

bool PlaySpeed(const Args &args, std::string *result, std::string *why) {
    if(args.empty()) return Usage("play-speed", why);
    return AnswerWindow(Act::SetPlaySpeed(Rest(args, 0)), result, why);
}

bool GoToTime(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 2) return Usage("go-to-time", why);
    Group *g = GroupArg(args[0], why);
    if(!g || !TimingShown(g, why)) return false;
    return Answer(Act::GoToTime(g->h, Rest(args, 1)), g->h, result, why);
}

// Those that take a group, a move, and what's typed for it.
bool GroupMove(const char *name, const Args &args, Group **g, int *to, std::string *why) {
    if(args.size() < 3) return Usage(name, why);
    *g = GroupArg(args[0], why);
    return *g && TimingShown(*g, why) && MoveArg(*g, args[1], to, why);
}

bool MoveTime(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int to;
    if(!GroupMove("move-time", args, &g, &to, why)) return false;
    return Answer(Act::SetMoveTime(g->h, to, Rest(args, 2)), g->h, result, why);
}

bool MoveRamp(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int to;
    if(!GroupMove("move-ramp", args, &g, &to, why)) return false;
    if(g->poseTime[to] <= 0) {
        *why = "the move to " + g->PoseTitle(to) + " is as quick as its limits allow; type its "
               "time first, with move-time";
        return false;
    }
    return Answer(Act::SetMoveRamp(g->h, to, Rest(args, 2)), g->h, result, why);
}

bool MoveShape(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int to;
    if(!GroupMove("move-shape", args, &g, &to, why)) return false;
    return Answer(Act::SetMoveShape(g->h, to, Rest(args, 2)), g->h, result, why);
}

bool Blend(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 3) return Usage("blend", why);
    Group *g = GroupArg(args[0], why);
    int at;
    if(!g || !TimingShown(g, why) || !PoseArg(g, args[1], &at, why)) return false;
    if(at < 1 || at + 1 >= g->PoseCount()) {
        *why = "a blend is at a pose with a move to it and another from it: not the first or "
               "the last";
        return false;
    }
    return Answer(Act::SetBlend(g->h, at, Rest(args, 2)), g->h, result, why);
}

bool DimensionLimit(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 3) return Usage("dimension-limit", why);
    Constraint *c = TimedArg(args[0], why);
    bool accel;
    if(!c || !Either(args[1], "speed", "accel", &accel, why)) return false;
    return Answer(Act::SetDimensionLimit(c->h, accel, Rest(args, 2)), c->h, result, why);
}

bool DimensionPeak(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 4) return Usage("dimension-peak", why);
    Constraint *c = TimedArg(args[0], why);
    if(!c) return false;
    Group *g = SK.GetGroup(c->group);
    int to;
    bool accel;
    if(!MoveArg(g, args[1], &to, why) || !Either(args[2], "speed", "accel", &accel, why)) {
        return false;
    }
    hConstraint hc = c->h;
    // Of the moves as they're timed now.
    SS.PoseTimingReady(g->h);
    return Answer(Act::SetDimensionPeak(hc, to, accel, Rest(args, 3)), hc, result, why);
}

bool PointLimit(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 3) return Usage("point-limit", why);
    Group *g = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    if(!g || !TimingShown(g, why)) return false;
    Entity *e = TimedPointArg(g, args[0], why);
    bool accel;
    if(!e || !Either(args[1], "speed", "accel", &accel, why)) return false;
    hEntity he = e->h;
    return Answer(Act::SetPointLimit(g->h, he, accel, Rest(args, 2)), he, result, why);
}

bool PointPeak(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 4) return Usage("point-peak", why);
    Group *g = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    if(!g || !TimingShown(g, why)) return false;
    Entity *e = TimedPointArg(g, args[0], why);
    int to;
    bool accel;
    if(!e || !MoveArg(g, args[1], &to, why) ||
       !Either(args[2], "speed", "accel", &accel, why)) {
        return false;
    }
    hEntity he = e->h;
    SS.PoseTimingReady(g->h);
    return Answer(Act::SetPointPeak(g->h, he, to, accel, Rest(args, 3)), he, result, why);
}

//-----------------------------------------------------------------------------
// Motion sets and drive sets
//-----------------------------------------------------------------------------

bool NewMotionSet(const Args &args, std::string *result, std::string *why) {
    if(args.empty() || args.size() > 2 || (args.size() == 2 && args[1] != "copy")) {
        return Usage("new-motion-set", why);
    }
    Group *g = GroupArg(args[0], why);
    if(!g) return false;
    return Answer(Act::NewMotionSet(g->h, args.size() == 2), g->h, result, why);
}

// Those that take a group and a motion set.
bool GroupMotionSet(const char *name, const Args &args, size_t least, Group **g, int *i,
                    std::string *why) {
    if(args.size() < least) return Usage(name, why);
    *g = GroupArg(args[0], why);
    return *g && MotionSetArg(*g, args[1], i, why);
}

bool SwitchMotionSet(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int i;
    if(args.size() != 2) return Usage("switch-motion-set", why);
    if(!GroupMotionSet("switch-motion-set", args, 2, &g, &i, why)) return false;
    // With just the one, it's the group's own already.
    bool done = g->motionSets.empty() || Act::SwitchMotionSet(g->h, i);
    return Answer(done, g->h, result, why);
}

bool RenameMotionSet(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int i;
    if(!GroupMotionSet("rename-motion-set", args, 3, &g, &i, why)) return false;
    return Answer(Act::RenameMotionSet(g->h, i, Rest(args, 2)), g->h, result, why);
}

bool DeleteMotionSet(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int i;
    if(args.size() != 2) return Usage("delete-motion-set", why);
    if(!GroupMotionSet("delete-motion-set", args, 2, &g, &i, why)) return false;
    // With just the one, which has no link to delete it.
    if(g->motionSets.size() < 2) {
        *why = "the only motion set of a group can't be deleted; delete its poses instead";
        return false;
    }
    return Answer(Act::DeleteMotionSet(g->h, i), g->h, result, why);
}

bool OtherMotionSets(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("other-motion-sets", why);
    Group *g = GroupArg(args[0], why);
    bool on;
    if(!g || !OnOff(args[1], &on, why)) return false;
    // As they're only drawn for the active group, and then no longer.
    if(on && g->h != SS.GW.activeGroup) {
        *why = g->DescriptionString() + " isn't the active group, whose other motion sets "
               "are drawn; activate it first";
        return false;
    }
    return Answer(Act::ShowOtherMotionSets(g->h, on), g->h, result, why);
}

// Which of a group's paths are drawn over the sketch, whether or not it's the
// active group: as the radios on its page, and the tick in the list of groups.
bool SetGroupPaths(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("set-group-paths", why);
    Group *g = GroupArg(args[0], why);
    if(!g) return false;
    int paths;
    if(args[1] == "none") {
        paths = Group::PATHS_NONE;
    } else if(args[1] == "set") {
        paths = Group::PATHS_OWN_SET;
    } else if(args[1] == "sets") {
        paths = Group::PATHS_EVERY_SET;
    } else {
        *why = "'" + args[1] + "' isn't none, set (the one it's in) or sets (every set but "
               "tests)";
        return false;
    }
    if(g->h == Group::HGROUP_REFERENCES) {
        *why = "the references have no poses, so no paths to draw";
        return false;
    }
    return Answer(Act::SetGroupPaths(g->h, paths), g->h, result, why);
}

// A motion set marked as a test, or not, of any group, as its page has it.
bool SetMotionSetTest(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int i;
    bool test;
    if(args.size() != 3) return Usage("set-motion-set-test", why);
    if(!GroupMotionSet("set-motion-set-test", args, 3, &g, &i, why) ||
       !OnOff(args[2], &test, why)) {
        return false;
    }
    if(g->motionSets.size() < 2) {
        *why = "with only the one motion set, there's none to mark as a test";
        return false;
    }
    return Answer(Act::SetMotionSetTest(g->h, i, test), g->h, result, why);
}

bool MirrorMotionSet(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("mirror-motion-set", why);
    Group *g = GroupArg(args[0], why);
    Entity *e = g ? EntityArg(args[1], why) : NULL;
    if(!g || !e) return false;
    if(e->type != Entity::Type::LINE_SEGMENT) {
        *why = args[1] + " isn't a line segment";
        return false;
    }
    return Answer(Act::MirrorMotionSet(g->h, e->h), g->h, result, why);
}

bool NewDriveSet(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 2) return Usage("new-drive-set", why);
    Group *g = GroupArg(args[0], why);
    std::vector<hConstraint> dims;
    if(!g || !Constraints(args, 1, &dims, why)) return false;
    return Answer(Act::NewDriveSet(g->h, dims), g->h, result, why);
}

bool SwitchDriveSet(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("switch-drive-set", why);
    Group *g = GroupArg(args[0], why);
    int set;
    if(!g || !DriveSetArg(g, args[1], /*free=*/true, &set, why)) return false;
    return Answer(Act::SwitchDriveSet(g->h, set), g->h, result, why);
}

bool RenameDriveSet(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 3) return Usage("rename-drive-set", why);
    Group *g = GroupArg(args[0], why);
    int set;
    if(!g || !DriveSetArg(g, args[1], /*free=*/false, &set, why)) return false;
    return Answer(Act::RenameDriveSet(g->h, set - 1, Rest(args, 2)), g->h, result, why);
}

bool DeleteDriveSet(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("delete-drive-set", why);
    Group *g = GroupArg(args[0], why);
    int set;
    if(!g || !DriveSetArg(g, args[1], /*free=*/false, &set, why)) return false;
    return Answer(Act::DeleteDriveSet(g->h, set - 1), g->h, result, why);
}

//-----------------------------------------------------------------------------
// Design, checks and output
//-----------------------------------------------------------------------------

bool DesignValue(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 2) return Usage("design-value", why);
    Constraint *c = ConstraintArg(args[0], why);
    if(!c) return false;
    if(!c->designVar || !c->CanBeDesignVariable()) {
        *why = args[0] + " isn't a design variable; mark it one first, with set-design-variable";
        return false;
    }
    hConstraint hc = c->h;
    return Answer(Act::SetDesignValue(hc, Rest(args, 1)), hc, result, why);
}

bool Sweep(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 4) return Usage("sweep", why);
    Constraint *c = ConstraintArg(args[0], why);
    if(!c) return false;
    // What's set for it left as it was, if it's refused.
    auto &sw = SS.designSweep;
    hConstraint var = sw.var;
    double from = sw.from, to = sw.to;
    int count = sw.count;
    bool done = Act::SweepVariable(c->h) && Act::SetSweepEnd(/*to=*/false, args[1]) &&
                Act::SetSweepEnd(/*to=*/true, args[2]) && Act::SetSweepCount(args[3]) &&
                Act::RunSweep(true);
    if(!done) {
        sw.var   = var;
        sw.from  = from;
        sw.to    = to;
        sw.count = count;
    }
    return AnswerWindow(done, result, why);
}

bool StopSweep(const Args &args, std::string *result, std::string *why) {
    if(!args.empty()) return Usage("stop-sweep", why);
    return AnswerWindow(Act::RunSweep(false), result, why);
}

bool ApplySweep(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("apply-sweep", why);
    const auto &sw = SS.designSweep;
    int n;
    if(!CountArg(args[0], (int)sw.runs.size(), &n, why)) return false;
    hConstraint var = sw.var;
    return Answer(Act::ApplySweep((size_t)n - 1), var, result, why);
}

bool NearSingularBelow(const Args &args, std::string *result, std::string *why) {
    if(args.empty()) return Usage("near-singular-below", why);
    return AnswerWindow(Act::SetNearSingularBelow(Rest(args, 0)), result, why);
}

// An obstacle, by any of its lines or curves.
Entity *ObstacleArg(const std::string &arg, std::string *why) {
    Entity *e = EntityArg(arg, why);
    if(!e) return NULL;
    Request *r = e->h.isFromRequest() ? SK.request.FindByIdNoOops(e->h.request()) : NULL;
    if(!r || !r->obstacle) {
        *why = arg + " isn't of an obstacle; make one with Motion > Toggle Obstacle";
        return NULL;
    }
    return e;
}

bool PushToGoals(const Args &args, std::string *result, std::string *why) {
    if(args.empty() || args.size() > 2) return Usage("push-to-goals", why);
    Group *g = GroupArg(args[0], why);
    if(!g) return false;
    hEntity only = {};
    if(args.size() == 2) {
        Entity *e = ObstacleArg(args[1], why);
        if(!e) return false;
        only = e->h;
    }
    hGroup hg = g->h;
    if(!Act::PushToGoals(hg, only)) {
        // What came of it, as it's said under the obstacles' heading.
        Settle(false, why);
        if(!SS.clearances.pushed.empty()) *why = SS.clearances.pushed;
        return false;
    }
    return Answer(true, hg, result, why);
}

bool ExportEvery(const Args &args, std::string *result, std::string *why) {
    if(args.empty()) return Usage("export-every", why);
    return AnswerWindow(Act::SetExportEvery(Rest(args, 0)), result, why);
}

// What's exported, and where.
bool AnswerExported(bool done, hGroup hg, const Platform::Path &path, std::string *result,
                    std::string *why) {
    if(!Answer(done, hg, result, why)) return false;
    *result = Object().Add("path", Quote(Plain(path))).Add("group", *result).Done();
    return true;
}

// Whether the last argument, after so many, is overwrite, as it may be.
bool Overwrite(const Args &args, size_t before, bool *overwrite) {
    *overwrite = args.size() == before + 1 && args[before] == "overwrite";
    return args.size() == before || *overwrite;
}

bool ExportTrajectory(const Args &args, std::string *result, std::string *why) {
    bool overwrite;
    if(!Overwrite(args, 2, &overwrite)) return Usage("export-trajectory", why);
    Group *g = GroupArg(args[0], why);
    if(!g) return false;
    Platform::Path csv = AbsolutePath(args[1]);
    // Nor the plots beside it over what mayn't be written over either.
    if(!MayWrite(csv, overwrite, why) || !MayWrite(csv.WithExtension("svg"), overwrite, why)) {
        return false;
    }
    return AnswerExported(Act::ExportTrajectory(g->h, csv), g->h, csv, result, why);
}

bool ExportTrajectoryAs(const Args &args, std::string *result, std::string *why) {
    bool overwrite;
    if(!Overwrite(args, 3, &overwrite)) return Usage("export-trajectory-as", why);
    Group *g = GroupArg(args[0], why);
    if(!g) return false;
    using Format = SolveSpaceUI::TrajectoryFormat;
    Format format;
    if(args[1] == "ros") {
        format = Format::ROS_JSON;
    } else if(args[1] == "arduino") {
        format = Format::ARDUINO;
    } else if(args[1] == "urscript") {
        format = Format::URSCRIPT;
    } else if(args[1] == "gcode") {
        format = Format::GCODE;
    } else {
        *why = "'" + args[1] + "' is ros, arduino, urscript or gcode";
        return false;
    }
    Platform::Path path = AbsolutePath(args[2]);
    if(!MayWrite(path, overwrite, why)) return false;
    return AnswerExported(Act::ExportTrajectoryAs(g->h, format, path), g->h, path, result, why);
}

bool PathsAsSplines(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("paths-as-splines", why);
    Group *g = GroupArg(args[0], why);
    if(!g) return false;
    // The group it's made in, which is then the active one.
    bool done = Act::PathsAsSplines(g->h);
    return Answer(done, SS.GW.activeGroup, result, why);
}

//-----------------------------------------------------------------------------
// The uncertainty, and pins
//-----------------------------------------------------------------------------

bool TrackUncertainty(const Args &args, std::string *result, std::string *why) {
    std::vector<hEntity> hes;
    if(args.empty()) return Usage("track-uncertainty", why);
    if(!Entities(args, 0, &hes, why)) return false;
    hGroup hg = SS.GW.activeGroup;
    // And then shown, on its tab, as from the menu.
    bool done = Act::TrackUncertainty(hg, hes);
    if(done) MotionWindow::ShowTab(MotionWindow::TAB_UNCERTAINTY);
    return Answer(done, hg, result, why);
}

bool UntrackUncertainty(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("untrack-uncertainty", why);
    Group *g = GroupArg(args[0], why);
    int n;
    if(!g || !CountArg(args[1], (int)g->uncTracked.size(), &n, why)) return false;
    return Answer(Act::UntrackUncertainty(g->h, (size_t)n - 1), g->h, result, why);
}

// A dimension that can have a ±.
Constraint *UncertainArg(const std::string &arg, std::string *why) {
    Constraint *c = ConstraintArg(arg, why);
    if(c && !c->CanHaveUncertainty()) {
        *why = arg + " can't have a ±: it's a dimension with a value that can";
        return NULL;
    }
    return c;
}

bool UncertaintySpread(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("uncertainty-spread", why);
    Constraint *c = UncertainArg(args[0], why);
    bool evenly;
    if(!c || !Either(args[1], "normal", "even", &evenly, why)) return false;
    hConstraint hc = c->h;
    return Answer(Act::SetUncertaintySpread(hc, evenly), hc, result, why);
}

bool Pin(const Args &args, std::string *result, std::string *why) {
    if(args.empty() || args.size() > 2) return Usage("pin", why);
    std::vector<hEntity> hes;
    if(!Entities(args, 0, &hes, why)) return false;
    hEntity on = (hes.size() > 1) ? hes[1] : hEntity{};
    return Answer(Act::TogglePin(hes[0], on), SS.GW.activeGroup, result, why);
}

//-----------------------------------------------------------------------------
// The analysis, sweeps, clearances, and what's drawn over the sketch
//-----------------------------------------------------------------------------

// The active group's moves, in pose mode, as the motion window's tabs show
// what's of them; or why not.
bool MovesShown(Group *g, const char *what, std::string *why) {
    if(g->h != SS.GW.activeGroup) {
        *why = g->DescriptionString() + " isn't the active group, whose " + what +
               " the motion window shows; activate it first";
        return false;
    }
    if(!g->PoseModeActive()) {
        *why = std::string("the motion window shows ") + what + " in pose mode, with two "
               "poses or more";
        return false;
    }
    return true;
}

Group *ActiveMovesShown(const char *what, std::string *why) {
    Group *g = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    if(!g) {
        *why = "there's no active group";
        return NULL;
    }
    return MovesShown(g, what, why) ? g : NULL;
}

bool ExportAnalysis(const Args &args, std::string *result, std::string *why) {
    bool overwrite;
    if(!Overwrite(args, 2, &overwrite)) return Usage("export-analysis", why);
    Group *g = GroupArg(args[0], why);
    if(!g || !MovesShown(g, "analysis", why)) return false;
    hGroup hg = g->h;
    Platform::Path page = AbsolutePath(args[1]);
    if(!MayWrite(page, overwrite, why)) return false;
    // Each set's folder beside it held to the same as the page, as where the
    // export's dialog took a tool's file: written into, if there's anything
    // in it, only to overwrite it.
    auto &dialogs = Platform::dialogsForTool;
    bool was = dialogs.overwrite;
    dialogs.overwrite = overwrite;
    bool done = Act::ExportAnalysis(hg, page);
    dialogs.overwrite = was;
    return AnswerExported(done, hg, page, result, why);
}

bool LeaveOutOfAnalysis(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int i;
    bool out;
    if(args.size() != 3) return Usage("leave-out-of-analysis", why);
    if(!GroupMotionSet("leave-out-of-analysis", args, 3, &g, &i, why) ||
       !OnOff(args[2], &out, why) || !MovesShown(g, "analysis", why)) {
        return false;
    }
    if(g->motionSets.size() < 2) {
        *why = "with only the one motion set, it's the analysis; there's none to leave out";
        return false;
    }
    return Answer(Act::LeaveOutOfAnalysis(g->h, i, out), g->h, result, why);
}

bool AnalysisVideo(const Args &args, std::string *result, std::string *why) {
    bool on;
    if(args.size() != 1) return Usage("analysis-video", why);
    if(!OnOff(args[0], &on, why)) return false;
    return AnswerWindow(Act::SetAnalysisVideo(on), result, why);
}

bool UncertaintyShown(const Args &args, std::string *result, std::string *why) {
    bool on;
    if(args.size() != 1) return Usage("uncertainty-shown", why);
    if(!OnOff(args[0], &on, why)) return false;
    return AnswerWindow(Act::ShowUncertainty(on), result, why);
}

bool ClearSweep(const Args &args, std::string *result, std::string *why) {
    if(!args.empty()) return Usage("clear-sweep", why);
    const auto &sw = SS.designSweep;
    if(sw.running) {
        *why = "the sweep is running; stop it first, with stop-sweep";
        return false;
    }
    if(sw.group != SS.GW.activeGroup || sw.runs.empty()) {
        *why = "there's no sweep of the active group's to clear";
        return false;
    }
    return AnswerWindow(Act::ClearSweep(), result, why);
}

bool SweepEverySet(const Args &args, std::string *result, std::string *why) {
    bool on;
    if(args.size() != 1) return Usage("sweep-every-set", why);
    if(!OnOff(args[0], &on, why)) return false;
    Group *g = ActiveMovesShown("the sweep", why);
    if(!g) return false;
    if(g->MotionSetCount() < 2) {
        *why = g->DescriptionString() + " has only the one motion set; a sweep walks every "
               "one only of more";
        return false;
    }
    return AnswerWindow(Act::SetSweepEverySet(on), result, why);
}

bool SweepGapAgainst(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("sweep-gap-against", why);
    Group *other = GroupArg(args[0], why);
    if(!other || !ActiveMovesShown("the clearance between sweeps", why)) return false;
    return AnswerWindow(Act::SetSweepGapOther(other->h), result, why);
}

bool FindSweepGap(const Args &args, std::string *result, std::string *why) {
    if(!args.empty()) return Usage("find-sweep-gap", why);
    if(!ActiveMovesShown("the clearance between sweeps", why)) return false;
    return AnswerWindow(Act::FindSweepGap(), result, why);
}

bool SweepGapUnderMouse(const Args &args, std::string *result, std::string *why) {
    bool on;
    if(args.size() != 1) return Usage("sweep-gap-under-mouse", why);
    if(!OnOff(args[0], &on, why) || !ActiveMovesShown("the clearance between sweeps", why)) {
        return false;
    }
    return AnswerWindow(Act::SetSweepGapUnderMouse(on), result, why);
}

bool ClearSweepGap(const Args &args, std::string *result, std::string *why) {
    if(!args.empty()) return Usage("clear-sweep-gap", why);
    Group *g = ActiveMovesShown("the clearance between sweeps", why);
    if(!g) return false;
    if(!SS.sweepGap.found || SS.sweepGap.group != g->h) {
        *why = "there's no clearance between sweeps found to clear; find it first, with "
               "find-sweep-gap";
        return false;
    }
    return AnswerWindow(Act::ClearSweepGap(), result, why);
}

bool SweepGapEverySet(const Args &args, std::string *result, std::string *why) {
    bool on;
    if(args.size() != 1) return Usage("sweep-gap-every-set", why);
    if(!OnOff(args[0], &on, why)) return false;
    Group *g = ActiveMovesShown("the clearance between sweeps", why);
    if(!g) return false;
    // Against the other group the window shows, which is the first, if none's
    // been chosen, or the one chosen isn't one it may be now.
    Group *o = SK.group.FindByIdNoOops(Act::SweepGapOtherAsShown());
    if(g->MotionSetCount() < 2 && !(o && o->h != g->h && o->MotionSetCount() > 1)) {
        *why = "neither group has more than the one motion set, to measure every one of";
        return false;
    }
    return AnswerWindow(Act::SetSweepGapEverySet(on), result, why);
}

bool WatchClearance(const Args &args, std::string *result, std::string *why) {
    std::vector<GraphicsWindow::Selection> between;
    if(args.empty()) return Usage("watch-clearance", why);
    if(!Selectable(args, &between, why) || !ActiveMovesShown("what's watched", why)) {
        return false;
    }
    hConstraint made = {};
    bool done = Act::WatchClearance(between, &made);
    return Answer(done, made, result, why);
}

bool OverlayShown(const Args &args, std::string *result, std::string *why) {
    bool hidden;
    if(args.size() < 2) return Usage("overlay", why);
    if(!Either(args.back(), "shown", "hidden", &hidden, why)) return false;
    std::string name = Rest(Args(args.begin(), args.end() - 1), 0);
    return AnswerWindow(Act::ShowOverlay(name, !hidden), result, why);
}

bool RemoveOverlay(const Args &args, std::string *result, std::string *why) {
    if(args.empty()) return Usage("remove-overlay", why);
    return AnswerWindow(Act::RemoveOverlay(Rest(args, 0)), result, why);
}

// Of an obstacle of the active group's, the body, from 1, nearest first, as
// it's listed under it; or the nearest, if it may be.
bool ClearanceBodyArg(const char *name, const Args &args, bool nearest, hEntity *obstacle,
                      size_t *body, std::string *why) {
    if(args.empty() || args.size() > 2 || (args.size() == 1 && !nearest)) {
        return Usage(name, why);
    }
    Entity *e = ObstacleArg(args[0], why);
    if(!e || !ActiveMovesShown("the clearances", why)) return false;
    const SolveSpaceUI::ObstacleClearance *oc = SS.ObstacleClearanceOf(e->h);
    if(!oc) {
        *why = args[0] + " isn't of an obstacle the active group keeps clear of";
        return false;
    }
    if(!oc->counts) {
        *why = args[0] + "'s obstacle isn't kept clear of: " + oc->why;
        return false;
    }
    int n = 1;
    if(args.size() == 2 && !CountArg(args[1], (int)oc->bodies.size(), &n, why)) return false;
    *obstacle = e->h;
    *body = (size_t)n - 1;
    return true;
}

bool SelectClearanceBody(const Args &args, std::string *result, std::string *why) {
    hEntity obstacle;
    size_t body;
    if(!ClearanceBodyArg("select-clearance-body", args, false, &obstacle, &body, why)) {
        return false;
    }
    // What's selected, as select answers it.
    if(!Settle(Act::SelectClearanceBody(obstacle, body), why)) return false;
    return VerbSelection({}, result, why);
}

bool GoToLeastClearance(const Args &args, std::string *result, std::string *why) {
    hEntity obstacle;
    size_t body;
    if(!ClearanceBodyArg("go-to-least-clearance", args, true, &obstacle, &body, why)) {
        return false;
    }
    hGroup hg = SS.GW.activeGroup;
    return Answer(Act::GoToLeastClearance(obstacle, body), hg, result, why);
}

bool ClearancesShown(const Args &args, std::string *result, std::string *why) {
    bool on;
    if(args.size() != 1) return Usage("clearances-shown", why);
    if(!OnOff(args[0], &on, why)) return false;
    return AnswerWindow(Act::ShowClearances(on), result, why);
}

const Action list[] = {
    { "step-pose", "g:<group> forward|back",
      "S to the next step of the moves, either way, as the motion window's arrows", StepPose },
    { "play", "g:<group> on|off",
      "plays the moves in time, as they're timed, at the speed set; or stops", Play },
    { "preview-paths", "g:<group> on|off [e:<entity> ...]",
      "previews the group moving between its poses, with the paths of the points given and of "
      "the ends of the lines and arcs; or stops", PreviewPaths },
    { "play-speed", "<speed>", "how much faster than real time the moves play", PlaySpeed },
    { "go-to-time", "g:<group> <seconds>",
      "S where it is at that time, as the moves are timed", GoToTime },
    { "move-time", "g:<group> <pose> auto|<seconds>[, <seconds speeding up>]",
      "how long the move to the pose takes: as little as its limits allow, or as typed, and "
      "how long it speeds up for", MoveTime },
    { "move-ramp", "g:<group> <pose> <seconds>",
      "how long the move to the pose, its time typed, speeds up for, and slows down for, "
      "keeping its time", MoveRamp },
    { "move-shape", "g:<group> <pose> <shape>",
      "how the move to the pose speeds up and slows down: trapezoid, s-curve, a fraction "
      "between them, or a cam law by its name", MoveShape },
    { "blend", "g:<group> <pose> stop|<fraction>",
      "how much the moves either side of the pose are blended there", Blend },
    { "dimension-limit", "c:<dimension> speed|accel none|<value>",
      "the fastest the dimension may go, or speed up, in the moves, in its units a second",
      DimensionLimit },
    { "dimension-peak", "c:<dimension> <pose> speed|accel <value>",
      "in the move to the pose, its time typed, the dimension's top speed or acceleration, set "
      "by how long the move speeds up for", DimensionPeak },
    { "point-limit", "e:<point> speed|accel none|<value>",
      "the fastest the point itself may go, or speed up, in the active group's moves, in any "
      "direction; it's followed", PointLimit },
    { "point-peak", "e:<point> <pose> speed|accel <value>",
      "in the move to the pose, its time typed, the point's top speed or acceleration",
      PointPeak },
    { "new-motion-set", "g:<group> [copy]",
      "a new motion set, empty, or a copy of the group's own, made the group's own",
      NewMotionSet },
    { "switch-motion-set", "g:<group> <set>",
      "that motion set, by its name or its number from 1, made the group's own",
      SwitchMotionSet },
    { "rename-motion-set", "g:<group> <set> <name>", "names the motion set",
      RenameMotionSet },
    { "delete-motion-set", "g:<group> <set>", "deletes the motion set", DeleteMotionSet },
    { "other-motion-sets", "g:<group> on|off",
      "the paths of the group's other motion sets drawn too, but tests, each in a shade of "
      "the group's colour, or only those of the set it's in; as set-group-paths sets or set",
      OtherMotionSets },
    { "set-group-paths", "g:<group> none|set|sets",
      "which of the group's paths between its poses are drawn over the sketch, whether or "
      "not it's the active group: none, those of the motion set it's in, or of every set "
      "but tests; kept with the group, and saved", SetGroupPaths },
    { "set-motion-set-test", "g:<group> <set> on|off",
      "the motion set, by its name or its number from 1, marked as a test, which leaves it "
      "out of the analysis, of the paths of every set, and of the clearance between every "
      "set's sweeps; or not", SetMotionSetTest },
    { "mirror-motion-set", "g:<group> e:<line>",
      "the poses of the group's motion set mirrored across the line", MirrorMotionSet },
    { "new-drive-set", "g:<group> c:<dimension> ...",
      "a drive set of those dimensions: a complete way of driving the group", NewDriveSet },
    { "switch-drive-set", "g:<group> <set>|free",
      "that drive set, by its name or its number from 1, drives the group, or in pose mode "
      "the move S is in; or the free set, none", SwitchDriveSet },
    { "rename-drive-set", "g:<group> <set> <name>", "names the drive set", RenameDriveSet },
    { "delete-drive-set", "g:<group> <set>", "deletes the drive set", DeleteDriveSet },
    { "design-value", "c:<dimension> <value>",
      "a design variable's value, everywhere, at every pose too", DesignValue },
    { "sweep", "c:<dimension> <from> <to> <values>",
      "walks the moves with the design variable at so many values from one to the other, "
      "drawing the paths each makes", Sweep },
    { "stop-sweep", "", "stops the sweep", StopSweep },
    { "apply-sweep", "<n>",
      "gives the design variable the value of the sweep's nth run, from 1", ApplySweep },
    { "near-singular-below", "never|<fraction>",
      "how near singular counts, against how it usually is through the moves",
      NearSingularBelow },
    { "push-to-goals", "g:<group> [e:<obstacle>]",
      "the poses' soft values changed, the least, so that each obstacle with a goal, or the "
      "one given, is kept that clear", PushToGoals },
    { "export-every", "<seconds>",
      "how often the moves are sampled, exported for a controller", ExportEvery },
    { "export-trajectory", "g:<group> <path> [overwrite]",
      "what the dimensions that drive the moves, and those watched, do through them: a table "
      "there, and plots beside it as an SVG; not over the sketch, or what it links or shows, "
      "nor over what's there unless overwrite's given", ExportTrajectory },
    { "export-trajectory-as", "g:<group> ros|arduino|urscript|gcode <path> [overwrite]",
      "the moves sampled for a controller, written there; not over the sketch, or what it "
      "links or shows, nor over what's there unless overwrite's given", ExportTrajectoryAs },
    { "paths-as-splines", "g:<group>",
      "the paths of the points previewed, as splines, in a new group after the group",
      PathsAsSplines },
    { "track-uncertainty", "e:<entity> ...",
      "tracks the uncertainty of the points, lines or curves of the active group; or if all "
      "of them are tracked, no longer", TrackUncertainty },
    { "untrack-uncertainty", "g:<group> <n>",
      "tracks the nth that's tracked, from 1, no longer", UntrackUncertainty },
    { "uncertainty-spread", "c:<dimension> normal|even",
      "the dimension's ± as three standard deviations, or spread evenly", UncertaintySpread },
    { "pin", "e:<point or line> [e:<line>]",
      "a pin at the pose the active group is at, or those ticked, or none if there's one; "
      "with a line, the point held on it", Pin },
    { "export-analysis", "g:<group> <path> [overwrite]",
      "everything of the motion sets not left out, for analysis: a page there, and beside it "
      "a folder for each set; not over the sketch, or what it links or shows, nor over what's "
      "there, nor into a set's folder with anything in it, unless overwrite's given; the "
      "page isn't opened", ExportAnalysis },
    { "leave-out-of-analysis", "g:<group> <set> on|off",
      "the motion set, by its name or its number from 1, left out of the analysis, or put "
      "back in it: marked as a test, or not, as set-motion-set-test", LeaveOutOfAnalysis },
    { "analysis-video", "on|off",
      "whether the analysis has a video of each motion set's moves", AnalysisVideo },
    { "uncertainty-shown", "on|off",
      "the uncertainty shown in the sketch, as ellipses and bodies, or not", UncertaintyShown },
    { "clear-sweep", "", "the sweep's runs, and their paths, cleared", ClearSweep },
    { "sweep-every-set", "on|off",
      "whether a sweep walks every motion set of the active group, or only its own; what's "
      "swept is cleared, if it's changed", SweepEverySet },
    { "sweep-gap-against", "g:<group>",
      "the other group whose sweep the active group's is measured against", SweepGapAgainst },
    { "find-sweep-gap", "",
      "the least gap between the space the active group's moves sweep through and the other "
      "group's, found", FindSweepGap },
    { "sweep-gap-under-mouse", "on|off",
      "whether hovering between the two sweeps shows the gap there; found first, if it isn't",
      SweepGapUnderMouse },
    { "clear-sweep-gap", "", "the gap between the sweeps cleared", ClearSweepGap },
    { "sweep-gap-every-set", "on|off",
      "whether the gap between the sweeps is of every motion set of each group; found again, "
      "if it was", SweepGapEverySet },
    { "watch-clearance", "e:<entity> e:<entity>",
      "the clearance between the two, selected, made and watched through the moves, as "
      "Constrain > Clearance makes it", WatchClearance },
    { "overlay", "<name> shown|hidden",
      "what the tools have drawn over the sketch, by its name, shown or hidden", OverlayShown },
    { "remove-overlay", "<name>",
      "what the tools have drawn over the sketch, by its name, removed", RemoveOverlay },
    { "select-clearance-body", "e:<obstacle> <n>",
      "of the obstacle, by any of its lines or curves, the nth body near it, from 1, nearest "
      "first, selected, the whole body", SelectClearanceBody },
    { "go-to-least-clearance", "e:<obstacle> [<n>]",
      "S where the obstacle's nth body, from 1, or the nearest, comes nearest to it in the "
      "moves", GoToLeastClearance },
    { "clearances-shown", "on|off",
      "the gaps to the obstacles drawn in the sketch, or not", ClearancesShown },
};

}

const Actions motionActions = { list, sizeof(list) / sizeof(list[0]) };

}
}
