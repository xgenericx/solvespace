//-----------------------------------------------------------------------------
// The bridge: actions on poses, and what the moves do, as the Property
// Browser's links do them. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"
#include "actions.h"

namespace SolveSpace {
namespace ForTool {

namespace {

//-----------------------------------------------------------------------------
// What an action's given
//-----------------------------------------------------------------------------

// How an action is asked for, as it's listed, if what's wrong isn't said
// already.
bool Usage(const char *name, std::string *why) {
    if(!why->empty()) return false;
    for(size_t i = 0; i < poseActions.n; i++) {
        const Action &a = poseActions.action[i];
        if(strcmp(a.name, name) == 0) *why = std::string("act ") + a.name + " " + a.params;
    }
    return false;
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

// A pose, by its letter, as B, or its alias.
bool PoseArg(Group *g, const std::string &arg, int *index, std::string *why) {
    *index = SS.FindPose(g->h, arg);
    if(*index >= 0) return true;
    *why = ssprintf("there's no pose %s of g:%x; a pose is named by its letter, as B, or its "
                    "alias", arg.c_str(), g->h.v);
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

// A drive set, by its name, or its number, from 1; as its place, from 0.
bool DriveSetArg(Group *g, const std::string &arg, int *i, std::string *why) {
    int count = (int)g->driveSets.size();
    for(int k = 0; k < count; k++) {
        if(g->DriveSetName(k) == arg) {
            *i = k;
            return true;
        }
    }
    int n;
    if(!CountArg(arg, count, &n, why)) {
        *why = g->DescriptionString() + " has no drive set " + arg + "; name it, or give its "
               "number, from 1";
        return false;
    }
    *i = n - 1;
    return true;
}

// Refused, but of a group in pose mode, the active group, with two poses or
// more, as the poses' page shows what's for moving between them.
bool InPoseMode(Group *g, std::string *why) {
    if(!g->PoseModeActive()) {
        *why = ssprintf("g:%x isn't in pose mode, as the active group, with poses", g->h.v);
    }
    return g->PoseModeActive();
}

Constraint *OverlapRuleArg(const std::string &arg, std::string *why) {
    Constraint *c = ConstraintArg(arg, why);
    if(c && !c->IsOverlapRule()) {
        *why = arg + " isn't an overlap rule";
        return NULL;
    }
    // Nor the one an obstacle keeps by itself, which isn't drawn, so has no
    // page with these links: what it is, and that it's a prod, are the
    // obstacle's, made again as the sketch is.
    if(c && c->IsObstacleRule()) {
        *why = arg + " is an obstacle's own rule, kept as its obstacle is: set the obstacle's "
               "with set-obstacle-kind and set-obstacle-clearance instead, or push the poses "
               "clear of it with push-to-goals";
        return NULL;
    }
    return c;
}

// The branch flips found last, of the sketch as it is still; or why not.
bool FlipsFound(std::string *why) {
    if(SS.BranchFlipsFoundFor(SS.branchFlips.selection) && !SS.branchFlips.flips.empty()) {
        return true;
    }
    *why = SS.BranchFlipsFoundFor(SS.branchFlips.selection)
         ? "with what's held, there are no branch flips: it's the only arrangement"
         : "no branch flips are found, for the active group as it is: select what's held, "
           "then command find-branch-flips-of-selected";
    return false;
}

//-----------------------------------------------------------------------------
// What they answer
//-----------------------------------------------------------------------------

bool Answer(bool done, hGroup hg, std::string *result) {
    if(!done) return false;
    Group *g = SK.group.FindByIdNoOops(hg);
    *result = g ? Describe(g) : "null";
    return true;
}

bool Answer(bool done, hConstraint hc, std::string *result) {
    if(!done) return false;
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    *result = c ? Describe(c) : "null";
    return true;
}

bool Answer(bool done, hEntity he, std::string *result) {
    if(!done) return false;
    Entity *e = SK.entity.FindByIdNoOops(he);
    *result = e ? Describe(e) : "null";
    return true;
}

// The poses ticked, by their letters.
bool Ticked(bool done, hGroup hg, std::string *result) {
    if(!done) return false;
    std::vector<std::string> poses;
    for(int i : SK.GetGroup(hg)->TickedPoses()) {
        poses.push_back(Quote(std::string(1, Group::PoseName(i))));
    }
    *result = Object()
        .Add("kind", Quote("ticked"))
        .Add("group", Handle(hg))
        .Add("poses", Array(poses))
        .Done();
    return true;
}

bool Playing(bool done, std::string *result) {
    if(!done) return false;
    const auto &play = SS.posePlay;
    *result = Object()
        .Add("kind", Quote("play"))
        .Add("playing", Boolean(play.playing))
        .Add("group", play.playing ? Handle(play.group) : std::string("null"))
        .Add("loop", Boolean(play.loop))
        .Done();
    return true;
}

bool Envelope(bool done, hGroup hg, std::string *result) {
    if(!done) return false;
    *result = Object()
        .Add("kind", Quote("envelope"))
        .Add("group", Handle(hg))
        .Add("shown", Boolean(SS.poseEnvelope.shown))
        .Add("perBody", Boolean(SS.poseEnvelope.perBody))
        .Add("preview", Boolean(SS.posePreview.group == hg))
        .Done();
    return true;
}

// The flips found, how many, which arrangement this is of them, from 1, as
// the page counts them, and which are flipped from as found.
bool Flips(bool done, std::string *result) {
    if(!done) return false;
    const auto &bf = SS.branchFlips;
    bool found = SS.BranchFlipsFoundFor(bf.selection);
    Object o;
    o.Add("kind", Quote("branch-flips"))
     .Add("found", Boolean(found))
     .Add("everyPose", Boolean(bf.everyPose));
    if(found) {
        uint64_t bits = SS.BranchArrangement(), at = 0;
        for(uint64_t x = bits; x; x >>= 1) at ^= x;
        std::vector<std::string> flipped;
        for(size_t i = 0; i < bf.flips.size(); i++) {
            flipped.push_back(Boolean(i < 64 && (bits & ((uint64_t)1 << i))));
        }
        o.Add("group", Handle(bf.group))
         .Add("flips", Number((double)bf.flips.size()))
         .Add("arrangement", Number((double)at + 1))
         .Add("flipped", Array(flipped));
    }
    *result = o.Done();
    return true;
}

//-----------------------------------------------------------------------------
// The poses
//-----------------------------------------------------------------------------

bool AddPoseDrivers(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("add-pose-drivers", why);
    Group *g = GroupArg(args[0], why);
    if(!g) return false;
    return Answer(Act::AddPoseDrivers(g->h), g->h, result);
}

bool TickPose(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 3) return Usage("tick-pose", why);
    Group *g = GroupArg(args[0], why);
    int pose;
    bool on;
    if(!g || !PoseArg(g, args[1], &pose, why) || !OnOff(args[2], &on, why) ||
       !InPoseMode(g, why)) {
        return false;
    }
    return Ticked(Act::TickPose(g->h, pose, on), g->h, result);
}

bool UntickPoses(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("untick-poses", why);
    Group *g = GroupArg(args[0], why);
    if(!g) return false;
    return Ticked(Act::UntickPoses(g->h), g->h, result);
}

// Every value; or where a point is, and the way a line points, either first,
// or a line alone.
bool CopyPoseToTicked(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 2 || args.size() > 3) return Usage("copy-pose-to-ticked", why);
    Group *g = GroupArg(args[0], why);
    if(!g || !InPoseMode(g, why)) return false;
    // Its handle, as what's refused puts back what was remembered, and with
    // it the group.
    hGroup hg = g->h;
    if(args[1] == "all") {
        if(args.size() != 2) return Usage("copy-pose-to-ticked", why);
        return Answer(Act::CopyPoseToTicked(hg, /*all=*/true, {}, {}), hg, result);
    }
    hEntity point = {}, line = {};
    for(size_t i = 1; i < args.size(); i++) {
        Entity *e = EntityArg(args[i], why);
        if(!e) return false;
        hEntity *to = e->IsPoint() ? &point :
                      (e->type == Entity::Type::LINE_SEGMENT) ? &line : NULL;
        if(!to) {
            *why = args[i] + " is neither a point nor a line segment";
            return false;
        }
        if(to->v) {
            *why = "one point, and one line segment, at most, are copied where they are";
            return false;
        }
        *to = e->h;
    }
    return Answer(Act::CopyPoseToTicked(hg, /*all=*/false, point, line), hg, result);
}

// The pin of a point or a line at a pose, or one linked with it.
bool UnpinPose(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 3) return Usage("unpin-pose", why);
    Group *g = GroupArg(args[0], why);
    int pose;
    if(!g || !PoseArg(g, args[1], &pose, why) || !InPoseMode(g, why)) return false;
    Entity *e = EntityArg(args[2], why);
    if(!e) return false;
    int pin = g->PosePinOf(e->h, pose);
    if(pin < 0) {
        *why = args[2] + " isn't pinned at pose " + args[1] + " of " + args[0];
        return false;
    }
    return Answer(Act::Unpin(g->h, pin), g->h, result);
}

bool PlayLoop(const Args &args, std::string *result, std::string *why) {
    bool on;
    if(args.size() != 1) return Usage("play-loop", why);
    if(!OnOff(args[0], &on, why)) return false;
    return Playing(Act::SetPlayLoop(on), result);
}

bool ShowEnvelope(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("envelope", why);
    Group *g = GroupArg(args[0], why);
    bool on;
    if(!g || !OnOff(args[1], &on, why) || !InPoseMode(g, why)) return false;
    return Envelope(Act::ShowEnvelope(g->h, on), g->h, result);
}

bool ShowEnvelopePerBody(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("envelope-per-body", why);
    Group *g = GroupArg(args[0], why);
    bool on;
    if(!g || !OnOff(args[1], &on, why) || !InPoseMode(g, why)) return false;
    return Envelope(Act::ShowEnvelopePerBody(g->h, on), g->h, result);
}

bool SelectMoving(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("select-moving", why);
    Group *g = GroupArg(args[0], why);
    if(!g) return false;
    if(g->PoseCount() < 2) {
        *why = args[0] + " has fewer than two poses, for its dimensions to change between";
        return false;
    }
    if(!Act::SelectMovingDimensions(g->h)) return false;
    SelectionChanged();
    return VerbSelection({}, result, why);
}

bool SetPoseHideOthers(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("set-pose-hide-others", why);
    Group *g = GroupArg(args[0], why);
    bool on;
    if(!g || !OnOff(args[1], &on, why) || !InPoseMode(g, why)) return false;
    return Answer(Act::SetPoseHideOthers(g->h, on), g->h, result);
}

bool SetHideUnaliased(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("set-hide-unaliased", why);
    Group *g = GroupArg(args[0], why);
    bool on;
    if(!g || !OnOff(args[1], &on, why)) return false;
    return Answer(Act::SetHideUnaliased(g->h, on), g->h, result);
}

// A point of the active group, in pose mode, that the dimensions that drive
// the moves don't already place, which the motion window shows anyway.
bool FollowPoint(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("follow-point", why);
    Entity *e = EntityArg(args[0], why);
    bool on;
    if(!e || !OnOff(args[1], &on, why)) return false;
    if(!e->IsPoint()) {
        *why = args[0] + " isn't a point";
        return false;
    }
    Group *active = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    if(!active || !InPoseMode(active, why)) return false;
    if(e->group != active->h) {
        *why = args[0] + " isn't of the active group, whose moves are followed";
        return false;
    }
    const auto &tm = SS.poseTiming;
    auto at = std::find(tm.points.begin(), tm.points.end(), e->h);
    size_t i = at - tm.points.begin();
    if(at != tm.points.end() && i < tm.pointDims.size() && !tm.pointDims[i].empty()) {
        *why = args[0] + " is placed by the dimensions that drive the moves, and so is "
               "followed already";
        return false;
    }
    hEntity he = e->h;
    return Answer(Act::FollowPoint(he, on), he, result);
}

//-----------------------------------------------------------------------------
// Overlap rules, and prods
//-----------------------------------------------------------------------------

bool SetOverlapSide(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 3) return Usage("set-overlap-side", why);
    Constraint *c = OverlapRuleArg(args[0], why);
    if(!c) return false;
    if(args[1] != "first" && args[1] != "second") {
        *why = "'" + args[1] + "' is first or second";
        return false;
    }
    Act::OverlapSide side;
    if(args[2] == "part") {
        side = Act::OverlapSide::PART;
    } else if(args[2] == "curve") {
        side = Act::OverlapSide::CURVE;
    } else if(args[2] == "body") {
        side = Act::OverlapSide::BODY;
    } else {
        *why = "'" + args[2] + "' is part, what it's part of; curve, just that curve; or body, "
               "the whole body it moves with";
        return false;
    }
    hConstraint hc = c->h;
    return Answer(Act::SetOverlapSide(hc, args[1] == "second", side), hc, result);
}

bool SetOverlapReshapes(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 2) return Usage("set-overlap-reshapes", why);
    Constraint *c = OverlapRuleArg(args[0], why);
    bool on;
    if(!c || !OnOff(args[1], &on, why)) return false;
    hConstraint hc = c->h;
    return Answer(Act::SetReshapesPoses(hc, on), hc, result);
}

bool PushProdClear(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("push-prod-clear", why);
    Constraint *c = OverlapRuleArg(args[0], why);
    if(!c) return false;
    if(!c->reshapesPoses) {
        *why = args[0] + " isn't a prod; make it one first, by set-overlap-reshapes " +
               args[0] + " on";
        return false;
    }
    hConstraint hc = c->h;
    return Answer(Act::PushProdClear(hc), hc, result);
}

//-----------------------------------------------------------------------------
// Branch flips
//-----------------------------------------------------------------------------

bool BranchArrangement(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("branch-arrangement", why);
    if(args[0] != "next" && args[0] != "previous") {
        *why = "'" + args[0] + "' is next or previous";
        return false;
    }
    if(!FlipsFound(why)) return false;
    return Flips(Act::StepBranchArrangement(args[0] == "next" ? +1 : -1), result);
}

bool MakeBranchFlip(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("make-branch-flip", why);
    int n;
    if(!FlipsFound(why) || !CountArg(args[0], (int)SS.branchFlips.flips.size(), &n, why)) {
        return false;
    }
    return Flips(Act::MakeBranchFlip((size_t)(n - 1)), result);
}

bool BranchFlipsEveryPose(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("branch-flips-every-pose", why);
    bool on;
    if(!OnOff(args[0], &on, why)) return false;
    return Flips(Act::SetBranchFlipsEveryPose(on), result);
}

//-----------------------------------------------------------------------------
// Drive sets
//-----------------------------------------------------------------------------

bool SetDriveSetDimensions(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 3) return Usage("set-drive-set-dimensions", why);
    Group *g = GroupArg(args[0], why);
    int set;
    if(!g || !DriveSetArg(g, args[1], &set, why)) return false;
    std::vector<hConstraint> dims;
    for(size_t i = 2; i < args.size(); i++) {
        Constraint *c = ConstraintArg(args[i], why);
        if(!c) return false;
        dims.push_back(c->h);
    }
    return Answer(Act::SetDriveSetDimensions(g->h, set, dims), g->h, result);
}

}

const Action poseList[] = {
    { "add-pose-drivers",        "g:<group>",
      "the dimensions that drive the moves added, from how the group was dragged into its "
      "poses, and what they don't move held, as its [add them now]", AddPoseDrivers },
    { "tick-pose",               "g:<group> <pose> on|off",
      "a pose ticked, for a dimension typed or stepped, or a pin made, to be changed at each "
      "ticked; or not. Not saved, nor undone", TickPose },
    { "untick-poses",            "g:<group>",
      "none of a group's poses ticked", UntickPoses },
    { "copy-pose-to-ticked",     "g:<group> all|e:<point> [e:<line>]",
      "the pose the group is at, or is being edited, copied to those ticked: every value; or "
      "where the point is, and the way the line points, or with a line alone, where it starts "
      "and the way it points", CopyPoseToTicked },
    { "unpin-pose",              "g:<group> <pose> e:<entity>",
      "the pin of a point or a line at a pose let go of", UnpinPose },
    { "play-loop",               "on|off",
      "whether playing the moves goes round again after the last; not saved", PlayLoop },
    { "envelope",                "g:<group> on|off",
      "the outline of all the moves sweep through, shown with their preview, or not; not "
      "saved", ShowEnvelope },
    { "envelope-per-body",       "g:<group> on|off",
      "the envelope of each body, in its colour, shown, or not, the envelope shown with it; "
      "not saved", ShowEnvelopePerBody },
    { "select-moving",           "g:<group>",
      "the dimensions that change between a group's poses selected, and nothing else; "
      "answers the selection", SelectMoving },
    { "set-pose-hide-others",    "g:<group> on|off",
      "in pose mode, only the dimensions that drive the move shown, or all", SetPoseHideOthers },
    { "set-hide-unaliased",      "g:<group> on|off",
      "only the dimensions with an alias shown, or all", SetHideUnaliased },
    { "follow-point",            "e:<point> on|off",
      "a point of the active group followed in the motion window, or not, and with that any "
      "limits set on it there", FollowPoint },
    { "set-overlap-side",        "c:<rule> first|second part|curve|body",
      "what an overlap rule's first or second is: what it's part of, just that curve, or the "
      "whole body it moves with, along the moves", SetOverlapSide },
    { "set-overlap-reshapes",    "c:<rule> on|off",
      "an overlap rule made a prod, which dragged reshapes the poses by their soft values, or "
      "not", SetOverlapReshapes },
    { "push-prod-clear",         "c:<rule>",
      "the poses pushed, by their soft values, till the prod holds all along the moves; or why "
      "it can't be, said", PushProdClear },
    { "branch-arrangement",      "next|previous",
      "of the branch flips found last, the next arrangement, or the one before, one flip from "
      "it", BranchArrangement },
    { "make-branch-flip",        "<n>",
      "of the branch flips found last, one made, by its number from 1, as they're listed",
      MakeBranchFlip },
    { "branch-flips-every-pose", "on|off",
      "whether a branch flip made while a pose is edited is made in every pose; not saved",
      BranchFlipsEveryPose },
    { "set-drive-set-dimensions", "g:<group> <set> c:<dimension> ...",
      "a drive set's dimensions made those given, as from those selected", SetDriveSetDimensions },
};
const Actions poseActions = { poseList, sizeof(poseList) / sizeof(poseList[0]) };

}
}
