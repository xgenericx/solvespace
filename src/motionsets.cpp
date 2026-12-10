//-----------------------------------------------------------------------------
// Motion sets: several motions of the same mechanism in one group, as the
// several places a robot reaches into, each its own poses, moves, timing and
// points followed, the mechanism the same for all. One is the group's own at a
// time; the others are kept, and can be walked as they are and drawn over the
// sketch, each in a colour of its own, to see all of them at once.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"

namespace SolveSpace {

std::string Group::MotionSetName(int i) const {
    if(i >= 0 && i < (int)motionSets.size() && !motionSets[i].name.empty()) {
        return motionSets[i].name;
    }
    return (i == 0) ? "main" : ssprintf("set %d", i + 1);
}

void Group::KeepMotionSet(MotionSet *ms) const {
    std::string name = ms->name;
    bool leftOut = ms->leftOut;
    *ms = {};
    ms->name        = name;
    ms->leftOut     = leftOut;
    ms->posesTaught = posesTaught;
    ms->poseS       = poseS;
    for(int i = 0; i < MAX_POSES; i++) {
        ms->poseTime[i]  = poseTime[i];
        ms->poseAccel[i] = poseAccel[i];
        ms->poseJerk[i]  = poseJerk[i];
        ms->poseBlend[i] = poseBlend[i];
        ms->poseLaw[i]   = poseLaw[i];
        ms->poseId[i]    = poseId[i];
        ms->poseLink[i]  = poseLink[i];
        ms->poseAlias[i] = poseAlias[i];
        ms->poseConfig[i] = poseConfig[i];
    }
    ms->poseLockOn  = poseLockOn;
    ms->poseLockOff = poseLockOff;
    ms->posePins    = posePins;
    for(int i = 0; i < MAX_POINT_MOTIONS; i++) ms->pointMotion[i] = pointMotion[i];
    for(const Constraint &c : SK.constraint) {
        if(c.group != h) continue;
        if(!c.poseTaught && !c.poseFree && !c.poseHeld) continue;
        MotionSetDimension d = {};
        d.constraint = c.h.v;
        d.poseTaught = c.poseTaught;
        d.poseFree   = c.poseFree;
        d.poseHeld   = c.poseHeld;
        d.poseDefinesOn  = c.poseDefinesOn;
        d.poseDefinesOff = c.poseDefinesOff;
        d.poseSoftOn     = c.poseSoftOn;
        d.poseSoftOff    = c.poseSoftOff;
        for(int i = 0; i < MAX_POSES; i++) d.poseValue[i] = c.poseValue[i];
        ms->dimensions.push_back(d);
    }
    KeepConfig(&ms->params);
    for(const Constraint &c : SK.constraint) {
        if(c.group != h) continue;
        // A design variable is the mechanism's, the same in every set.
        if(c.poseTaught && !c.designVar) ms->values.push_back({ c.h.v, c.valA });
        if(c.KeepsSense()) ms->senses.push_back({ c.h.v, c.sense });
    }
}

// Where the set left the group's lines and points, if it was ever left: true
// if so. Those made since, it has nothing of, and those deleted are passed by.
static bool PutBackWhereSetLeftIt(const Group::MotionSet &ms) {
    Group::PutConfig(ms.params);
    for(const auto &kept : ms.values) {
        Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ kept.first });
        if(c && c->poseTaught && !c->designVar) c->valA = kept.second;
    }
    return !ms.params.empty();
}

// The dimensions that it doesn't have, as those made since, aren't in any of
// its poses. And a design variable is the mechanism's, the same in every set:
// at its own value, at each pose too.
void Group::UseMotionSet(const MotionSet &ms) {
    posesTaught = ms.posesTaught;
    poseS       = ms.poseS;
    for(int i = 0; i < MAX_POSES; i++) {
        poseTime[i]  = ms.poseTime[i];
        poseAccel[i] = ms.poseAccel[i];
        poseJerk[i]  = ms.poseJerk[i];
        poseBlend[i] = ms.poseBlend[i];
        poseLaw[i]   = ms.poseLaw[i];
        poseId[i]    = ms.poseId[i];
        poseLink[i]  = ms.poseLink[i];
        poseAlias[i] = ms.poseAlias[i];
        poseConfig[i] = ms.poseConfig[i];
    }
    poseLockOn  = ms.poseLockOn;
    poseLockOff = ms.poseLockOff;
    posePins    = ms.posePins;
    for(int i = 0; i < MAX_POINT_MOTIONS; i++) pointMotion[i] = ms.pointMotion[i];
    for(Constraint &c : SK.constraint) {
        if(c.group != h) continue;
        c.poseTaught = c.poseFree = c.poseHeld = 0;
        c.poseDefinesOn = c.poseDefinesOff = 0;
        c.poseSoftOn = c.poseSoftOff = 0;
        for(int i = 0; i < MAX_POSES; i++) c.poseValue[i] = 0;
        for(const MotionSetDimension &d : ms.dimensions) {
            if(d.constraint != c.h.v) continue;
            c.poseTaught = d.poseTaught;
            c.poseFree   = d.poseFree;
            c.poseHeld   = d.poseHeld;
            c.poseDefinesOn  = d.poseDefinesOn;
            c.poseDefinesOff = d.poseDefinesOff;
            c.poseSoftOn     = d.poseSoftOn;
            c.poseSoftOff    = d.poseSoftOff;
            for(int i = 0; i < MAX_POSES; i++) c.poseValue[i] = d.poseValue[i];
        }
        if(c.designVar && c.poseTaught) {
            for(int i = 0; i < MAX_POSES; i++) c.poseValue[i] = c.valA;
        }
        // The way round each is in the set; or if it hasn't one, as from a
        // file from before, below.
        if(c.CanKeepSense()) {
            c.sense = 0;
            for(const auto &kept : ms.senses) {
                if(kept.first == c.h.v) c.sense = kept.second;
            }
        }
    }
    // Those it hasn't, the way they were as its first pose was taught, which
    // is what its moves start from, if that was kept; else the way they are
    // where the set puts the group, taken as it's next solved.
    const Config &first = poseConfig[PoseRoot(0)];
    bool unkept = false;
    for(const Constraint &c : SK.constraint) {
        unkept = unkept || (c.group == h && c.sense == 0 && !c.reference && c.CanKeepSense());
    }
    if(unkept && !first.empty()) {
        std::vector<double> was;
        for(const Param &p : SK.param) was.push_back(p.val);
        PutConfig(first);
        for(Constraint &c : SK.constraint) {
            if(c.group != h || c.sense != 0 || c.reference || !c.CanKeepSense()) continue;
            c.sense = c.SenseNow();
        }
        size_t i = 0;
        for(Param &p : SK.param) p.val = was[i++];
    }
    EnsurePoseIds();
}

// Whether what's pinned is of the group no more: a point or line of a request
// that's gone, which is made again from it each time; or else, one that was
// made as the group last was, gone.
static bool PinnedIsGone(const Group &g, hEntity he) {
    if(he.isFromRequest()) {
        Request *r = SK.request.FindByIdNoOops(he.request());
        return !r || r->group != g.h;
    }
    Entity *e = SK.entity.FindByIdNoOops(he);
    return !e || e->group != g.h;
}

// What's kept of the dimensions that have been deleted since, which one added
// after, with the same handle again, would otherwise be taken for. And the
// pins of what's gone, or at poses gone, of the group's own and each set's.
void SolveSpaceUI::PruneMotionSets() {
    for(Group &g : SK.group) {
        for(Group::MotionSet &ms : g.motionSets) {
            auto &dims = ms.dimensions;
            auto gone = [&](const Group::MotionSetDimension &d) {
                Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ d.constraint });
                return !c || c->group != g.h;
            };
            dims.erase(std::remove_if(dims.begin(), dims.end(), gone), dims.end());
            auto pinGone = [&](const Group::PosePin &pin) {
                bool posed = false;
                for(int i = 0; i < Group::MAX_POSES && (ms.posesTaught & (1 << i)); i++) {
                    posed = posed || (pin.poseId != 0 && ms.poseId[i] == pin.poseId);
                }
                return !posed || PinnedIsGone(g, pin.entity);
            };
            auto &pins = ms.posePins;
            pins.erase(std::remove_if(pins.begin(), pins.end(), pinGone), pins.end());
        }
        auto pinGone = [&](const Group::PosePin &pin) {
            return g.PoseIndexOfId(pin.poseId) < 0 || PinnedIsGone(g, pin.entity);
        };
        g.posePins.erase(std::remove_if(g.posePins.begin(), g.posePins.end(), pinGone),
                         g.posePins.end());
    }
}

// As the group has them all now: its own kept, as it is, among the others.
void SolveSpaceUI::KeepActiveMotionSet(Group *g) {
    if(g->motionSets.empty()) return;
    g->activeMotionSet = max(0, min((int)g->motionSets.size() - 1, g->activeMotionSet));
    g->KeepMotionSet(&g->motionSets[g->activeMotionSet]);
}

// The dimensions that move in the group's own motion, in pose mode: taught at
// every pose, and not the same at all of them. Where they are is only where
// that motion has them, which, for another that holds them, isn't where it
// holds them.
static std::vector<hConstraint> MovingInOwnMotion(const Group *g) {
    std::vector<hConstraint> moving;
    int n = g->PoseCount(), all = (1 << n) - 1;
    if(!g->PoseModeActive()) return moving;
    for(const Constraint &c : SK.constraint) {
        if(c.group != g->h || (c.poseTaught & all) != all) continue;
        for(int i = 1; i < n; i++) {
            if(fabs(c.poseValue[i] - c.poseValue[0]) > 1e-9 * max(1.0, fabs(c.poseValue[0]))) {
                moving.push_back(c.h);
                break;
            }
        }
    }
    return moving;
}

// Set i made the group's own, from where it left the group, if it was ever
// left, so that it's the same whichever set was the group's before; or from
// where the group is. Out of pose mode, as it is, and back in, as turning pose
// mode on does, so that the joints turn the way their values say. Then the
// moves walked again, timed again, and shown.
static void MakeMotionSetOwn(hGroup hg, int i) {
    Group *g = SK.GetGroup(hg);
    SS.StopPosePlay();
    SS.StopPoseBlend(hg);
    std::vector<hConstraint> moving = MovingInOwnMotion(g);
    g->poseEditing = 0;
    bool mode = (g->poseMode != 0);
    g->poseMode = 0;
    g->activeMotionSet = i;
    g->UseMotionSet(g->motionSets[i]);
    // Then nothing of the one before is carried into it.
    if(PutBackWhereSetLeftIt(g->motionSets[i])) moving.clear();
    if(mode) {
        SS.GoIntoPoseMode(hg, moving);
    } else {
        SS.MarkGroupDirty(hg);
        SS.GenerateAll();
    }
    SS.ForgetPoseWalkCache();
    SS.poseWalk.dirty = true;
    SS.MarkGroupDirty(hg);
    if(SS.otherMotionSets.shown && SS.otherMotionSets.group == hg) SS.ShowOtherMotionSets(hg);
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
    SS.GW.Invalidate();
}

bool SolveSpaceUI::NewMotionSet(hGroup hg, bool copy) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    if(g->MotionSetCount() >= Group::MAX_MOTION_SETS) {
        Error(_("A group can have at most %d motion sets."), (int)Group::MAX_MOTION_SETS);
        return false;
    }
    UndoRemember();
    g = SK.GetGroup(hg);
    // The group's own, as the first, if it was all there was.
    if(g->motionSets.empty()) {
        Group::MotionSet main = {};
        main.name = "main";
        g->motionSets.push_back(main);
        g->activeMotionSet = 0;
    }
    KeepActiveMotionSet(g);
    Group::MotionSet made = {};
    if(copy) {
        made = g->motionSets[g->activeMotionSet];
        made.name = g->MotionSetName(g->activeMotionSet) + " copy";
        // And in the analysis, as a new one is, whether that was or not.
        made.leftOut = false;
    } else {
        // With no poses, nor anything followed, to teach poses of its own.
        made.name = ssprintf("set %d", (int)g->motionSets.size() + 1);
    }
    // Named as none of the others is.
    std::string base = made.name;
    for(int k = 2; ; k++) {
        bool taken = false;
        for(int j = 0; j < (int)g->motionSets.size(); j++) {
            taken = taken || g->MotionSetName(j) == made.name;
        }
        if(!taken) break;
        made.name = ssprintf("%s %d", base.c_str(), k);
    }
    g->motionSets.push_back(made);
    MakeMotionSetOwn(hg, (int)g->motionSets.size() - 1);
    return true;
}

bool SolveSpaceUI::SwitchMotionSet(hGroup hg, int i, bool rememberForUndo) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || i < 0 || i >= (int)g->motionSets.size()) return false;
    if(i == g->activeMotionSet) return true;
    if(rememberForUndo) UndoRemember();
    g = SK.GetGroup(hg);
    KeepActiveMotionSet(g);
    MakeMotionSetOwn(hg, i);
    return true;
}

bool SolveSpaceUI::RenameMotionSet(hGroup hg, int i, const std::string &typed) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || i < 0 || i >= g->MotionSetCount()) return false;
    std::string name = typed;
    name.erase(0, name.find_first_not_of(" \t"));
    name.erase(name.find_last_not_of(" \t") + 1);
    if(name.empty()) {
        Error(_("A motion set needs a name."));
        return false;
    }
    for(int j = 0; j < g->MotionSetCount(); j++) {
        if(j != i && g->MotionSetName(j) == name) {
            Error(_("Another motion set of this group is called “%s”."), name.c_str());
            return false;
        }
    }
    UndoRemember();
    g = SK.GetGroup(hg);
    if(g->motionSets.empty()) {
        g->motionSets.push_back({});
        g->activeMotionSet = 0;
        KeepActiveMotionSet(g);
    }
    g->motionSets[i].name = name;
    if(otherMotionSets.shown && otherMotionSets.group == hg) ShowOtherMotionSets(hg);
    ScheduleShowTW();
    ScheduleShowMW();
    return true;
}

// The last one there is can't be. The group's own, for the one after it, or
// the one before, if it's last.
bool SolveSpaceUI::DeleteMotionSet(hGroup hg, int i) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || i < 0 || i >= (int)g->motionSets.size()) return false;
    if(g->motionSets.size() < 2) {
        Error(_("The only motion set of a group can't be deleted; delete its poses "
                "instead."));
        return false;
    }
    UndoRemember();
    g = SK.GetGroup(hg);
    KeepActiveMotionSet(g);
    int active = g->activeMotionSet;
    g->motionSets.erase(g->motionSets.begin() + i);
    if(i != active) {
        g->activeMotionSet = (active > i) ? active - 1 : active;
        if(otherMotionSets.shown && otherMotionSets.group == hg) ShowOtherMotionSets(hg);
        ScheduleShowTW();
        ScheduleShowMW();
        return true;
    }
    MakeMotionSetOwn(hg, min(i, (int)g->motionSets.size() - 1));
    return true;
}

// The group's own walked as WalkPoseWith does it; another, made the group's
// own for as long as that takes, from the sketch as it is, as switching to it
// would, and then the group's own as it was. False if it can't be walked, as
// with fewer than two poses.
bool SolveSpaceUI::WalkMotionSet(hGroup hg, int i, const std::vector<PoseOverride> &overrides,
                                 PoseWalkResult *result) {
    *result = {};
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || i < 0 || i >= g->MotionSetCount()) return false;
    hGroup was = GW.activeGroup;
    GW.activeGroup = hg;
    if(g->motionSets.empty() || i == g->activeMotionSet) {
        bool walked = WalkPoseWith(hg, overrides, result);
        GW.activeGroup = was;
        return walked;
    }
    KeepActiveMotionSet(g);
    Group::MotionSet own = g->motionSets[g->activeMotionSet];
    std::vector<hConstraint> moving = MovingInOwnMotion(g);
    int mode = g->poseMode, editing = g->poseEditing, blendAt = g->poseBlendAt;
    g->UseMotionSet(g->motionSets[i]);
    if(PutBackWhereSetLeftIt(g->motionSets[i])) moving.clear();
    g->poseMode = 1;
    g->poseEditing = 0;
    g->poseBlendAt = 0;
    bool walked = g->PoseModeActive() && WalkPoseWith(hg, overrides, result, &moving);
    g = SK.GetGroup(hg);
    g->UseMotionSet(own);
    PutBackWhereSetLeftIt(own);
    g->poseMode = mode;
    g->poseEditing = editing;
    g->poseBlendAt = blendAt;
    GW.activeGroup = was;
    return walked;
}

//-----------------------------------------------------------------------------
// In the file, after everything they're of: each set of each group that has
// them, a line for each thing in it, each well within the length of a line
// that's read.
//-----------------------------------------------------------------------------
// Where everything is at a pose, so many to a line.
static void SaveConfigLines(std::string *out, const char *key, int pose,
                            const Group::Config &config) {
    const size_t perLine = 24;
    for(size_t at = 0; at < config.size(); at += perLine) {
        ssappendf(out, "%s=%d", key, pose);
        for(size_t i = at; i < config.size() && i < at + perLine; i++) {
            ssappendf(out, " %08x %.17g", config[i].first, config[i].second);
        }
        ssappendf(out, "\n");
    }
}

// A pin, on a line: the number of its pose, what's pinned, where, and the way
// it points, if it's a line; and for a point held on a line, the line it's
// held on, after, which those that don't know of that leave out.
static void SavePinLine(std::string *out, const char *key, const Group::PosePin &pin) {
    ssappendf(out, "%s=%d %08x %.17g %.17g %.17g %.17g %.17g %.17g", key, pin.poseId,
            pin.entity.v, pin.at.x, pin.at.y, pin.at.z, pin.dir.x, pin.dir.y, pin.dir.z);
    if(pin.onLine) ssappendf(out, " %08x", pin.line.v);
    ssappendf(out, "\n");
}

static bool LoadPinLine(const char *val, std::vector<Group::PosePin> *pins) {
    Group::PosePin pin = {};
    unsigned he, hl;
    int got = sscanf(val, "%d %x %lf %lf %lf %lf %lf %lf %x", &pin.poseId, &he, &pin.at.x,
                     &pin.at.y, &pin.at.z, &pin.dir.x, &pin.dir.y, &pin.dir.z, &hl);
    if(got != 8 && got != 9) return false;
    pin.entity = hEntity{ he };
    if(got == 9) {
        pin.onLine = true;
        pin.line   = hEntity{ hl };
    }
    pins->push_back(pin);
    return true;
}

// One of those lines, onto those already read for the pose.
static bool LoadConfigValues(const char *val, Group::Config *configs) {
    int pose, at = 0;
    if(sscanf(val, "%d%n", &pose, &at) != 1 || pose < 0 || pose >= Group::MAX_POSES) {
        return false;
    }
    const char *p = val + at;
    for(;;) {
        unsigned h;
        double v;
        int used = 0;
        if(sscanf(p, " %x %lf%n", &h, &v, &used) != 2) break;
        configs[pose].push_back({ h, v });
        p += used;
    }
    while(*p == ' ') p++;
    return *p == '\0';
}

void SolveSpaceUI::SaveMotionSets(std::string *out) {
    for(const Group &g : SK.group) {
        for(size_t set = 0; set < g.motionSets.size(); set++) {
            const Group::MotionSet &ms = g.motionSets[set];
            ssappendf(out, "MotionSet.group=%08x\n", g.h.v);
            if(!ms.name.empty()) ssappendf(out, "MotionSet.name=%s\n", ms.name.c_str());
            if(ms.leftOut) ssappendf(out, "MotionSet.leftOut=1\n");
            // And which poses are locked, as chosen, if any, after that, which
            // is all that a version from before reads.
            if(ms.poseLockOn != 0 || ms.poseLockOff != 0) {
                ssappendf(out, "MotionSet.posesTaught=%d %d %d\n", ms.posesTaught,
                          ms.poseLockOn, ms.poseLockOff);
            } else {
                ssappendf(out, "MotionSet.posesTaught=%d\n", ms.posesTaught);
            }
            ssappendf(out, "MotionSet.poseS=%.17g\n", ms.poseS);
            for(int i = 0; i < Group::MAX_POSES; i++) {
                if(ms.poseTime[i] == 0 && ms.poseAccel[i] == 0 && ms.poseJerk[i] == 0 &&
                   ms.poseBlend[i] == 0 && ms.poseLaw[i] == 0 && ms.poseId[i] == 0 &&
                   ms.poseLink[i] == 0) {
                    continue;
                }
                ssappendf(out, "MotionSet.pose=%d %.17g %.17g %.17g %.17g %d %d %d\n", i,
                        ms.poseTime[i], ms.poseAccel[i], ms.poseJerk[i], ms.poseBlend[i],
                        ms.poseLaw[i], ms.poseId[i], ms.poseLink[i]);
            }
            for(int i = 0; i < Group::MAX_POSES; i++) {
                if(ms.poseAlias[i].empty()) continue;
                ssappendf(out, "MotionSet.alias=%d %s\n", i, ms.poseAlias[i].c_str());
            }
            for(int i = 0; i < Group::MAX_POINT_MOTIONS; i++) {
                const Group::PointMotion &pm = ms.pointMotion[i];
                if(pm.point.v == 0 && !pm.follow && pm.maxSpeed == 0 && pm.maxAccel == 0) continue;
                ssappendf(out, "MotionSet.point=%d %08x %d %.17g %.17g\n", i, pm.point.v,
                        pm.follow, pm.maxSpeed, pm.maxAccel);
            }
            for(const Group::MotionSetDimension &d : ms.dimensions) {
                int k = Group::MAX_POSES;
                while(k > 0 && d.poseValue[k - 1] == 0) k--;
                std::string values;
                for(int i = 0; i < k; i++) ssappendf(&values, " %.17g", d.poseValue[i]);
                // And which poses it defines, as chosen, if any, after all of
                // that, which is all that a version from before reads; and
                // then where it's soft or hard, as chosen, if anywhere.
                bool soft = d.poseSoftOn != 0 || d.poseSoftOff != 0;
                if(d.poseDefinesOn != 0 || d.poseDefinesOff != 0 || soft) {
                    ssappendf(&values, " %d %d", d.poseDefinesOn, d.poseDefinesOff);
                }
                if(soft) ssappendf(&values, " %d %d", d.poseSoftOn, d.poseSoftOff);
                ssappendf(out, "MotionSet.dimension=%08x %d %d %d %d%s\n", d.constraint,
                        d.poseTaught, d.poseFree, d.poseHeld, k, values.c_str());
            }
            for(const auto &p : ms.params) {
                ssappendf(out, "MotionSet.param=%08x %.17g\n", p.first, p.second);
            }
            for(const auto &v : ms.values) {
                ssappendf(out, "MotionSet.value=%08x %.17g\n", v.first, v.second);
            }
            for(const auto &s : ms.senses) {
                ssappendf(out, "MotionSet.sense=%08x %d\n", s.first, s.second);
            }
            // And where everything is at its poses, and its pins; but the
            // group's own's are the group's, saved with it.
            if((int)set != g.activeMotionSet) {
                for(int i = 0; i < Group::MAX_POSES; i++) {
                    SaveConfigLines(out, "MotionSet.config", i, ms.poseConfig[i]);
                }
                for(const Group::PosePin &pin : ms.posePins) SavePinLine(out, "MotionSet.pin", pin);
            }
            ssappendf(out, "AddMotionSet\n\n");
        }
    }
}

// Each group's own, after everything they're of; and its pins.
void SolveSpaceUI::SavePoseConfigs(std::string *out) {
    for(const Group &g : SK.group) {
        bool any = !g.posePins.empty() || !g.linkedStyle.empty() || !g.uncTracked.empty();
        for(int i = 0; i < Group::MAX_POSES; i++) any = any || !g.poseConfig[i].empty();
        if(!any) continue;
        ssappendf(out, "PoseConfig.group=%08x\n", g.h.v);
        for(int i = 0; i < Group::MAX_POSES; i++) {
            SaveConfigLines(out, "PoseConfig.pose", i, g.poseConfig[i]);
        }
        for(const Group::PosePin &pin : g.posePins) SavePinLine(out, "PoseConfig.pin", pin);
        // And the styles given to what's linked in, with the group's other
        // own lists, though not of its poses.
        for(const auto &styled : g.linkedStyle) {
            ssappendf(out, "PoseConfig.linkedStyle=%08x %08x\n", styled.first, styled.second);
        }
        for(hEntity he : g.uncTracked) ssappendf(out, "PoseConfig.uncTracked=%08x\n", he.v);
        ssappendf(out, "\n");
    }
}

namespace {
hGroup loadingConfigGroup;
}

bool SolveSpaceUI::LoadPoseConfigLine(const char *line, bool *unknown) {
    *unknown = false;
    const char *e = strchr(line, '=');
    if(!e) return false;
    std::string key(line, e - line);
    const char *val = e + 1;
    if(key == "PoseConfig.group") {
        unsigned v = 0;
        if(sscanf(val, "%x", &v) != 1) return false;
        loadingConfigGroup = hGroup{ v };
        return true;
    } else if(key == "PoseConfig.pose") {
        Group *g = SK.group.FindByIdNoOops(loadingConfigGroup);
        return g && LoadConfigValues(val, g->poseConfig);
    } else if(key == "PoseConfig.pin") {
        Group *g = SK.group.FindByIdNoOops(loadingConfigGroup);
        return g && LoadPinLine(val, &g->posePins);
    } else if(key == "PoseConfig.linkedStyle") {
        Group *g = SK.group.FindByIdNoOops(loadingConfigGroup);
        unsigned he = 0, hs = 0;
        if(!g || sscanf(val, "%x %x", &he, &hs) != 2) return false;
        g->linkedStyle[he] = hs;
        return true;
    } else if(key == "PoseConfig.uncTracked") {
        Group *g = SK.group.FindByIdNoOops(loadingConfigGroup);
        unsigned he = 0;
        if(!g || sscanf(val, "%x", &he) != 1) return false;
        g->uncTracked.push_back(hEntity{ he });
        return true;
    }
    *unknown = true;
    return false;
}

namespace {
hGroup           loadingSetGroup;
Group::MotionSet loadingSet;
}

bool SolveSpaceUI::LoadMotionSetLine(const char *line, bool *unknown) {
    *unknown = false;
    if(strcmp(line, "AddMotionSet") == 0) {
        Group *g = SK.group.FindByIdNoOops(loadingSetGroup);
        if(!g || (int)g->motionSets.size() >= Group::MAX_MOTION_SETS) return false;
        g->motionSets.push_back(loadingSet);
        loadingSet = {};
        loadingSetGroup = {};
        return true;
    }
    const char *e = strchr(line, '=');
    if(!e) return false;
    std::string key(line, e - line);
    const char *val = e + 1;
    Group::MotionSet &ms = loadingSet;
    if(key == "MotionSet.group") {
        loadingSet = {};
        unsigned v = 0;
        if(sscanf(val, "%x", &v) != 1) return false;
        loadingSetGroup = hGroup{ v };
    } else if(key == "MotionSet.name") {
        ms.name = val;
    } else if(key == "MotionSet.leftOut") {
        ms.leftOut = (atoi(val) != 0);
    } else if(key == "MotionSet.posesTaught") {
        // Then which poses are locked, as chosen, if any.
        ms.posesTaught = atoi(val);
        sscanf(val, "%*d %d %d", &ms.poseLockOn, &ms.poseLockOff);
    } else if(key == "MotionSet.poseS") {
        ms.poseS = atof(val);
    } else if(key == "MotionSet.pose") {
        int i, law, id, link;
        double time, accel, jerk, blend;
        if(sscanf(val, "%d %lf %lf %lf %lf %d %d %d", &i, &time, &accel, &jerk, &blend,
                  &law, &id, &link) != 8 || i < 0 || i >= Group::MAX_POSES) {
            return false;
        }
        ms.poseTime[i] = time;
        ms.poseAccel[i] = accel;
        ms.poseJerk[i] = jerk;
        ms.poseBlend[i] = blend;
        ms.poseLaw[i] = law;
        ms.poseId[i] = id;
        ms.poseLink[i] = link;
    } else if(key == "MotionSet.alias") {
        int i, at = 0;
        if(sscanf(val, "%d %n", &i, &at) != 1 || i < 0 || i >= Group::MAX_POSES) return false;
        ms.poseAlias[i] = val + at;
    } else if(key == "MotionSet.point") {
        int i, follow;
        unsigned point;
        double speed, accel;
        if(sscanf(val, "%d %x %d %lf %lf", &i, &point, &follow, &speed, &accel) != 5 ||
           i < 0 || i >= Group::MAX_POINT_MOTIONS) {
            return false;
        }
        ms.pointMotion[i] = { hEntity{ point }, follow, speed, accel };
    } else if(key == "MotionSet.dimension") {
        Group::MotionSetDimension d = {};
        unsigned h;
        int k, at = 0;
        if(sscanf(val, "%x %d %d %d %d%n", &h, &d.poseTaught, &d.poseFree, &d.poseHeld, &k,
                  &at) != 5 || k < 0 || k > Group::MAX_POSES) {
            return false;
        }
        d.constraint = h;
        const char *p = val + at;
        for(int i = 0; i < k; i++) {
            char *end;
            d.poseValue[i] = strtod(p, &end);
            if(end == p) return false;
            p = end;
        }
        // Then which poses it defines, as chosen, if any; and where it's
        // soft or hard.
        sscanf(p, " %d %d %d %d", &d.poseDefinesOn, &d.poseDefinesOff,
               &d.poseSoftOn, &d.poseSoftOff);
        ms.dimensions.push_back(d);
    } else if(key == "MotionSet.param") {
        unsigned h;
        double v;
        if(sscanf(val, "%x %lf", &h, &v) != 2) return false;
        ms.params.push_back({ h, v });
    } else if(key == "MotionSet.value") {
        unsigned h;
        double v;
        if(sscanf(val, "%x %lf", &h, &v) != 2) return false;
        ms.values.push_back({ h, v });
    } else if(key == "MotionSet.sense") {
        unsigned h;
        int s;
        if(sscanf(val, "%x %d", &h, &s) != 2 || (s != 1 && s != -1)) return false;
        ms.senses.push_back({ h, s });
    } else if(key == "MotionSet.config") {
        if(!LoadConfigValues(val, ms.poseConfig)) return false;
    } else if(key == "MotionSet.pin") {
        if(!LoadPinLine(val, &ms.posePins)) return false;
    } else {
        // As a newer version may write; what's after the values a line has,
        // as one of a dimension's, is passed by in the same way.
        *unknown = true;
        return false;
    }
    return true;
}

// A colour for each, besides the blue to red of a sweep.
RgbaColor SolveSpaceUI::MotionSetColor(int i) {
    static const RgbaColor colors[] = {
        RgbaColor::FromFloat(1.0f, 0.55f, 0.1f), RgbaColor::FromFloat(0.9f, 0.3f, 0.9f),
        RgbaColor::FromFloat(0.3f, 0.9f, 0.4f), RgbaColor::FromFloat(1.0f, 0.95f, 0.3f),
        RgbaColor::FromFloat(0.5f, 0.6f, 1.0f), RgbaColor::FromFloat(1.0f, 0.4f, 0.4f),
    };
    return colors[i % (int)(sizeof(colors) / sizeof(colors[0]))];
}

// The others, each walked as it is and drawn over the sketch in its colour:
// the paths of the points followed, its own and those of the group's own;
// and faintly, the lines and curves of the group at every step, to see where
// each reaches.
void SolveSpaceUI::ShowOtherMotionSets(hGroup hg) {
    for(const std::string &name : otherMotionSets.overlays) GW.RemoveOverlay(name);
    otherMotionSets.overlays.clear();
    otherMotionSets.shown = true;
    otherMotionSets.group = hg;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || g->motionSets.size() < 2) {
        GW.Invalidate();
        return;
    }
    std::vector<hEntity> followed = FollowedPoints(hg);
    std::vector<hEntity> curves;
    for(const Entity &e : SK.entity) {
        if(e.group != hg || e.construction) continue;
        if(e.IsPoint() || e.IsNormal() || e.IsWorkplane() || e.IsFace()) continue;
        curves.push_back(e.h);
    }
    int count = (int)g->motionSets.size(), active = g->activeMotionSet;
    for(int i = 0; i < count; i++) {
        if(i == active) continue;
        g = SK.GetGroup(hg);
        const Group::MotionSet &ms = g->motionSets[i];
        int steps = g->PoseSteps(), n = 0;
        while(n < Group::MAX_POSES && (ms.posesTaught & (1 << n))) n++;
        if(n < 2) continue;
        sweepCollect.on = true;
        sweepCollect.curves = curves;
        sweepCollect.at.assign((n - 1) * steps + 1, {});
        PoseWalkResult r;
        bool walked = WalkMotionSet(hg, i, {}, &r);
        auto at = std::move(sweepCollect.at);
        sweepCollect.on = false;
        sweepCollect.curves.clear();
        sweepCollect.at.clear();
        if(!walked) continue;
        RgbaColor color = MotionSetColor(i);
        std::vector<GraphicsWindow::OverlayLine> lines;
        for(const auto &step : at) {
            for(const auto &pieces : step) {
                GraphicsWindow::OverlayLine line = { {}, color.WithAlpha(70), 1 };
                for(const auto &p : pieces) {
                    if(!line.points.empty() && line.points.back().Equals(p.first)) {
                        line.points.push_back(p.second);
                        continue;
                    }
                    if(line.points.size() > 1) lines.push_back(line);
                    line.points = { p.first, p.second };
                }
                if(line.points.size() > 1) lines.push_back(line);
            }
        }
        std::vector<hEntity> points = followed;
        for(hEntity he : r.timedPoints) {
            if(std::find(points.begin(), points.end(), he) == points.end()) points.push_back(he);
        }
        for(hEntity he : points) {
            const std::vector<Vector> *path = r.PathOf(he);
            if(!path) continue;
            GraphicsWindow::OverlayLine line = { {}, color, 2.5 };
            for(const Vector &v : *path) {
                if(std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z)) {
                    line.points.push_back(v);
                    continue;
                }
                if(line.points.size() > 1) lines.push_back(line);
                line.points.clear();
            }
            if(line.points.size() > 1) lines.push_back(line);
        }
        std::string name = "motion set " + SK.GetGroup(hg)->MotionSetName(i);
        GW.SetOverlay(name, std::move(lines));
        otherMotionSets.overlays.push_back(name);
    }
    GW.Invalidate();
}

void SolveSpaceUI::HideOtherMotionSets() {
    for(const std::string &name : otherMotionSets.overlays) GW.RemoveOverlay(name);
    otherMotionSets.overlays.clear();
    otherMotionSets.shown = false;
    GW.Invalidate();
}

// Once the group's own has been walked again, as after anything has changed,
// the others too, which the same change may have changed; but not while
// dragging, and only once things have settled.
void SolveSpaceUI::ScheduleOtherMotionSets() {
    if(!otherMotionSets.shown) return;
    if(!otherMotionSets.timer) {
        otherMotionSets.timer = Platform::CreateTimer();
        otherMotionSets.timer->onTimeout = [this] {
            if(!otherMotionSets.shown) return;
            if(otherMotionSets.group != GW.activeGroup) {
                HideOtherMotionSets();
                ScheduleShowTW();
                return;
            }
            if(GW.pending.operation != GraphicsWindow::Pending::NONE || poseWalk.dirty) {
                otherMotionSets.timer->RunAfter(300);
                return;
            }
            ShowOtherMotionSets(otherMotionSets.group);
        };
    }
    otherMotionSets.timer->RunAfter(300);
}

// As Motion > New Motion Set, or Copy Motion Set, and the links by the motion
// sets: each made, or chosen, the group's own.
bool Act::NewMotionSet(hGroup hg, bool copy) {
    return SS.NewMotionSet(hg, copy);
}

bool Act::SwitchMotionSet(hGroup hg, int i) {
    return SS.SwitchMotionSet(hg, i);
}

bool Act::RenameMotionSet(hGroup hg, int i, const std::string &name) {
    return SS.RenameMotionSet(hg, i, name);
}

bool Act::DeleteMotionSet(hGroup hg, int i) {
    return SS.DeleteMotionSet(hg, i);
}

// The others drawn over the sketch, each in its colour, or not.
bool Act::ShowOtherMotionSets(hGroup hg, bool shown) {
    if(!SK.group.FindByIdNoOops(hg)) return false;
    // Not walked again, if they're shown already.
    if(shown) {
        if(!SS.otherMotionSets.shown || SS.otherMotionSets.group != hg) {
            SS.ShowOtherMotionSets(hg);
        }
    } else if(SS.otherMotionSets.shown && SS.otherMotionSets.group == hg) {
        SS.HideOtherMotionSets();
    }
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
    return true;
}

} // namespace SolveSpace
