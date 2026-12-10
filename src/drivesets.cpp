//-----------------------------------------------------------------------------
// Drive sets: several ways of driving the same mechanism in one group, each
// complete, as an arm by its joint angles, or by where its tip is and the way
// its tool points, as a pendant jogs it by its joints or along its base. One
// drives at a time, and the dimensions of the others only measure, so that a
// switch moves nothing: those of the set switched to start from what they
// measured. Or none does, as the free set, so that the group can be dragged.
// A dimension in none of them drives, or only measures, as it does. In pose
// mode, one drives each move, which says the path it takes: by the joints, an
// even move of each, or by the tip, a straight line, between the same poses.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"

namespace SolveSpace {

std::string Group::DriveSetName(int i) const {
    if(i >= 0 && i < (int)driveSets.size() && !driveSets[i].name.empty()) {
        return driveSets[i].name;
    }
    return ssprintf("set %d", i + 1);
}

int Group::DriveSetForMoves() const {
    int n = (int)driveSets.size();
    if(n == 0) return 0;
    if(activeDriveSet > 0 && activeDriveSet <= n) return activeDriveSet;
    if(lastDriveSet > 0 && lastDriveSet <= n) return lastDriveSet;
    return 1;
}

// The set whose dimensions, of those there still are, are just those that
// drive, plus one; or 0 with none driving, or -1 if no set's are.
static int SetDrivenBy(const Group *g, std::vector<uint32_t> driving) {
    if(driving.empty()) return 0;
    std::sort(driving.begin(), driving.end());
    for(int i = 0; i < (int)g->driveSets.size(); i++) {
        std::vector<uint32_t> dims;
        for(uint32_t v : g->driveSets[i].dims) {
            if(SK.constraint.FindByIdNoOops(hConstraint{ v })) dims.push_back(v);
        }
        std::sort(dims.begin(), dims.end());
        if(dims == driving) return i + 1;
    }
    return -1;
}

int Group::DriveSetDriving() const {
    if(driveSets.empty()) return -1;
    std::vector<uint32_t> driving;
    for(const Constraint &c : SK.constraint) {
        if(c.group == h && !c.reference && InDriveSets(c.h.v)) driving.push_back(c.h.v);
    }
    return SetDrivenBy(this, driving);
}

int Group::MoveDriveSet(int to) const {
    if(driveSets.empty() || to < 1 || to >= PoseCount()) return -1;
    std::vector<uint32_t> driving;
    for(const Constraint &c : SK.constraint) {
        if(c.group != h || !InDriveSets(c.h.v) || !c.HasAllPoses()) continue;
        // One held through it is neither.
        int state = c.PoseStateIn(to);
        if(state == Constraint::POSE_HELD) return -1;
        if(state == Constraint::POSE_DRIVES) driving.push_back(c.h.v);
    }
    return SetDrivenBy(this, driving);
}

// The dimensions of all of the sets, each once, with set i's as dims, or with
// a new one of them, as -1.
static std::vector<uint32_t> DimensionsOfSets(const Group *g, const std::vector<uint32_t> &dims,
                                              int i) {
    std::vector<uint32_t> all = dims;
    for(int j = 0; j < (int)g->driveSets.size(); j++) {
        if(j == i) continue;
        all.insert(all.end(), g->driveSets[j].dims.begin(), g->driveSets[j].dims.end());
    }
    std::sort(all.begin(), all.end());
    all.erase(std::unique(all.begin(), all.end()), all.end());
    return all;
}

SolveSpaceUI::DriveSetCheck SolveSpaceUI::CheckDriveSet(hGroup hg,
                                                         const std::vector<uint32_t> &dims,
                                                         int i) {
    DriveSetCheck check = {};
    check.fit = DriveSetFit::COMPLETE;
    for(uint32_t v : dims) {
        Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
        if(!c || c->group != hg || !c->CanBeInDriveSet()) {
            check.fit = DriveSetFit::CANT_DRIVE;
            check.cant = hConstraint{ v };
            return check;
        }
    }

    TryDriveSet(hg, dims, i, [&]() {
        Group *g = SK.GetGroup(hg);
        WriteEqSystemForGroup(hg);
        int rank = 0, dof = 0;
        // The Jacobian found as the equations are evaluated, as the walk does,
        // rather than each derivative written out, which is most of the time.
        const bool byAD = sys.jacobianByAD;
        sys.jacobianByAD = true;
        SolveResult how = sys.SolveRank(g, &rank, &dof);
        if(how == SolveResult::TOO_MANY_UNKNOWNS) {
            // Too large to tell; which can only be found by switching.
            check.fit = DriveSetFit::COMPLETE;
        } else if(how == SolveResult::REDUNDANT_OKAY) {
            // Not each taking a freedom here; and if that's so near here too,
            // where everything is a little otherwise, too many anywhere.
            uint32_t seed = 12345;
            for(Param &p : sys.param) {
                seed = seed * 1664525u + 1013904223u;
                double r = (double)(seed >> 8) / 16777216.0 * 2 - 1;
                p.val += 1e-3 * (1 + fabs(p.val)) * r;
            }
            if(sys.TestRank(&dof, &rank)) {
                check.fit = (dof > 0) ? DriveSetFit::FREEDOM_LEFT : DriveSetFit::SINGULAR_HERE;
            } else {
                check.fit = DriveSetFit::TOO_MANY;
            }
        } else if(dof > 0) {
            check.fit = DriveSetFit::FREEDOM_LEFT;
        }
        sys.jacobianByAD = byAD;
        check.dof = dof;
    });
    return check;
}

void SolveSpaceUI::TryDriveSet(hGroup hg, const std::vector<uint32_t> &dims, int i,
                               const std::function<void()> &f) {
    // Its dimensions driving, and the rest of the sets' only measuring, for
    // as long as it takes, and then as they were. In pose mode, so in the move
    // whose drivers are chosen, as it is, not as blended into the next; where
    // those with a value at every pose drive or are free as the move has them.
    Group *g = SK.GetGroup(hg);
    const bool posing = g->PoseModeActive();
    const int bit = posing ? 1 << g->PoseDriversTo(g->poseS) : 0;
    struct Was {
        hConstraint h;
        bool        reference;
        int         poseFree, poseHeld;
    };
    std::vector<Was> was;
    for(uint32_t v : DimensionsOfSets(g, dims, i)) {
        Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
        if(!c) continue;
        was.push_back({ c->h, c->reference, c->poseFree, c->poseHeld });
        bool drives = std::find(dims.begin(), dims.end(), v) != dims.end();
        if(posing && c->HasAllPoses()) {
            c->poseFree &= ~bit;
            c->poseHeld &= ~bit;
            if(!drives) c->poseFree |= bit;
        } else {
            c->reference = !drives;
        }
    }
    const bool allowRedundant = g->allowRedundant, suppressDof = g->suppressDofCalculation,
               editDrag = g->poseEditDrag, sFree = g->poseSFree;
    const int blendAt = g->poseBlendAt;
    g->allowRedundant = false;
    g->suppressDofCalculation = false;
    g->poseBlendAt = 0;
    f();
    g = SK.GetGroup(hg);
    g->allowRedundant = allowRedundant;
    g->suppressDofCalculation = suppressDof;
    g->poseEditDrag = editDrag;
    g->poseSFree = sFree;
    g->poseBlendAt = blendAt;
    for(const Was &w : was) {
        Constraint *c = SK.GetConstraint(w.h);
        c->reference = w.reference;
        c->poseFree = w.poseFree;
        c->poseHeld = w.poseHeld;
    }
    // And what a rigid body holds, as it is again.
    ConstraintBase::MarkHeldByRigid(hg);
    Platform::FreeAllTemporary();
}

// What the checks depend on: the group's sets, its dimensions, as they drive
// or measure, and in pose mode, as they do in each move, and which move's
// drivers are chosen; and where everything is.
static uint64_t DriveSetKey(hGroup hg) {
    uint64_t key = 1469598103934665603ULL;
    auto mix = [&](uint64_t x) {
        key ^= x;
        key *= 1099511628211ULL;
    };
    auto mixDouble = [&](double v) {
        uint64_t x;
        memcpy(&x, &v, sizeof(x));
        mix(x);
    };
    Group *g = SK.GetGroup(hg);
    mix(hg.v);
    for(const Group::DriveSet &ds : g->driveSets) {
        mix(ds.dims.size());
        for(uint32_t v : ds.dims) mix(v);
    }
    const bool posing = g->PoseModeActive();
    mix(posing);
    if(posing) {
        mix((uint64_t)g->PoseCount());
        mix((uint64_t)g->PoseDriversTo(g->poseS));
        mix((uint64_t)g->poseEditing);
    }
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        mix(c.h.v);
        mix((uint64_t)c.type);
        mix(c.reference);
        mix(c.jointLeader.v);
        mix(c.designVar);
        mix(c.jointAngle);
        if(posing) {
            mix((uint32_t)c.poseTaught);
            mix((uint32_t)c.poseFree);
            mix((uint32_t)c.poseHeld);
        }
    }
    for(const Request &r : SK.request) {
        if(r.group == hg) mix(r.h.v);
    }
    for(const Param &p : SK.param) {
        mix(p.h.v);
        mixDouble(p.val);
    }
    return key;
}

const std::vector<SolveSpaceUI::DriveSetCheck> &SolveSpaceUI::DriveSetChecks(hGroup hg) {
    auto &cache = driveSetChecks;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || g->driveSets.empty()) {
        cache.group = {};
        cache.checks.clear();
        return cache.checks;
    }
    bool known = cache.group == hg && cache.checks.size() == g->driveSets.size();
    // Held, as last found, if of the group's sets as they are; or none. Found
    // from lines and curves that aren't the sketch's, the solve would fail.
    if(cache.hold) {
        if(!known) cache.checks.clear();
        return cache.checks;
    }
    // As last found, while it's dragged, walked or played, so as not to slow
    // any of them.
    if(known && (GW.pending.operation != GraphicsWindow::Pending::NONE ||
                 poseWalk.walking || poseWalk.inProgress ||
                 (posePlay.playing && posePlay.group == hg))) {
        return cache.checks;
    }
    uint64_t key = DriveSetKey(hg);
    if(known && cache.key == key) return cache.checks;
    cache.checks.clear();
    for(int i = 0; i < (int)g->driveSets.size(); i++) {
        cache.checks.push_back(CheckDriveSet(hg, SK.GetGroup(hg)->driveSets[i].dims, i));
    }
    cache.group = hg;
    // As the dimensions are now, which the checks put back as they were.
    cache.key = DriveSetKey(hg);
    return cache.checks;
}

std::string SolveSpaceUI::DriveSetCheckSays(hGroup hg, const DriveSetCheck &check) {
    switch(check.fit) {
        case DriveSetFit::COMPLETE:
            return _("it drives the group completely");
        case DriveSetFit::FREEDOM_LEFT:
            return ssprintf(_("it would leave %d %s, so it isn't complete: add what would "
                              "take %s"), check.dof, check.dof == 1 ? "freedom" : "freedoms",
                            check.dof == 1 ? "it" : "them");
        case DriveSetFit::TOO_MANY:
            return _("there'd be more driving the group than it has freedoms; what drives "
                     "it now and isn't in a set still would, so make a set of that first, "
                     "as of its joints, for it to only measure while this drives");
        case DriveSetFit::SINGULAR_HERE: {
            Group *g = SK.group.FindByIdNoOops(hg);
            bool posing = g && g->PoseModeActive();
            return ssprintf(_("it's singular where the group is now, as an arm is straight "
                              "out, so its dimensions don't each take a freedom here, though "
                              "they would a little way off; %s"),
                            posing ? _("move S into the move, off it, first")
                                   : _("move the group off it first"));
        }
        case DriveSetFit::CANT_DRIVE: {
            Constraint *c = SK.constraint.FindByIdNoOops(check.cant);
            if(!c || c->group != hg) return _("one of its dimensions is gone");
            std::string name = c->Name(), why;
            if(c->jointLeader.v != 0) {
                why = _("follows a joint angle");
            } else if(c->designVar) {
                why = _("is a design variable, which is the mechanism's own");
            } else if(c->heldByRigid) {
                why = _("is held by a rigid body");
            } else if(c->type == Constraint::Type::ANGLE && !c->jointAngle) {
                why = _("is a plain angle, which can't drive the moves; make it a joint angle");
            } else {
                why = _("can't drive the moves between poses");
            }
            return ssprintf(_("“%s” %s, so it can't be in a drive set"), name.c_str(),
                            why.c_str());
        }
    }
    return "";
}

std::string SolveSpaceUI::DriveSetCheckBrief(const DriveSetCheck &check) {
    switch(check.fit) {
        case DriveSetFit::COMPLETE:
            return "";
        case DriveSetFit::FREEDOM_LEFT:
            return ssprintf(_("%d %s left"), check.dof,
                            check.dof == 1 ? _("freedom") : _("freedoms"));
        case DriveSetFit::TOO_MANY:
            return _("too many would drive");
        case DriveSetFit::SINGULAR_HERE:
            return _("singular here");
        case DriveSetFit::CANT_DRIVE: {
            Constraint *c = SK.constraint.FindByIdNoOops(check.cant);
            if(!c) return _("a dimension is gone");
            return ssprintf(_("“%s” can't drive"), c->Name().c_str());
        }
    }
    return "";
}

// The sets' dimensions as set to says, plus one, or the free set, as 0: those
// of it driving, from what they measure, so that nothing moves, and the rest
// only measuring.
static void PutDriveSetFlags(hGroup hg, int to) {
    Group *g = SK.GetGroup(hg);
    for(Constraint &c : SK.constraint) {
        if(c.group != hg || !g->InDriveSets(c.h.v)) continue;
        bool drives = to > 0 && g->DriveSetHas(to - 1, c.h.v);
        if(drives && c.reference) c.ModifyToSatisfy();
        c.reference = !drives;
    }
    g->activeDriveSet = to;
    if(to > 0) g->lastDriveSet = to;
}

// In pose mode, the move to the pose at index driven by the set, plus one:
// its dimensions drive it, each from its value at the pose it's from to that
// at the pose it goes to, and the rest of the sets' are free in it. So the
// path it takes changes, but not where it goes from, or to.
static void PutMoveDriveSet(hGroup hg, int to, int set) {
    Group *g = SK.GetGroup(hg);
    int bit = 1 << to;
    for(Constraint &c : SK.constraint) {
        if(c.group != hg || !g->InDriveSets(c.h.v) || !c.HasAllPoses()) continue;
        c.poseFree &= ~bit;
        c.poseHeld &= ~bit;
        if(!g->DriveSetHas(set - 1, c.h.v)) c.poseFree |= bit;
        c.poseFree |= 1;
    }
    g->dofCheckOk = false;
}

// Of set i's dimensions, one without a value at every pose, so that it can't
// drive a move; or none.
static Constraint *DriveSetUnposed(hGroup hg, int i) {
    for(uint32_t v : SK.GetGroup(hg)->driveSets[i].dims) {
        Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
        if(c && !c->HasAllPoses()) return c;
    }
    return NULL;
}

// Whether set i can drive the move whose drivers are chosen, where the group
// is in it: each of its dimensions has a value at every pose, to go between,
// and it's complete there. If not, saying why, if it's to.
static bool CanDriveMove(hGroup hg, int i, bool say) {
    Group *g = SK.GetGroup(hg);
    std::string name = g->DriveSetName(i),
                move = g->PoseMoveName(g->PoseDriversTo(g->poseS) - 1);
    if(Constraint *c = DriveSetUnposed(hg, i)) {
        if(say) {
            Error(_("“%s”, of the drive set “%s”, hasn't a value at every pose, so the "
                    "set can't drive a move."), c->Name().c_str(), name.c_str());
        }
        return false;
    }
    SolveSpaceUI::DriveSetCheck check = SS.CheckDriveSet(hg, g->driveSets[i].dims, i);
    if(check.fit == SolveSpaceUI::DriveSetFit::COMPLETE) return true;
    if(say) {
        Error(_("The drive set “%s” can't drive the move %s where the group is in it: %s."),
              name.c_str(), move.c_str(), SS.DriveSetCheckSays(hg, check).c_str());
    }
    return false;
}

// Once the sets have changed: the one that their dimensions say drives, if
// any; or else the one preferred, plus one, if it can drive here; or else the
// free set. In pose mode, the move whose drivers are chosen likewise, but for
// the free set, which drives no move: driven as it is, if a set has it, or
// else by the one preferred, if it can; the rest are settled out of pose mode.
static void SettleDriveSets(hGroup hg, int preferred) {
    Group *g = SK.GetGroup(hg);
    int n = (int)g->driveSets.size();
    if(g->lastDriveSet < 0 || g->lastDriveSet > n) g->lastDriveSet = 0;
    if(n == 0) {
        g->activeDriveSet = 0;
        g->lastDriveSet = 0;
        return;
    }
    if(g->PoseModeActive()) {
        int to = g->PoseDriversTo(g->poseS);
        if(g->MoveDriveSet(to) < 0 && preferred > 0 && preferred <= n &&
           CanDriveMove(hg, preferred - 1, /*say=*/false)) {
            PutMoveDriveSet(hg, to, preferred);
        }
        g = SK.GetGroup(hg);
        int driving = g->DriveSetDriving();
        if(g->activeDriveSet < 0 || g->activeDriveSet > n) g->activeDriveSet = 0;
        if(driving >= 0) g->activeDriveSet = driving;
        if(driving > 0) g->lastDriveSet = driving;
        return;
    }
    int driving = g->DriveSetDriving();
    if(driving >= 0) {
        g->activeDriveSet = driving;
        if(driving > 0) g->lastDriveSet = driving;
        return;
    }
    int to = 0;
    if(preferred > 0 && preferred <= n &&
       SS.CheckDriveSet(hg, g->driveSets[preferred - 1].dims, preferred - 1).fit ==
           SolveSpaceUI::DriveSetFit::COMPLETE) {
        to = preferred;
    }
    PutDriveSetFlags(hg, to);
}

static void DriveSetsChanged(hGroup hg) {
    SS.MarkGroupDirty(hg);
    SS.GenerateAll();
    SS.ScheduleShowTW();
}

// The dimensions chosen, each once, as a set of the group has them; or false,
// saying why, if there are none, or any is of another group, or can't be in
// a set. Said in a few words as brief, if it's given, instead.
static bool ChosenForDriveSet(hGroup hg, const std::vector<hConstraint> &chosen,
                              std::vector<uint32_t> *dims, std::string *brief = NULL) {
    dims->clear();
    for(hConstraint hc : chosen) {
        Constraint *c = SK.constraint.FindByIdNoOops(hc);
        if(!c || !c->HasLabel() || c->type == Constraint::Type::COMMENT) continue;
        if(c->group != hg) {
            if(brief) {
                *brief = ssprintf(_("“%s” is of another group"), c->Name().c_str());
            } else {
                Error(_("The dimensions of a drive set are all of its group; “%s” is of "
                        "another."), c->Name().c_str());
            }
            return false;
        }
        if(!c->CanBeInDriveSet()) {
            SolveSpaceUI::DriveSetCheck check = {};
            check.fit = SolveSpaceUI::DriveSetFit::CANT_DRIVE;
            check.cant = hc;
            if(brief) {
                *brief = SS.DriveSetCheckBrief(check);
            } else {
                Error("%s.", SS.DriveSetCheckSays(hg, check).c_str());
            }
            return false;
        }
        if(std::find(dims->begin(), dims->end(), hc.v) == dims->end()) dims->push_back(hc.v);
    }
    if(dims->empty()) {
        if(brief) {
            *brief = _("no dimensions");
        } else {
            Error(_("Select the dimensions that are to drive the group, as a set: its joint "
                    "angles, say, or where its tip is and the way its tool points."));
        }
        return false;
    }
    return true;
}

static bool SameDimensions(std::vector<uint32_t> a, std::vector<uint32_t> b) {
    std::sort(a.begin(), a.end());
    std::sort(b.begin(), b.end());
    return a == b;
}

// Whether a set can be made of them, besides set i, or as a new one, -1: if
// not, saying why, or in a few words as brief. One that's singular here can
// be, to drive elsewhere.
static bool CanBeDriveSet(hGroup hg, const std::vector<uint32_t> &dims, int i,
                          std::string *brief = NULL) {
    Group *g = SK.GetGroup(hg);
    for(int j = 0; j < (int)g->driveSets.size(); j++) {
        if(j != i && SameDimensions(g->driveSets[j].dims, dims)) {
            if(brief) {
                *brief = ssprintf(_("“%s” already"), g->DriveSetName(j).c_str());
            } else {
                Error(_("Those are the dimensions of the drive set “%s” already."),
                      g->DriveSetName(j).c_str());
            }
            return false;
        }
    }
    SolveSpaceUI::DriveSetCheck check = SS.CheckDriveSet(hg, dims, i);
    if(check.fit != SolveSpaceUI::DriveSetFit::COMPLETE &&
       check.fit != SolveSpaceUI::DriveSetFit::SINGULAR_HERE) {
        if(brief) {
            *brief = SS.DriveSetCheckBrief(check);
        } else {
            Error(_("A drive set drives the group completely, but with these driving, %s."),
                  SS.DriveSetCheckSays(hg, check).c_str());
        }
        return false;
    }
    return true;
}

std::string SolveSpaceUI::NewDriveSetWhyNot(hGroup hg, const std::vector<hConstraint> &chosen) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg == Group::HGROUP_REFERENCES) return _("no group");
    if((int)g->driveSets.size() >= Group::MAX_DRIVE_SETS) {
        return ssprintf(_("%d sets at most"), (int)Group::MAX_DRIVE_SETS);
    }
    std::vector<uint32_t> dims;
    std::string brief;
    if(!ChosenForDriveSet(hg, chosen, &dims, &brief) || !CanBeDriveSet(hg, dims, -1, &brief)) {
        return brief;
    }
    return "";
}

std::vector<SolveSpaceUI::DriveSetChoice> SolveSpaceUI::DriveSetChoices(
                                        hGroup hg, const std::vector<hConstraint> &chosen) {
    std::vector<DriveSetChoice> choices;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return choices;
    const std::vector<DriveSetCheck> &checks = DriveSetChecks(hg);
    g = SK.GetGroup(hg);
    const bool posing = g->PoseModeActive();
    const int driving = posing ? g->MoveDriveSet(g->PoseDriversTo(g->poseS))
                               : g->DriveSetDriving();
    for(int i = 0; i < (int)g->driveSets.size() && i < (int)checks.size(); i++) {
        bool has = false;
        for(hConstraint hc : chosen) has = has || g->DriveSetHas(i, hc.v);
        if(!has) continue;
        DriveSetChoice choice = {};
        choice.set = i + 1;
        choice.driving = (driving == i + 1);
        Constraint *unposed = posing ? DriveSetUnposed(hg, i) : NULL;
        if(unposed) {
            choice.whyNot = ssprintf(_("“%s” isn't posed"), unposed->Name().c_str());
        } else if(!choice.driving) {
            choice.whyNot = DriveSetCheckBrief(checks[i]);
        }
        choices.push_back(choice);
    }
    // And the free set, to drag the group; but it drives no move.
    if(!choices.empty() && !posing) {
        DriveSetChoice free = {};
        free.set = 0;
        free.driving = (driving == 0);
        choices.push_back(free);
    }
    return choices;
}

bool SolveSpaceUI::NewDriveSet(hGroup hg, const std::vector<hConstraint> &chosen) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg == Group::HGROUP_REFERENCES) return false;
    if((int)g->driveSets.size() >= Group::MAX_DRIVE_SETS) {
        Error(_("A group can have at most %d drive sets."), (int)Group::MAX_DRIVE_SETS);
        return false;
    }
    std::vector<uint32_t> dims;
    if(!ChosenForDriveSet(hg, chosen, &dims) || !CanBeDriveSet(hg, dims, -1)) return false;

    // Numbered, as no other is.
    UndoRemember();
    g = SK.GetGroup(hg);
    Group::DriveSet made = {};
    made.name = ssprintf("set %d", (int)g->driveSets.size() + 1);
    std::string base = made.name;
    for(int k = 2; ; k++) {
        bool taken = false;
        for(int j = 0; j < (int)g->driveSets.size(); j++) {
            taken = taken || g->DriveSetName(j) == made.name;
        }
        if(!taken) break;
        made.name = ssprintf("%s %d", base.c_str(), k);
    }
    made.dims = dims;
    g->driveSets.push_back(made);
    SettleDriveSets(hg, (int)g->driveSets.size());
    DriveSetsChanged(hg);
    return true;
}

// In pose mode, the move whose drivers are chosen driven by the set, plus
// one: by the joints, say, each turning evenly, or by the tip, straight; but
// not by the free set, which drives nothing.
static bool SwitchMoveDriveSet(hGroup hg, int set) {
    Group *g = SK.GetGroup(hg);
    int to = g->PoseDriversTo(g->poseS);
    if(set == 0) {
        Error(_("In pose mode, a drive set drives each move, and so says the path it takes; "
                "the free set drives nothing, and is for dragging the group out of pose "
                "mode."));
        return false;
    }
    if(g->MoveDriveSet(to) == set) return true;
    if(!CanDriveMove(hg, set - 1, /*say=*/true)) return false;
    SS.UndoRemember();
    PutMoveDriveSet(hg, to, set);
    DriveSetsChanged(hg);
    return true;
}

bool SolveSpaceUI::SwitchDriveSet(hGroup hg, int to) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || g->driveSets.empty() || to < 0 || to > (int)g->driveSets.size()) return false;
    if(g->PoseModeActive()) return SwitchMoveDriveSet(hg, to);
    if(to == g->activeDriveSet && g->DriveSetDriving() == to) return true;
    if(to > 0) {
        DriveSetCheck check = CheckDriveSet(hg, g->driveSets[to - 1].dims, to - 1);
        if(check.fit != DriveSetFit::COMPLETE) {
            Error(_("The drive set “%s” can't drive the group here: %s."),
                  g->DriveSetName(to - 1).c_str(), DriveSetCheckSays(hg, check).c_str());
            return false;
        }
    }
    UndoRemember();
    PutDriveSetFlags(hg, to);
    DriveSetsChanged(hg);
    return true;
}

// The one after it, of those that can drive here; after the last, the free
// set, and after that the first again. In pose mode, of the move whose
// drivers are chosen, with no free set.
bool SolveSpaceUI::NextDriveSet(hGroup hg) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    int n = (int)g->driveSets.size();
    if(n == 0) {
        Error(_("The active group has no drive sets; select the dimensions to drive it, as "
                "its joint angles, and make one with Motion > New Drive Set from Selected."));
        return false;
    }
    if(g->PoseModeActive()) {
        int to = g->PoseDriversTo(g->poseS), from = max(0, g->MoveDriveSet(to));
        for(int k = 1; k <= n; k++) {
            int set = (from + k - 1) % n + 1;
            if(set == from) break;
            if(CanDriveMove(hg, set - 1, /*say=*/false)) return SwitchDriveSet(hg, set);
        }
        g = SK.GetGroup(hg);
        Error(_("None of the other drive sets can drive the move %s where the group is in "
                "it; see why on its page, under drive sets."),
              g->PoseMoveName(to - 1).c_str());
        return false;
    }
    int from = max(0, g->activeDriveSet);
    for(int k = 1; k <= n; k++) {
        int to = (from + k) % (n + 1);
        if(to == 0) return SwitchDriveSet(hg, 0);
        g = SK.GetGroup(hg);
        if(CheckDriveSet(hg, g->driveSets[to - 1].dims, to - 1).fit == DriveSetFit::COMPLETE) {
            return SwitchDriveSet(hg, to);
        }
    }
    Error(_("None of the other drive sets can drive the group where it is now; see why on "
            "its page, under drive sets."));
    return false;
}

bool SolveSpaceUI::SetDriveSetDimensions(hGroup hg, int i, const std::vector<hConstraint> &chosen) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || i < 0 || i >= (int)g->driveSets.size()) return false;
    std::vector<uint32_t> dims;
    if(!ChosenForDriveSet(hg, chosen, &dims) || !CanBeDriveSet(hg, dims, i)) return false;
    if(SameDimensions(g->driveSets[i].dims, dims)) return true;
    UndoRemember();
    g = SK.GetGroup(hg);
    int active = g->activeDriveSet;
    // In pose mode, the moves it drove, it drives still, as it is now.
    std::vector<int> drove;
    if(g->PoseModeActive()) {
        for(int to = 1; to < g->PoseCount(); to++) {
            if(g->MoveDriveSet(to) == i + 1) drove.push_back(to);
        }
    }
    // What's no longer in any set drives, or only measures, as it did.
    g->driveSets[i].dims = dims;
    for(int to : drove) PutMoveDriveSet(hg, to, i + 1);
    SettleDriveSets(hg, active);
    DriveSetsChanged(hg);
    return true;
}

bool SolveSpaceUI::RenameDriveSet(hGroup hg, int i, const std::string &typed) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || i < 0 || i >= (int)g->driveSets.size()) return false;
    std::string name = typed;
    name.erase(0, name.find_first_not_of(" \t"));
    name.erase(name.find_last_not_of(" \t") + 1);
    if(name.empty()) {
        Error(_("A drive set needs a name."));
        return false;
    }
    if(name == "free") {
        Error(_("The free set is called “free”; call this one something else."));
        return false;
    }
    for(int j = 0; j < (int)g->driveSets.size(); j++) {
        if(j != i && g->DriveSetName(j) == name) {
            Error(_("Another drive set of this group is called “%s”."), name.c_str());
            return false;
        }
    }
    UndoRemember();
    SK.GetGroup(hg)->driveSets[i].name = name;
    ScheduleShowTW();
    return true;
}

// Its dimensions that are in no other set drive, or only measure, as they
// did; and with the last of them gone, there's no free set either.
bool SolveSpaceUI::DeleteDriveSet(hGroup hg, int i) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || i < 0 || i >= (int)g->driveSets.size()) return false;
    UndoRemember();
    g = SK.GetGroup(hg);
    auto after = [&](int k) { return (k == i + 1) ? 0 : (k > i + 1) ? k - 1 : k; };
    g->activeDriveSet = after(g->activeDriveSet);
    g->lastDriveSet = after(g->lastDriveSet);
    g->driveSets.erase(g->driveSets.begin() + i);
    SettleDriveSets(hg, g->activeDriveSet);
    DriveSetsChanged(hg);
    return true;
}

bool SolveSpaceUI::DriveSetsDecide(hConstraint hc) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->InDriveSet()) return false;
    Group *g = SK.GetGroup(c->group);
    std::string sets;
    int count = 0;
    for(int i = 0; i < (int)g->driveSets.size(); i++) {
        if(!g->DriveSetHas(i, hc.v)) continue;
        if(count++ > 0) sets += ", ";
        sets += "“" + g->DriveSetName(i) + "”";
    }
    Error(_("“%s” is in the drive set%s %s, which says whether it drives: it drives while "
            "its set does, and only measures otherwise. Switch drive sets instead, on the "
            "group's page; or take it out of %s first."),
          c->Name().c_str(), count == 1 ? "" : "s", sets.c_str(), count == 1 ? "it" : "them");
    return true;
}

void SolveSpaceUI::PruneDriveSets() {
    for(Group &g : SK.group) {
        if(g.driveSets.empty()) continue;
        auto gone = [&](uint32_t v) {
            Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
            return !c || c->group != g.h;
        };
        for(Group::DriveSet &ds : g.driveSets) {
            ds.dims.erase(std::remove_if(ds.dims.begin(), ds.dims.end(), gone), ds.dims.end());
        }
        // A set with nothing left goes, and which drives, and drove last, go
        // with it.
        for(int i = (int)g.driveSets.size() - 1; i >= 0; i--) {
            if(!g.driveSets[i].dims.empty()) continue;
            auto after = [&](int k) { return (k == i + 1) ? 0 : (k > i + 1) ? k - 1 : k; };
            g.activeDriveSet = after(g.activeDriveSet);
            g.lastDriveSet = after(g.lastDriveSet);
            g.driveSets.erase(g.driveSets.begin() + i);
        }
        int n = (int)g.driveSets.size();
        if(g.activeDriveSet < 0 || g.activeDriveSet > n) g.activeDriveSet = 0;
        if(g.lastDriveSet < 0 || g.lastDriveSet > n) g.lastDriveSet = 0;
        int driving = g.DriveSetDriving();
        if(driving >= 0) {
            g.activeDriveSet = driving;
            if(driving > 0) g.lastDriveSet = driving;
        }
    }
}

void SolveSpaceUI::SettleDriveSetsOutOfPoseMode(hGroup hg) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || g->driveSets.empty() || g->PoseModeActive() || g->DriveSetDriving() >= 0) return;
    SettleDriveSets(hg, g->activeDriveSet);
    MarkGroupDirty(hg);
    GenerateAll();
}

//-----------------------------------------------------------------------------
// In the file, after everything they're of: each set of each group that has
// them, its dimensions so many to a line, each well within the length of a
// line that's read.
//-----------------------------------------------------------------------------
void SolveSpaceUI::SaveDriveSets(std::string *out) {
    for(const Group &g : SK.group) {
        for(const Group::DriveSet &ds : g.driveSets) {
            ssappendf(out, "DriveSet.group=%08x\n", g.h.v);
            if(!ds.name.empty()) ssappendf(out, "DriveSet.name=%s\n", ds.name.c_str());
            const size_t perLine = 24;
            for(size_t at = 0; at < ds.dims.size(); at += perLine) {
                ssappendf(out, "DriveSet.dims=");
                for(size_t i = at; i < ds.dims.size() && i < at + perLine; i++) {
                    ssappendf(out, (i == at) ? "%08x" : " %08x", ds.dims[i]);
                }
                ssappendf(out, "\n");
            }
            ssappendf(out, "AddDriveSet\n\n");
        }
    }
}

namespace {
hGroup          loadingDriveSetGroup;
Group::DriveSet loadingDriveSet;
}

bool SolveSpaceUI::LoadDriveSetLine(const char *line, bool *unknown) {
    *unknown = false;
    if(strcmp(line, "AddDriveSet") == 0) {
        Group *g = SK.group.FindByIdNoOops(loadingDriveSetGroup);
        if(!g || (int)g->driveSets.size() >= Group::MAX_DRIVE_SETS) return false;
        g->driveSets.push_back(loadingDriveSet);
        loadingDriveSet = {};
        loadingDriveSetGroup = {};
        return true;
    }
    const char *e = strchr(line, '=');
    if(!e) return false;
    std::string key(line, e - line);
    const char *val = e + 1;
    if(key == "DriveSet.group") {
        loadingDriveSet = {};
        unsigned v = 0;
        if(sscanf(val, "%x", &v) != 1) return false;
        loadingDriveSetGroup = hGroup{ v };
    } else if(key == "DriveSet.name") {
        loadingDriveSet.name = val;
    } else if(key == "DriveSet.dims") {
        const char *p = val;
        for(;;) {
            unsigned v;
            int used = 0;
            if(sscanf(p, " %x%n", &v, &used) != 1) break;
            loadingDriveSet.dims.push_back(v);
            p += used;
        }
        while(*p == ' ') p++;
        return *p == '\0';
    } else {
        // As a newer version may write.
        *unknown = true;
        return false;
    }
    return true;
}

// As the links by the drive sets, and Motion > New Drive Set from Selected:
// each by its place, from 0; to switch to, from 1, with 0 the free set.
bool Act::NewDriveSet(hGroup hg, const std::vector<hConstraint> &dims) {
    return SS.NewDriveSet(hg, dims);
}

bool Act::SwitchDriveSet(hGroup hg, int to) {
    return SS.SwitchDriveSet(hg, to);
}

bool Act::SetDriveSetDimensions(hGroup hg, int i, const std::vector<hConstraint> &dims) {
    return SS.SetDriveSetDimensions(hg, i, dims);
}

bool Act::RenameDriveSet(hGroup hg, int i, const std::string &name) {
    return SS.RenameDriveSet(hg, i, name);
}

bool Act::DeleteDriveSet(hGroup hg, int i) {
    return SS.DeleteDriveSet(hg, i);
}

} // namespace SolveSpace
