//-----------------------------------------------------------------------------
// Poses. A group can be taught a list of them, A, B, C and so on, each the
// values of all of its dimensions. In pose mode, the group moves from each
// pose to the next as S goes from 0 at A to 1 at B, 2 at C, and on. Each move
// is made by the dimensions chosen to drive the move to its pose, each going
// in proportion from its value in the pose before to that in the pose after:
// for joint angles, a move in joint space, or for the position of a tool, a
// straight line. The others are held at their own values through the move,
// like the lengths of links, or if they're references, only measure. S can
// be set, stepped, played, or dragged, and the paths that some points take
// can be previewed.
//-----------------------------------------------------------------------------
#include <climits>
#include <set>
#include "solvespace.h"
#include "actions.h"

namespace SolveSpace {

// How far a joint angle may turn in one step of a move, so that it turns the
// way that the move says, and is never asked to turn half way round at once,
// from where it could go either way.
static const double MAX_JOINT_STEP = 30;

static double CurrentValue(const Constraint &c) {
    if(c.FollowsCurve()) return c.ParamValueNow(c.ParamAt(0), c.valA);
    return c.IsJointAngle() ? c.JointAngleValue() : c.valA;
}

// What it measures, as a pose that it defines is checked: a joint angle with
// its turns, as it's taught.
static double CheckedValue(const Constraint &c) {
    return c.IsJointAngle() ? c.JointAngleValue() : c.MeasuredValue();
}

static std::string ValueString(const Constraint &c, double v) {
    if(c.type == Constraint::Type::ANGLE) return SS.DegreeToString(v) + "°";
    if(c.ValueIsDistance()) return SS.MmToString(v, true);
    return ssprintf("%.6g", v);
}

// Remove bit i from a set of bits for poses, or open a gap at it.
static int RemovePoseBit(int bits, int i) {
    int low = bits & ((1 << i) - 1);
    return low | ((bits >> (i + 1)) << i);
}
static int InsertPoseBit(int bits, int i) {
    int low = bits & ((1 << i) - 1);
    return low | ((bits >> i) << (i + 1));
}
// Whether the pose at from is locked, as chosen, or neither, chosen for the
// pose at to too.
static void CopyPoseLock(Group *g, int from, int to) {
    int bit = 1 << to;
    g->poseLockOn = (g->poseLockOn & ~bit) | ((g->poseLockOn >> from & 1) << to);
    g->poseLockOff = (g->poseLockOff & ~bit) | ((g->poseLockOff >> from & 1) << to);
}

std::vector<int> Group::PoseLinked(int i) const {
    std::vector<int> linked;
    int root = PoseRoot(i);
    for(int j = 0; j < PoseCount(); j++) {
        if(j == root || PoseRoot(j) == root) linked.push_back(j);
    }
    if(linked.empty()) linked.push_back(i);
    return linked;
}

std::string Group::PoseTitle(int i) const {
    const std::string &alias = PoseAliasOf(i);
    return alias.empty() ? std::string(1, PoseName(i)) : alias;
}

std::string Group::PoseLabel(int i) const {
    std::string label = PoseAliasOf(i);
    int root = PoseRoot(i);
    if(root != i) {
        label += (label.empty() ? "=" : " =") + std::string(1, PoseName(root));
    }
    return label;
}

std::string Group::PoseMoveName(int k) const {
    return PoseTitle(k) + " to " + PoseTitle(k + 1);
}

void Group::EnsurePoseIds() {
    int next = 1;
    for(int i = 0; i < MAX_POSES; i++) next = std::max(next, poseId[i] + 1);
    for(int i = 0; i < PoseCount(); i++) {
        if(poseId[i] == 0) poseId[i] = next++;
    }
}

// Its own parameters: of its lines and points and the rest, and of its
// constraints, as a joint angle's, which counts its turns; but not S's.
void Group::KeepConfig(Config *config) const {
    config->clear();
    std::set<uint32_t> seen;
    auto keep = [&](hParam hp) {
        if(hp.v == 0 || !seen.insert(hp.v).second) return;
        if(const Param *p = SK.param.FindByIdNoOops(hp)) config->push_back({ hp.v, p->val });
    };
    SK.ForEachEntityOf(h, [&](const Entity &e) {
        for(hParam hp : e.param) keep(hp);
    });
    for(const Constraint &c : SK.constraint) {
        if(c.group != h) continue;
        for(int i = 0; i <= 8; i++) keep(c.h.param(i));
    }
}

// Those made since it was kept, it has nothing of; and those deleted since,
// are passed by. But a joint angle made since, as one added from how the
// group was dragged, would be left at its angle now, wherever its lines are
// put, from which the solve could bring them round another way, as a
// four-bar crossed; so it's put at the angle they're at, counting its turns
// from what it's taught at the pose, if that's the pose put, or else from
// where it was.
void Group::PutConfig(const Config &config, int pose) {
    std::set<uint32_t> put;
    hGroup of = {};
    for(const auto &kept : config) {
        Param *p = SK.param.FindByIdNoOops(hParam{ kept.first });
        if(!p) continue;
        p->val = kept.second;
        put.insert(kept.first);
        if(!of.v && !(kept.first & 0x80000000)) {
            if(Request *r = SK.request.FindByIdNoOops(hParam{ kept.first }.request())) {
                of = r->group;
            }
        }
    }
    if(!of.v) return;
    for(Constraint &c : SK.constraint) {
        if(c.group != of || !c.JointAngleHasParam() || put.count(c.valP.v)) continue;
        Param *p = SK.param.FindByIdNoOops(c.valP);
        if(!p) continue;
        double measured = c.JointAngleMeasured(), from = p->val;
        if(pose >= 0 && pose < MAX_POSES && (c.poseTaught & (1 << pose))) {
            from = c.poseValue[pose];
        }
        if(std::isfinite(measured)) p->val = measured + 360 * round((from - measured) / 360);
    }
}

// Whatever the pose at index has, those linked with it have too.
static void SyncLinkedPoses(Group *g, int index) {
    std::vector<int> linked = g->PoseLinked(index);
    if(linked.size() < 2) return;
    for(Constraint &c : SK.constraint) {
        if(c.group != g->h) continue;
        for(int j : linked) {
            if(j == index) continue;
            c.poseValue[j] = c.poseValue[index];
            if(c.poseTaught & (1 << index)) c.poseTaught |= (1 << j);
        }
    }
}

static std::string Trimmed(const std::string &s) {
    size_t first = s.find_first_not_of(" \t"), last = s.find_last_not_of(" \t");
    return (first == std::string::npos) ? "" : s.substr(first, last - first + 1);
}

static bool SameName(const std::string &a, const std::string &b) {
    if(a.size() != b.size()) return false;
    for(size_t i = 0; i < a.size(); i++) {
        if(tolower((unsigned char)a[i]) != tolower((unsigned char)b[i])) return false;
    }
    return true;
}

int SolveSpaceUI::FindPose(hGroup hg, const std::string &typed) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return -1;
    std::string name = Trimmed(typed);
    int n = g->PoseCount();
    if(name.size() == 1) {
        int i = toupper((unsigned char)name[0]) - 'A';
        return (i >= 0 && i < n) ? i : -1;
    }
    for(int i = 0; i < n; i++) {
        if(!g->poseAlias[i].empty() && SameName(g->poseAlias[i], name)) return i;
    }
    return -1;
}

bool SolveSpaceUI::SetPoseAlias(hGroup hg, int index, const std::string &typed) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || index < 0 || index >= g->PoseCount()) return false;
    int root = g->PoseRoot(index);
    std::string alias = Trimmed(typed);
    if(!alias.empty()) {
        std::string why;
        if(!Constraint::IsValidAlias(alias, &why)) {
            Error("%s", why.c_str());
            return false;
        }
        if(alias.size() == 1) {
            Error(_("A pose's alias can't be a single letter, as A is, which names a pose "
                    "by where it is."));
            return false;
        }
    }
    if(alias == g->poseAlias[root]) return true;
    int other = -1;
    for(int i = 0; i < g->PoseCount(); i++) {
        if(i != root && g->PoseRoot(i) == i && !g->poseAlias[i].empty() &&
           SameName(g->poseAlias[i], alias)) other = i;
    }
    if(other >= 0) {
        bool move = false;
        if(movePoseAliasAnswer) {
            move = movePoseAliasAnswer(other, root);
        } else if(Platform::MessageDialogRef dialog = CreateMessageDialog(GW.window)) {
            using Platform::MessageDialog;
            dialog->SetType(MessageDialog::Type::QUESTION);
            dialog->SetTitle(C_("title", "Alias Already Used"));
            dialog->SetMessage(ssprintf(_("“%s” is already the alias of pose %c."),
                                        alias.c_str(), Group::PoseName(other)));
            dialog->SetDescription(ssprintf(_("Use it for pose %c instead, and clear it "
                                              "from pose %c?"),
                                            Group::PoseName(root), Group::PoseName(other)));
            dialog->AddButton(C_("button", "&Yes"), MessageDialog::Response::YES,
                              /*isDefault=*/true);
            dialog->AddButton(C_("button", "&No"), MessageDialog::Response::NO);
            move = (dialog->RunModal() == MessageDialog::Response::YES);
        }
        if(!move) return false;
    }
    UndoRemember();
    g = SK.GetGroup(hg);
    if(other >= 0) g->poseAlias[other].clear();
    g->poseAlias[root] = alias;
    // Only named differently: in the lists, and the moves' names.
    ScheduleShowTW();
    ScheduleShowMW();
    GW.Invalidate();
    return true;
}

bool SolveSpaceUI::LinkPose(hGroup hg, int index, int target) {
    Group *g = SK.group.FindByIdNoOops(hg);
    int n = g ? g->PoseCount() : 0;
    if(!g || index < 0 || index >= n || target < 0 || target >= n) return false;
    if(index == target) {
        Error(_("A pose can't be linked to itself."));
        return false;
    }
    int root = g->PoseRoot(target);
    if(g->PoseRoot(index) == root) return true;
    StopPosePlay();
    UndoRemember();
    g = SK.GetGroup(hg);
    g->EnsurePoseIds();
    // It, and if others are linked to it, those too.
    std::vector<int> moving = (g->PoseRoot(index) == index) ? g->PoseLinked(index)
                                                             : std::vector<int>{ index };
    int was = g->PoseRoot(index);
    if(g->poseAlias[root].empty() && was == index) g->poseAlias[root] = g->poseAlias[index];
    for(int j : moving) {
        g->poseLink[j] = g->poseId[root];
        if(j != root) g->poseAlias[j].clear();
    }
    g->poseLink[root] = 0;
    // They're all the same position now, as it is where it's linked to.
    SyncLinkedPoses(g, root);
    int editing = g->PoseEditing();
    if(editing >= 0 && std::find(moving.begin(), moving.end(), editing) != moving.end()) {
        StopPoseEdit(hg);
    }
    g = SK.GetGroup(hg);
    if(g->PoseModeActive()) MovePoseTo(hg, g->poseS);
    MarkGroupDirty(hg);
    GenerateAll();
    ScheduleShowTW();
    ScheduleShowMW();
    return true;
}

void SolveSpaceUI::UnlinkPose(hGroup hg, int index) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || index < 0 || index >= g->PoseCount() || !g->PoseIsLinked(index)) return;
    UndoRemember();
    g = SK.GetGroup(hg);
    std::vector<int> linked = g->PoseLinked(index);
    if(g->PoseRoot(index) == index) {
        // The rest stay linked, to the next of them, which takes the name,
        // and where everything is at it, and whether it's locked.
        int heir = (linked[0] == index) ? linked[1] : linked[0];
        g->poseAlias[heir] = g->poseAlias[index];
        g->poseAlias[index].clear();
        g->poseConfig[heir] = g->poseConfig[index];
        CopyPoseLock(g, index, heir);
        g->poseLink[heir] = 0;
        for(int j : linked) {
            if(j != heir && j != index) g->poseLink[j] = g->poseId[heir];
        }
    } else {
        // It's where the one it was linked to is, until it's changed; and
        // locked or not as that is.
        g->poseConfig[index] = g->poseConfig[g->PoseRoot(index)];
        CopyPoseLock(g, g->PoseRoot(index), index);
    }
    g->poseLink[index] = 0;
    MarkGroupDirty(hg);
    poseWalk.dirty = true;
    ScheduleShowTW();
    ScheduleShowMW();
    GW.Invalidate();
}

// Record the values of all of the group's dimensions in the pose at index,
// which may be one past the last, for a new pose. A new pose is moved to as
// the move to the pose driversOf, if any, is, since that's how the group
// moves now, and so makes a move that can be solved; or else, of those that
// aren't references, by the joint angles and whatever has changed since the
// pose before, while the rest are held on the way, and references are free.
// But of the drive sets' dimensions, by the set that drives, or that drove
// last, while the free set does: its own drive, and the rest are free.
// Returns whether that changed anything.
bool SolveSpaceUI::RecordPose(hGroup hg, int index, int driversOf) {
    Group *g = SK.GetGroup(hg);
    int bit = 1 << index;
    bool changed = !(g->posesTaught & bit);
    const int moves = g->DriveSetForMoves();
    for(Constraint &c : SK.constraint) {
        if(c.group != hg || (!c.HasLabel() && !c.FollowsCurve()) ||
           c.type == Constraint::Type::COMMENT) continue;
        double v = CurrentValue(c);
        if(!(c.poseTaught & bit)) {
            int state;
            if(driversOf > 0 && (c.poseTaught & (1 << driversOf))) {
                state = c.PoseStateIn(driversOf);
            } else if(moves > 0 && g->InDriveSets(c.h.v)) {
                state = g->DriveSetHas(moves - 1, c.h.v) ? Constraint::POSE_DRIVES
                                                         : Constraint::POSE_FREE;
            } else {
                int before = index - 1;
                bool differs = before >= 0 && (c.poseTaught & (1 << before)) &&
                    fabs(c.poseValue[before] - v) > 1e-9 * max(1.0, fabs(v));
                state = c.reference ? Constraint::POSE_FREE :
                        (c.IsJointAngle() || differs) ? Constraint::POSE_DRIVES :
                                                        Constraint::POSE_HELD;
            }
            // One added from how the group was dragged drives every move, as
            // a joint angle does, so that a drag can still move it.
            if(c.poseAuto && !c.reference) state = Constraint::POSE_DRIVES;
            c.poseFree &= ~bit;
            c.poseHeld &= ~bit;
            if(state != Constraint::POSE_DRIVES) c.poseFree |= bit;
            if(state == Constraint::POSE_HELD) c.poseHeld |= bit;
            changed = true;
        } else if(fabs(c.poseValue[index] - v) > 1e-9 * max(1.0, fabs(v))) {
            changed = true;
        }
        c.poseValue[index] = v;
        c.poseTaught |= bit;
        c.poseFree |= 1;
    }
    g->posesTaught |= bit;
    g->poseVersion = 2;
    g->EnsurePoseIds();
    // And for those linked with it, the same position.
    SyncLinkedPoses(g, index);
    // And where everything is, as it's taught there.
    g->KeepConfig(&g->poseConfig[g->PoseRoot(index)]);
    return changed;
}

// Whether the group is where it was taught at the pose at index: nothing has
// been changed since, so that teaching it again would only copy it.
static bool AtPoseAsTaught(Group *g, int index) {
    if(index < 0 || index >= g->PoseCount()) return false;
    const Group::Config &taught = g->poseConfig[g->PoseRoot(index)];
    if(taught.empty()) return false;
    Group::Config now;
    g->KeepConfig(&now);
    std::map<uint32_t, double> was;
    for(const auto &p : taught) was[p.first] = p.second;
    for(const auto &p : now) {
        auto it = was.find(p.first);
        if(it != was.end() && fabs(it->second - p.second) > 1e-9 * max(1.0, fabs(p.second))) {
            return false;
        }
    }
    return true;
}

// Teach the pose at index where the group is now. The group is then at that
// pose, so nothing moves; and then edits it, as editing says, plus one, or
// shapes the next as Group::POSE_NEXT, or neither, as 0, or as it was, as -1.
// What it moved, from the pose before, is dimensioned to drive the moves, if
// it isn't yet, and finish says so.
static void TeachPoseAt(hGroup hg, int index, int editing, int driversOf, bool finish) {
    SS.RecordPose(hg, index, driversOf);
    Group *g = SK.GetGroup(hg);
    g->poseS = index;
    if(editing >= 0) g->poseEditing = editing;
    SS.MarkGroupDirty(hg);
    // Solve now, so that the parameter for S exists as soon as it's needed.
    SS.GenerateAll();
    if(finish) SS.FinishPoseShaping(hg, /*rememberForUndo=*/false);
}

// A pose is taught where the group is now; in pose mode, a new one as a
// snapshot, after which what's done goes into the next, not yet taught, until
// it's taught in turn, as the next pose; and so on. The next is only taught if
// it's changed since the last, so as not to copy it. One taught again while
// it, or another, is being edited, is edited.
void SolveSpaceUI::TeachPose(hGroup hg, int index) {
    Group *g = SK.GetGroup(hg);
    int n = g->PoseCount();
    if(index >= Group::MAX_POSES) {
        Error(_("A group can have at most %d poses."), (int)Group::MAX_POSES);
        return;
    }
    if(index > n) index = n;
    if(index == n && g->PoseNext() && AtPoseAsTaught(g, n - 1)) {
        Message(_("The group is where pose %c is. Drag it, or change its dimensions, into the "
                  "next pose, then teach that."), Group::PoseName(n - 1));
        return;
    }
    StopPosePlay();
    UndoRemember();
    g = SK.GetGroup(hg);
    int editing = -1;
    if(g->poseMode && index == n) {
        editing = (n + 1 < Group::MAX_POSES) ? (int)Group::POSE_NEXT : 0;
    } else if(g->PoseEditing() >= 0) {
        editing = index + 1;
    }
    // A new pose is moved to as the group moves now, in pose mode.
    int driversOf = g->PoseModeActive() ? g->PoseDriversTo(g->poseS) : 0;
    TeachPoseAt(hg, index, editing, driversOf, /*finish=*/true);
}

// A new pose after the one at index, taught where the group is now.
void SolveSpaceUI::InsertPose(hGroup hg, int after) {
    Group *g = SK.GetGroup(hg);
    int n = g->PoseCount();
    if(n >= Group::MAX_POSES) {
        Error(_("A group can have at most %d poses."), (int)Group::MAX_POSES);
        return;
    }
    int at = max(0, min(n, after + 1));
    // Moved to as the group moves now, in pose mode, from the move that goes
    // to where that pose is after the gap is opened for the new one.
    int driversOf = g->PoseModeActive() ? g->PoseDriversTo(g->poseS) : 0;
    if(driversOf >= at) driversOf++;
    StopPosePlay();
    UndoRemember();
    for(Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        for(int i = n - 1; i >= at; i--) c.poseValue[i + 1] = c.poseValue[i];
        c.poseTaught = InsertPoseBit(c.poseTaught, at);
        c.poseFree   = InsertPoseBit(c.poseFree, at) | 1;
        c.poseHeld   = InsertPoseBit(c.poseHeld, at);
        c.poseDefinesOn  = InsertPoseBit(c.poseDefinesOn, at);
        c.poseDefinesOff = InsertPoseBit(c.poseDefinesOff, at);
        c.poseSoftOn     = InsertPoseBit(c.poseSoftOn, at);
        c.poseSoftOff    = InsertPoseBit(c.poseSoftOff, at);
    }
    g->posesTaught = InsertPoseBit(g->posesTaught, at);
    g->poseLockOn  = InsertPoseBit(g->poseLockOn, at);
    g->poseLockOff = InsertPoseBit(g->poseLockOff, at);
    // The new move to it is timed by its limits, to begin with.
    for(int i = n - 1; i >= at; i--) {
        g->poseTime[i + 1] = g->poseTime[i];
        g->poseAccel[i + 1] = g->poseAccel[i];
        g->poseBlend[i + 1] = g->poseBlend[i];
        g->poseJerk[i + 1] = g->poseJerk[i];
        g->poseLaw[i + 1] = g->poseLaw[i];
        g->poseId[i + 1] = g->poseId[i];
        g->poseLink[i + 1] = g->poseLink[i];
        g->poseAlias[i + 1] = g->poseAlias[i];
        g->poseConfig[i + 1] = std::move(g->poseConfig[i]);
    }
    // A pose of its own, linked to none.
    g->poseId[at] = 0;
    g->poseLink[at] = 0;
    g->poseAlias[at].clear();
    g->poseConfig[at].clear();
    g->poseTime[at] = 0;
    g->poseAccel[at] = 0;
    g->poseJerk[at] = 0;
    g->poseLaw[at] = 0;
    // And stops there.
    g->poseBlend[at] = 0;
    TeachPoseAt(hg, at, g->poseMode ? at + 1 : -1, driversOf, /*finish=*/false);
}

void SolveSpaceUI::DeletePose(hGroup hg, int index) {
    Group *g = SK.GetGroup(hg);
    int n = g->PoseCount();
    if(index < 0 || index >= n) return;
    StopPosePlay();
    UndoRemember();
    // What's linked to it is linked to the next of them instead, which takes
    // its name, and its lock.
    std::vector<int> linked = g->PoseLinked(index);
    // And its pins, at the same position still, go to another of those, the
    // first of them; or with none, they're gone with it.
    int keeper = (linked.size() > 1) ? g->PoseRoot(index) : -1;
    if(keeper == index) keeper = (linked[0] == index) ? linked[1] : linked[0];
    if(keeper >= 0 && g->poseId[index] != 0) {
        for(Group::PosePin &pin : g->posePins) {
            if(pin.poseId != g->poseId[index]) continue;
            bool there = false;
            for(const Group::PosePin &other : g->posePins) {
                there = there || (other.poseId == g->poseId[keeper] && other.entity == pin.entity);
            }
            if(!there) pin.poseId = g->poseId[keeper];
        }
    }
    if(linked.size() > 1 && g->PoseRoot(index) == index) {
        int heir = (linked[0] == index) ? linked[1] : linked[0];
        int heirId = g->poseId[heir];
        g->poseAlias[heir] = g->poseAlias[index];
        g->poseConfig[heir] = g->poseConfig[index];
        CopyPoseLock(g, index, heir);
        g->poseLink[heir] = 0;
        for(int j : linked) {
            if(j != heir && j != index) g->poseLink[j] = heirId;
        }
    }
    for(Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        for(int i = index; i < Group::MAX_POSES - 1; i++) c.poseValue[i] = c.poseValue[i + 1];
        c.poseValue[Group::MAX_POSES - 1] = 0;
        c.poseTaught = RemovePoseBit(c.poseTaught, index);
        c.poseFree   = RemovePoseBit(c.poseFree, index) | 1;
        c.poseHeld   = RemovePoseBit(c.poseHeld, index);
        c.poseDefinesOn  = RemovePoseBit(c.poseDefinesOn, index);
        c.poseDefinesOff = RemovePoseBit(c.poseDefinesOff, index);
        c.poseSoftOn     = RemovePoseBit(c.poseSoftOn, index);
        c.poseSoftOff    = RemovePoseBit(c.poseSoftOff, index);
    }
    g->posesTaught = RemovePoseBit(g->posesTaught, index);
    g->poseLockOn  = RemovePoseBit(g->poseLockOn, index);
    g->poseLockOff = RemovePoseBit(g->poseLockOff, index);
    for(int i = index; i < Group::MAX_POSES - 1; i++) {
        g->poseTime[i] = g->poseTime[i + 1];
        g->poseAccel[i] = g->poseAccel[i + 1];
        g->poseBlend[i] = g->poseBlend[i + 1];
        g->poseJerk[i] = g->poseJerk[i + 1];
        g->poseLaw[i] = g->poseLaw[i + 1];
        g->poseId[i] = g->poseId[i + 1];
        g->poseLink[i] = g->poseLink[i + 1];
        g->poseAlias[i] = g->poseAlias[i + 1];
        g->poseConfig[i] = std::move(g->poseConfig[i + 1]);
    }
    g->poseId[Group::MAX_POSES - 1] = 0;
    g->poseLink[Group::MAX_POSES - 1] = 0;
    g->poseAlias[Group::MAX_POSES - 1].clear();
    g->poseConfig[Group::MAX_POSES - 1].clear();
    g->poseTime[Group::MAX_POSES - 1] = 0;
    g->poseAccel[Group::MAX_POSES - 1] = 0;
    g->poseBlend[Group::MAX_POSES - 1] = 0;
    g->poseJerk[Group::MAX_POSES - 1] = 0;
    g->poseLaw[Group::MAX_POSES - 1] = 0;
    int editing = g->poseEditing - 1;
    if(g->poseEditing == Group::POSE_NEXT) {
        // Still the next.
    } else if(editing == index) {
        g->poseEditing = 0;
    } else if(editing > index) {
        g->poseEditing -= 1;
    }
    if(g->poseS > index) g->poseS -= 1;
    g->poseS = max(0.0, min((double)max(0, n - 2), g->poseS));
    MarkGroupDirty(hg);
    GenerateAll();
}

// Whether the dimension will drive the group at S = s once in pose mode, and
// the value it will have there; for going into pose mode.
static bool WillDriveAt(const Constraint &c, const Group *g, double s, double *value) {
    int n = g->PoseCount(), all = (1 << n) - 1;
    if(n < 2 || !c.CanBePosed() || (c.poseTaught & all) != all) return false;
    int k = g->PoseSegment(s);
    *value = c.poseValue[k] + (s - k) * (c.poseValue[k + 1] - c.poseValue[k]);
    return !(c.poseFree & (1 << (k + 1)));
}

// Put the dimensions at their new values together, from wherever they are,
// in steps small enough that no joint angle turns too far in one, so that
// each turns the way its new value says. Returns false if the group couldn't
// be solved on the way, and stops there.
struct ValueMove {
    hConstraint h;
    double      from, to;
};
static bool StepValues(hGroup hg, const std::vector<ValueMove> &moves) {
    int steps = 1;
    for(const ValueMove &m : moves) {
        Constraint *c = SK.constraint.FindByIdNoOops(m.h);
        if(c && c->IsJointAngle()) {
            steps = max(steps, (int)ceil(fabs(m.to - m.from) / MAX_JOINT_STEP));
        }
    }
    SS.poseWalk.hold = true;
    bool ok = true;
    for(int i = 1; i <= steps && ok; i++) {
        for(const ValueMove &m : moves) {
            Constraint *c = SK.constraint.FindByIdNoOops(m.h);
            if(c) c->valA = (i == steps) ? m.to : m.from + (m.to - m.from) * i / steps;
        }
        SS.MarkGroupDirty(hg);
        SS.GenerateAll();
        ok = SK.GetGroup(hg)->IsSolvedOkay();
    }
    SS.poseWalk.hold = false;
    return ok;
}

// Turning pose mode on puts the dimensions that drive at S at their values
// there, from wherever they are, so that joint angles turn the right way; or
// at the nearest pose, if S is beyond them where one would be zero or negative
// and can't be. With fewer than two poses there's nothing to move between
// yet, and pose mode is for shaping them, by dragging the joints. Turning it
// off leaves each dimension at the value it has.
void SolveSpaceUI::SetPoseMode(hGroup hg, bool on) {
    Group *g = SK.GetGroup(hg);
    if(on == (g->poseMode != 0)) return;
    StopPosePlay();
    UndoRemember();
    g->poseEditing = 0;
    if(!on) {
        g->poseMode = 0;
        MarkGroupDirty(hg);
        GenerateAll();
        // And which drive set drives, as sets made or changed in pose mode
        // may leave it.
        SettleDriveSetsOutOfPoseMode(hg);
        return;
    }
    GoIntoPoseMode(hg);
}

// The values that the dimensions driving at S will be put at, from where they
// are; S moved to the nearest pose, if it's where one would be zero or
// negative, and can't be. And those given that are held at S, at their values
// there too, rather than where they are: as, from another motion set, those
// that moved in it, and so are where it left them, not where they're held.
static std::vector<ValueMove> MovesIntoPoseMode(Group *g,
                                                const std::vector<hConstraint> &held = {}) {
    hGroup hg = g->h;
    std::vector<ValueMove> moves;
    auto collect = [&](double s) {
        moves.clear();
        bool ok = true;
        for(Constraint &c : SK.constraint) {
            double to = 0;
            if(c.group != hg) continue;
            bool drives = WillDriveAt(c, g, s, &to);
            if(!drives) {
                int k = g->PoseSegment(s), bit = 1 << (k + 1);
                bool given = std::find(held.begin(), held.end(), c.h) != held.end();
                int n = g->PoseCount(), all = (1 << n) - 1;
                if(!given || n < 2 || !c.CanBePosed() || (c.poseTaught & all) != all ||
                   !(c.poseHeld & bit)) {
                    continue;
                }
            }
            if(!c.ValueCanBeNegative() && to <= LENGTH_EPS) {
                ok = false;
                continue;
            }
            // Only what drives now can be moved there by its value.
            if(c.reference) continue;
            moves.push_back({ c.h, CurrentValue(c), to });
        }
        return ok;
    };
    if(!collect(g->poseS)) {
        g->poseS = max(0.0, min(g->PoseCount() - 1.0, floor(g->poseS + 0.5)));
        collect(g->poseS);
    }
    return moves;
}

// Into pose mode, from out of it, as it is.
void SolveSpaceUI::GoIntoPoseMode(hGroup hg, const std::vector<hConstraint> &held) {
    Group *g = SK.GetGroup(hg);
    if(g->PoseCount() < 2) {
        g->poseMode = 1;
        MarkGroupDirty(hg);
        GenerateAll();
        return;
    }
    StepValues(hg, MovesIntoPoseMode(g, held));
    SK.GetGroup(hg)->poseMode = 1;
    MarkGroupDirty(hg);
    GenerateAll();
}

// Put the group at the pose at index as it was taught there, to be edited:
// where everything was then, held there by what drives the move to it, at its
// values. Only where the moves leave the group no freedom, where that only
// chooses between the ways it could be; not where it would take the place of
// where something has since been put by hand. False, with everything as it
// was, if it isn't kept, or there's freedom, or it can't be solved there.
static bool GoToPoseAsTaught(hGroup hg, int index) {
    Group *g = SK.GetGroup(hg);
    const Group::Config config = g->poseConfig[g->PoseRoot(index)];
    if(config.empty() || g->solved.dof != 0) return false;
    if(SS.poseWalk.group == hg) {
        for(int dof : SS.poseWalk.segmentDof) {
            if(dof > 0) return false;
        }
    }
    std::vector<double> saved;
    for(const Param &p : SK.param) saved.push_back(p.val);
    std::vector<std::pair<hConstraint, double>> valuesWere;
    Group::PutConfig(config, index);
    // The move whose drivers hold the pose being edited: the one to it, or
    // for the first, from it; references too, as a tip's position, which
    // hold it at what they're given, rather than what they measure.
    int to = (index == 0) ? 1 : index;
    for(Constraint &c : SK.constraint) {
        if(c.group != hg || !c.HasAllPoses()) continue;
        if(c.PoseStateIn(to) != Constraint::POSE_DRIVES) continue;
        valuesWere.push_back({ c.h, c.valA });
        c.valA = c.poseValue[index];
    }
    double sWas = g->poseS;
    g->poseBlendAt = 0;
    g->poseS = index;
    g->poseEditing = index + 1;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll();
    if(SK.GetGroup(hg)->IsSolvedOkay()) return true;
    g = SK.GetGroup(hg);
    g->poseEditing = 0;
    g->poseS = sWas;
    for(const auto &was : valuesWere) {
        if(Constraint *c = SK.constraint.FindByIdNoOops(was.first)) c->valA = was.second;
    }
    size_t i = 0;
    for(Param &p : SK.param) {
        if(i < saved.size()) p.val = saved[i];
        i++;
    }
    SS.MarkGroupDirty(hg);
    SS.GenerateAll();
    return false;
}

// Hold the group at the pose at index, to change it: its dimensions are then
// its own, as out of pose mode, to change, and drags turn its joints instead
// of moving S; and whatever is done is recorded in the pose. It starts as it
// was taught there, if that's kept, so that what it records is that pose,
// however the group got to where it is; or else from elsewhere, it goes
// there along the moves first, or with just the one pose, by its values. If
// it can't get there, it isn't edited, since what it would record wouldn't
// be that pose.
void SolveSpaceUI::EditPose(hGroup hg, int index, bool rememberForUndo) {
    Group *g = SK.GetGroup(hg);
    if(!g->poseMode || index < 0 || index >= g->PoseCount()) return;
    StopPosePlay();
    if(rememberForUndo) UndoRemember();
    if(g->PoseModeActive() && GoToPoseAsTaught(hg, index)) return;
    g = SK.GetGroup(hg);
    bool there;
    if(g->PoseModeActive()) {
        there = MovePoseTo(hg, index);
    } else {
        std::vector<ValueMove> moves;
        for(Constraint &c : SK.constraint) {
            if(c.group != hg || !c.CanBePosed() || !(c.poseTaught & (1 << index))) continue;
            if(c.ActsAsReference()) continue;
            moves.push_back({ c.h, CurrentValue(c), c.poseValue[index] });
        }
        there = StepValues(hg, moves);
    }
    if(!there) return;
    g = SK.GetGroup(hg);
    g->poseEditing = index + 1;
    g->poseS = index;
    MarkGroupDirty(hg);
    GenerateAll();
}

// Stop editing a pose, and move between the poses again, from it.
void SolveSpaceUI::StopPoseEdit(hGroup hg) {
    Group *g = SK.GetGroup(hg);
    if(g->poseEditing == 0) return;
    // The next pose, being shaped: taught, if it's changed since the last, and
    // then the moves, from it.
    if(g->poseEditing == Group::POSE_NEXT) {
        int n = g->PoseCount();
        if(g->PoseNext() && n > 0 && !AtPoseAsTaught(g, n - 1)) {
            StopPosePlay();
            UndoRemember();
            int driversOf = g->PoseModeActive() ? g->PoseDriversTo(g->poseS) : 0;
            TeachPoseAt(hg, n, 0, driversOf, /*finish=*/true);
            return;
        }
        g->poseEditing = 0;
        MarkGroupDirty(hg);
        GenerateAll();
        return;
    }
    FinishPoseShaping(hg, /*rememberForUndo=*/true);
    g = SK.GetGroup(hg);
    g->poseEditing = 0;
    MarkGroupDirty(hg);
    GenerateAll();
}

// A dimension added to the active group after its poses were taught has no
// value in them, so couldn't be chosen to drive a move. So it's measured in
// each pose, with the group moved there as it is, and taught those values,
// driving no move: held through them all at its own value, as it was added,
// or if it's a reference, free. Returns whether there were any.
bool SolveSpaceUI::LearnNewPoseDimensions() {
    if(poseWalk.hold || GW.pending.operation != GraphicsWindow::Pending::NONE) return false;
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    if(!g || !g->PoseModeActive() || !g->IsSolvedOkay()) return false;
    hGroup hg = g->h;
    const int n = g->PoseCount(), all = (1 << n) - 1;

    struct Fresh {
        hConstraint h;
        bool        reference;
        double      valA;
        std::vector<double> at;
    };
    std::vector<Fresh> fresh;
    for(Constraint &c : SK.constraint) {
        if(c.group != hg || !c.HasLabel() || c.type == Constraint::Type::COMMENT) continue;
        if(!c.CanBePosed() || (c.poseTaught & all) == all) continue;
        fresh.push_back({ c.h, c.reference != 0, c.valA, std::vector<double>(n, CurrentValue(c)) });
        // Measuring, while it's measured.
        c.reference = true;
    }
    if(fresh.empty()) return false;

    std::vector<double> saved;
    for(const Param &p : SK.param) saved.push_back(p.val);
    auto restore = [&]() {
        size_t i = 0;
        for(Param &p : SK.param) p.val = saved[i++];
    };
    const double s0 = g->poseS;
    const int editing = g->poseEditing;
    g->poseEditing = 0;
    // From the pose nearest to where the group is, outward, each from the last,
    // so that joint angles keep count of their turns.
    auto measureAt = [&](int k) {
        SK.GetGroup(hg)->poseS = k;
        SolveGroup(hg, /*andFindFree=*/false);
        if(!SK.GetGroup(hg)->IsSolvedOkay()) return;
        for(Fresh &f : fresh) {
            Constraint *c = SK.constraint.FindByIdNoOops(f.h);
            if(!c) continue;
            c->ModifyToSatisfy();
            f.at[k] = CurrentValue(*c);
        }
    };
    int nearest = max(0, min(n - 1, (int)floor(s0 + 0.5)));
    for(int k = nearest; k >= 0; k--) measureAt(k);
    restore();
    for(Fresh &f : fresh) SK.constraint.FindById(f.h)->valA = f.valA;
    for(int k = nearest + 1; k < n; k++) measureAt(k);
    restore();
    g = SK.GetGroup(hg);
    g->poseS = s0;
    g->poseEditing = editing;

    for(Fresh &f : fresh) {
        Constraint *c = SK.constraint.FindById(f.h);
        c->reference = f.reference;
        c->valA = f.valA;
        // What it was taught while a pose was edited, it keeps.
        for(int k = 0; k < n; k++) {
            if(!(c->poseTaught & (1 << k))) c->poseValue[k] = f.at[k];
        }
        c->poseTaught |= all;
        c->poseFree |= all;
        c->poseHeld = f.reference ? 0 : (all & ~1);
    }
    MarkGroupDirty(hg);
    return true;
}

// Each point of the group's rigid bodies in a workplane put where its body's
// frame puts it, as the solve places it: so that after the frames are guessed
// on from the last steps, which bends a body that turns a little out of its
// shape, the solve still places each body by its frame, rather than finding
// it out of shape and solving all its points, and then solving again.
void SolveSpaceUI::PutRigidPointsInShape(hGroup hg) {
    auto inPlane = [](hEntity he, hEntity wrkpl) -> Entity * {
        Entity *e = SK.entity.FindByIdNoOops(he);
        return (e && e->type == Entity::Type::POINT_IN_2D && e->workplane == wrkpl) ? e : NULL;
    };
    auto isBodyPoint = [](const Constraint &c) {
        return c.type == Constraint::Type::RIGID && c.ptA.v != 0 &&
               c.workplane != Entity::FREE_IN_3D;
    };
    // The points made one by being coincident, as the solve makes them, which
    // are put together: a body's point that's another's frame moves that
    // frame too. Only the group's own, not what an earlier group solved.
    std::map<uint32_t, uint32_t> parent;
    std::function<uint32_t(uint32_t)> root = [&](uint32_t v) {
        auto it = parent.find(v);
        if(it == parent.end() || it->second == v) return v;
        return it->second = root(it->second);
    };
    std::map<uint32_t, std::vector<Entity *>> together;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || c.type != Constraint::Type::POINTS_COINCIDENT) continue;
        Entity *a = SK.entity.FindByIdNoOops(c.ptA), *b = SK.entity.FindByIdNoOops(c.ptB);
        if(!a || !b || a->type != Entity::Type::POINT_IN_2D || a->type != b->type ||
           a->workplane != b->workplane) {
            continue;
        }
        parent[root(c.ptA.v)] = root(c.ptB.v);
    }
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        for(hEntity he : { c.ptA, c.ptB }) {
            Entity *e = SK.entity.FindByIdNoOops(he);
            if(!e || e->type != Entity::Type::POINT_IN_2D || e->group != hg) continue;
            std::vector<Entity *> &with = together[root(he.v)];
            if(std::find(with.begin(), with.end(), e) == with.end()) with.push_back(e);
        }
    }
    // Not a frame's own points, which the frames are guessed by.
    std::set<uint32_t> anchors;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && isBodyPoint(c)) {
            anchors.insert(root(c.ptB.v));
            anchors.insert(root(c.entityA.v));
        }
    }
    // Each point by the first body that places it; along a chain of bodies,
    // each frame on from where the body before put it.
    std::set<uint32_t> put;
    for(int pass = 0; pass < 4; pass++) {
        double moved = 0;
        put.clear();
        for(const Constraint &c : SK.constraint) {
            if(c.group != hg || !isBodyPoint(c) || c.ptA == c.entityA) continue;
            Entity *a = inPlane(c.ptB, c.workplane), *b = inPlane(c.entityA, c.workplane),
                   *p = inPlane(c.ptA, c.workplane);
            uint32_t at = root(c.ptA.v);
            if(!a || !b || !p || p->group != hg || anchors.count(at) || !put.insert(at).second) {
                continue;
            }
            double au = SK.GetParam(a->param[0])->val, av = SK.GetParam(a->param[1])->val,
                   ex = SK.GetParam(b->param[0])->val - au,
                   ey = SK.GetParam(b->param[1])->val - av, ee = ex * ex + ey * ey;
            if(!(ee > LENGTH_EPS * LENGTH_EPS)) continue;
            double k = c.rigid[Constraint::RIGID_SPAN] / ee, along = c.valA,
                   across = c.rigid[Constraint::RIGID_ACROSS],
                   u = au + (along * ex - across * ey) * k,
                   v = av + (along * ey + across * ex) * k;
            auto it = together.find(at);
            std::vector<Entity *> one = { p };
            for(Entity *e : (it != together.end()) ? it->second : one) {
                Param *pu = SK.GetParam(e->param[0]), *pv = SK.GetParam(e->param[1]);
                moved = max(moved, max(fabs(pu->val - u), fabs(pv->val - v)));
                pu->val = u;
                pv->val = v;
            }
        }
        if(moved < LENGTH_EPS) break;
    }
}

// Move the group to S = s, in steps small enough that no joint angle turns
// too far in one, and not so far as to ask a dimension that can't be negative
// to be. Returns false if it refused to, or failed to solve on the way.
bool SolveSpaceUI::MovePoseTo(hGroup hg, double s1) {
    Group *g = SK.GetGroup(hg);
    if(!g->PoseModeActive()) return false;
    // Which stops any pose being edited, from where the move then starts; and
    // being held where two moves are blended, from along the one there.
    g->poseEditing = 0;
    g->poseBlendAt = 0;
    double s0 = g->poseS;
    int n = g->PoseCount();

    // The poses passed on the way, where a joint angle may turn back.
    std::vector<double> through = { s0 };
    for(int i = 1; i < n - 1; i++) {
        if((i > s0 && i < s1) || (i < s0 && i > s1)) through.push_back(i);
    }
    if(s1 < s0) std::reverse(through.begin() + 1, through.end());
    through.push_back(s1);

    int steps = max(1, (int)ceil(fabs(s1 - s0) * g->PoseSteps() - 1e-9));
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        bool driving = (c.IsPosed() && c.DrivesAtPose(s1)) || c.JointLeader();
        if(!driving) continue;
        double to = c.ValueAtPose(s1);
        if(!c.ValueCanBeNegative() && to <= LENGTH_EPS) {
            Error(_("At S = %.3f, %s would be %s, but what it measures can't be zero or "
                    "negative.%s"),
                  s1, c.DescriptionString().c_str(), ValueString(c, to).c_str(),
                  HowToMakeSigned(c.h).c_str());
            return false;
        }
        if(c.IsJointAngle()) {
            double turn = 0;
            for(size_t i = 1; i < through.size(); i++) {
                turn += fabs(c.ValueAtPose(through[i]) - c.ValueAtPose(through[i - 1]));
            }
            steps = max(steps, (int)ceil(turn / MAX_JOINT_STEP));
        }
    }

    // S changing doesn't change the moves, so neither what the walk found.
    poseWalk.hold = true;
    bool ok = true;
    auto &solved = poseMoveSolved;
    auto values = [&]() {
        std::vector<double> v;
        v.reserve(SK.param.n);
        for(const Param &p : SK.param) v.push_back(p.val);
        return v;
    };
    for(int i = 1; i <= steps && ok; i++) {
        double s = (i == steps) ? s1 : s0 + (s1 - s0) * i / steps;
        // On from the last two steps, if it's just where the last left it,
        // and they're of the same move as this, and not too far apart.
        std::vector<double> now = values();
        size_t have = solved.s.size();
        if(solved.group == hg && have == 2 && solved.at[1] == now) {
            double before = solved.s[0], last = solved.s[1];
            double ratio = (last == before) ? 0 : (s - last) / (last - before);
            bool sameMove = true;
            for(int j = 1; j < n - 1; j++) {
                if(j > min(before, s) && j < max(before, s)) sameMove = false;
            }
            if(sameMove && ratio > 0 && ratio <= 2) {
                size_t j = 0;
                for(Param &p : SK.param) {
                    p.val += ratio * (solved.at[1][j] - solved.at[0][j]);
                    j++;
                }
                PutRigidPointsInShape(hg);
            }
        }
        SK.GetGroup(hg)->poseS = s;
        MarkGroupDirty(hg);
        GenerateAll();
        ok = SK.GetGroup(hg)->IsSolvedOkay();
        if(ok) {
            if(solved.group != hg || (have > 0 && solved.at.back() != now)) {
                solved.s.clear();
                solved.at.clear();
            }
            solved.group = hg;
            solved.s.push_back(s);
            solved.at.push_back(values());
            if(solved.s.size() > 2) {
                solved.s.erase(solved.s.begin());
                solved.at.erase(solved.at.begin());
            }
        } else {
            solved.s.clear();
            solved.at.clear();
        }
    }
    poseWalk.hold = false;
    return ok;
}

// A flip made in every pose, so that the moves go on in it: made at the pose
// being edited, or the one the group is at or nearest, as it was taught there;
// and then from there along the moves to each of the others in turn, both
// ways, each taught again as the moves arrive at it. So the joint angles that
// only measure count their turns on from there, as they would go, rather
// than at each pose by itself. It holds all along, unless a move goes
// through where the two ways meet, as an arm through straight, and so comes
// out as it was; which poses do, report says. False, with everything as it
// was, and why in report, if it can't be made, or the moves can't be solved
// on the way.
bool SolveSpaceUI::FlipInEveryPose(hGroup hg, const std::function<bool()> &flip,
                                   const std::function<int()> &side, std::string *report) {
    report->clear();
    Group *g = SK.GetGroup(hg);
    if(!g->PoseModeActive()) return false;
    StopPosePlay();
    int n = g->PoseCount();

    // All that it changes, to put back.
    std::vector<double> params;
    for(const Param &p : SK.param) params.push_back(p.val);
    std::vector<Constraint> dims;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg) dims.push_back(c);
    }
    std::vector<Group::Config> configs(g->poseConfig, g->poseConfig + Group::MAX_POSES);
    const double sWas = g->poseS;
    const int editingWas = g->poseEditing;
    auto putParams = [&]() {
        size_t i = 0;
        for(Param &p : SK.param) {
            if(i < params.size()) p.val = params[i];
            i++;
        }
    };
    auto putBack = [&]() {
        putParams();
        for(const Constraint &c : dims) {
            if(Constraint *d = SK.constraint.FindByIdNoOops(c.h)) *d = c;
        }
        Group *gb = SK.GetGroup(hg);
        for(int k = 0; k < Group::MAX_POSES; k++) gb->poseConfig[k] = configs[k];
        gb->poseS = sWas;
        gb->poseEditing = editingWas;
        poseWalk.hold = false;
        MarkGroupDirty(hg);
        GenerateAll();
    };

    // Which way it was at each pose, as taught there.
    std::vector<int> was(n, 0);
    for(int i = 0; i < n; i++) {
        const Group::Config &config = g->poseConfig[g->PoseRoot(i)];
        if(config.empty()) {
            putParams();
            *report = ssprintf(_("Pose %s isn't kept as it was taught yet, to flip it from; "
                                 "preview the paths between the poses once first."),
                               g->PoseTitle(i).c_str());
            return false;
        }
        Group::PutConfig(config, i);
        was[i] = side();
    }
    putParams();

    // There, as taught, as if to be edited; and flipped, and so taught again.
    int start = (g->PoseEditing() >= 0) ? g->PoseEditing()
                                        : max(0, min(n - 1, (int)floor(sWas + 0.5)));
    std::string title = g->PoseTitle(start);
    bool there = GoToPoseAsTaught(hg, start);
    if(!there && MovePoseTo(hg, start)) {
        g = SK.GetGroup(hg);
        g->poseEditing = start + 1;
        g->poseS = start;
        MarkGroupDirty(hg);
        GenerateAll();
        there = SK.GetGroup(hg)->IsSolvedOkay();
    }
    if(!there) {
        putBack();
        *report = ssprintf(_("The group couldn't be put at pose %s, to flip it there."),
                           title.c_str());
        return false;
    }
    if(!flip()) {
        putBack();
        *report = ssprintf(_("That flip can't be made at pose %s: it would mirror a rigid body, "
                             "or an arc."), title.c_str());
        return false;
    }
    poseWalk.hold = true;
    MarkGroupDirty(hg);
    GenerateAll();
    if(!SK.GetGroup(hg)->IsSolvedOkay() || side() != -was[start]) {
        putBack();
        *report = ssprintf(_("That flip doesn't solve at pose %s: something else holds it as "
                             "it is there."), title.c_str());
        return false;
    }

    // Then along the moves, each way, from there.
    std::vector<char> done(n, 0);
    for(int k : SK.GetGroup(hg)->PoseLinked(start)) done[k] = 1;
    std::vector<int> unflipped;
    auto along = [&](int dir) {
        Group *ga = SK.GetGroup(hg);
        Group::PutConfig(ga->poseConfig[ga->PoseRoot(start)], start);
        ga->poseEditing = 0;
        ga->poseS = start;
        for(int i = start + dir; i >= 0 && i < n; i += dir) {
            auto failed = [&]() {
                *report = ssprintf(_("The moves couldn't be solved on the way to pose %s, "
                                     "flipped; nothing was changed."),
                                   SK.GetGroup(hg)->PoseTitle(i).c_str());
                return false;
            };
            // At a pose, a joint angle counts its turns from what it was taught
            // there, which is as it was before the flip; so first just short of
            // it, and those that the move doesn't drive taught what they are
            // there, as they go on along it.
            if(!done[i]) {
                if(!MovePoseTo(hg, i - dir * 1e-6)) return failed();
                ga = SK.GetGroup(hg);
                for(Constraint &c : SK.constraint) {
                    if(c.group != hg || !c.IsJointAngle() || !c.JointAngleHasParam() ||
                       !c.HasAllPoses() || c.IsPoseDriver()) {
                        continue;
                    }
                    for(int k : ga->PoseLinked(i)) c.poseValue[k] = c.JointAngleValue();
                }
            }
            if(!MovePoseTo(hg, i)) return failed();
            poseWalk.hold = true;
            ga = SK.GetGroup(hg);
            if(done[i]) continue;
            for(int k : ga->PoseLinked(i)) done[k] = 1;
            RecordPose(hg, i, 0);
            if(side() != -was[i]) unflipped.push_back(i);
        }
        return true;
    };
    if(!along(+1) || !along(-1)) {
        std::string why = *report;
        putBack();
        *report = why;
        return false;
    }

    // And back where it was: at the pose it was editing, or along the moves.
    g = SK.GetGroup(hg);
    if(editingWas > 0) {
        Group::PutConfig(g->poseConfig[g->PoseRoot(editingWas - 1)], editingWas - 1);
        g->poseS = editingWas - 1;
        g->poseEditing = editingWas;
    } else {
        Group::PutConfig(g->poseConfig[g->PoseRoot(start)], start);
        g->poseS = start;
        if(fabs(sWas - start) > 1e-12) MovePoseTo(hg, sWas);
    }
    poseWalk.hold = false;
    ForgetPoseWalkCache();
    poseWalk.dirty = true;
    poseWalk.posesChanged = true;
    MarkGroupDirty(hg);
    GenerateAll();

    if(!unflipped.empty()) {
        std::string at;
        for(size_t i = 0; i < unflipped.size(); i++) {
            if(i > 0) at += (i + 1 == unflipped.size()) ? " and " : ", ";
            at += SK.GetGroup(hg)->PoseTitle(unflipped[i]);
        }
        *report = ssprintf(_("Flipped in every pose but %s, where the moves arrive as they "
                             "were: on the way there, they go through where the two ways "
                             "meet, as an arm through straight, and come out the way they "
                             "went in."), at.c_str());
    }
    return true;
}

// Hold the group where two moves are blended, by the joints there, as the
// next solve has it.
void SolveSpaceUI::HoldPoseBlended(hGroup hg, const PoseWhen &w, double t,
                                   const std::vector<std::pair<hConstraint, double>> &joints) {
    Group *g = SK.GetGroup(hg);
    g->poseBlendAt = w.next;
    g->poseBlendTime = t;
    g->poseBlendJoints = joints;
    g->poseS = w.s;
}

void SolveSpaceUI::StopPoseBlend(hGroup hg) {
    if(Group *g = SK.group.FindByIdNoOops(hg)) g->poseBlendAt = 0;
}

// Go to where the moves are at time t, as they're timed: along the move that
// it's in, or where two are blended, along the one that counts more there,
// which is near, and then held there by the joints.
bool SolveSpaceUI::MovePoseToTime(hGroup hg, double t) {
    Group *g = SK.GetGroup(hg);
    if(!g->PoseModeActive() || !PoseTimingReady(hg)) return false;
    PoseWhen w = PoseWhenAt(hg, t);
    if(!MovePoseTo(hg, w.s)) return false;
    std::vector<std::pair<hConstraint, double>> joints;
    if(w.next < 0 || !PoseBlendedJoints(hg, w, &joints)) return true;
    HoldPoseBlended(hg, w, t, joints);
    poseWalk.hold = true;
    MarkGroupDirty(hg);
    GenerateAll();
    poseWalk.hold = false;
    return SK.GetGroup(hg)->IsSolvedOkay();
}

// Step S to the next of the steps in the moves, either way. Where two moves
// are blended, as they're played, through the blend, at the time S is at the
// step: not those steps that S isn't at any time, of the move that counts
// less there, which playing never goes to.
void SolveSpaceUI::StepPose(hGroup hg, int direction) {
    Group *g = SK.GetGroup(hg);
    if(!g->PoseModeActive()) return;
    int steps = g->PoseSteps();
    double k = g->poseS * steps;
    double next = (direction > 0) ? floor(k + 1e-6) + 1 : ceil(k - 1e-6) - 1;
    UndoRemember();
    // Beyond the poses, where nothing's blended, as S is.
    double last = (g->PoseCount() - 1) * steps;
    bool blended = false;
    for(int at = 1; at < g->PoseCount() - 1; at++) blended = blended || g->poseBlend[at] > 0;
    if(!blended || k < -1e-6 || k > last + 1e-6 || next < 0 || next > last ||
       !PoseTimingReady(hg)) {
        MovePoseTo(hg, next / steps);
        return;
    }
    double now = PoseTimeNow(hg), t = PoseTimeAtS(hg, next / steps);
    while((direction > 0) ? (t <= now + 1e-9 && next < last) : (t >= now - 1e-9 && next > 0)) {
        next += direction;
        t = PoseTimeAtS(hg, next / steps);
    }
    if(PoseWhenAt(hg, t).next < 0) {
        MovePoseTo(hg, next / steps);
    } else {
        MovePoseToTime(hg, t);
    }
}

// Play the moves in time, as they're timed, towards the first or the last
// pose, at the speed chosen; or stop playing them. Each frame goes to where S
// is at the time played to, however long the last one took, so that a sketch
// slow to solve skips frames, rather than falling behind.
void SolveSpaceUI::TogglePosePlay(hGroup hg) {
    if(posePlay.playing) {
        StopPosePlay();
        return;
    }
    Group *g = SK.GetGroup(hg);
    if(!g->PoseModeActive()) {
        // In pose mode with fewer than two poses, which the poses say.
        if(!g->poseMode) Error(_("Turn on pose mode to play the moves between the poses."));
        return;
    }
    if(!PoseTimingReady(hg)) return;

    double last = g->PoseCount() - 1;
    UndoRemember();
    posePlay.playing = true;
    posePlay.group = hg;
    if(g->poseS >= last - 1e-6) {
        posePlay.direction = -1;
    } else if(g->poseS <= 1e-6 || posePlay.direction == 0) {
        posePlay.direction = 1;
    }
    posePlay.time = PoseTimeNow(hg);
    posePlay.lastMillis = GetMilliseconds();
    if(!posePlay.timer) posePlay.timer = Platform::CreateTimer();
    posePlay.timer->onTimeout = [this] {
        if(!posePlay.playing) return;
        Group *g = SK.group.FindByIdNoOops(posePlay.group);
        // Stop for anything else, like a drag.
        if(!g || !g->PoseModeActive() ||
           GW.pending.operation != GraphicsWindow::Pending::NONE ||
           !PoseTimingReady(posePlay.group)) {
            StopPosePlay();
            return;
        }
        int64_t now = GetMilliseconds();
        double speed = (posePlay.speed > 0) ? posePlay.speed : 1;
        posePlay.time += posePlay.direction * speed * (now - posePlay.lastMillis) / 1000.0;
        posePlay.lastMillis = now;
        double total = PoseTimelineLength(posePlay.group);
        bool atEnd = false;
        if(posePlay.time >= total) {
            posePlay.time = total;
            atEnd = true;
        } else if(posePlay.time <= 0) {
            posePlay.time = 0;
            atEnd = true;
        }
        // With the Jacobian found as the equations are evaluated, as the walk
        // finds it, rather than each derivative written out, which is most of
        // a solve; the same, but sooner.
        // And each rigid body solved for as its frame, its points placed by it.
        const bool byAD = sys.jacobianByAD, byRigid = sys.placeByRigid;
        sys.jacobianByAD = true;
        sys.placeByRigid = poseWalk.byRigid;
        bool moved = MovePoseToTime(posePlay.group, posePlay.time);
        sys.jacobianByAD = byAD;
        sys.placeByRigid = byRigid;
        // Which made everything again just now, as it was asked to; not again
        // after, which would only draw the sketch again, as it is.
        scheduledGenerateAll = false;
        if(!moved) {
            StopPosePlay();
            Error(_("Stopped playing at S = %.3f, where the sketch can't be solved."),
                  SK.GetGroup(posePlay.group)->poseS);
            return;
        }
        if(atEnd) {
            if(posePlay.loop) {
                posePlay.direction = -posePlay.direction;
            } else {
                StopPosePlay();
                return;
            }
        }
        ScheduleShowTW();
        // And the next once this one's drawn, at the timer's next tick, not
        // 15 ms on, which may be the tick after.
        posePlay.timer->RunAfterNextFrame();
    };
    posePlay.timer->RunAfterNextFrame();
    ScheduleShowTW();
}

void SolveSpaceUI::StopPosePlay() {
    posePlay.playing = false;
    ScheduleShowTW();
}

// A step either way, as the motion window's arrows, or the menu, take.
bool Act::StepPose(hGroup hg, int direction) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    if(!g->PoseModeActive()) {
        Error(_("Teach the active group two poses or more, and turn on pose mode, to move "
                "between them."));
        return false;
    }
    SS.StepPose(hg, direction);
    return true;
}

// Playing the moves, as above, or not; whatever was playing stopped first.
// Saying why not, if they can't be.
bool Act::PlayPoses(hGroup hg, bool play) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    if(SS.posePlay.playing) {
        if(play && SS.posePlay.group == hg) return true;
        SS.StopPosePlay();
    }
    if(!play) return true;
    // Out of pose mode, which playing says.
    if(g->poseMode && !g->PoseModeActive()) {
        Error(_("Teach the active group two poses or more, and turn on pose mode, to move "
                "between them."));
        return false;
    }
    if(g->poseMode && hg != SS.GW.activeGroup) {
        Error(_("%s isn't the active group, whose moves are played; activate it first."),
              g->DescriptionString().c_str());
        return false;
    }
    SS.TogglePosePlay(hg);
    if(!SS.posePlay.playing && SK.GetGroup(hg)->PoseModeActive()) {
        Error(_("The moves aren't walked and timed yet, to be played as they're timed; play "
                "them once they are."));
    }
    return SS.posePlay.playing;
}

// Choose what a dimension does in the move that its group is in, or the move
// to the pose being edited: drive it, be held through it, or be free.
void SolveSpaceUI::SetPoseState(hConstraint hc, int state) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanChoosePoseDriver() || c->PoseStateInChosenMove() == state) return;
    Group *g = SK.GetGroup(c->group);
    int bit = 1 << c->PoseDriversTo();
    UndoRemember();
    c->poseFree &= ~bit;
    c->poseHeld &= ~bit;
    if(state != Constraint::POSE_DRIVES) c->poseFree |= bit;
    if(state == Constraint::POSE_HELD) c->poseHeld |= bit;
    c->poseFree |= 1;
    g->dofCheckOk = false;
    MarkGroupDirty(c->group);
    GenerateAll();
}

// Choose whether a dimension's value at the pose at index is part of what
// that pose is; or for a pose linked to another, the other. As it would be
// by default, the default again, which follows what drives the move.
void SolveSpaceUI::SetPoseDefines(hConstraint hc, int index, bool defines) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->HasAllPoses() || c->designVar) return;
    Group *g = SK.GetGroup(c->group);
    if(index < 0 || index >= g->PoseCount() || c->DefinesPose(index) == defines) return;
    UndoRemember();
    c = SK.GetConstraint(hc);
    int bit = 1 << g->PoseRoot(index);
    c->poseDefinesOn &= ~bit;
    c->poseDefinesOff &= ~bit;
    if(defines != c->DefinesPoseByDefault(index)) {
        if(defines) {
            c->poseDefinesOn |= bit;
        } else {
            c->poseDefinesOff |= bit;
        }
    }
    MarkGroupDirty(c->group);
    poseWalk.dirty = true;
    GenerateAll();
}

// Choose whether a prod may change a dimension's value at the pose at index;
// or for a pose linked to another, the other. As it would be with nothing
// chosen, the default again, as the pose's lock has it. Not at a pose chosen
// to be locked, where everything's hard. That changes nothing until a prod is
// dragged, so there's nothing to solve again.
void SolveSpaceUI::SetPoseSoft(hConstraint hc, int index, bool soft) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanBeSoftAtPose(index)) return;
    if(soft && c->LockedAgainstProds()) {
        Message(_("%s is locked against drags, and so against prods too: it's hard at "
                  "every pose. Unlock it to make it soft."), c->Name().c_str());
        return;
    }
    Group *g = SK.GetGroup(c->group);
    if(g->PoseLockChosen(index) == 1) {
        Message(_("Pose %s is locked: a prod changes nothing at it, and everything there is "
                  "hard. Unlock it, in the list of poses, to make what's there soft or hard."),
                g->PoseTitle(index).c_str());
        return;
    }
    if(c->SoftAtPose(index) == soft) return;
    UndoRemember();
    c = SK.GetConstraint(hc);
    int bit = 1 << SK.GetGroup(c->group)->PoseRoot(index);
    c->poseSoftOn &= ~bit;
    c->poseSoftOff &= ~bit;
    if(soft != c->SoftAtPoseUnchosen(index)) {
        if(soft) {
            c->poseSoftOn |= bit;
        } else {
            c->poseSoftOff |= bit;
        }
    }
    ScheduleShowTW();
}

// Choose whether a pose is locked, so that a prod changes nothing at it; or
// for a pose linked to another, the first of them, which all of them are as.
// As it would be by default, the default again, which follows which poses
// are the first and last. Nothing to solve again, as for soft and hard.
void SolveSpaceUI::SetPoseLocked(hGroup hg, int index, bool locked) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || index < 0 || index >= g->PoseCount() || g->PoseLocked(index) == locked) return;
    UndoRemember();
    g = SK.GetGroup(hg);
    int bit = 1 << g->PoseRoot(index);
    g->poseLockOn &= ~bit;
    g->poseLockOff &= ~bit;
    if(locked != g->PoseLockedByDefault(index)) {
        if(locked) {
            g->poseLockOn |= bit;
        } else {
            g->poseLockOff |= bit;
        }
    }
    ScheduleShowTW();
}

// Make an overlap rule a prod, or not.
void SolveSpaceUI::SetReshapesPoses(hConstraint hc, bool reshapes) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->IsOverlapRule() || (c->reshapesPoses != 0) == reshapes) return;
    UndoRemember();
    SK.GetConstraint(hc)->reshapesPoses = reshapes ? 1 : 0;
    ScheduleShowTW();
}

// Of those that can be posed, so that a drag shapes a pose by the rest. That
// changes nothing until a drag does, so there's nothing to solve again.
bool SolveSpaceUI::LockAgainstShaping(const std::vector<hConstraint> &hcs, bool locked) {
    std::vector<hConstraint> which;
    for(hConstraint hc : hcs) {
        Constraint *c = SK.constraint.FindByIdNoOops(hc);
        if(c && c->CanBeLockedWhileShaping() && (c->poseLocked != 0) != locked) which.push_back(hc);
    }
    if(which.empty()) return false;
    UndoRemember();
    for(hConstraint hc : which) SK.GetConstraint(hc)->poseLocked = locked ? 1 : 0;
    unsaved = true;
    GW.Invalidate();
    ScheduleShowTW();
    return true;
}

int SolveSpaceUI::PoseDefiners(hGroup hg, int index) {
    int count = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && c.DefinesPose(index)) count++;
    }
    return count;
}

bool SolveSpaceUI::PoseMovesArriveAsDefined(hGroup hg, std::string *why) {
    why->clear();
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || !g->PoseModeActive() || hg != GW.activeGroup) return true;
    if(poseWalk.group != hg || poseWalk.dirty || poseWalk.inProgress) {
        poseWalk.dirty = true;
        UpdatePoseWalk();
    }
    g = SK.GetGroup(hg);
    if(poseWalk.group != hg) return true;
    for(int i = 0; i < g->PoseCount(); i++) {
        if(i < (int)poseWalk.mismatch.size() && poseWalk.mismatch[i]) {
            *why += ssprintf("\n    at %s, the move there arrives otherwise than the next leaves",
                             g->PoseTitle(i).c_str());
        }
        if(i < (int)poseWalk.assembledOtherwise.size() && poseWalk.assembledOtherwise[i]) {
            *why += ssprintf("\n    at %s, the moves arrive put together otherwise than it's "
                             "taught, as a linkage crossed", g->PoseTitle(i).c_str());
        }
        if(i >= (int)poseWalk.offDefined.size()) continue;
        for(const PoseOffDefinition &off : poseWalk.offDefined[i]) {
            Constraint *c = SK.constraint.FindByIdNoOops(off.h);
            if(!c) continue;
            *why += ssprintf("\n    at %s, %s arrives at %s, where it's taught %s",
                             g->PoseTitle(i).c_str(), c->Name().c_str(),
                             ValueString(*c, off.arrived).c_str(),
                             ValueString(*c, off.defined).c_str());
        }
    }
    return why->empty();
}

// The dimensions that change between the poses.
int SolveSpaceUI::PoseDimensionsThatDiffer(hGroup hg) {
    Group *g = SK.GetGroup(hg);
    int n = g->PoseCount(), all = (1 << n) - 1, count = 0;
    if(n < 2) return 0;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !c.CanBePosed() || (c.poseTaught & all) != all) continue;
        for(int i = 1; i < n; i++) {
            if(fabs(c.poseValue[i] - c.poseValue[0]) > 1e-9 * max(1.0, fabs(c.poseValue[0]))) {
                count++;
                break;
            }
        }
    }
    return count;
}

// How many of those drive the move to the pose at index.
int SolveSpaceUI::PoseDrivers(hGroup hg, int to) {
    Group *g = SK.GetGroup(hg);
    int n = g->PoseCount(), all = (1 << n) - 1, count = 0;
    if(n < 2) return 0;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !c.CanBePosed() || (c.poseTaught & all) != all) continue;
        if(!(c.poseFree & (1 << to))) count++;
    }
    return count;
}

void SolveSpaceUI::ClearPosePreview() {
    GW.previewDirty = true;
    posePreview.group = {};
    posePreview.points.clear();
    posePreview.paths.clear();
    posePreview.flags.clear();
    posePreview.frames.clear();
    posePreview.curvePieces.clear();
    posePreview.curves.clear();
    posePreview.blendPaths.clear();
    poseWalk.dirty = true;
}

// Preview the group as it moves between its poses: faintly, the lines and
// curves that move, at each step; and the paths of the selected points, and
// of the ends of the selected lines and arcs, if any. Or stop.
void SolveSpaceUI::TogglePosePreview(hGroup hg) {
    if(posePreview.group == hg) {
        Act::PreviewPaths(hg, /*on=*/false, {});
        return;
    }
    GW.GroupSelection();
    std::vector<hEntity> of = GW.gs.point;
    of.insert(of.end(), GW.gs.entity.begin(), GW.gs.entity.end());
    if(Act::PreviewPaths(hg, /*on=*/true, of)) GW.ClearSelection();
}

// The preview, as above, of the points given, and of the ends of the lines
// and arcs, and the middles of the circles, given; or none. Kept with the
// group, and saved, as its paths drawn, in the motion set it's in, if they
// weren't drawn already; and the preview begun if it's the active group's,
// or else drawn as a ghost, as the groups before the active one are.
bool Act::PreviewPaths(hGroup hg, bool on, const std::vector<hEntity> &of) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    if(!on) return Act::SetGroupPaths(hg, Group::PATHS_NONE);
    if(!g->PoseModeActive()) {
        if(!g->poseMode) Error(_("Turn on pose mode to preview the paths between the poses."));
        return false;
    }

    std::vector<hEntity> points;
    auto add = [&](hEntity he) {
        if(std::find(points.begin(), points.end(), he) == points.end()) points.push_back(he);
    };
    for(hEntity he : of) {
        Entity *e = SK.GetEntity(he);
        switch(e->type) {
            case Entity::Type::LINE_SEGMENT:  add(e->point[0]); add(e->point[1]); break;
            case Entity::Type::ARC_OF_CIRCLE: add(e->point[1]); add(e->point[2]); break;
            case Entity::Type::CIRCLE:        add(e->point[0]); break;
            default: if(e->IsPoint()) add(he); break;
        }
    }
    if(g->pathsShown == Group::PATHS_NONE) SS.SetGroupPathsShown(hg, Group::PATHS_OWN_SET);
    if(hg == SS.GW.activeGroup) SS.StartPosePreview(hg, points);
    SS.ScheduleGroupPaths();
    SS.ScheduleShowTW();
    SS.GW.Invalidate();
    return true;
}

void SolveSpaceUI::StartPosePreview(hGroup hg, const std::vector<hEntity> &points) {
    ClearPosePreview();
    posePreview.group = hg;
    posePreview.points = points;
    poseWalk.dirty = true;
    UpdatePoseWalk();
    GW.Invalidate();
}

bool SolveSpaceUI::Dragging() {
    switch(SS.GW.pending.operation) {
        case GraphicsWindow::Pending::DRAGGING_POINTS:
        case GraphicsWindow::Pending::DRAGGING_NEW_POINT:
        case GraphicsWindow::Pending::DRAGGING_NEW_LINE_POINT:
        case GraphicsWindow::Pending::DRAGGING_NEW_CUBIC_POINT:
        case GraphicsWindow::Pending::DRAGGING_NEW_ARC_POINT:
        case GraphicsWindow::Pending::DRAGGING_RADIUS:
        case GraphicsWindow::Pending::DRAGGING_NORMAL:
        case GraphicsWindow::Pending::DRAGGING_NEW_RADIUS:
            return true;
        default:
            return false;
    }
}

// Whether the group, where it is now, isn't as walking the moves found it at
// this S: any of its points, or the dimensions whose motion is followed. As
// when something is dragged that moves more than S does, like a point that
// only a free line is measured from, which changes the moves, and not only
// where the group is along them. Between the walk's steps, where it's found
// as along a line between them, by as much as it bends there, or more.
bool SolveSpaceUI::PoseWalkOutOfDate() {
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    const auto &tm = poseTiming;
    if(!g || !g->PoseModeActive() || tm.group != g->h || tm.steps < 1) return false;
    int n = g->PoseCount(), steps = tm.steps, last = (n - 1) * steps;
    double u = g->poseS * steps;
    if(u < 0 || u > last) return false;
    int a = max(0, min(last - 1, (int)floor(u)));
    double f = u - a;
    auto differs = [&](double now, const std::vector<double> &y, int at) {
        if(at < 0 || at + 1 >= (int)y.size() || !std::isfinite(y[at]) ||
           !std::isfinite(y[at + 1])) {
            return false;
        }
        double bend = 0;
        if(at >= 1 && std::isfinite(y[at - 1])) bend = fabs(y[at + 1] - 2 * y[at] + y[at - 1]);
        if(at + 2 < (int)y.size() && std::isfinite(y[at + 2])) {
            bend = max(bend, fabs(y[at + 2] - 2 * y[at + 1] + y[at]));
        }
        double expect = y[at] + f * (y[at + 1] - y[at]);
        return fabs(now - expect) > bend + 1e-6 * (1 + fabs(expect));
    };
    auto moved = [&](Vector now, const std::vector<Vector> &y, int at) {
        for(int axis = 0; axis < 3; axis++) {
            std::vector<double> c;
            for(int j = at - 1; j <= at + 2; j++) {
                c.push_back((j >= 0 && j < (int)y.size()) ? y[j].Element(axis) : NAN);
            }
            // Just the four around it, from the one before.
            if(differs(now.Element(axis), c, 1)) return true;
        }
        return false;
    };
    for(size_t i = 0; i < tm.dims.size() && i < tm.values.size(); i++) {
        Constraint *c = SK.constraint.FindByIdNoOops(tm.dims[i]);
        if(c && differs(c->MeasuredValue(), tm.values[i], a)) return true;
    }
    if(poseWalk.group != g->h) return false;
    for(size_t i = 0; i < poseWalk.points.size() && i < poseWalk.pointsAt.size(); i++) {
        Entity *e = SK.entity.FindByIdNoOops(poseWalk.points[i]);
        if(e && moved(e->PointGetNum(), poseWalk.pointsAt[i], a)) return true;
    }
    return false;
}

// The time a walk is given at once, with a window to draw in; the rest is put
// off to after the sketch is drawn again, as much each time, so that neither a
// drag nor what's just been changed waits long for it.
int64_t SolveSpaceUI::PoseWalkSlice() {
    const int64_t SLICE = 12;
    if(poseWalk.sliceMs > 0) return poseWalk.sliceMs;
    return GW.window ? SLICE : 0;
}

// Walk the active group along its moves again, if anything but S has changed
// them. While dragging, only if the poses have, as in shaping one by dragging
// it, or anything else has changed the moves, as when dragging a point that
// what's followed is measured from; not when just moving along the moves,
// which doesn't change them. Then all of the moves, so that what that does to
// all of them shows as it's done, but no more often than leaves the drag as
// much time again, with where it stops walked after. And without what's
// dragged pulling at the group at each step of the walk, with the drag as it
// was after. Then show what it found.
void SolveSpaceUI::UpdatePoseWalk(int64_t budget) {
    if(!poseWalk.dirty || poseWalk.hold) return;
    // A walk put off part way goes on as soon as it can.
    bool goingOn = poseWalk.inProgress && budget > 0;
    if(Dragging() && !goingOn) {
        if(!poseWalk.posesChanged && !PoseWalkOutOfDate()) return;
        int64_t now = GetMilliseconds();
        if(now < poseWalk.nextWalk) {
            if(!poseWalk.timer) {
                poseWalk.timer = Platform::CreateTimer();
                poseWalk.timer->onTimeout = [this] {
                    UpdatePoseWalk(PoseWalkSlice());
                    GW.Invalidate();
                };
            }
            poseWalk.timer->RunAfter((unsigned)(poseWalk.nextWalk - now));
            return;
        }
    }
    int64_t started = GetMilliseconds();
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    bool editDrag = g && g->poseEditDrag, sFree = g && g->poseSFree;
    poseWalk.walking = true;
    sys.jacobianByAD = poseWalk.byAD;
    sys.placeByRigid = poseWalk.byRigid;
    sys.findConditioning = (poseWalk.singularBelow > 0);
    WalkPoseMoves(budget, /*own=*/true);
    sys.findConditioning = false;
    sys.jacobianByAD = false;
    sys.placeByRigid = false;
    poseWalk.walking = false;
    // What it solved last is freed with the rest, and not to be solved again.
    sys.canSolveAgain = false;
    poseWalk.posesChanged = false;
    if((g = SK.group.FindByIdNoOops(GW.activeGroup)) != NULL) {
        g->poseEditDrag = editDrag;
        g->poseSFree = sFree;
    }
    int64_t now = GetMilliseconds();
    poseWalk.nextWalk = now + (now - started);
    poseWalk.took = now - started;
    // Till it's done, what the last walk found is what there is.
    poseWalk.deferred = poseWalk.inProgress;
    // Walked again, as after a change, the gap between sweeps, if found, may
    // not be as it was.
    if(!poseWalk.inProgress && sweepGap.found && sweepGap.group == GW.activeGroup) {
        sweepGap.stale = true;
    }
    // The group put where its moves have it at S, if it isn't, as after it
    // got there some other way, or another motion set was the group's; which
    // changes nothing that was found.
    if(!poseWalk.inProgress && !poseWalk.canonical.empty() &&
       poseWalk.group == GW.activeGroup) {
        bool differs = false;
        for(const auto &kept : poseWalk.canonical) {
            const Param *p = SK.param.FindByIdNoOops(hParam{ kept.first });
            if(p && fabs(p->val - kept.second) > 1e-7 * max(1.0, fabs(kept.second))) {
                differs = true;
                break;
            }
        }
        if(differs) {
            Group::PutConfig(poseWalk.canonical);
            bool held = poseWalk.hold;
            poseWalk.hold = true;
            MarkGroupDirty(poseWalk.group);
            GenerateAll();
            poseWalk.hold = held;
        }
    }
    // And the paths of the group's other motion sets, and of the groups
    // before it, if drawn, which the same change may have changed.
    if(!poseWalk.inProgress) ScheduleGroupPaths();
    if(poseWalk.dirty && budget > 0) {
        if(!poseWalk.slice) {
            poseWalk.slice = Platform::CreateTimer();
            poseWalk.slice->onTimeout = [this] {
                UpdatePoseWalk(PoseWalkSlice());
                GW.Invalidate();
            };
        }
        poseWalk.slice->RunAfterNextFrame();
    }
    if(!poseWalk.inProgress) ScheduleShowTW();
}

// As UpdatePoseWalk, but with a window to draw in, only for so long at once,
// and the rest after the sketch has been drawn again: so that what's changed,
// like a circle drawn and snapped to an image, shows at once, and its paths
// after; and a drag goes on as the moves are walked.
void SolveSpaceUI::UpdatePoseWalkAfterDrawing() {
    UpdatePoseWalk(PoseWalkSlice());
}

// Walk the active group along all of its moves: solve it at each step of S
// from the first pose to the last, and beyond them to S if it's outside, each
// step starting from the last, as the moves would be made, outward from
// where S is now. That finds, for each move, its degrees of freedom and
// whether it can be solved; for each pose between two moves, whether the
// group is the same arriving by one as leaving by the other, which it may not
// be if the dimensions driving one could leave it in either of two
// arrangements, like an arm with its elbow up or down; and the paths of the
// points previewed. Then put everything back as it was.
// What the last walk found at each step, kept to be used again for the moves
// that nothing has changed: while a pose is edited, everything but the moves
// into and out of it, since only its values change as it's shaped. Kept with
// all that it was found from, but those values, to tell if anything else has
// changed, when it's all found again.
namespace {
typedef std::vector<std::pair<Vector, Vector>> WalkPieces;
struct WalkCache {
    bool                                    valid = false;
    // Just how the walk is made up, of what, without any values.
    std::vector<double>                     shape;
    // All that each step was found from, but the values of the poses being
    // edited; and those: each as one of those kept, or -1 for a step not
    // found, of a walk put off part way. Going on with a walk while dragging,
    // steps found before are used whatever has changed, and so are found
    // from different values; each found again, after, as it is.
    std::vector<std::vector<double>>        prints, editeds;
    std::vector<int>                        printAt, editedAt;
    // Which of the lines and curves moved, and so are drawn at each step.
    std::vector<char>                       curveMoves;
    // And which solve each step is of, a number of its own for each; and
    // which were solved while only some steps were, as while dragging, from
    // further back than the step before.
    std::vector<uint64_t>                   solveAt;
    std::vector<char>                       coarseAt;
    std::vector<int>                        flags;
    std::vector<std::vector<Vector>>        paths;
    std::vector<std::vector<WalkPieces>>    curveAt;
    std::vector<std::vector<double>>        capturedAt;
    std::vector<std::vector<Vector>>        capturedPointsAt, pointsAt;
    std::vector<int>                        segmentDof, segmentSolved, mismatch;
    std::vector<std::vector<SolveSpaceUI::PoseOffDefinition>> offDefined;
    std::vector<std::vector<hConstraint>>   pastLimits;
    std::vector<std::vector<std::pair<hConstraint, int>>> brokenParts;
    std::vector<std::vector<double>>        params;
    std::vector<double>                     conditionAt;
    std::vector<std::pair<hConstraint, int>>    nearOf;
    double                                      nearBand = 0;
    std::vector<std::vector<SolveSpaceUI::ObstacleNearAt>> nearAt;
    // And whether what defines each pose is enough, and agrees, and where
    // it puts the group together otherwise, as found from the poses as they
    // were taught, which are kept with it.
    std::vector<double>                     definedFrom;
    std::vector<int>                        definedFree;
    std::vector<char>                       definedAgree, assembledOtherwise;
    // Whether it's all of a walk, every step of it found as it then was, and
    // nothing put off: as it settles, once nothing more is changing.
    bool                                    settled = false;
};
WalkCache walkCache;
// And the last few such walks before it, each with the blends solved then, to
// be used again if the moves are put back as they were for one, as by an undo.
struct WalkKept {
    WalkCache                                   cache;
    std::vector<SolveSpaceUI::PoseBlendSolved>  blends;
};
std::vector<WalkKept> walksKept;
const size_t WALKS_KEPT = 3;
// Each solve at a step of a walk, numbered, never again the same.
uint64_t walkSolves = 0;
}

// The moves into and out of the pose, and beyond the first or last pose, where
// that goes on from one of them.
bool SolveSpaceUI::PoseSampleEdited(size_t j) {
    Group *g = SK.group.FindByIdNoOops(posePreview.group);
    if(!g || posePreview.steps <= 0) return false;
    int P = g->PoseEditing(), n = g->PoseCount(), steps = posePreview.steps;
    if(P < 0) return false;
    // Of those linked with it too, the same position.
    std::vector<int> edited = g->PoseLinked(P);
    auto isEdited = [&](int i) {
        return std::find(edited.begin(), edited.end(), i) != edited.end();
    };
    auto moveEdited = [&](int m) { return isEdited(m) || isEdited(m + 1); };
    int k = (int)j + posePreview.firstStep, lastK = (n - 1) * steps;
    if(k <= 0) return moveEdited(0);
    if(k >= lastK) return moveEdited(n - 2);
    if(k % steps == 0) return moveEdited(k / steps - 1) || moveEdited(k / steps);
    return moveEdited((k - 1) / steps);
}

// Of what's found at each step from the first pose, those at steps skipped, as
// between the nearest either side that weren't.
static double Between(double a, double b, double t) { return a + (b - a) * t; }
static Vector Between(Vector a, Vector b, double t) { return a.Plus(b.Minus(a).ScaledBy(t)); }
template<typename T>
static void FillSkippedSteps(std::vector<T> *at, const std::vector<char> &skipped, int kmin) {
    auto isSkipped = [&](int k) {
        int j = k - kmin;
        return j >= 0 && j < (int)skipped.size() && skipped[j];
    };
    int last = -1;
    for(int k = 0; k < (int)at->size(); k++) {
        if(isSkipped(k)) continue;
        for(int m = last + 1; last >= 0 && m < k; m++) {
            (*at)[m] = Between((*at)[last], (*at)[k], (double)(m - last) / (k - last));
        }
        last = k;
    }
}

void SolveSpaceUI::ForgetPoseWalkCache() {
    walkCache = {};
    walksKept.clear();
    poseBlendsSolved.clear();
    poseBlendsSlowed = {};
}

// Nothing of what was found walking another sketch's moves, as a sketch is
// opened or made: as which of its poses are put together otherwise.
void SolveSpaceUI::ForgetPoseWalk() {
    ForgetPoseWalkCache();
    poseTiming = {};
    poseWalk.group = {};
    poseWalk.mismatch.clear();
    poseWalk.offDefined.clear();
    poseWalk.definedFree.clear();
    poseWalk.definedAgree.clear();
    poseWalk.assembledOtherwise.clear();
    poseWalk.inProgress = false;
    poseWalk.deferred = false;
    poseWalk.dirty = true;
}

void SolveSpaceUI::WalkPoseMoves(int64_t budget, bool own) {
    // Whatever it finds, the preview is drawn again from; but not if it's put
    // off part way, which leaves it as it is.
    bool wasDirty = GW.previewDirty;
    GW.previewDirty = true;
    // What's shown, kept showing if the walk is put off part way, till it's
    // done.
    int64_t started = GetMilliseconds();
    bool goingOn = poseWalk.inProgress;
    poseWalk.inProgress = false;
    // Taken rather than copied, as large as it is, to be found again.
    auto shownPreview = std::move(posePreview);
    posePreview.group = shownPreview.group;
    posePreview.points = shownPreview.points;
    posePreview.firstStep = shownPreview.firstStep;
    posePreview.steps = shownPreview.steps;
    hGroup shownGroup = poseWalk.group;
    std::vector<int> shownDof = poseWalk.segmentDof, shownSolved = poseWalk.segmentSolved,
                     shownMismatch = poseWalk.mismatch;
    std::vector<std::vector<hConstraint>> shownPastLimits = poseWalk.pastLimits;
    std::vector<std::vector<std::pair<hConstraint, int>>> shownBrokenParts = poseWalk.brokenParts;
    std::vector<std::vector<PoseOffDefinition>> shownOffDefined = poseWalk.offDefined;
    std::vector<hEntity> shownPoints = poseWalk.points;
    std::vector<std::vector<Vector>> shownPointsAt = std::move(poseWalk.pointsAt);
    std::vector<std::pair<hConstraint, int>> shownNearOf = poseWalk.nearOf;
    std::vector<std::vector<ObstacleNearAt>> shownNearAt;
    double shownNearBand = poseWalk.nearBand;
    if(own) shownNearAt = std::move(poseWalk.nearAt);
    auto showAsBefore = [&]() {
        posePreview = std::move(shownPreview);
        poseWalk.group = shownGroup;
        poseWalk.segmentDof = shownDof;
        poseWalk.segmentSolved = shownSolved;
        poseWalk.mismatch = shownMismatch;
        poseWalk.pastLimits = shownPastLimits;
        poseWalk.brokenParts = shownBrokenParts;
        poseWalk.offDefined = shownOffDefined;
        poseWalk.points = shownPoints;
        poseWalk.pointsAt = std::move(shownPointsAt);
        if(own) {
            poseWalk.nearOf = shownNearOf;
            poseWalk.nearAt = std::move(shownNearAt);
            poseWalk.nearBand = shownNearBand;
        }
    };
    poseWalk.dirty = false;
    poseWalk.group = {};
    poseWalk.segmentDof.clear();
    poseWalk.segmentSolved.clear();
    poseWalk.mismatch.clear();
    poseWalk.pastLimits.clear();
    poseWalk.brokenParts.clear();
    poseWalk.offDefined.clear();
    posePreview.paths.clear();
    posePreview.flags.clear();
    posePreview.frames.clear();
    posePreview.curvePieces.clear();
    posePreview.curves.clear();
    posePreview.blendPaths.clear();
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    if(!g || !g->PoseModeActive()) {
        poseWalk.pointsAt = std::move(shownPointsAt);
        if(own) {
            poseWalk.nearOf.clear();
            poseWalk.nearWalk++;
        }
        return;
    }

    hGroup hg = g->h;
    // While a pose is being edited, the moves are walked as they now are; and
    // each move as it is, not where it's held blended with the next.
    int editing = g->poseEditing;
    g->poseEditing = 0;
    const int blendAt = g->poseBlendAt;
    const double blendTime = g->poseBlendTime;
    const std::vector<std::pair<hConstraint, double>> blendJoints = g->poseBlendJoints;
    g->poseBlendAt = 0;
    std::vector<hEntity> points;
    if(posePreview.group == hg) {
        for(hEntity he : posePreview.points) {
            Entity *e = SK.entity.FindByIdNoOops(he);
            if(e && e->IsPoint()) points.push_back(he);
        }
        posePreview.points = points;
    }
    std::vector<hEntity> groupPoints;
    SK.ForEachEntityOf(hg, [&](const Entity &e) {
        if(e.IsPoint()) groupPoints.push_back(e.h);
    });
    auto positions = [&]() {
        std::vector<Vector> at;
        for(hEntity he : groupPoints) at.push_back(SK.GetEntity(he)->PointGetNum());
        return at;
    };
    // For the preview, the group's lines and curves, each as short lines.
    typedef std::vector<std::pair<Vector, Vector>> Pieces;
    bool previewing = (posePreview.group == hg);
    std::vector<hEntity> curves;
    if(previewing) {
        SK.ForEachEntityOf(hg, [&](const Entity &e) {
            if(e.IsPoint() || e.IsNormal() || e.IsWorkplane() || e.IsFace()) return;
            // Not an obstacle, which isn't of the mechanism; nor what's only
            // there to construct the rest, as the sweeps and the other motion
            // sets leave it out too.
            if(e.obstacle || e.construction) return;
            curves.push_back(e.h);
        });
    }
    auto piecesOf = [&](hEntity he) {
        Pieces pieces;
        SBezierList sbl = {};
        SK.GetEntity(he)->GenerateBezierCurves(&sbl);
        for(int i = 0; i < sbl.l.n; i++) {
            List<Vector> lv = {};
            sbl.l[i].MakePwlInto(&lv);
            for(int k = 1; k < lv.n; k++) pieces.push_back({ lv[k - 1], lv[k] });
            lv.Clear();
        }
        sbl.Clear();
        return pieces;
    };

    // What a curve's pieces are made from: its points, its normal and its
    // radius, as they are, and how finely; and, made from the same again, the
    // same pieces, not made again, as at every step of a curve that doesn't
    // move. Every step has its pieces still; just not made again each time.
    struct PiecesKept {
        bool                made = false;
        std::vector<double> from;
        Pieces              pieces;
    };
    std::vector<double> fromNow;
    auto madeFrom = [&](hEntity he, std::vector<double> *from) {
        from->clear();
        Entity *e = SK.GetEntity(he);
        int points = 0;
        bool normal = false, distance = false;
        switch(e->type) {
            case Entity::Type::LINE_SEGMENT:   points = 2; break;
            case Entity::Type::ARC_OF_CIRCLE:  points = 3; normal = true; break;
            case Entity::Type::CIRCLE:         points = 1; normal = distance = true; break;
            case Entity::Type::CUBIC:          points = 4 + e->extraPoints; break;
            case Entity::Type::CUBIC_PERIODIC: points = 3 + e->extraPoints; break;
            case Entity::Type::TTF_TEXT:       points = 2; normal = true; break;
            default: return false;
        }
        for(int k = 0; k < points; k++) {
            Vector p = SK.GetEntity(e->point[k])->PointGetNum();
            from->insert(from->end(), { p.x, p.y, p.z });
        }
        if(normal) {
            Quaternion q = SK.GetEntity(e->normal)->NormalGetNum();
            from->insert(from->end(), { q.w, q.vx, q.vy, q.vz });
        }
        if(distance) from->push_back(SK.GetEntity(e->distance)->DistanceGetNum());
        from->insert(from->end(), { SS.ChordTolMm(), (double)SS.GetMaxSegments() });
        return true;
    };
    auto piecesKept = [&](hEntity he, PiecesKept *kept) {
        bool known = madeFrom(he, &fromNow);
        if(known && kept->made && fromNow.size() == kept->from.size() &&
           memcmp(fromNow.data(), kept->from.data(), fromNow.size() * sizeof(double)) == 0) {
            return kept->pieces;
        }
        kept->pieces = piecesOf(he);
        kept->made = known;
        std::swap(kept->from, fromNow);
        return kept->pieces;
    };

    const int n = g->PoseCount(), steps = g->PoseSteps(), lastK = (n - 1) * steps;
    const double s0 = g->poseS;
    int kmin = (int)floor(min(0.0, s0) * steps + 1e-9),
        kmax = (int)ceil(max(n - 1.0, s0) * steps - 1e-9);
    kmin = max(kmin, -2 * steps);
    kmax = min(kmax, lastK + 2 * steps);
    int count = kmax - kmin + 1;
    posePreview.paths.assign(points.size(), std::vector<Vector>(count));
    posePreview.flags.assign(count, POSE_SAMPLE_OK);
    posePreview.firstStep = kmin;
    posePreview.steps = steps;
    std::vector<std::vector<Pieces>> curveAt(curves.size(), std::vector<Pieces>(count));
    std::vector<PiecesKept> curveKept(curves.size()), sweepKept;
    // Kept for the next walk, once this one's done with them; taken rather
    // than copied, as many as they are, as those of the last are, used again.
    struct KeepPieces {
        std::vector<std::vector<Pieces>> *from, *to;
        ~KeepPieces() { *to = std::move(*from); }
    } keepPieces = { &curveAt, &walkCache.curveAt };
    poseWalk.group = hg;
    poseWalk.segmentDof.assign(n - 1, -1);
    poseWalk.segmentSolved.assign(n - 1, 1);
    poseWalk.mismatch.assign(n, 0);
    poseWalk.pastLimits.assign(n - 1, std::vector<hConstraint>());
    poseWalk.brokenParts.assign(n - 1, std::vector<std::pair<hConstraint, int>>());
    poseWalk.offDefined.assign(n, std::vector<PoseOffDefinition>());
    // The dimensions with limits, which the moves may take past them; and
    // whether the last step did.
    std::vector<hConstraint> limited;
    for(const Constraint &c : SK.constraint) {
        if(c.group == hg && c.limits != 0 && c.CanBeLimited()) limited.push_back(c.h);
        // And its overlap rules, which the moves may break, as past a limit.
        if(c.group == hg && c.IsOverlapRule()) limited.push_back(c.h);
    }
    bool pastLimit = false;
    // And of the sketch as it's made, which the walk doesn't change, for its
    // overlap rules, if it has any.
    uint64_t overlapStamp = 0;
    for(hConstraint hc : limited) {
        if(overlapStamp == 0 && SK.GetConstraint(hc)->IsOverlapRule()) {
            overlapStamp = OverlapStructureStamp();
        }
    }
    // Of those that are kept all along, apart or inside, also between the
    // steps, as the first thing sweeps through what's between where it was
    // and where it is: measured as the walk comes to each step, from the one
    // it came from, and if that's broken, the step it comes to shown so, as
    // past a limit. For that, each one's two things as they were at the step
    // the walk came to last, and at the one before; and at the step it
    // starts from, to go on from there the other way. And how much each keeps
    // to at the step, which can tell that it can't be broken between, where
    // that's all that's asked: of all but a prod's rules, of which how much
    // each keeps to all the way is asked, and the gap along its way across,
    // if it has one.
    // Each such rule, as it's measured: one, or of an obstacle's, each part
    // of everything that moves, each a body, on its own; and of each rule,
    // where its first is, and how many.
    struct Swept {
        hConstraint rule;
        int         part;
    };
    std::vector<Swept> swept;
    std::vector<int> sweptOf(limited.size(), -1), sweptParts(limited.size(), 0);
    for(size_t r = 0; r < limited.size(); r++) {
        const Constraint *c = SK.GetConstraint(limited[r]);
        if(!c->IsOverlapRule() || !OverlapSweeps(c->type)) continue;
        int parts = c->IsObstacleRule() ? OverlapParts(*c, overlapStamp) : 1;
        sweptOf[r] = (int)swept.size();
        sweptParts[r] = parts;
        for(int p = 0; p < parts; p++) swept.push_back({ c->h, c->IsObstacleRule() ? p : -1 });
    }
    // And of the group's own walk, how near each part of everything that moves
    // comes to each obstacle, at every step, exactly as far as a band round
    // it: of each of those that's of an obstacle's rule, which it's of there.
    std::vector<int> nearSlotOf(swept.size(), -1);
    std::vector<std::pair<hConstraint, int>> nearOf;
    for(size_t i = 0; own && poseWalk.measureNear && i < swept.size(); i++) {
        if(!SK.GetConstraint(swept[i].rule)->IsObstacleRule()) continue;
        nearSlotOf[i] = (int)nearOf.size();
        nearOf.push_back({ swept[i].rule, swept[i].part });
    }
    const bool measureNear = !nearOf.empty();
    const double nearBand = measureNear ? ClearanceBand(hg) : 0;
    if(own) {
        poseWalk.nearOf = nearOf;
        poseWalk.nearBand = nearBand;
        poseWalk.nearAt.assign(nearOf.size(),
                               std::vector<ObstacleNearAt>(lastK + 1, { NAN, false, {} }));
    }
    std::vector<ObstacleNear> partNears;
    std::vector<double> ownAt(swept.size(), NAN);
    std::vector<Vector> wayAt(swept.size(), Vector::From(0, 0, 0));
    std::vector<char> boundAt(swept.size(), 0);
    std::vector<std::shared_ptr<OverlapKept>> keptAt(swept.size()), keptBefore(swept.size()),
                                              keptStart(swept.size());
    const int NO_STEP = INT_MIN;
    int keptStep = NO_STEP, startStep = NO_STEP;
    std::vector<OverlapSince> between(swept.size());
    std::vector<int> prodOf(swept.size(), -1);
    std::vector<Vector> acrossOf(swept.size(), Vector::From(0, 0, 0));
    // Of a prod's, measured exactly as far as it's asked, and beyond that,
    // only to know it's at least so much; of any other, only to tell whether
    // it's broken.
    const double prodBand = !prodCollect.on ? NAN :
                            (prodCollect.band > 0) ? prodCollect.band : VERY_POSITIVE;
    std::vector<double> partMargins;
    std::vector<Vector> partWays;
    std::vector<char> partBound;
    if(prodCollect.on) {
        for(size_t i = 0; i < swept.size(); i++) {
            const auto &prod = prodCollect;
            for(size_t p = 0; p < prod.rules.size(); p++) {
                int part = (p < prod.parts.size()) ? prod.parts[p] : -1;
                // Of an obstacle's asked for as a whole, each of its parts.
                if(prod.rules[p] != swept[i].rule) continue;
                if(part != swept[i].part && !(part < 0 && swept[i].part >= 0)) continue;
                prodOf[i] = (int)p;
                if(p < prod.across.size() && prod.across[p].Magnitude() > 0.5) {
                    acrossOf[i] = prod.across[p];
                }
                break;
            }
        }
    }
    auto keepSwept = [&](int k) {
        for(size_t i = 0; i < swept.size(); i++) {
            OverlapKeep(*SK.GetConstraint(swept[i].rule), overlapStamp, &keptAt[i],
                        swept[i].part);
        }
        keptStep = k;
    };
    // Of an obstacle's rule, a part of everything that moves found breaking it
    // in the move that's solved for, noted, once.
    int segNow = -1;
    auto noteBroken = [&](hConstraint hc, int part) {
        if(segNow < 0 || segNow >= (int)poseWalk.brokenParts.size()) return;
        auto &parts = poseWalk.brokenParts[segNow];
        std::pair<hConstraint, int> rp = { hc, part };
        if(std::find(parts.begin(), parts.end(), rp) == parts.end()) parts.push_back(rp);
    };
    bool pastBetween = false;
    // Where each of the group's points is at each step, from the first pose to
    // the last, to tell if a drag has changed that.
    poseWalk.points = groupPoints;
    poseWalk.pointsAt.assign(groupPoints.size(),
                             std::vector<Vector>(lastK + 1, Vector::From(NAN, NAN, NAN)));
    // And the values of the dimensions that drive any move, at each step from
    // the first pose to the last, to time the moves by.
    std::vector<hConstraint> captured = PoseCapturedDimensions(hg);
    std::vector<std::vector<double>> capturedAt(captured.size(),
                                                std::vector<double>(lastK + 1, NAN));
    // And where each of the points that they place is.
    std::vector<hEntity> capturedPoints = PoseCapturedPoints(hg, captured, NULL);
    std::vector<std::vector<Vector>> capturedPointsAt(
        capturedPoints.size(), std::vector<Vector>(lastK + 1, Vector::From(NAN, NAN, NAN)));
    // And how near the solve is to losing rank at each.
    std::vector<double> conditionAt(lastK + 1, NAN);

    std::vector<double> saved;
    for(const Param &p : SK.param) saved.push_back(p.val);
    auto restore = [&]() {
        size_t i = 0;
        for(Param &p : SK.param) p.val = saved[i++];
    };
    // And what solving found of the group, as it is now; put back after, as
    // it was, rather than solved for again. As the dimensions held at their
    // limits, which the walk doesn't hold, and which parameters are known.
    struct SolvedWas {
        SolveResult                         how;
        int                                 dof, findToFixTimeout;
        bool                                timeout, dofCheckOk;
        std::vector<hConstraint>            remove;
        std::vector<std::pair<hConstraint, int>> held;
        std::vector<char>                   known, free;
    } solvedWas;
    {
        Group *gw = SK.GetGroup(hg);
        solvedWas.how = gw->solved.how;
        solvedWas.dof = gw->solved.dof;
        solvedWas.findToFixTimeout = gw->solved.findToFixTimeout;
        solvedWas.timeout = gw->solved.timeout;
        solvedWas.dofCheckOk = gw->dofCheckOk;
        for(const hConstraint &hc : gw->solved.remove) solvedWas.remove.push_back(hc);
        for(const Constraint &c : SK.constraint) {
            if(c.group == hg) solvedWas.held.push_back({ c.h, c.limitHeld });
        }
        for(const Param &p : SK.param) {
            solvedWas.known.push_back(p.known);
            solvedWas.free.push_back(p.free);
        }
    }
    auto putSolvedBack = [&]() {
        restore();
        Group *gw = SK.GetGroup(hg);
        gw->solved.how = solvedWas.how;
        gw->solved.dof = solvedWas.dof;
        gw->solved.findToFixTimeout = solvedWas.findToFixTimeout;
        gw->solved.timeout = solvedWas.timeout;
        gw->dofCheckOk = solvedWas.dofCheckOk;
        gw->solved.remove.Clear();
        for(hConstraint hc : solvedWas.remove) gw->solved.remove.Add(&hc);
        for(const auto &held : solvedWas.held) {
            if(Constraint *c = SK.constraint.FindByIdNoOops(held.first)) c->limitHeld = held.second;
        }
        size_t i = 0;
        for(Param &p : SK.param) {
            p.known = solvedWas.known[i];
            p.free = solvedWas.free[i];
            i++;
        }
    };
    // Solve at s, for the move there or for the one given: in the move that
    // the last solve was in, solved well, only by Newton's method, with the
    // equations as that solve wrote them, which are the same all along it.
    int solvedIn = -1;
    poseWalk.solvedFully = 0;
    auto solveAt = [&](double s, int segment) {
        Group *gg = SK.GetGroup(hg);
        gg->poseSegmentOverride = segment + 1;
        int seg = gg->PoseSegment(s);
        if(!(poseWalk.quickly && seg == solvedIn && SolveGroupAgain(hg, s))) {
            gg->poseS = s;
            SolveGroup(hg, /*andFindFree=*/false);
            poseWalk.solvedFully++;
        }
        gg = SK.GetGroup(hg);
        solvedIn = (gg->IsSolvedOkay() && sys.canSolveAgain) ? seg : -1;
        gg->poseSegmentOverride = 0;
        bool ok = gg->IsSolvedOkay();
        pastLimit = false;
        segNow = seg;
        if(ok) {
            poseWalk.segmentDof[seg] = max(poseWalk.segmentDof[seg], gg->solved.dof);
            int kNow = (int)lround(s * steps);
            for(size_t r = 0; r < limited.size(); r++) {
                hConstraint hc = limited[r];
                Constraint *c = SK.GetConstraint(hc);
                bool allowed;
                if(c->IsObstacleRule()) {
                    // Each part as far as it's asked: of a prod's, exactly
                    // as far as its band, with the way out of each; of
                    // another's, only to tell whether it's broken.
                    int at = sweptOf[r];
                    bool prod = at >= 0 && sweptParts[r] > 0 && prodOf[at] >= 0;
                    allowed = !ObstaclePartsNow(*c, overlapStamp,
                                                prod ? prodBand : measureNear ? nearBand : 0,
                                                &partMargins, prod ? &partWays : NULL,
                                                &partBound, measureNear ? &partNears : NULL);
                    for(int p = 0; at >= 0 && p < sweptParts[r]; p++) {
                        bool known = p < (int)partMargins.size();
                        ownAt[at + p] = known ? partMargins[p] : NAN;
                        wayAt[at + p] = (known && prod) ? partWays[p] : Vector::From(0, 0, 0);
                        boundAt[at + p] = known ? partBound[p] : 0;
                        if(known && partMargins[p] < -1e2 * LENGTH_EPS) noteBroken(hc, p);
                        // How near it comes here: at a pose, the nearer of
                        // the moves either side of it.
                        int slot = nearSlotOf[at + p];
                        if(!known || slot < 0 || kNow < 0 || kNow > lastK ||
                           p >= (int)partNears.size() || !std::isfinite(partMargins[p])) {
                            continue;
                        }
                        ObstacleNearAt &was = poseWalk.nearAt[slot][kNow];
                        if(std::isfinite(was.margin) && was.margin <= partMargins[p]) continue;
                        was = { partMargins[p], partBound[p] != 0, partNears[p] };
                    }
                } else if(c->IsOverlapRule()) {
                    double *own = (sweptOf[r] >= 0) ? &ownAt[sweptOf[r]] : NULL;
                    allowed = !OverlapBrokenNow(*c, overlapStamp, own);
                } else {
                    allowed = c->LimitsAllow(c->MeasuredValue());
                }
                if(allowed) continue;
                pastLimit = true;
                std::vector<hConstraint> &past = poseWalk.pastLimits[seg];
                if(std::find(past.begin(), past.end(), hc) == past.end()) past.push_back(hc);
            }
            // And all the way from the step the walk came from, the first
            // time it's solved at this one, in the move between them; then
            // as it is here, kept, for the next.
            int k = (int)lround(s * steps);
            if(!swept.empty()) {
                if(keptStep != k) {
                    std::swap(keptBefore, keptAt);
                    bool next = (keptStep == k - 1 || keptStep == k + 1);
                    for(size_t i = 0; i < swept.size() && next; i++) {
                        Constraint *c = SK.GetConstraint(swept[i].rule);
                        // Of a prod's, how much it keeps to, exactly as far
                        // as asked; of another's, only whether it's broken.
                        bool prod = prodOf[i] >= 0;
                        between[i] = OverlapMeasureSince(*c, *keptBefore[i], overlapStamp,
                                                         acrossOf[i], ownAt[i], swept[i].part,
                                                         prod ? prodBand : NAN);
                        if(!between[i].measured || !between[i].broken) continue;
                        pastBetween = true;
                        if(swept[i].part >= 0) noteBroken(c->h, swept[i].part);
                        std::vector<hConstraint> &past = poseWalk.pastLimits[seg];
                        if(std::find(past.begin(), past.end(), c->h) == past.end()) {
                            past.push_back(c->h);
                        }
                    }
                }
                keepSwept(k);
            }
        } else {
            poseWalk.segmentSolved[seg] = 0;
            keptStep = NO_STEP;
        }
        return ok;
    };
    poseWalk.samplesSolved = 0;
    // As the move to the pose at index arrives there, what defines it that's
    // otherwise: as an elbow bent the other way, or a carriage elsewhere on
    // its rail. True if anything is.
    auto arrivesOff = [&](int index) {
        std::vector<PoseOffDefinition> off;
        for(const Constraint &c : SK.constraint) {
            if(c.group != hg || !c.DefinesPose(index)) continue;
            double arrived = CheckedValue(c), defined = c.poseValue[index];
            if(fabs(arrived - defined) > 1e3 * LENGTH_EPS) off.push_back({ c.h, arrived, defined });
        }
        poseWalk.offDefined[index] = off;
        return !off.empty();
    };
    auto sample = [&](int k, bool forward) {
        poseWalk.samplesSolved++;
        double s = (double)k / steps;
        bool ok, mismatch = false, off = false;
        pastBetween = false;
        for(OverlapSince &b : between) b.measured = false;
        if(k > 0 && k < lastK && k % steps == 0) {
            // Both sides of the pose, in the order that the walk comes to them;
            // and as the move to it arrives, what defines it.
            int j = k / steps;
            bool okBefore = solveAt(s, forward ? j - 1 : j);
            if(forward && okBefore) off = arrivesOff(j);
            std::vector<Vector> before = positions();
            ok = solveAt(s, forward ? j : j - 1);
            if(!forward && ok) off = arrivesOff(j);
            std::vector<Vector> after = positions();
            if(okBefore && ok) {
                for(size_t i = 0; i < before.size(); i++) {
                    if(before[i].Minus(after[i]).Magnitude() > 1e3 * LENGTH_EPS) mismatch = true;
                }
            }
            if(mismatch) poseWalk.mismatch[j] = 1;
        } else {
            ok = solveAt(s, -1);
            // At the first pose, where the moves start, and the last.
            if(ok && (k == 0 || k == lastK)) off = arrivesOff(k / steps);
        }
        int j = k - kmin;
        if(!ok) {
            posePreview.flags[j] = POSE_SAMPLE_FAILED;
        } else if(mismatch || off) {
            posePreview.flags[j] = POSE_SAMPLE_MISMATCH;
        } else if(pastLimit || pastBetween) {
            posePreview.flags[j] = POSE_SAMPLE_PAST_LIMIT;
        } else if(k < 0 || k > lastK) {
            posePreview.flags[j] = POSE_SAMPLE_EXTRAPOLATED;
        }
        for(size_t i = 0; i < points.size(); i++) {
            posePreview.paths[i][j] = SK.GetEntity(points[i])->PointGetNum();
        }
        for(size_t i = 0; i < curves.size(); i++) curveAt[i][j] = piecesKept(curves[i], &curveKept[i]);
        if(ok && k >= 0 && k <= lastK) {
            conditionAt[k] = sys.conditioning;
            for(size_t i = 0; i < captured.size(); i++) {
                capturedAt[i][k] = SK.GetConstraint(captured[i])->MeasuredValue();
            }
            for(size_t i = 0; i < capturedPoints.size(); i++) {
                capturedPointsAt[i][k] = SK.GetEntity(capturedPoints[i])->PointGetNum();
            }
            for(size_t i = 0; i < groupPoints.size(); i++) {
                poseWalk.pointsAt[i][k] = SK.GetEntity(groupPoints[i])->PointGetNum();
            }
            // And, asked for, how much the rules keep to, and what the
            // dimensions measure: of a rule kept all along, the least of how
            // much it keeps to here, and all the way from the step the walk
            // came from, with the way out of that, if it's less.
            auto &prod = prodCollect;
            if(prod.on) {
                for(size_t i = 0; i < prod.rules.size(); i++) {
                    Constraint *c = SK.constraint.FindByIdNoOops(prod.rules[i]);
                    if(!c || k >= (int)prod.margin[i].size()) continue;
                    int part = (i < prod.parts.size()) ? prod.parts[i] : -1;
                    bool wayAsked = i < prod.way.size() && k < (int)prod.way[i].size();
                    // As measured at the step, of each part of an obstacle's
                    // asked for, the least, there and all the way from the
                    // step before, if that's less; not of what's only at least
                    // so much.
                    double m = NAN;
                    Vector way = Vector::From(0, 0, 0);
                    bool any = false;
                    for(size_t b = 0; b < swept.size(); b++) {
                        if(prodOf[b] != (int)i) continue;
                        any = true;
                        double own = c->IsObstacleRule() ? ownAt[b] : NAN;
                        Vector ownWay = wayAt[b];
                        if(!c->IsObstacleRule()) {
                            own = OverlapMargin(*c, overlapStamp, wayAsked ? &ownWay : NULL);
                        }
                        if(std::isfinite(own) && between[b].measured && !between[b].bound &&
                           between[b].margin < own) {
                            own = between[b].margin;
                            ownWay = between[b].way;
                        }
                        if(std::isnan(m) || own < m) {
                            m = own;
                            way = ownWay;
                        }
                    }
                    if(!any) {
                        if(c->IsObstacleRule()) continue;
                        m = OverlapMargin(*c, overlapStamp, wayAsked ? &way : NULL);
                    }
                    prod.margin[i][k] = m;
                    if(wayAsked) prod.way[i][k] = way;
                    if(i < prod.across.size() && prod.across[i].Magnitude() > 0.5 &&
                       i < prod.gap.size() && k < (int)prod.gap[i].size() &&
                       i < prod.gapBack.size() && k < (int)prod.gapBack[i].size()) {
                        prod.gap[i][k] = OverlapGapAlong(*c, prod.across[i], overlapStamp, part);
                        prod.gapBack[i][k] = OverlapGapAlong(*c, prod.across[i].ScaledBy(-1),
                                                             overlapStamp, part);
                        // And all the way from the step before.
                        for(size_t b = 0; b < swept.size(); b++) {
                            const OverlapSince &since = between[b];
                            if(prodOf[b] != (int)i || !since.measured) continue;
                            if(!std::isfinite(since.gap)) continue;
                            prod.gap[i][k] = min(prod.gap[i][k], since.gap);
                            prod.gapBack[i][k] = min(prod.gapBack[i][k], since.gapBack);
                        }
                    }
                }
                for(size_t i = 0; i < prod.dims.size(); i++) {
                    Constraint *c = SK.constraint.FindByIdNoOops(prod.dims[i]);
                    if(c && k < (int)prod.value[i].size()) prod.value[i][k] = CheckedValue(*c);
                }
                for(size_t i = 0; i < prod.points.size() && i < prod.pointAt.size(); i++) {
                    Entity *e = SK.entity.FindByIdNoOops(prod.points[i]);
                    if(e && k < (int)prod.pointAt[i].size()) prod.pointAt[i][k] = e->PointGetNum();
                }
            }
            // And, asked for, where those lines and curves are, each as short
            // lines, for the space that the group sweeps through.
            auto &sweep = sweepCollect;
            if(sweep.on && k < (int)sweep.at.size()) {
                sweep.at[k].clear();
                if(sweepKept.size() != sweep.curves.size()) sweepKept.assign(sweep.curves.size(), {});
                for(size_t i = 0; i < sweep.curves.size(); i++) {
                    sweep.at[k].push_back(piecesKept(sweep.curves[i], &sweepKept[i]));
                }
            }
        }
    };

    // All that the walk is found from, but the values of the pose being
    // edited, and of those linked with it, the same position used again: to
    // tell if it's only those that have changed since the last.
    int P = editing - 1;
    std::vector<int> edited;
    if(P >= 0 && P < n) edited = g->PoseLinked(P);
    auto isEdited = [&](int i) {
        return std::find(edited.begin(), edited.end(), i) != edited.end();
    };
    // The moves start from the first pose as it was taught, if that's been
    // kept, so that they're the same however the group got to where it is:
    // each step from the one before, from there. But only where they leave
    // the group no freedom, as now, and when last walked: then where it was
    // taught only chooses between the ways it could be, as which way an
    // elbow bends, or how many turns a joint has made; with freedom left,
    // where it was taught would take the place of where it's been put since,
    // by hand, as a base that nothing holds, dragged. Or else from where the
    // group is, outward.
    const Group::Config first = g->poseConfig[g->PoseRoot(0)];
    bool determined = (g->solved.dof == 0);
    if(shownGroup == hg) {
        for(int dof : shownDof) determined = determined && dof <= 0;
    }
    const bool anchored = !first.empty() && determined;
    // And how the walk is made up, of what, without the values; and the
    // values of the poses edited. And for the blends, all of it but the
    // poses, whichever is edited, if any, and the values in each pose: so
    // that one is found again only for the poses either side of it, and not
    // just for a pose being edited, or done with.
    std::vector<double> print, shape, editedValues, whole;
    std::vector<std::vector<double>> valuesIn(n);
    auto add = [&](double v) {
        print.push_back(v);
        whole.push_back(v);
    };
    auto addShape = [&](double v) {
        add(v);
        shape.push_back(v);
    };
    addShape(hg.v); addShape(n); addShape(steps); addShape(kmin); addShape(kmax);
    print.push_back(editing);
    shape.push_back(editing);
    addShape(previewing); addShape(SK.param.n); addShape(anchored);
    // Where S is, which the walk only starts from if not from the first pose.
    if(!anchored) add(s0);
    for(int i = 0; i < n; i++) addShape(g->poseLink[i] ? g->PoseRoot(i) : -1);
    for(const std::vector<hEntity> *list : { &points, &curves, &groupPoints, &capturedPoints }) {
        addShape((double)list->size());
        for(hEntity he : *list) addShape(he.v);
    }
    for(const std::vector<hConstraint> *list : { &captured, &limited }) {
        addShape((double)list->size());
        for(hConstraint hc : *list) addShape(hc.v);
    }
    std::vector<hEntity> locked;
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::WHERE_DRAGGED && c.group == hg) locked.push_back(c.ptA);
        if(c.group != hg) continue;
        addShape(c.h.v); addShape((double)c.type); addShape(c.reference);
        addShape(c.jointAngle); addShape(c.jointLeader.v);
        add(c.jointRatio); add(c.jointOffset); add(c.jointPaused);
        // But not what an overlap rule has in the poses, which it takes no
        // part in: as it's recorded in a pose edited, and not in one made
        // again, it would seem to change with every pose edited.
        const bool inPoses = !c.IsOverlapRule();
        if(inPoses) {
            addShape(c.poseTaught); addShape(c.poseFree); addShape(c.poseHeld);
        }
        addShape(c.poseDefinesOn); addShape(c.poseDefinesOff); addShape(c.designVar);
        addShape(c.limits); add(c.limitMin); add(c.limitMax);
        add(c.other); add(c.other2);
        // And an overlap rule's two things, and its margin, which change what
        // it finds broken along the moves.
        if(c.IsOverlapRule()) {
            addShape(c.entityA.v);
            addShape(c.entityB.v);
            add(c.valA);
            // And of a side that counts as the whole body it moves with,
            // which body that is, as last found.
            add(c.wholeBody);
            add(c.wholeBody2);
            if(c.wholeBody) add((double)PoseBodyStamp(c.entityA));
            if(c.wholeBody2) add((double)PoseBodyStamp(c.entityB));
            // And of an obstacle's, the bodies of everything that moves, as
            // last found.
            if(c.IsObstacleRule()) {
                auto it = poseBodies.find(c.group.v);
                bool found = it != poseBodies.end() && it->second.found;
                add(found ? (double)it->second.version : 0);
            }
        }
        // What it holds its own value to, through a move that it's held in,
        // or in all of them, for one that takes no part in them; not a
        // reference one, which only measures, or held, is held at its values
        // in the poses.
        bool posed = c.HasAllPoses();
        if(!c.reference && (!posed || c.poseHeld != 0)) add(c.valA);
        for(int i = 0; i < n && inPoses; i++) {
            if(!isEdited(i)) {
                print.push_back(c.poseValue[i]);
            } else {
                editedValues.push_back(c.poseValue[i]);
            }
            valuesIn[i].push_back(c.poseValue[i]);
        }
    }
    // Where the walk starts from: the first pose as it was taught, which is
    // edited with it; or, with no pose edited, where everything is.
    if(anchored) {
        for(const auto &kept : first) {
            for(double v : { (double)kept.first, kept.second }) {
                if(isEdited(0)) {
                    editedValues.push_back(v);
                } else {
                    print.push_back(v);
                }
            }
        }
    } else if(P < 0) {
        for(const Param &p : SK.param) add(p.val);
    }
    // And where all that's fixed in the solve is: what's of other groups,
    // and what's locked where dragged.
    for(const Param &p : SK.param) {
        if(p.h.v & 0x80000000) continue;
        Request *r = SK.request.FindByIdNoOops(p.h.request());
        if(r && r->group != hg) add(p.val);
    }
    for(hEntity he : locked) {
        if(Entity *e = SK.entity.FindByIdNoOops(he)) {
            Vector at = e->PointGetNum();
            add(at.x); add(at.y); add(at.z);
        }
    }

    // While a pose is edited, held at it, and nothing else has changed, only
    // the moves into and out of it, and of those linked with it, are walked
    // again; and the poses at their ends, to tell if a move arrives at them
    // differently from how the next leaves. The rest is as it was found, but
    // what's past the first pose or the last, if that's part of one of them.
    // And those too, if the poses edited haven't changed either, or none is;
    // and with no pose edited, whatever was found, if nothing at all has
    // changed, as when going on with a walk put off part way. And while
    // dragging, going on with one, whatever was found, whatever has changed
    // since, but how the walk is made up: found again once it's done, after.
    // As it was walked before the last: if it's not of what was last walked,
    // all of it, but of one kept from before, as an undo puts it back, that
    // used again, with its blends, and the last kept in its place. Or if it's
    // of neither, what was last walked kept, before it's walked from.
    auto settledAs = [&](const WalkCache &c) {
        return c.valid && c.settled && SameValues(c.shape, shape) &&
               c.printAt.size() == (size_t)count && c.prints.size() == 1 &&
               c.editeds.size() == 1 && SameValues(c.prints[0], print) &&
               SameValues(c.editeds[0], editedValues) && c.nearOf == nearOf &&
               c.nearBand == nearBand;
    };
    if(own && !goingOn && !settledAs(walkCache)) {
        bool found = false;
        for(WalkKept &kept : walksKept) {
            if(!settledAs(kept.cache)) continue;
            std::swap(kept.cache, walkCache);
            std::swap(kept.blends, poseBlendsSolved);
            found = true;
            break;
        }
        if(!found && walkCache.settled) {
            if(walksKept.size() >= WALKS_KEPT) walksKept.erase(walksKept.begin());
            walksKept.push_back({ walkCache, poseBlendsSolved });
        }
    }
    // Nothing as it was found, if what's measured of the obstacles isn't.
    if(own && (walkCache.nearOf != nearOf || walkCache.nearBand != nearBand)) {
        walkCache.valid = false;
    }
    bool sameShape = walkCache.valid && SameValues(walkCache.shape, shape) &&
                     walkCache.printAt.size() == (size_t)count;
    auto versionOf = [](const std::vector<std::vector<double>> &kept,
                        const std::vector<double> &v) {
        for(size_t i = 0; i < kept.size(); i++) {
            if(SameValues(kept[i], v)) return (int)i;
        }
        return -1;
    };
    int printNow = sameShape ? versionOf(walkCache.prints, print) : -1,
        editedNow = sameShape ? versionOf(walkCache.editeds, editedValues) : -1;
    bool reuse = sameShape && printNow >= 0 && (P < 0 || fabs(s0 - P) < 1e-9);
    bool roughly = sameShape && budget > 0 && goingOn && Dragging();
    auto moveEdited = [&](int m) { return isEdited(m) || isEdited(m + 1); };
    // The moves that the sample at step k is of: at a pose between two, both.
    auto movesOf = [&](int k, int *a, int *b) {
        int m = (k <= 0) ? 0 : (k >= lastK) ? n - 2 : (k - 1) / steps;
        *a = *b = m;
        if(k > 0 && k < lastK && k % steps == 0) {
            *a = k / steps - 1;
            *b = k / steps;
        }
    };
    // While the group's own walk is dragged, of the steps to be solved again,
    // only every so many of each move, and those at its poses, so that the
    // paths follow the drag that much more often; all found again once it's
    // done. Not for a push, which asks how much is kept to at every step.
    const int stride = (own && budget > 0 && previewing && Dragging() && !prodCollect.on)
                       ? max(1, poseWalk.dragStride) : 1;
    auto reusable = [&](int k) {
        int j = k - kmin;
        if(!sameShape || walkCache.printAt[j] < 0) return false;
        // Nor, walking every step, one solved while only some were.
        if(stride == 1 && j < (int)walkCache.coarseAt.size() && walkCache.coarseAt[j]) {
            return false;
        }
        if(roughly) return true;
        if(!reuse || walkCache.printAt[j] != printNow) return false;
        int a, b;
        movesOf(k, &a, &b);
        return (!moveEdited(a) && !moveEdited(b)) || walkCache.editedAt[j] == editedNow;
    };
    auto reused = [&](int k) {
        int j = k - kmin;
        posePreview.flags[j] = walkCache.flags[j];
        for(size_t i = 0; i < points.size(); i++) posePreview.paths[i][j] = walkCache.paths[i][j];
        for(size_t i = 0; i < curves.size(); i++) curveAt[i][j] = std::move(walkCache.curveAt[i][j]);
        if(k >= 0 && k <= lastK) {
            conditionAt[k] = walkCache.conditionAt[k];
            for(size_t i = 0; i < captured.size(); i++) {
                capturedAt[i][k] = walkCache.capturedAt[i][k];
            }
            for(size_t i = 0; i < capturedPoints.size(); i++) {
                capturedPointsAt[i][k] = walkCache.capturedPointsAt[i][k];
            }
            for(size_t i = 0; i < groupPoints.size(); i++) {
                poseWalk.pointsAt[i][k] = walkCache.pointsAt[i][k];
            }
            for(size_t i = 0; measureNear && i < nearOf.size(); i++) {
                if(i < walkCache.nearAt.size() && k < (int)walkCache.nearAt[i].size()) {
                    poseWalk.nearAt[i][k] = walkCache.nearAt[i][k];
                }
            }
        }
    };
    // Where everything was solved to at each step, to go on from: where a
    // move is walked again after one that's found as it was, from where that
    // one ended.
    std::vector<std::vector<double>> paramsAt(count);
    auto keep = [&](int k) {
        std::vector<double> &at = paramsAt[k - kmin];
        at.clear();
        for(const Param &p : SK.param) at.push_back(p.val);
    };
    auto startFrom = [&](int k) {
        const std::vector<double> &at = walkCache.params[k - kmin];
        if(at.size() != (size_t)SK.param.n) return;
        size_t i = 0;
        for(Param &p : SK.param) p.val = at[i++];
    };
    // Which steps are found, and of those, which as they were; and, with a
    // time given, whether it ran out, when the rest is put off.
    std::vector<char> known(count, 0), wasReused(count, 0);
    std::vector<uint64_t> solveOf(count, 0);
    bool stopped = false, incomplete = false;
    int solvedHere = 0;
    // From the first pose, back to before it, if S is, and then on from it;
    // or from where S is, either way.
    int kstart = anchored ? 0 : max(kmin, min(kmax, (int)floor(s0 * steps + 1e-9)));
    // Which are walked, with a stride: but always the ends, where it starts,
    // and those either side of S, which a drag is told from.
    const int nearS = (int)floor(s0 * steps + 1e-9);
    auto walkedAt = [&](int k) {
        if(stride <= 1 || k == kmin || k == kmax || k == kstart) return true;
        if(k >= nearS - 1 && k <= nearS + 2) return true;
        return ((k % steps) + steps) % steps % stride == 0;
    };
    std::vector<char> skipped(count, 0);
    auto walk = [&](int k, bool forward) {
        int j = k - kmin, before = forward ? k - 1 : k + 1;
        // Going on from the last step found, past any skipped.
        while(before >= kmin && before <= kmax && skipped[before - kmin]) {
            before += forward ? -1 : 1;
        }
        if(reusable(k)) {
            reused(k);
            paramsAt[j] = walkCache.params[j];
            known[j] = wasReused[j] = 1;
            solveOf[j] = walkCache.solveAt[j];
            return;
        }
        if(!walkedAt(k)) {
            skipped[j] = 1;
            posePreview.flags[j] = POSE_SAMPLE_SKIPPED;
            return;
        }
        // Each step goes on from the one before, so once one is put off, all
        // after it are.
        if(stopped || (budget > 0 && GetMilliseconds() - started > budget) ||
           (budget > 0 && poseWalk.sliceSteps > 0 && solvedHere >= poseWalk.sliceSteps)) {
            stopped = incomplete = true;
            return;
        }
        if(before >= kmin && before <= kmax && wasReused[before - kmin]) startFrom(before);
        // What's kept of the rules swept between steps, as at the step the
        // walk comes from: as found there; or at the step it started from,
        // going on from there the other way; or as found before, put back.
        if(!swept.empty() && keptStep != before) {
            if(before == startStep) {
                keptAt = keptStart;
                keptStep = startStep;
            } else if(before >= kmin && before <= kmax && wasReused[before - kmin] &&
                      walkCache.params[before - kmin].size() == (size_t)SK.param.n) {
                keepSwept(before);
            }
        }
        sample(k, forward);
        if(k == kstart && keptStep == k) {
            keptStart = keptAt;
            startStep = k;
        }
        keep(k);
        known[j] = 1;
        solveOf[j] = ++walkSolves;
        solvedHere++;
    };

    auto loadAt = [&](int k) {
        const std::vector<double> &at = paramsAt[k - kmin];
        if(at.size() != (size_t)SK.param.n) return false;
        size_t i = 0;
        for(Param &p : SK.param) p.val = at[i++];
        return true;
    };
    if(anchored) Group::PutConfig(first, 0);
    for(int k = kstart; k >= kmin; k--) walk(k, /*forward=*/false);
    if(!anchored || !loadAt(kstart)) restore();
    stopped = false;
    for(int k = kstart + 1; k <= kmax; k++) walk(k, /*forward=*/true);
    restore();
    // Whether all but the moves being edited are just as they were, when
    // only those are drawn again.
    bool stillSame = sameShape && P >= 0;
    for(int k = kmin; k <= kmax && stillSame; k++) {
        int j = k - kmin, a, b;
        movesOf(k, &a, &b);
        if(moveEdited(a) || moveEdited(b)) continue;
        // A step put off is shown as it was.
        if(!known[j] && incomplete) continue;
        if(!wasReused[j] || walkCache.printAt[j] != printNow) stillSame = false;
    }
    if(sameShape) {
        // And what was found of the moves at the steps that weren't walked
        // again, with what was found at those that were; and of the poses
        // between them.
        std::vector<int> reusedOf(n - 1, 0), solvedOf(n - 1, 0);
        for(int k = kmin; k <= kmax; k++) {
            int j = k - kmin, a, b;
            if(!known[j]) continue;
            movesOf(k, &a, &b);
            std::vector<int> &of = wasReused[j] ? reusedOf : solvedOf;
            if(a >= 0 && a + 1 < n) of[a]++;
            if(b != a && b >= 0 && b + 1 < n) of[b]++;
        }
        for(int m = 0; m + 1 < n; m++) {
            if(reusedOf[m] == 0) continue;
            bool partsKept = m < (int)walkCache.brokenParts.size();
            if(solvedOf[m] == 0) {
                poseWalk.segmentDof[m] = walkCache.segmentDof[m];
                poseWalk.segmentSolved[m] = walkCache.segmentSolved[m];
                poseWalk.pastLimits[m] = walkCache.pastLimits[m];
                if(partsKept) poseWalk.brokenParts[m] = walkCache.brokenParts[m];
                continue;
            }
            poseWalk.segmentDof[m] = max(poseWalk.segmentDof[m], walkCache.segmentDof[m]);
            poseWalk.segmentSolved[m] = poseWalk.segmentSolved[m] && walkCache.segmentSolved[m];
            for(hConstraint hc : walkCache.pastLimits[m]) {
                std::vector<hConstraint> &past = poseWalk.pastLimits[m];
                if(std::find(past.begin(), past.end(), hc) == past.end()) past.push_back(hc);
            }
            for(const auto &rp : partsKept ? walkCache.brokenParts[m]
                                           : std::vector<std::pair<hConstraint, int>>()) {
                auto &parts = poseWalk.brokenParts[m];
                if(std::find(parts.begin(), parts.end(), rp) == parts.end()) parts.push_back(rp);
            }
        }
        for(int j = 0; j < n; j++) {
            int k = j * steps;
            if(k >= kmin && k <= kmax && wasReused[k - kmin]) {
                poseWalk.mismatch[j] = walkCache.mismatch[j];
                if(j < (int)walkCache.offDefined.size()) {
                    poseWalk.offDefined[j] = walkCache.offDefined[j];
                }
            }
        }
    }
    // Kept for the next, with what it was found from.
    // Each step with what it was found from: now, or as before, if it was
    // used as it was; and of those, just the ones some step was found from.
    std::vector<std::vector<double>> prints, editeds;
    std::vector<int> printAt(count, -1), editedAt(count, -1);
    // Each kept once, as it's first come to, by which of those kept before
    // it was, if it was; and as it is now.
    std::vector<int> printFrom(walkCache.prints.size(), -1),
                     editedFrom(walkCache.editeds.size(), -1);
    auto keepOld = [](std::vector<std::vector<double>> *kept, std::vector<int> *from,
                      std::vector<std::vector<double>> *old, int o) {
        if((*from)[o] < 0) {
            kept->push_back(std::move((*old)[o]));
            (*from)[o] = (int)kept->size() - 1;
        }
        return (*from)[o];
    };
    int printHere = -1, editedHere = -1;
    auto keepNow = [&](std::vector<std::vector<double>> *kept, std::vector<int> *from,
                       std::vector<std::vector<double>> *old, int now,
                       const std::vector<double> &v, int *here) {
        if(*here < 0) {
            if(now >= 0) {
                *here = keepOld(kept, from, old, now);
            } else {
                kept->push_back(v);
                *here = (int)kept->size() - 1;
            }
        }
        return *here;
    };
    bool stale = false;
    std::vector<char> coarseAt(count, 0);
    for(int k = kmin; k <= kmax; k++) {
        int j = k - kmin;
        if(!known[j]) continue;
        coarseAt[j] = wasReused[j] ? (j < (int)walkCache.coarseAt.size() && walkCache.coarseAt[j])
                                   : (stride > 1);
        if(!wasReused[j]) {
            printAt[j] = keepNow(&prints, &printFrom, &walkCache.prints, printNow, print,
                                 &printHere);
            editedAt[j] = keepNow(&editeds, &editedFrom, &walkCache.editeds, editedNow,
                                  editedValues, &editedHere);
            continue;
        }
        int was = walkCache.printAt[j], wasEdited = walkCache.editedAt[j];
        printAt[j] = keepOld(&prints, &printFrom, &walkCache.prints, was);
        editedAt[j] = keepOld(&editeds, &editedFrom, &walkCache.editeds, wasEdited);
        int a, b;
        movesOf(k, &a, &b);
        if(was != printNow || ((moveEdited(a) || moveEdited(b)) && wasEdited != editedNow)) {
            stale = true;
        }
    }
    walkCache.valid = true;
    walkCache.shape = shape;
    walkCache.prints = std::move(prints);
    walkCache.editeds = std::move(editeds);
    walkCache.printAt = std::move(printAt);
    walkCache.solveAt = solveOf;
    walkCache.coarseAt = std::move(coarseAt);
    walkCache.editedAt = std::move(editedAt);
    walkCache.flags = posePreview.flags;
    walkCache.paths = posePreview.paths;
    walkCache.capturedAt = capturedAt;
    walkCache.capturedPointsAt = capturedPointsAt;
    walkCache.pointsAt = poseWalk.pointsAt;
    walkCache.segmentDof = poseWalk.segmentDof;
    walkCache.segmentSolved = poseWalk.segmentSolved;
    walkCache.mismatch = poseWalk.mismatch;
    walkCache.offDefined = poseWalk.offDefined;
    walkCache.pastLimits = poseWalk.pastLimits;
    walkCache.brokenParts = poseWalk.brokenParts;
    walkCache.params = std::move(paramsAt);
    walkCache.conditionAt = conditionAt;
    if(own) {
        walkCache.nearOf = nearOf;
        walkCache.nearBand = nearBand;
        walkCache.nearAt = poseWalk.nearAt;
    }
    walkCache.settled = !incomplete && !stale && stride == 1 && !Dragging() &&
                        std::find(skipped.begin(), skipped.end(), 1) == skipped.end();

    // Put off part way: what's shown is as it was, till it's done, but the
    // solver's results for the group, as it starts.
    if(incomplete) {
        g = SK.GetGroup(hg);
        g->poseS = s0;
        g->poseEditing = editing;
        g->poseBlendAt = blendAt;
        g->poseBlendTime = blendTime;
        g->poseBlendJoints = blendJoints;
        putSolvedBack();
        // While dragging, the steps found so far are shown as they're found,
        // and the rest as they were, so that the paths follow the drag more
        // often; with the same lines and curves drawn at each step.
        bool showSoFar = Dragging() && previewing &&
            shownPreview.flags.size() == (size_t)count &&
            shownPreview.frames.size() == (size_t)count &&
            shownPreview.paths.size() == points.size() &&
            walkCache.curveMoves.size() == curves.size();
        for(size_t i = 0; showSoFar && i < points.size(); i++) {
            if(shownPreview.paths[i].size() != (size_t)count) showSoFar = false;
        }
        std::vector<std::vector<Vector>> pathsSoFar;
        std::vector<int> flagsSoFar;
        if(showSoFar) {
            pathsSoFar = std::move(posePreview.paths);
            flagsSoFar = std::move(posePreview.flags);
        }
        showAsBefore();
        GW.previewDirty = wasDirty;
        if(showSoFar) {
            if(posePreview.curvePieces.size() != (size_t)count) {
                posePreview.curvePieces.assign(count, std::vector<int>());
            }
            posePreview.curves.clear();
            for(size_t i = 0; i < curves.size(); i++) {
                if(walkCache.curveMoves[i]) posePreview.curves.push_back(curves[i]);
            }
            for(int j = 0; j < count; j++) {
                // And those skipped as not there, rather than as they were.
                if(!known[j] && !skipped[j]) continue;
                posePreview.flags[j] = flagsSoFar[j];
                for(size_t i = 0; i < points.size(); i++) posePreview.paths[i][j] = pathsSoFar[i][j];
                Pieces &frame = posePreview.frames[j];
                frame.clear();
                posePreview.curvePieces[j].clear();
                for(size_t i = 0; i < curves.size(); i++) {
                    if(!walkCache.curveMoves[i]) continue;
                    frame.insert(frame.end(), curveAt[i][j].begin(), curveAt[i][j].end());
                    posePreview.curvePieces[j].push_back((int)curveAt[i][j].size());
                }
                if(posePreview.frameSolve.size() == (size_t)count) {
                    posePreview.frameSolve[j] = solveOf[j];
                }
            }
            if(stillSame) {
                GW.previewEditedDirty = true;
            } else {
                GW.previewDirty = true;
            }
        }
        poseWalk.inProgress = true;
        poseWalk.dirty = true;
        return;
    }
    if(own) poseWalk.nearWalk++;
    // Done with some of it found as it was before, while dragging, or only
    // some of the steps: found again, all of it, once that's done.
    const bool anySkipped = std::find(skipped.begin(), skipped.end(), 1) != skipped.end();
    if(stale || anySkipped) poseWalk.dirty = true;
    // Where everything is at each pose, for one whose that isn't kept yet,
    // as from a file from before it was: as the moves have it, now.
    if(own && P < 0 && !stale && !Dragging()) {
        g = SK.GetGroup(hg);
        std::vector<std::pair<size_t, uint32_t>> mine;
        {
            Group::Config now;
            g->KeepConfig(&now);
            std::set<uint32_t> handles;
            for(const auto &kept : now) handles.insert(kept.first);
            size_t i = 0;
            for(const Param &p : SK.param) {
                if(handles.count(p.h.v)) mine.push_back({ i, p.h.v });
                i++;
            }
        }
        for(int i = 0; i < n; i++) {
            if(g->PoseRoot(i) != i || !g->poseConfig[i].empty()) continue;
            int j = i * steps - kmin;
            if(j < 0 || j >= count || posePreview.flags[j] == POSE_SAMPLE_FAILED) continue;
            const std::vector<double> &at = walkCache.params[j];
            if(at.size() != (size_t)SK.param.n) continue;
            for(const auto &m : mine) g->poseConfig[i].push_back({ m.second, at[m.first] });
        }
    }
    // And with every step as it was, what's previewed is just as it was; or
    // but for the moves being edited.
    if(solvedHere == 0 && !stale && sameShape) {
        GW.previewDirty = wasDirty;
    } else if(stillSame) {
        GW.previewDirty = wasDirty;
        GW.previewEditedDirty = true;
    }

    // How near singular each move comes, against how it usually is through
    // that move: the moves made by different dimensions measure it in their
    // units, as degrees or millimetres, and so can't be compared with each
    // other. And where in the preview it's nearer than it should be. The step
    // at a pose between two moves is of whichever was solved there last, and
    // so of neither.
    {
        poseWalk.conditionAt = conditionAt;
        auto median = [](std::vector<double> v) {
            if(v.empty()) return (double)NAN;
            std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
            return v[v.size() / 2];
        };
        auto between = [&](int k) { return k > 0 && k < lastK && k % steps == 0; };
        std::vector<double> finite;
        std::vector<std::vector<double>> inMove(max(0, n - 1));
        for(int k = 0; k <= lastK; k++) {
            if(!std::isfinite(conditionAt[k])) continue;
            finite.push_back(conditionAt[k]);
            if(between(k)) continue;
            int a, b;
            movesOf(k, &a, &b);
            if(a >= 0 && a + 1 < n) inMove[a].push_back(conditionAt[k]);
        }
        poseWalk.usualCondition = median(finite);
        std::vector<double> usualOf(max(0, n - 1));
        for(int m = 0; m + 1 < n; m++) usualOf[m] = median(inMove[m]);
        poseWalk.leastCondition.assign(n - 1, NAN);
        poseWalk.leastConditionAt.assign(n - 1, -1);
        for(int k = 0; k <= lastK; k++) {
            if(!std::isfinite(conditionAt[k]) || between(k)) continue;
            int m, b;
            movesOf(k, &m, &b);
            if(m < 0 || m + 1 >= n || !(usualOf[m] > 0)) continue;
            double against = conditionAt[k] / usualOf[m];
            double &least = poseWalk.leastCondition[m];
            if(!std::isfinite(least) || against < least) {
                least = against;
                poseWalk.leastConditionAt[m] = k;
            }
            int j = k - kmin;
            if(previewing && j >= 0 && j < (int)posePreview.flags.size() &&
               posePreview.flags[j] == POSE_SAMPLE_OK && against < poseWalk.singularBelow) {
                posePreview.flags[j] = POSE_SAMPLE_NEAR_SINGULAR;
            }
        }
    }

    // Timed, and solved for through the blends, which are made from that:
    // each from all that the walk found the steps of the moves either side
    // from, with the values of the poses edited, if either is a move into or
    // out of one; and from where it found everything at the pose, by which
    // solve found it there, or else from where everything is. With steps
    // skipped, timed by what they capture as between those either side, till
    // they're all found: as it was, the moves would seem out of date at every
    // step of the drag, walked again and again.
    if(anySkipped) {
        for(std::vector<double> &at : capturedAt) FillSkippedSteps(&at, skipped, kmin);
        for(std::vector<Vector> &at : capturedPointsAt) FillSkippedSteps(&at, skipped, kmin);
    }
    UpdatePoseTiming(hg, steps, capturedAt, capturedPointsAt);
    std::vector<PoseBlendFrom> blendFrom(n);
    for(int at = 1; at + 1 < n; at++) {
        PoseBlendFrom &from = blendFrom[at];
        from.key = whole;
        from.values.clear();
        for(int i = at - 1; i <= at + 1; i++) {
            from.values.insert(from.values.end(), valuesIn[i].begin(), valuesIn[i].end());
        }
        int j = at * steps - kmin;
        from.start = NULL;
        if(j >= 0 && j < count && solveOf[j] != 0 &&
           walkCache.params[j].size() == (size_t)SK.param.n) {
            from.start = &walkCache.params[j];
            from.key.push_back(0);
        } else {
            from.key.push_back(-1);
            for(const Param &p : SK.param) from.key.push_back(p.val);
        }
    }
    // But while the group's dragged, not one that would have to be solved
    // again: through a sketch as big as a drawing's, that takes a second or
    // two, all at once, which held the drag up as long whenever a walk was
    // done. It's shown again once the drag's done, and the moves walked again.
    // And the moves either side of a blend slowed for their limits in it.
    if(SolvePoseBlendsInLimits(hg, previewing ? points : std::vector<hEntity>(), blendFrom,
                               /*putOff=*/own && Dragging())) {
        poseWalk.dirty = true;
    }

    // And where the group is at S, as the moves have it: solved there from
    // the step before, toward the first pose; for the group's own walk to put
    // it at, unless a pose is edited, or it's dragged, or held where two moves
    // are blended, or the moves can't be solved on the way there.
    poseWalk.canonical.clear();
    if(own && anchored && P < 0 && blendAt == 0 && !Dragging()) {
        int kseed = (s0 >= 0) ? max(0, (int)ceil(s0 * steps - 1e-9) - 1)
                              : min(0, (int)ceil(s0 * steps - 1e-9));
        kseed = max(kmin, min(kmax, kseed));
        bool solvedThere = true;
        for(int k = min(0, kseed); k <= max(0, kseed); k++) {
            if(posePreview.flags[k - kmin] == POSE_SAMPLE_FAILED) solvedThere = false;
        }
        // And without freedom on the way, which the walk would have moved as
        // little as it could, step by step, and so somewhere else again.
        int segmentOfS = SK.GetGroup(hg)->PoseSegment(s0);
        for(int m = 0; m <= segmentOfS && m < (int)poseWalk.segmentDof.size(); m++) {
            if(poseWalk.segmentDof[m] != 0) solvedThere = false;
        }
        const std::vector<double> &at = walkCache.params[kseed - kmin];
        if(solvedThere && at.size() == (size_t)SK.param.n) {
            size_t i = 0;
            for(Param &p : SK.param) p.val = at[i++];
            Group *gs = SK.GetGroup(hg);
            gs->poseSegmentOverride = 0;
            gs->poseS = s0;
            SolveGroup(hg, /*andFindFree=*/false);
            gs = SK.GetGroup(hg);
            if(gs->IsSolvedOkay()) gs->KeepConfig(&poseWalk.canonical);
        }
    }

    // And whether what defines each pose, with the mechanism and what's held,
    // is enough to tell where the group is there, and agrees: solved by that
    // alone, from where it was taught. Again only when the walk has found
    // something again, as after a change; and not while dragging.
    // Or as the walk it's of found it, kept with it, if the poses are as
    // they were taught then, as after an undo.
    if(own && P < 0 && !Dragging()) {
        std::vector<double> definedFrom;
        Group *gk = SK.GetGroup(hg);
        for(int i = 0; i < n; i++) {
            if(gk->PoseRoot(i) != i) continue;
            definedFrom.push_back(i);
            definedFrom.push_back((double)gk->poseConfig[i].size());
            for(const auto &kept : gk->poseConfig[i]) {
                definedFrom.push_back(kept.first);
                definedFrom.push_back(kept.second);
            }
        }
        if(solvedHere == 0 && sameShape && (int)walkCache.definedFree.size() == n &&
           SameValues(walkCache.definedFrom, definedFrom)) {
            poseWalk.definedFree = walkCache.definedFree;
            poseWalk.definedAgree = walkCache.definedAgree;
            poseWalk.assembledOtherwise = walkCache.assembledOtherwise;
        } else {
            poseWalk.definedFree.assign(n, -1);
            poseWalk.definedAgree.assign(n, 1);
            poseWalk.assembledOtherwise.assign(n, 0);
            for(int i = 0; i < n; i++) {
                Group *gd = SK.GetGroup(hg);
                if(gd->PoseRoot(i) != i) continue;
                const Group::Config &config = gd->poseConfig[i];
                if(config.empty()) continue;
                Group::PutConfig(config, i);
                bool redundantWas = gd->allowRedundant;
                gd->allowRedundant = true;
                gd->poseDefinitionCheck = i + 1;
                gd->poseSegmentOverride = 0;
                gd->poseS = i;
                SolveGroup(hg, /*andFindFree=*/false);
                gd = SK.GetGroup(hg);
                SolveResult how = gd->solved.how;
                bool agree = (how == SolveResult::OKAY || how == SolveResult::REDUNDANT_OKAY);
                poseWalk.definedAgree[i] = agree;
                poseWalk.definedFree[i] = agree ? gd->solved.dof : -1;
                // Where everything is, so, against where the moves arrive.
                if(agree && gd->solved.dof == 0 && i * steps <= lastK) {
                    for(size_t p = 0; p < groupPoints.size(); p++) {
                        if(p >= poseWalk.pointsAt.size()) break;
                        Vector arrived = poseWalk.pointsAt[p][i * steps];
                        if(!std::isfinite(arrived.x)) continue;
                        Vector here = SK.GetEntity(groupPoints[p])->PointGetNum();
                        if(here.Minus(arrived).Magnitude() > 1e3 * LENGTH_EPS) {
                            poseWalk.assembledOtherwise[i] = 1;
                            break;
                        }
                    }
                }
                gd->poseDefinitionCheck = 0;
                gd->allowRedundant = redundantWas;
            }
            // Those linked to another, as it is.
            Group *gd = SK.GetGroup(hg);
            for(int i = 0; i < n; i++) {
                int root = gd->PoseRoot(i);
                if(root == i) continue;
                poseWalk.definedFree[i] = poseWalk.definedFree[root];
                poseWalk.definedAgree[i] = poseWalk.definedAgree[root];
                poseWalk.assembledOtherwise[i] = poseWalk.assembledOtherwise[root];
            }
            walkCache.definedFrom = definedFrom;
            walkCache.definedFree = poseWalk.definedFree;
            walkCache.definedAgree = poseWalk.definedAgree;
            walkCache.assembledOtherwise = poseWalk.assembledOtherwise;
        }
    }
    // Shown at the pose as arriving otherwise, as found now or before.
    if(own && poseWalk.group == hg) {
        for(int i = 0; i < n && i < (int)poseWalk.assembledOtherwise.size(); i++) {
            if(!poseWalk.assembledOtherwise[i]) continue;
            int j = i * steps - kmin;
            if(j >= 0 && j < (int)posePreview.flags.size() &&
               posePreview.flags[j] != POSE_SAMPLE_FAILED) {
                posePreview.flags[j] = POSE_SAMPLE_MISMATCH;
            }
        }
    }

    // And the solver's results for the group as they were.
    g = SK.GetGroup(hg);
    g->poseS = s0;
    g->poseEditing = editing;
    g->poseBlendAt = blendAt;
    g->poseBlendTime = blendTime;
    g->poseBlendJoints = blendJoints;
    putSolvedBack();
    if(!previewing) {
        posePreview.paths.clear();
        posePreview.flags.clear();
        posePreview.blendPaths.clear();
        return;
    }

    // Of the lines and curves, just those that move; the others would only
    // be drawn over themselves at every step.
    std::vector<char> moving(curves.size(), 0);
    for(size_t i = 0; i < curves.size(); i++) {
        const Pieces &first = curveAt[i][0];
        bool moves = false;
        for(int j = 1; j < count && !moves; j++) {
            if(skipped[j]) continue;
            const Pieces &at = curveAt[i][j];
            if(at.size() != first.size()) {
                moves = true;
                break;
            }
            for(size_t k = 0; k < at.size(); k++) {
                if(at[k].first.Minus(first[k].first).Magnitude() > 1e3 * LENGTH_EPS ||
                   at[k].second.Minus(first[k].second).Magnitude() > 1e3 * LENGTH_EPS) {
                    moves = true;
                    break;
                }
            }
        }
        moving[i] = moves;
    }
    // At each step, those of them that do: as they were shown, if made of
    // the same solve there, and the same of them move; or made again.
    bool sameMoving = (moving == walkCache.curveMoves) &&
                      shownPreview.frames.size() == (size_t)count &&
                      shownPreview.frameSolve.size() == (size_t)count;
    walkCache.curveMoves = moving;
    posePreview.frames.assign(count, Pieces());
    posePreview.frameSolve = solveOf;
    posePreview.curvePieces.assign(count, std::vector<int>());
    posePreview.curves.clear();
    for(size_t i = 0; i < curves.size(); i++) {
        if(moving[i]) posePreview.curves.push_back(curves[i]);
    }
    bool samePieces = sameMoving && shownPreview.curvePieces.size() == (size_t)count;
    for(int j = 0; j < count; j++) {
        Pieces &frame = posePreview.frames[j];
        if(sameMoving && solveOf[j] != 0 && shownPreview.frameSolve[j] == solveOf[j]) {
            frame = std::move(shownPreview.frames[j]);
            if(samePieces) {
                posePreview.curvePieces[j] = std::move(shownPreview.curvePieces[j]);
                continue;
            }
            for(size_t i = 0; i < curves.size(); i++) {
                if(moving[i]) posePreview.curvePieces[j].push_back((int)curveAt[i][j].size());
            }
            continue;
        }
        for(size_t i = 0; i < curves.size(); i++) {
            if(!moving[i]) continue;
            frame.insert(frame.end(), curveAt[i][j].begin(), curveAt[i][j].end());
            posePreview.curvePieces[j].push_back((int)curveAt[i][j].size());
        }
    }
}

const std::vector<Vector> *SolveSpaceUI::PoseWalkResult::PathOf(hEntity point) const {
    for(size_t i = 0; i < points.size() && i < pointsAt.size(); i++) {
        if(points[i] == point) return &pointsAt[i];
    }
    return NULL;
}

bool SolveSpaceUI::PoseNearSingularIn(int move) {
    if(move < 0 || move >= (int)poseWalk.leastCondition.size()) return false;
    double least = poseWalk.leastCondition[move];
    return std::isfinite(least) && least < poseWalk.singularBelow;
}

bool SolveSpaceUI::PoseWalkResult::PastAnyLimit() const {
    for(const auto &past : pastLimits) {
        if(!past.empty()) return true;
    }
    // Or over a speed or acceleration limit.
    for(const auto &over : overRates) {
        if(!over.empty()) return true;
    }
    return false;
}

// Walked as it is, but with those values, from the start: what was found of
// the moves as they are isn't to be used, nor what's found now kept, nor shown.
// Then everything as it was, the values too.
bool SolveSpaceUI::WalkPoseWith(hGroup hg, const std::vector<PoseOverride> &overrides,
                                PoseWalkResult *result,
                                const std::vector<hConstraint> *approach) {
    *result = {};
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg != GW.activeGroup || !g->PoseModeActive()) return false;
    for(const PoseOverride &o : overrides) {
        Constraint *c = SK.constraint.FindByIdNoOops(o.c);
        if(!c || c->group != hg || o.pose < -1 || o.pose >= g->PoseCount()) return false;
        if(!std::isfinite(o.value)) return false;
    }
    // Moves that aren't the group's own, as another motion set's, while its own
    // don't move, as with too few poses or out of pose mode, have none of the
    // parameters that only moves are solved with: S, and the joint angles'
    // own. Those, for as long as they're walked.
    std::vector<hParam> added;
    if(approach) {
        ParamList need = {};
        Group::AddParam(&need, g->PoseSParam(), g->poseS);
        for(Constraint &c : SK.constraint) {
            if(c.group == hg) c.Generate(&need);
        }
        for(Param &p : need) {
            if(SK.param.FindByIdNoOops(p.h)) continue;
            Param q = {};
            q.h = p.h;
            q.val = p.val;
            SK.param.Add(&q);
            added.push_back(p.h);
        }
        need.Clear();
        g = SK.GetGroup(hg);
    }
    // Into the moves as they are from the sketch as it is, as if going into
    // pose mode, from where the group is now: for moves it isn't in, as
    // another motion set's, so that it gets into them the same way, its joints
    // turning the way their values say. With all of that put back after.
    struct Approached {
        bool                                    on = false;
        double                                  s;
        std::vector<double>                     val;
        std::vector<char>                       known, free;
        SolveResult                             how;
        int                                     dof, findToFixTimeout;
        bool                                    timeout, dofCheckOk;
        std::vector<hConstraint>                remove;
        std::vector<std::pair<hConstraint, double>> valA;
        std::vector<std::pair<hConstraint, int>>    held;
    } approached;
    if(approach) {
        auto &a = approached;
        a.on = true;
        a.s = g->poseS;
        for(const Param &p : SK.param) {
            a.val.push_back(p.val);
            a.known.push_back(p.known);
            a.free.push_back(p.free);
        }
        a.how = g->solved.how;
        a.dof = g->solved.dof;
        a.findToFixTimeout = g->solved.findToFixTimeout;
        a.timeout = g->solved.timeout;
        a.dofCheckOk = g->dofCheckOk;
        for(const hConstraint &hc : g->solved.remove) a.remove.push_back(hc);
        for(const Constraint &c : SK.constraint) {
            if(c.group != hg) continue;
            a.valA.push_back({ c.h, c.valA });
            a.held.push_back({ c.h, c.limitHeld });
        }
        g->poseMode = 0;
        std::vector<ValueMove> moves = MovesIntoPoseMode(g, *approach);
        int steps = 1;
        for(const ValueMove &m : moves) {
            Constraint *c = SK.constraint.FindByIdNoOops(m.h);
            if(c && c->IsJointAngle()) {
                steps = max(steps, (int)ceil(fabs(m.to - m.from) / MAX_JOINT_STEP));
            }
        }
        poseWalk.walking = true;
        for(int i = 1; i <= steps; i++) {
            for(const ValueMove &m : moves) {
                Constraint *c = SK.constraint.FindByIdNoOops(m.h);
                if(c) c->valA = (i == steps) ? m.to : m.from + (m.to - m.from) * i / steps;
            }
            SolveGroup(hg, /*andFindFree=*/false);
            if(!SK.GetGroup(hg)->IsSolvedOkay()) break;
        }
        poseWalk.walking = false;
        sys.canSolveAgain = false;
        g = SK.GetGroup(hg);
        g->poseMode = 1;
        // The joint angles' own, added, from where they've been put.
        for(Constraint &c : SK.constraint) {
            if(c.group != hg || !c.JointAngleHasParam()) continue;
            if(std::find(added.begin(), added.end(), c.valP) == added.end()) continue;
            if(Param *p = SK.param.FindByIdNoOops(c.valP)) p->val = c.valA;
        }
    }
    auto putApproachBack = [&]() {
        auto &a = approached;
        if(!a.on) return;
        size_t i = 0;
        for(Param &p : SK.param) {
            if(i < a.val.size()) {
                p.val = a.val[i];
                p.known = a.known[i];
                p.free = a.free[i];
            }
            i++;
        }
        Group *gw = SK.GetGroup(hg);
        gw->poseS = a.s;
        gw->solved.how = a.how;
        gw->solved.dof = a.dof;
        gw->solved.findToFixTimeout = a.findToFixTimeout;
        gw->solved.timeout = a.timeout;
        gw->dofCheckOk = a.dofCheckOk;
        gw->solved.remove.Clear();
        for(hConstraint hc : a.remove) gw->solved.remove.Add(&hc);
        for(const auto &v : a.valA) {
            if(Constraint *c = SK.constraint.FindByIdNoOops(v.first)) c->valA = v.second;
        }
        for(const auto &held : a.held) {
            if(Constraint *c = SK.constraint.FindByIdNoOops(held.first)) c->limitHeld = held.second;
        }
    };
    std::vector<Constraint> valuesWere;
    for(const PoseOverride &o : overrides) {
        bool kept = false;
        for(const Constraint &c : valuesWere) kept = kept || c.h == o.c;
        if(!kept) valuesWere.push_back(*SK.GetConstraint(o.c));
    }
    // Its own value, everywhere: at every pose too, if it has them.
    for(const PoseOverride &o : overrides) {
        Constraint *c = SK.GetConstraint(o.c);
        if(o.pose < 0) {
            c->valA = o.value;
            for(int i = 0; i < Group::MAX_POSES; i++) c->poseValue[i] = o.value;
        } else {
            c->poseValue[o.pose] = o.value;
        }
    }

    auto shownPreview = std::move(posePreview);
    auto shownWalk = poseWalk;
    auto shownTiming = poseTiming;
    WalkCache shownCache = std::move(walkCache);
    std::vector<PoseBlendSolved> shownBlends = std::move(poseBlendsSolved);
    auto shownSlowed = std::move(poseBlendsSlowed);
    bool previewDirty = GW.previewDirty, previewEditedDirty = GW.previewEditedDirty;
    bool editDrag = g->poseEditDrag, sFree = g->poseSFree;

    posePreview = {};
    walkCache = {};
    poseBlendsSolved.clear();
    poseBlendsSlowed = {};
    poseWalk.dirty = true;
    poseWalk.inProgress = false;
    poseWalk.walking = true;
    sys.jacobianByAD = poseWalk.byAD;
    sys.placeByRigid = poseWalk.byRigid;
    sys.findConditioning = (poseWalk.singularBelow > 0);
    WalkPoseMoves(/*budget=*/0);
    sys.findConditioning = false;
    sys.jacobianByAD = false;
    sys.placeByRigid = false;
    poseWalk.walking = false;
    sys.canSolveAgain = false;

    PoseWalkResult &r = *result;
    r.walked = (poseWalk.group == hg);
    if(r.walked) {
        r.steps = SK.GetGroup(hg)->PoseSteps();
        r.segmentDof = poseWalk.segmentDof;
        r.segmentSolved = poseWalk.segmentSolved;
        r.mismatch = poseWalk.mismatch;
        r.pastLimits = poseWalk.pastLimits;
        r.points = poseWalk.points;
        r.pointsAt = std::move(poseWalk.pointsAt);
        r.conditionAt = poseWalk.conditionAt;
        r.leastCondition = poseWalk.leastCondition;
        r.usualCondition = poseWalk.usualCondition;
        r.solved = true;
        for(int ok : r.segmentSolved) r.solved = r.solved && ok;
        const auto &tm = poseTiming;
        if(tm.group == hg) {
            r.dims = tm.dims;
            r.values = tm.values;
            r.moves = tm.moves;
            r.timedPoints = tm.points;
            for(const PoseMoveTiming &m : tm.moves) {
                r.overRates.push_back(PoseMoveRatesOver(hg, m, tm.dims, tm.points));
            }
            if(!tm.start.empty() && tm.start.size() == tm.moves.size()) {
                r.time = tm.start.back() + tm.moves.back().time;
            }
        }
    }

    posePreview = std::move(shownPreview);
    poseWalk = std::move(shownWalk);
    poseTiming = std::move(shownTiming);
    walkCache = std::move(shownCache);
    poseBlendsSolved = std::move(shownBlends);
    poseBlendsSlowed = std::move(shownSlowed);
    GW.previewDirty = previewDirty;
    GW.previewEditedDirty = previewEditedDirty;
    for(const Constraint &was : valuesWere) {
        Constraint *c = SK.GetConstraint(was.h);
        c->valA = was.valA;
        for(int i = 0; i < Group::MAX_POSES; i++) c->poseValue[i] = was.poseValue[i];
    }
    putApproachBack();
    for(hParam hp : added) SK.param.RemoveById(hp);
    if((g = SK.group.FindByIdNoOops(hg)) != NULL) {
        g->poseEditDrag = editDrag;
        g->poseSFree = sFree;
    }
    return r.walked;
}

// The dimensions that, at a pose between two moves, drive the move to it but
// only measure in the move from it, as the tip's x and y where a move by the
// tip arrives and one by the joints leaves.
static std::vector<hConstraint> ArrivingOnly(const Group *g, int pose) {
    std::vector<hConstraint> them;
    int n = g->PoseCount();
    if(pose <= 0 || pose >= n - 1) return them;
    for(const Constraint &c : SK.constraint) {
        if(c.group != g->h || !c.HasAllPoses()) continue;
        if(c.PoseStateIn(pose) == Constraint::POSE_DRIVES &&
           c.PoseStateIn(pose + 1) == Constraint::POSE_FREE) {
            them.push_back(c.h);
        }
    }
    return them;
}

bool SolveSpaceUI::PoseAsLeft(hGroup hg, int pose, const std::vector<PoseOverride> &overrides,
                              std::vector<PoseOverride> *arriving) {
    arriving->clear();
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || !g->PoseModeActive()) return false;
    std::vector<hConstraint> them = ArrivingOnly(g, pose);
    if(them.empty()) return true;
    // Everything as it is, to be put back.
    std::vector<double> val;
    std::vector<char> known, free;
    for(const Param &p : SK.param) {
        val.push_back(p.val);
        known.push_back(p.known);
        free.push_back(p.free);
    }
    struct Was {
        hConstraint h;
        double      valA;
        int         limitHeld;
        double      poseValue[Group::MAX_POSES];
    };
    std::vector<Was> was;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        Was w = { c.h, c.valA, c.limitHeld, {} };
        for(int i = 0; i < Group::MAX_POSES; i++) w.poseValue[i] = c.poseValue[i];
        was.push_back(w);
    }
    double s = g->poseS;
    int segment = g->poseSegmentOverride;
    SolveResult how = g->solved.how;
    int dof = g->solved.dof;
    bool dofCheckOk = g->dofCheckOk;
    std::vector<hConstraint> remove;
    for(const hConstraint &hc : g->solved.remove) remove.push_back(hc);
    bool walking = poseWalk.walking;

    // The values given, at the pose and those linked to it; solved from where
    // everything was as it was taught there, in the move from it.
    for(const PoseOverride &o : overrides) {
        Constraint *c = SK.constraint.FindByIdNoOops(o.c);
        if(!c) continue;
        if(o.pose < 0) {
            for(int i = 0; i < Group::MAX_POSES; i++) c->poseValue[i] = o.value;
        } else {
            c->poseValue[o.pose] = o.value;
        }
    }
    const Group::Config &taught = g->poseConfig[g->PoseRoot(pose)];
    if(!taught.empty()) Group::PutConfig(taught, pose);
    g->poseS = pose;
    g->poseSegmentOverride = pose + 1;
    if(Param *p = SK.param.FindByIdNoOops(g->PoseSParam())) p->val = pose;
    poseWalk.walking = true;
    SolveGroup(hg, /*andFindFree=*/false);
    poseWalk.walking = walking;
    sys.canSolveAgain = false;
    g = SK.GetGroup(hg);
    bool solved = g->IsSolvedOkay();
    if(solved) {
        for(hConstraint hc : them) {
            Constraint *c = SK.GetConstraint(hc);
            double v = c->MeasuredValue(), at = c->poseValue[pose];
            // A joint angle with as many turns as it had there.
            if(c->IsJointAngle()) v += 360 * floor((at - v) / 360 + 0.5);
            arriving->push_back({ hc, pose, v });
        }
    }

    size_t i = 0;
    for(Param &p : SK.param) {
        if(i < val.size()) {
            p.val = val[i];
            p.known = known[i];
            p.free = free[i];
        }
        i++;
    }
    for(const Was &w : was) {
        Constraint *c = SK.constraint.FindByIdNoOops(w.h);
        if(!c) continue;
        c->valA = w.valA;
        c->limitHeld = w.limitHeld;
        for(int k = 0; k < Group::MAX_POSES; k++) c->poseValue[k] = w.poseValue[k];
    }
    g->poseS = s;
    g->poseSegmentOverride = segment;
    g->solved.how = how;
    g->solved.dof = dof;
    g->dofCheckOk = dofCheckOk;
    g->solved.remove.Clear();
    for(hConstraint hc : remove) g->solved.remove.Add(&hc);
    return solved;
}

static bool Finite(Vector v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// In pose mode, moving between the poses, what's dragged goes along the path
// that it takes: S moves to where that path comes nearest the mouse, and the
// group is solved there, with nothing pulled toward the mouse, so the rest
// can't wander and nothing free moves. The path is as walking the moves found
// it, walked again first if that's out of date: for a point, its own; for a
// line segment, that of the place on it where it was grabbed, as far from
// one end as it was; and for an arc, a circle or a cubic, that of whichever
// of its points was nearest. False if it has none that moves with S, which is
// then dragged as anything is.
bool GraphicsWindow::StartDraggingAlongPath(hEntity he) {
    Group *g = SK.group.FindByIdNoOops(activeGroup);
    if(!g || !g->PosesMove()) return false;
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(!e || e->group != g->h || e->IsNormal() || e->IsWorkplane() || e->IsFace()) return false;
    if(SS.poseWalk.group != g->h || SS.poseWalk.dirty) {
        SS.poseWalk.dirty = true;
        SS.UpdatePoseWalk();
    }
    const auto &walk = SS.poseWalk;
    if(walk.group != g->h) return false;
    auto pathOf = [&](hEntity pt) -> const std::vector<Vector> * {
        for(size_t i = 0; i < walk.points.size() && i < walk.pointsAt.size(); i++) {
            if(walk.points[i] == pt) return &walk.pointsAt[i];
        }
        return NULL;
    };
    Point2d at = orig.mouseOnButtonDown;
    std::vector<Vector> path;
    if(e->IsPoint()) {
        const std::vector<Vector> *p = pathOf(he);
        if(!p) return false;
        path = *p;
    } else if(e->type == Entity::Type::LINE_SEGMENT) {
        const std::vector<Vector> *pa = pathOf(e->point[0]), *pb = pathOf(e->point[1]);
        if(!pa || !pb || pa->size() != pb->size()) return false;
        Point2d a = ProjectPoint(SK.GetEntity(e->point[0])->PointGetNum()),
                b = ProjectPoint(SK.GetEntity(e->point[1])->PointGetNum()),
                ab = b.Minus(a);
        double len2 = ab.Dot(ab),
               f = (len2 > 1e-12) ? max(0.0, min(1.0, at.Minus(a).Dot(ab) / len2)) : 0.5;
        for(size_t k = 0; k < pa->size(); k++) {
            path.push_back((*pa)[k].Plus((*pb)[k].Minus((*pa)[k]).ScaledBy(f)));
        }
    } else {
        const std::vector<Vector> *best = NULL;
        double nearest = VERY_POSITIVE;
        for(int i = 0; i < MAX_POINTS_IN_ENTITY; i++) {
            Entity *pt = SK.entity.FindByIdNoOops(e->point[i]);
            const std::vector<Vector> *p = pt ? pathOf(pt->h) : NULL;
            if(!p) continue;
            double d = ProjectPoint(pt->PointGetNum()).DistanceTo(at);
            if(d < nearest) {
                nearest = d;
                best = p;
            }
        }
        if(!best) return false;
        path = *best;
    }
    // Whether it moves with S at all, as the screen shows it.
    double spread = 0;
    for(const Vector &v : path) {
        if(!Finite(v) || !Finite(path[0])) continue;
        spread = max(spread, ProjectPoint(v).DistanceTo(ProjectPoint(path[0])));
    }
    if(spread < 2 || path.size() < 2) return false;

    pending.path = path;
    pending.operation = Pending::DRAGGING_ALONG_PATH;
    return true;
}

// Where along the path being dragged along the mouse is nearest, as S. From
// where S is now, going whichever way gets nearer, for as long as it does;
// unless somewhere else on it, as where it doubles back or crosses itself, is
// nearer by far. Between the walk's steps, where on the line between them.
double GraphicsWindow::SAlongPath(Point2d mp, double sNow) {
    const std::vector<Vector> &path = pending.path;
    Group *g = SK.GetGroup(activeGroup);
    int n = g->PoseCount(), pieces = (int)path.size() - 1;
    if(n < 2 || pieces < 1) return sNow;
    double steps = (double)pieces / (n - 1);
    // How near the mouse each piece between steps comes, and where on it.
    std::vector<double> dist(pieces, VERY_POSITIVE), along(pieces, 0);
    for(int k = 0; k < pieces; k++) {
        if(!Finite(path[k]) || !Finite(path[k + 1])) continue;
        Point2d a = ProjectPoint(path[k]), ab = ProjectPoint(path[k + 1]).Minus(a);
        double len2 = ab.Dot(ab),
               f = (len2 > 1e-12) ? max(0.0, min(1.0, mp.Minus(a).Dot(ab) / len2)) : 0;
        dist[k] = mp.DistanceTo(a.Plus(ab.ScaledBy(f)));
        along[k] = f;
    }
    int from = max(0, min(pieces - 1, (int)floor(sNow * steps)));
    int local = from;
    for(int dir : { -1, 1 }) {
        for(int k = from + dir; k >= 0 && k < pieces; k += dir) {
            // A little further is still on the way, as along a line the
            // nearest place moves from one piece to the next.
            if(dist[k] > dist[k - dir] + 1) break;
            if(dist[k] < dist[local]) local = k;
        }
    }
    // Somewhere else, only if nearer by far.
    const double JUMP = 30;
    int best = local;
    for(int k = 0; k < pieces; k++) {
        if(dist[k] < dist[best]) best = k;
    }
    int k = (dist[best] < dist[local] - JUMP) ? best : local;
    if(dist[k] >= VERY_POSITIVE) return sNow;
    return max(0.0, min((double)(n - 1), (k + along[k]) / steps));
}

} // namespace SolveSpace
