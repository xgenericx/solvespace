//-----------------------------------------------------------------------------
// Poses. A group can be taught a list of them, A, B, C and so on, each the
// values of all of its dimensions. In pose mode, the group moves from each
// pose to the next as S goes from 0 at A to 1 at B, 2 at C, and on. Each move
// is made by the dimensions chosen to drive the move to its pose, each going
// in proportion from its value in the pose before to that in the pose after,
// while the others only measure: for joint angles, a move in joint space, or
// for the position of a tool, a straight line. Dimensions with the same value
// in every pose, like the lengths of links, hold the group together through
// every move. S can be set, stepped, played, or dragged, and the paths that
// some points take can be previewed.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

// How far a joint angle may turn in one step of a move, so that it turns the
// way that the move says, and is never asked to turn half way round at once,
// from where it could go either way.
static const double MAX_JOINT_STEP = 30;

static double CurrentValue(const Constraint &c) {
    return c.IsJointAngle() ? c.JointAngleValue() : c.valA;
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

// Record the values of all of the group's dimensions as the pose at index,
// which may be one past the last, for a new pose. A new pose is moved to by
// the dimensions that drive now, while those that only measure now measure on
// the way. The group is then at that pose, so nothing moves.
static void TeachPoseAt(hGroup hg, int index) {
    Group *g = SK.GetGroup(hg);
    for(Constraint &c : SK.constraint) {
        if(c.group != hg || !c.HasLabel() || c.type == Constraint::Type::COMMENT) continue;
        int bit = 1 << index;
        c.poseValue[index] = CurrentValue(c);
        if(!(c.poseTaught & bit)) {
            if(c.reference) {
                c.poseFree |= bit;
            } else {
                c.poseFree &= ~bit;
            }
        }
        c.poseTaught |= bit;
        c.poseFree |= 1;
    }
    g->posesTaught |= (1 << index);
    g->poseS = index;
    SS.MarkGroupDirty(hg);
    // Solve now, so that the parameter for S exists as soon as it's needed.
    SS.GenerateAll();
}

void SolveSpaceUI::TeachPose(hGroup hg, int index) {
    Group *g = SK.GetGroup(hg);
    int n = g->PoseCount();
    if(index >= Group::MAX_POSES) {
        Error(_("A group can have at most %d poses."), (int)Group::MAX_POSES);
        return;
    }
    if(index > n) index = n;
    UndoRemember();
    TeachPoseAt(hg, index);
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
    UndoRemember();
    for(Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        for(int i = n - 1; i >= at; i--) c.poseValue[i + 1] = c.poseValue[i];
        c.poseTaught = InsertPoseBit(c.poseTaught, at);
        c.poseFree   = InsertPoseBit(c.poseFree, at) | 1;
    }
    g->posesTaught = InsertPoseBit(g->posesTaught, at);
    TeachPoseAt(hg, at);
}

void SolveSpaceUI::DeletePose(hGroup hg, int index) {
    Group *g = SK.GetGroup(hg);
    int n = g->PoseCount();
    if(index < 0 || index >= n) return;
    StopPosePlay();
    UndoRemember();
    for(Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        for(int i = index; i < Group::MAX_POSES - 1; i++) c.poseValue[i] = c.poseValue[i + 1];
        c.poseValue[Group::MAX_POSES - 1] = 0;
        c.poseTaught = RemovePoseBit(c.poseTaught, index);
        c.poseFree   = RemovePoseBit(c.poseFree, index) | 1;
    }
    g->posesTaught = RemovePoseBit(g->posesTaught, index);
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
    bool structure = true;
    for(int i = 1; i < n; i++) {
        if(fabs(c.poseValue[i] - c.poseValue[0]) > 1e-9 * max(1.0, fabs(c.poseValue[0]))) {
            structure = false;
        }
    }
    if(structure) return !c.reference;
    return !(c.poseFree & (1 << (k + 1)));
}

// Turning pose mode on puts the dimensions that drive at S at their values
// there, from wherever they are, in steps, so that joint angles turn the right
// way. Turning it off leaves each at the value it has.
void SolveSpaceUI::SetPoseMode(hGroup hg, bool on) {
    Group *g = SK.GetGroup(hg);
    if(on == (g->poseMode != 0)) return;
    if(!on) {
        StopPosePlay();
        UndoRemember();
        g->poseMode = 0;
        MarkGroupDirty(hg);
        GenerateAll();
        return;
    }

    if(g->PoseCount() < 2) {
        Error(_("Teach the group at least two poses first: set its dimensions for "
                "each and choose Analyze -> Teach New Pose (Ctrl+Shift+J). The poses "
                "are also on the group's page in the Property Browser."));
        return;
    }
    struct Move {
        hConstraint h;
        double      from, to;
    };
    std::vector<Move> moves;
    int steps = 1;
    double s = g->poseS;
    for(Constraint &c : SK.constraint) {
        double to;
        if(c.group != hg || !WillDriveAt(c, g, s, &to)) continue;
        if(!c.ValueCanBeNegative() && to <= LENGTH_EPS) {
            Error(_("At S = %.3f, %s would be %s, but what it measures can't be zero or "
                    "negative. Move S back between the poses first."),
                  s, c.DescriptionString().c_str(), ValueString(c, to).c_str());
            return;
        }
        // Only what drives now can be moved there by its value.
        if(c.reference) continue;
        double from = CurrentValue(c);
        moves.push_back({ c.h, from, to });
        if(c.IsJointAngle()) {
            steps = max(steps, (int)ceil(fabs(to - from) / MAX_JOINT_STEP));
        }
    }

    UndoRemember();
    poseWalk.hold = true;
    for(int i = 1; i <= steps; i++) {
        for(const Move &m : moves) {
            Constraint *c = SK.constraint.FindByIdNoOops(m.h);
            if(c) c->valA = (i == steps) ? m.to : m.from + (m.to - m.from) * i / steps;
        }
        MarkGroupDirty(hg);
        GenerateAll();
    }
    poseWalk.hold = false;
    SK.GetGroup(hg)->poseMode = 1;
    MarkGroupDirty(hg);
    GenerateAll();
}

// Move the group to S = s, in steps small enough that no joint angle turns
// too far in one, and not so far as to ask a dimension that can't be negative
// to be. Returns false if it refused to, or failed to solve on the way.
bool SolveSpaceUI::MovePoseTo(hGroup hg, double s1) {
    Group *g = SK.GetGroup(hg);
    if(!g->PoseModeActive()) return false;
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
                    "negative."),
                  s1, c.DescriptionString().c_str(), ValueString(c, to).c_str());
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
    for(int i = 1; i <= steps && ok; i++) {
        SK.GetGroup(hg)->poseS = (i == steps) ? s1 : s0 + (s1 - s0) * i / steps;
        MarkGroupDirty(hg);
        GenerateAll();
        ok = SK.GetGroup(hg)->IsSolvedOkay();
    }
    poseWalk.hold = false;
    return ok;
}

// Step S to the next of the steps in the moves, either way.
void SolveSpaceUI::StepPose(hGroup hg, int direction) {
    Group *g = SK.GetGroup(hg);
    if(!g->PoseModeActive()) return;
    int steps = g->PoseSteps();
    double k = g->poseS * steps;
    double next = (direction > 0) ? floor(k + 1e-6) + 1 : ceil(k - 1e-6) - 1;
    UndoRemember();
    MovePoseTo(hg, next / steps);
}

// Play the moves a step at a time, towards the first or the last pose; or
// stop playing them.
void SolveSpaceUI::TogglePosePlay(hGroup hg) {
    if(posePlay.playing) {
        StopPosePlay();
        return;
    }
    Group *g = SK.GetGroup(hg);
    if(!g->PoseModeActive()) {
        Error(_("Turn on pose mode to play the moves between the poses."));
        return;
    }

    double last = g->PoseCount() - 1;
    UndoRemember();
    posePlay.playing = true;
    posePlay.group = hg;
    if(g->poseS >= last - 1e-6) {
        posePlay.direction = -1;
    } else if(g->poseS <= 1e-6 || posePlay.direction == 0) {
        posePlay.direction = 1;
    }
    if(!posePlay.timer) posePlay.timer = Platform::CreateTimer();
    posePlay.timer->onTimeout = [this] {
        if(!posePlay.playing) return;
        Group *g = SK.group.FindByIdNoOops(posePlay.group);
        // Stop for anything else, like a drag.
        if(!g || !g->PoseModeActive() ||
           GW.pending.operation != GraphicsWindow::Pending::NONE) {
            StopPosePlay();
            return;
        }
        int steps = g->PoseSteps();
        double s = g->poseS, last = g->PoseCount() - 1;
        if(s > last) posePlay.direction = -1;
        if(s < 0) posePlay.direction = 1;
        double k = s * steps;
        double next = (posePlay.direction > 0) ? floor(k + 1e-6) + 1 : ceil(k - 1e-6) - 1;
        next = max(0.0, min(last, next / steps));
        if(!MovePoseTo(posePlay.group, next)) {
            StopPosePlay();
            Error(_("Stopped playing at S = %.3f, where the sketch can't be solved."),
                  SK.GetGroup(posePlay.group)->poseS);
            return;
        }
        if(next <= 0 || next >= last) {
            if(posePlay.loop) {
                posePlay.direction = -posePlay.direction;
            } else {
                StopPosePlay();
                return;
            }
        }
        ScheduleShowTW();
        posePlay.timer->RunAfter(50);
    };
    posePlay.timer->RunAfterNextFrame();
    ScheduleShowTW();
}

void SolveSpaceUI::StopPosePlay() {
    posePlay.playing = false;
    ScheduleShowTW();
}

// Make a dimension drive the move that its group is in, or only measure
// during it.
void SolveSpaceUI::TogglePoseDriver(hConstraint hc) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->IsPosed() || c->IsPoseStructure()) return;
    Group *g = SK.GetGroup(c->group);
    int to = g->PoseSegment(c->PoseSValue()) + 1;
    UndoRemember();
    c->poseFree ^= (1 << to);
    c->poseFree |= 1;
    g->dofCheckOk = false;
    MarkGroupDirty(c->group);
    GenerateAll();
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
        bool structure = true;
        for(int i = 1; i < n; i++) {
            if(fabs(c.poseValue[i] - c.poseValue[0]) > 1e-9 * max(1.0, fabs(c.poseValue[0]))) {
                structure = false;
            }
        }
        if(!structure && !(c.poseFree & (1 << to))) count++;
    }
    return count;
}

void SolveSpaceUI::ClearPosePreview() {
    posePreview.group = {};
    posePreview.points.clear();
    posePreview.paths.clear();
    posePreview.flags.clear();
    posePreview.frames.clear();
    poseWalk.dirty = true;
}

// Preview the group as it moves between its poses: faintly, the lines and
// curves that move, at each step; and the paths of the selected points, and
// of the ends of the selected lines and arcs, if any. Or stop.
void SolveSpaceUI::TogglePosePreview(hGroup hg) {
    if(posePreview.group == hg) {
        ClearPosePreview();
        GW.Invalidate();
        return;
    }
    if(!SK.GetGroup(hg)->PoseModeActive()) {
        Error(_("Turn on pose mode to preview the paths between the poses."));
        return;
    }

    GW.GroupSelection();
    std::vector<hEntity> points;
    auto add = [&](hEntity he) {
        if(std::find(points.begin(), points.end(), he) == points.end()) points.push_back(he);
    };
    for(hEntity he : GW.gs.point) add(he);
    for(hEntity he : GW.gs.entity) {
        Entity *e = SK.GetEntity(he);
        switch(e->type) {
            case Entity::Type::LINE_SEGMENT:  add(e->point[0]); add(e->point[1]); break;
            case Entity::Type::ARC_OF_CIRCLE: add(e->point[1]); add(e->point[2]); break;
            case Entity::Type::CIRCLE:        add(e->point[0]); break;
            default: break;
        }
    }
    ClearPosePreview();
    posePreview.group = hg;
    posePreview.points = points;
    poseWalk.dirty = true;
    UpdatePoseWalk();
    GW.ClearSelection();
    GW.Invalidate();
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
void SolveSpaceUI::UpdatePoseWalk() {
    if(!poseWalk.dirty || poseWalk.hold) return;
    // Not while dragging; it's done again once the drag has finished.
    if(GW.pending.operation == GraphicsWindow::Pending::DRAGGING_POINTS) return;

    poseWalk.dirty = false;
    poseWalk.group = {};
    poseWalk.segmentDof.clear();
    poseWalk.segmentSolved.clear();
    poseWalk.mismatch.clear();
    posePreview.paths.clear();
    posePreview.flags.clear();
    posePreview.frames.clear();
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    if(!g || !g->PoseModeActive()) return;

    hGroup hg = g->h;
    std::vector<hEntity> points;
    if(posePreview.group == hg) {
        for(hEntity he : posePreview.points) {
            Entity *e = SK.entity.FindByIdNoOops(he);
            if(e && e->IsPoint()) points.push_back(he);
        }
        posePreview.points = points;
    }
    std::vector<hEntity> groupPoints;
    for(const Entity &e : SK.entity) {
        if(e.group == hg && e.IsPoint()) groupPoints.push_back(e.h);
    }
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
        for(const Entity &e : SK.entity) {
            if(e.group != hg || e.IsPoint() || e.IsNormal() || e.IsWorkplane() || e.IsFace()) {
                continue;
            }
            curves.push_back(e.h);
        }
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

    const int n = g->PoseCount(), steps = g->PoseSteps(), lastK = (n - 1) * steps;
    const double s0 = g->poseS;
    int kmin = (int)floor(min(0.0, s0) * steps + 1e-9),
        kmax = (int)ceil(max(n - 1.0, s0) * steps - 1e-9);
    kmin = max(kmin, -2 * steps);
    kmax = min(kmax, lastK + 2 * steps);
    int count = kmax - kmin + 1;
    posePreview.paths.assign(points.size(), std::vector<Vector>(count));
    posePreview.flags.assign(count, POSE_SAMPLE_OK);
    std::vector<std::vector<Pieces>> curveAt(curves.size(), std::vector<Pieces>(count));
    poseWalk.group = hg;
    poseWalk.segmentDof.assign(n - 1, -1);
    poseWalk.segmentSolved.assign(n - 1, 1);
    poseWalk.mismatch.assign(n, 0);

    std::vector<double> saved;
    for(const Param &p : SK.param) saved.push_back(p.val);
    auto restore = [&]() {
        size_t i = 0;
        for(Param &p : SK.param) p.val = saved[i++];
    };
    // Solve at s, for the move there or for the one given.
    auto solveAt = [&](double s, int segment) {
        Group *gg = SK.GetGroup(hg);
        gg->poseS = s;
        gg->poseSegmentOverride = segment + 1;
        SolveGroup(hg, /*andFindFree=*/false);
        gg = SK.GetGroup(hg);
        int seg = gg->PoseSegment(s);
        gg->poseSegmentOverride = 0;
        bool ok = gg->IsSolvedOkay();
        if(ok) {
            poseWalk.segmentDof[seg] = max(poseWalk.segmentDof[seg], gg->solved.dof);
        } else {
            poseWalk.segmentSolved[seg] = 0;
        }
        return ok;
    };
    auto sample = [&](int k, bool forward) {
        double s = (double)k / steps;
        bool ok, mismatch = false;
        if(k > 0 && k < lastK && k % steps == 0) {
            // Both sides of the pose, in the order that the walk comes to them.
            int j = k / steps;
            bool okBefore = solveAt(s, forward ? j - 1 : j);
            std::vector<Vector> before = positions();
            ok = solveAt(s, forward ? j : j - 1);
            std::vector<Vector> after = positions();
            if(okBefore && ok) {
                for(size_t i = 0; i < before.size(); i++) {
                    if(before[i].Minus(after[i]).Magnitude() > 1e3 * LENGTH_EPS) mismatch = true;
                }
            }
            if(mismatch) poseWalk.mismatch[j] = 1;
        } else {
            ok = solveAt(s, -1);
        }
        int j = k - kmin;
        if(!ok) {
            posePreview.flags[j] = POSE_SAMPLE_FAILED;
        } else if(mismatch) {
            posePreview.flags[j] = POSE_SAMPLE_MISMATCH;
        } else if(k < 0 || k > lastK) {
            posePreview.flags[j] = POSE_SAMPLE_EXTRAPOLATED;
        }
        for(size_t i = 0; i < points.size(); i++) {
            posePreview.paths[i][j] = SK.GetEntity(points[i])->PointGetNum();
        }
        for(size_t i = 0; i < curves.size(); i++) curveAt[i][j] = piecesOf(curves[i]);
    };

    int kstart = max(kmin, min(kmax, (int)floor(s0 * steps + 1e-9)));
    for(int k = kstart; k >= kmin; k--) sample(k, /*forward=*/false);
    restore();
    for(int k = kstart + 1; k <= kmax; k++) sample(k, /*forward=*/true);
    restore();

    // And the solver's results for the group as they were, from the same start.
    SK.GetGroup(hg)->poseS = s0;
    SolveGroup(hg, /*andFindFree=*/false);
    restore();
    if(!previewing) {
        posePreview.paths.clear();
        posePreview.flags.clear();
        return;
    }

    // Of the lines and curves, just those that move; the others would only
    // be drawn over themselves at every step.
    posePreview.frames.assign(count, Pieces());
    for(size_t i = 0; i < curves.size(); i++) {
        const Pieces &first = curveAt[i][0];
        bool moves = false;
        for(int j = 1; j < count && !moves; j++) {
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
        if(!moves) continue;
        for(int j = 0; j < count; j++) {
            Pieces &frame = posePreview.frames[j];
            frame.insert(frame.end(), curveAt[i][j].begin(), curveAt[i][j].end());
        }
    }
}

} // namespace SolveSpace
