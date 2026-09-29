//-----------------------------------------------------------------------------
// Poses. A group can be taught two, A and B, each the values of all of its
// dimensions. In pose mode, each of those dimensions holds the value that is
// the same fraction S of the way from its value in A to its value in B, so
// that as S goes from 0 to 1 the whole group moves from one pose to the other,
// every dimension in proportion: for joint angles, a move in joint space. S
// can be set, stepped, played, or dragged, and the paths that some points take
// can be previewed.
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

// Record the values of all the dimensions of the group as pose A or B. The
// group is then at that pose, so that nothing moves.
void SolveSpaceUI::TeachPose(hGroup hg, int which) {
    Group *g = SK.GetGroup(hg);
    UndoRemember();
    for(Constraint &c : SK.constraint) {
        if(c.group != hg || !c.HasLabel() || c.type == Constraint::Type::COMMENT) continue;
        double v = CurrentValue(c);
        if(which == Group::POSE_A) {
            c.poseA = v;
        } else {
            c.poseB = v;
        }
        c.poseTaught |= which;
    }
    g->posesTaught |= which;
    g->poseS = (which == Group::POSE_A) ? 0 : 1;
    MarkGroupDirty(hg);
    // Solve now, so that the parameter for S exists as soon as it's needed.
    GenerateAll();
}

// Turning pose mode on puts the dimensions at their values for S, from
// wherever they are, in steps, so that joint angles turn the right way there.
// Turning it off leaves each at the value it has.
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

    const int both = Group::POSE_A | Group::POSE_B;
    if((g->posesTaught & both) != both) {
        Error(_("Teach the group both of its poses first: set its dimensions for "
                "the first pose and choose Analyze -> Teach Pose A (Ctrl+Shift+J), "
                "then for the second and choose Teach Pose B (Ctrl+Shift+K). "
                "They're also on the group's page in the Property Browser."));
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
        if(c.group != hg || !c.CanBePosed()) continue;
        if((c.poseTaught & both) != both) continue;
        double to = c.poseA + s * (c.poseB - c.poseA);
        if(!c.ValueCanBeNegative() && to <= LENGTH_EPS) {
            Error(_("At S = %.3f, %s would be %s, but what it measures can't be zero or "
                    "negative. Move S back between the poses first."),
                  s, c.DescriptionString().c_str(), ValueString(c, to).c_str());
            return;
        }
        double from = CurrentValue(c);
        moves.push_back({ c.h, from, to });
        if(c.IsJointAngle()) {
            steps = max(steps, (int)ceil(fabs(to - from) / MAX_JOINT_STEP));
        }
    }

    UndoRemember();
    posePreview.hold = true;
    for(int i = 1; i <= steps; i++) {
        for(const Move &m : moves) {
            Constraint *c = SK.constraint.FindByIdNoOops(m.h);
            if(c) c->valA = (i == steps) ? m.to : m.from + (m.to - m.from) * i / steps;
        }
        MarkGroupDirty(hg);
        GenerateAll();
    }
    posePreview.hold = false;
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

    int steps = max(1, (int)ceil(fabs(s1 - s0) * g->PoseSteps() - 1e-9));
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !(c.IsPosed() || c.JointLeader())) continue;
        double from = c.ValueAtPose(s0), to = c.ValueAtPose(s1);
        if(!c.ValueCanBeNegative() && to <= LENGTH_EPS) {
            Error(_("At S = %.3f, %s would be %s, but what it measures can't be zero or "
                    "negative."),
                  s1, c.DescriptionString().c_str(), ValueString(c, to).c_str());
            return false;
        }
        if(c.IsJointAngle()) {
            steps = max(steps, (int)ceil(fabs(to - from) / MAX_JOINT_STEP));
        }
    }

    // S changing doesn't change the paths that points take between the poses.
    posePreview.hold = true;
    bool ok = true;
    for(int i = 1; i <= steps && ok; i++) {
        SK.GetGroup(hg)->poseS = (i == steps) ? s1 : s0 + (s1 - s0) * i / steps;
        MarkGroupDirty(hg);
        GenerateAll();
        ok = SK.GetGroup(hg)->IsSolvedOkay();
    }
    posePreview.hold = false;
    return ok;
}

// Step S to the next of the steps between the poses, either way.
void SolveSpaceUI::StepPose(hGroup hg, int direction) {
    Group *g = SK.GetGroup(hg);
    if(!g->PoseModeActive()) return;
    int steps = g->PoseSteps();
    double k = g->poseS * steps;
    double next = (direction > 0) ? floor(k + 1e-6) + 1 : ceil(k - 1e-6) - 1;
    UndoRemember();
    MovePoseTo(hg, next / steps);
}

// Play the move a step at a time, towards the other pose; or stop playing it.
void SolveSpaceUI::TogglePosePlay(hGroup hg) {
    if(posePlay.playing) {
        StopPosePlay();
        return;
    }
    Group *g = SK.GetGroup(hg);
    if(!g->PoseModeActive()) {
        Error(_("Turn on pose mode to play the move between the poses."));
        return;
    }

    UndoRemember();
    posePlay.playing = true;
    posePlay.group = hg;
    if(g->poseS >= 1 - 1e-6) {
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
        double s = g->poseS;
        if(s > 1) posePlay.direction = -1;
        if(s < 0) posePlay.direction = 1;
        double k = s * steps;
        double next = (posePlay.direction > 0) ? floor(k + 1e-6) + 1 : ceil(k - 1e-6) - 1;
        next = max(0.0, min(1.0, next / steps));
        if(!MovePoseTo(posePlay.group, next)) {
            StopPosePlay();
            Error(_("Stopped playing at S = %.3f, where the sketch can't be solved."),
                  SK.GetGroup(posePlay.group)->poseS);
            return;
        }
        if(next <= 0 || next >= 1) {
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

int SolveSpaceUI::PoseDimensionsThatDiffer(hGroup hg) {
    const int both = Group::POSE_A | Group::POSE_B;
    int n = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !c.CanBePosed() || (c.poseTaught & both) != both) continue;
        if(fabs(c.poseB - c.poseA) > 1e-9) n++;
    }
    return n;
}

void SolveSpaceUI::ClearPosePreview() {
    posePreview.group = {};
    posePreview.points.clear();
    posePreview.paths.clear();
    posePreview.flags.clear();
    posePreview.dirty = false;
}

// Preview the paths of the selected points, and of the ends of the selected
// lines and arcs, as the group moves between its poses; or stop.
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
    if(points.empty()) {
        Error(_("Select the points, or the lines or arcs whose ends are the points, "
                "to preview the paths of."));
        return;
    }

    ClearPosePreview();
    posePreview.group = hg;
    posePreview.points = points;
    posePreview.dirty = true;
    UpdatePosePreview();
    GW.ClearSelection();
    GW.Invalidate();
}

// Find the paths for the preview: solve the group at each step of S between
// the poses, and beyond them to S if it's outside, and record where each
// point is. Then put everything back as it was. The steps go outward from
// where S is now, each starting from the last, as a move would.
void SolveSpaceUI::UpdatePosePreview() {
    if(!posePreview.group.v || !posePreview.dirty || posePreview.hold) return;
    Group *g = SK.group.FindByIdNoOops(posePreview.group);
    if(!g) {
        ClearPosePreview();
        return;
    }
    posePreview.paths.clear();
    posePreview.flags.clear();
    if(!g->PoseModeActive()) return;
    // Not while dragging; it's done again once the drag has finished.
    if(GW.pending.operation == GraphicsWindow::Pending::DRAGGING_POINTS) return;

    std::vector<hEntity> points;
    for(hEntity he : posePreview.points) {
        Entity *e = SK.entity.FindByIdNoOops(he);
        if(e && e->IsPoint()) points.push_back(he);
    }
    posePreview.points = points;
    if(points.empty()) {
        ClearPosePreview();
        return;
    }

    hGroup hg = g->h;
    const int steps = g->PoseSteps();
    const double s0 = g->poseS;
    int kmin = (int)floor(min(0.0, s0) * steps + 1e-9),
        kmax = (int)ceil(max(1.0, s0) * steps - 1e-9);
    kmin = max(kmin, -2 * steps);
    kmax = min(kmax, 3 * steps);
    int n = kmax - kmin + 1;
    posePreview.paths.assign(points.size(), std::vector<Vector>(n));
    posePreview.flags.assign(n, POSE_SAMPLE_OK);

    std::vector<double> saved;
    for(const Param &p : SK.param) saved.push_back(p.val);
    auto restore = [&]() {
        size_t i = 0;
        for(Param &p : SK.param) p.val = saved[i++];
    };
    auto sample = [&](int k) {
        SK.GetGroup(hg)->poseS = (double)k / steps;
        SolveGroup(hg, /*andFindFree=*/false);
        int j = k - kmin;
        if(!SK.GetGroup(hg)->IsSolvedOkay()) {
            posePreview.flags[j] = POSE_SAMPLE_FAILED;
        } else if(k < 0 || k > steps) {
            posePreview.flags[j] = POSE_SAMPLE_EXTRAPOLATED;
        }
        for(size_t i = 0; i < points.size(); i++) {
            posePreview.paths[i][j] = SK.GetEntity(points[i])->PointGetNum();
        }
    };

    int kstart = max(kmin, min(kmax, (int)floor(s0 * steps + 1e-9)));
    for(int k = kstart; k >= kmin; k--) sample(k);
    restore();
    for(int k = kstart + 1; k <= kmax; k++) sample(k);
    restore();

    // And the solver's results for the group as they were, from the same start.
    SK.GetGroup(hg)->poseS = s0;
    SolveGroup(hg, /*andFindFree=*/false);
    restore();
    posePreview.dirty = false;
}

} // namespace SolveSpace
