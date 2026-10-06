//-----------------------------------------------------------------------------
// The motion tools, for synthesizing and tweaking the moves of the active
// group: design variables, the dimensions of the mechanism that they may
// vary; and sweeping one, to see the moves, and the paths, that each of a
// range of values would make.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

// Its value everywhere: its own, and at every pose, which with all the same
// is what it is through the moves.
bool SolveSpaceUI::SetDesignValue(hConstraint hc, double value) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanBeDesignVariable() || !std::isfinite(value)) return false;
    UndoRemember();
    c = SK.GetConstraint(hc);
    c->valA = value;
    for(int i = 0; i < Group::MAX_POSES; i++) c->poseValue[i] = value;
    MarkGroupDirty(c->group);
    ScheduleShowTW();
    ScheduleShowMW();
    return true;
}

std::vector<hEntity> SolveSpaceUI::FollowedPoints(hGroup hg) {
    std::vector<hEntity> points;
    if(posePreview.group == hg) {
        for(hEntity he : posePreview.points) {
            Entity *e = SK.entity.FindByIdNoOops(he);
            if(e && e->IsPoint()) points.push_back(he);
        }
    }
    if(points.empty() && poseTiming.group == hg) points = poseTiming.points;
    return points;
}

// From blue, for the first, through green, to red, for the last.
RgbaColor SolveSpaceUI::SweepColor(size_t i, size_t count) {
    double t = (count > 1) ? (double)i / (double)(count - 1) : 0;
    double h = (1 - t) * 4, s = 0.85, v = 1;
    int sector = (int)floor(h);
    double f = h - sector, p = v * (1 - s), q = v * (1 - s * f), u = v * (1 - s * (1 - f));
    double r, g, b;
    switch(sector) {
        case 0:  r = v; g = u; b = p; break;
        case 1:  r = q; g = v; b = p; break;
        case 2:  r = p; g = v; b = u; break;
        case 3:  r = p; g = q; b = v; break;
        default: r = u; g = p; b = v; break;
    }
    return RgbaColor::FromFloat((float)r, (float)g, (float)b);
}

bool SolveSpaceUI::StartDesignSweep(hConstraint var, double from, double to, int count) {
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    Constraint *c = SK.constraint.FindByIdNoOops(var);
    if(!g || !g->PoseModeActive() || g->PoseCount() < 2) {
        Error(_("Sweep a design variable of the active group, in pose mode, once it has two "
                "poses or more."));
        return false;
    }
    if(!c || c->group != g->h || !c->designVar || !c->CanBeDesignVariable()) {
        Error(_("Only a design variable of the active group can be swept."));
        return false;
    }
    if(count < 2 || count > 50 || !std::isfinite(from) || !std::isfinite(to) || from == to) {
        Error(_("A sweep is of from 2 to 50 values, from one to another."));
        return false;
    }
    std::vector<hEntity> points = FollowedPoints(g->h);
    if(points.empty()) {
        Error(_("Preview the paths of some points first, for the sweep to show how they "
                "would go."));
        return false;
    }
    StopDesignSweep();
    ClearDesignSweep();
    designSweep.group = g->h;
    designSweep.var = var;
    designSweep.from = from;
    designSweep.to = to;
    designSweep.count = count;
    designSweep.points = points;
    designSweep.running = true;
    if(!designSweep.timer) {
        designSweep.timer = Platform::CreateTimer();
        designSweep.timer->onTimeout = [this] {
            if(StepDesignSweep()) designSweep.timer->RunAfter(1);
            GW.Invalidate();
            ScheduleShowTW();
        };
    }
    designSweep.timer->RunAfter(1);
    return true;
}

bool SolveSpaceUI::StepDesignSweep() {
    auto &sw = designSweep;
    if(!sw.running) return false;
    Group *g = SK.group.FindByIdNoOops(sw.group);
    Constraint *c = SK.constraint.FindByIdNoOops(sw.var);
    if(!g || g->h != GW.activeGroup || !g->PoseModeActive() || !c) {
        StopDesignSweep();
        return false;
    }
    size_t i = sw.runs.size();
    if(i >= (size_t)sw.count) {
        sw.running = false;
        return false;
    }
    DesignSweepRun run = {};
    run.value = sw.from + (sw.to - sw.from) * (double)i / (double)(sw.count - 1);
    PoseWalkResult r;
    run.walked = WalkPoseWith(sw.group, { { sw.var, -1, run.value } }, &r);
    run.solved = run.walked && r.solved;
    run.pastLimit = run.walked && r.PastAnyLimit();
    run.time = r.time;
    for(hEntity he : sw.points) {
        const std::vector<Vector> *path = r.PathOf(he);
        run.paths.push_back(path ? *path : std::vector<Vector>());
    }
    sw.runs.push_back(std::move(run));
    DrawDesignSweep();
    if(sw.runs.size() >= (size_t)sw.count) sw.running = false;
    return sw.running;
}

void SolveSpaceUI::StopDesignSweep() {
    designSweep.running = false;
}

void SolveSpaceUI::ClearDesignSweep() {
    StopDesignSweep();
    if(!designSweep.overlay.empty()) GW.RemoveOverlay(designSweep.overlay);
    designSweep.overlay.clear();
    designSweep.runs.clear();
    designSweep.points.clear();
}

// Each walk's paths, as far as each was solved, in its colour.
void SolveSpaceUI::DrawDesignSweep() {
    auto &sw = designSweep;
    Constraint *c = SK.constraint.FindByIdNoOops(sw.var);
    std::string name = "sweep of " + (c ? c->DescriptionString() : std::string("?"));
    if(!sw.overlay.empty() && sw.overlay != name) GW.RemoveOverlay(sw.overlay);
    sw.overlay = name;
    std::vector<GraphicsWindow::OverlayLine> lines;
    for(size_t i = 0; i < sw.runs.size(); i++) {
        RgbaColor color = SweepColor(i, (size_t)sw.count);
        for(const std::vector<Vector> &path : sw.runs[i].paths) {
            GraphicsWindow::OverlayLine line = { {}, color, 1.5 };
            for(const Vector &p : path) {
                if(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
                    line.points.push_back(p);
                    continue;
                }
                if(line.points.size() > 1) lines.push_back(line);
                line.points.clear();
            }
            if(line.points.size() > 1) lines.push_back(line);
        }
    }
    GW.SetOverlay(name, std::move(lines));
}

bool SolveSpaceUI::ApplyDesignSweep(size_t run) {
    if(run >= designSweep.runs.size()) return false;
    return SetDesignValue(designSweep.var, designSweep.runs[run].value);
}

// The paths of the points followed, as the moves were walked, made into
// geometry: in a sketch of its own, after the group, for what's to be made
// from them, as a cam's slot, a guard, or a drawing. Each move's path a chain
// of splines through every step of the walk, as many points at most in each
// as a spline has, each going on from the last in the same direction; and in
// the group's workplane, if it has one.
static const int PATH_SPLINE_STEPS = 9;
static hRequest AddPathSpline(const std::vector<Vector> &through, Vector startHandle,
                              Vector endHandle, hEntity workplane) {
    Request r = {};
    r.group = SS.GW.activeGroup;
    r.workplane = workplane;
    r.type = Request::Type::CUBIC;
    r.construction = false;
    r.extraPoints = (int)through.size() - 2;
    SK.request.AddAndAssignId(&r);
    r.Generate(&SK.entity, &SK.param);
    std::vector<Vector> points;
    points.push_back(through.front());
    points.push_back(startHandle);
    points.insert(points.end(), through.begin() + 1, through.end() - 1);
    points.push_back(endHandle);
    points.push_back(through.back());
    for(size_t i = 0; i < points.size(); i++) {
        SK.GetEntity(r.h.entity(1 + (int)i))->PointForceTo(points[i]);
    }
    return r.h;
}

std::vector<hConstraint> SolveSpaceUI::PoseExportedJoints(hGroup hg) {
    std::vector<hConstraint> joints, drivers;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || poseTiming.group != hg) return joints;
    int n = g->PoseCount();
    for(hConstraint hc : poseTiming.dims) {
        Constraint *c = SK.GetConstraint(hc);
        bool drives = false;
        for(int to = 1; to < n && !drives; to++) {
            drives = (c->TimedStateIn(to) == Constraint::POSE_DRIVES);
        }
        if(!drives) continue;
        drivers.push_back(hc);
        if(c->IsJointAngle()) joints.push_back(hc);
    }
    return joints.empty() ? drivers : joints;
}

// A joint's name: its alias, if it has one, or as it's described.
static std::string JointName(hConstraint hc) {
    Constraint *c = SK.GetConstraint(hc);
    return c->alias.empty() ? c->DescriptionString() : c->alias;
}

// Its value, speed or acceleration in SI units, as a robot's are, radians and
// metres; or in degrees and millimetres, as a hobby servo's are.
static double InSI(const Constraint *c, double v) {
    if(c->type == Constraint::Type::ANGLE) return v * PI / 180;
    if(c->ValueIsDistance()) return v / 1000;
    return v;
}
static const char *UnitSI(const Constraint *c) {
    if(c->type == Constraint::Type::ANGLE) return "rad";
    if(c->ValueIsDistance()) return "m";
    return "";
}
static const char *UnitPlain(const Constraint *c) {
    if(c->type == Constraint::Type::ANGLE) return "degrees";
    if(c->ValueIsDistance()) return "mm";
    return "";
}

std::string SolveSpaceUI::PoseTrajectoryText(hGroup hg, TrajectoryFormat format, double dt,
                                             std::string *why) {
    std::string unused;
    if(!why) why = &unused;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || !g->PoseModeActive() || !PoseTimingReady(hg)) {
        *why = "the moves aren't timed: turn on pose mode, with two poses or more";
        return "";
    }
    if(!(dt > 0)) {
        *why = "the time between samples must be more than zero";
        return "";
    }
    std::vector<hConstraint> joints = PoseExportedJoints(hg);
    std::vector<hEntity> tracked;
    if(format == TrajectoryFormat::GCODE) {
        std::vector<hEntity> followed = FollowedPoints(hg);
        if(followed.empty()) {
            *why = "no point is followed: preview the path of the one to export";
            return "";
        }
        tracked.push_back(followed[0]);
    } else if(joints.empty()) {
        *why = "nothing drives the moves";
        return "";
    }
    PoseTrajectory tr = SamplePoseTrajectoryEvery(hg, dt, tracked);
    if(!tr.solved || tr.time.empty()) {
        *why = "the moves can't be solved all the way";
        return "";
    }
    // Of each joint, which of the dimensions sampled it is.
    std::vector<size_t> of;
    for(hConstraint hc : joints) {
        of.push_back(std::find(tr.dims.begin(), tr.dims.end(), hc) - tr.dims.begin());
    }
    size_t count = tr.time.size();
    std::string source = saveFile.IsEmpty() ? std::string("an unsaved sketch")
                                            : saveFile.FileName();
    std::string about = ssprintf("from %s, group %s, every %.6g s, %d samples, %.6g s in all",
                                 source.c_str(), g->DescriptionString().c_str(), dt,
                                 (int)count, tr.time.back());
    std::string out;
    switch(format) {
        case TrajectoryFormat::ROS_JSON: {
            // A trajectory_msgs/JointTrajectory, in SI units.
            out += "{\n  \"joint_names\": [";
            for(size_t j = 0; j < joints.size(); j++) {
                out += ssprintf("%s\"%s\"", j ? ", " : "", JointName(joints[j]).c_str());
            }
            out += "],\n  \"points\": [\n";
            for(size_t i = 0; i < count; i++) {
                std::string pos, vel, acc;
                for(size_t j = 0; j < joints.size(); j++) {
                    const Constraint *c = SK.GetConstraint(joints[j]);
                    const char *sep = j ? ", " : "";
                    pos += ssprintf("%s%.9g", sep, InSI(c, tr.value[of[j]][i]) + 0.0);
                    vel += ssprintf("%s%.9g", sep, InSI(c, tr.speed[of[j]][i]) + 0.0);
                    acc += ssprintf("%s%.9g", sep, InSI(c, tr.accel[of[j]][i]) + 0.0);
                }
                double t = tr.time[i];
                long long sec = (long long)floor(t);
                long long nsec = (long long)llround((t - sec) * 1e9);
                if(nsec >= 1000000000) {
                    sec++;
                    nsec -= 1000000000;
                }
                out += ssprintf("    {\"positions\": [%s], \"velocities\": [%s], "
                                "\"accelerations\": [%s], "
                                "\"time_from_start\": {\"sec\": %lld, \"nanosec\": %lld}}%s\n",
                                pos.c_str(), vel.c_str(), acc.c_str(), sec, nsec,
                                (i + 1 < count) ? "," : "");
            }
            out += "  ]\n}\n";
            break;
        }

        case TrajectoryFormat::ARDUINO: {
            out += "// The moves of a SolveSpace sketch, " + about + ".\n";
            out += "// Each row is where the joints are at a sample, in order:\n";
            for(hConstraint hc : joints) {
                const Constraint *c = SK.GetConstraint(hc);
                std::string unit = UnitPlain(c);
                out += "//   " + JointName(hc) + (unit.empty() ? "" : ", in " + unit) + "\n";
            }
            out += "#pragma once\n"
                   "#if defined(__AVR__)\n#include <avr/pgmspace.h>\n#else\n#define PROGMEM\n"
                   "#endif\n\n";
            out += ssprintf("#define TRAJECTORY_SAMPLES %d\n#define TRAJECTORY_JOINTS %d\n",
                            (int)count, (int)joints.size());
            out += ssprintf("static const float TRAJECTORY_DT = %.9gf; // seconds\n\n", dt);
            out += "static const float trajectory[TRAJECTORY_SAMPLES][TRAJECTORY_JOINTS] "
                   "PROGMEM = {\n";
            for(size_t i = 0; i < count; i++) {
                out += "    { ";
                for(size_t j = 0; j < joints.size(); j++) {
                    out += ssprintf("%s%.6ff", j ? ", " : "", tr.value[of[j]][i] + 0.0);
                }
                out += ssprintf(" }%s\n", (i + 1 < count) ? "," : "");
            }
            out += "};\n";
            break;
        }

        case TrajectoryFormat::URSCRIPT: {
            // Six joints, as a UR arm has; those there aren't, at zero.
            out += "# The moves of a SolveSpace sketch, " + about + ".\n";
            out += "# Joints, in radians:";
            for(size_t j = 0; j < 6; j++) {
                out += (j < joints.size()) ? " " + JointName(joints[j]) : std::string(" 0");
                out += (j < 5) ? "," : "\n";
            }
            if(joints.size() > 6) {
                out += ssprintf("# (of %d joints, only the first six)\n", (int)joints.size());
            }
            auto q = [&](size_t i) {
                std::string s = "[";
                for(size_t j = 0; j < 6; j++) {
                    double v = (j < joints.size())
                        ? InSI(SK.GetConstraint(joints[j]), tr.value[of[j]][i]) : 0;
                    s += ssprintf("%s%.6f", j ? ", " : "", v + 0.0);
                }
                return s + "]";
            };
            out += "def solvespace_moves():\n";
            out += "  movej(" + q(0) + ", a=1.0, v=0.5)\n";
            for(size_t i = 1; i < count; i++) {
                out += "  servoj(" + q(i) +
                       ssprintf(", t=%.6g, lookahead_time=0.1, gain=300)\n",
                                tr.time[i] - tr.time[i - 1]);
            }
            out += "  stopj(2.0)\nend\nsolvespace_moves()\n";
            break;
        }

        case TrajectoryFormat::GCODE: {
            // In the group's workplane, if it has one, or else as in 3d; in
            // millimetres, at the speed the point goes.
            Entity *w = SK.entity.FindByIdNoOops(g->activeWorkplane);
            bool planar = w && w->IsWorkplane();
            Vector origin = Vector::From(0, 0, 0), u = Vector::From(1, 0, 0),
                   v = Vector::From(0, 1, 0), nn = Vector::From(0, 0, 1);
            if(planar) {
                origin = w->WorkplaneGetOffset();
                Quaternion qw = w->Normal()->NormalGetNum();
                u = qw.RotationU();
                v = qw.RotationV();
                nn = qw.RotationN();
            }
            auto at = [&](size_t i) {
                Vector p = tr.trackedWhere[0][i].Minus(origin);
                return Vector::From(p.Dot(u), p.Dot(v), p.Dot(nn));
            };
            out += "; The path of " + PosePointName(tracked[0], {}) +
                   " through the moves of a SolveSpace sketch,\n; " + about + ".\n";
            out += planar ? "; In the group's workplane.\n" : "; In 3d.\n";
            out += "G21 ; millimetres\nG90 ; absolute\n";
            Vector p0 = at(0);
            out += ssprintf("G0 X%.4f Y%.4f Z%.4f\n", p0.x + 0.0, p0.y + 0.0, p0.z + 0.0);
            for(size_t i = 1; i < count; i++) {
                Vector p = at(i), before = at(i - 1);
                double step = tr.time[i] - tr.time[i - 1];
                double feed = (step > 0) ? p.Minus(before).Magnitude() / step * 60 : 0;
                // Not standing still, which is no feed at all.
                feed = max(feed, 1.0);
                out += ssprintf("G1 X%.4f Y%.4f Z%.4f F%.1f\n", p.x + 0.0, p.y + 0.0,
                                p.z + 0.0, feed);
            }
            out += "M2\n";
            break;
        }
    }
    return out;
}

bool SolveSpaceUI::ExportPoseTrajectoryAs(hGroup hg, TrajectoryFormat format, double dt,
                                          const Platform::Path &path) {
    std::string why;
    std::string text = PoseTrajectoryText(hg, format, dt, &why);
    if(text.empty()) {
        Error(_("Couldn't export the moves: %s."), why.c_str());
        return false;
    }
    if(!Platform::WriteFile(path, text)) {
        Error(_("Couldn't write to '%s'."), path.raw.c_str());
        return false;
    }
    return true;
}

bool SolveSpaceUI::MakePathsIntoSplines(hGroup hg) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg != GW.activeGroup || !g->PoseModeActive()) {
        Error(_("Make the paths of the active group, in pose mode, into geometry."));
        return false;
    }
    if(poseWalk.group != hg || poseWalk.dirty) {
        poseWalk.dirty = true;
        UpdatePoseWalk();
    }
    std::vector<hEntity> points = FollowedPoints(hg);
    if(points.empty() || poseWalk.group != hg) {
        Error(_("Preview the paths of some points first, to make them into geometry."));
        return false;
    }
    int n = g->PoseCount(), steps = g->PoseSteps();
    // Each stretch along a move with each of its steps solved, from one end of
    // a spline to the other.
    struct Piece {
        std::vector<Vector> through;
        Vector              startHandle, endHandle;
        bool                joinsLast;
    };
    std::vector<Piece> pieces;
    auto finite = [](Vector v) {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    for(hEntity he : points) {
        size_t i = std::find(poseWalk.points.begin(), poseWalk.points.end(), he) -
                   poseWalk.points.begin();
        if(i >= poseWalk.pointsAt.size()) continue;
        const std::vector<Vector> &y = poseWalk.pointsAt[i];
        bool last = false;
        for(int m = 0; m + 1 < n; m++) {
            int k0 = m * steps, k1 = (m + 1) * steps;
            if(k1 >= (int)y.size()) break;
            // As far as it goes, if it goes at all.
            double along = 0;
            for(int k = k0; k < k1; k++) {
                if(finite(y[k]) && finite(y[k + 1])) along += y[k + 1].Minus(y[k]).Magnitude();
            }
            if(along < 1e3 * LENGTH_EPS) {
                last = false;
                continue;
            }
            // How fast it goes at step k, along the move: from the steps either
            // side, or at its ends, the one inside.
            auto rate = [&](int k) {
                int lo = (k > k0 && finite(y[k - 1])) ? k - 1 : k,
                    hi = (k < k1 && finite(y[k + 1])) ? k + 1 : k;
                if(hi == lo) return Vector::From(0, 0, 0);
                return y[hi].Minus(y[lo]).ScaledBy(1.0 / (hi - lo));
            };
            int chunks = (steps + PATH_SPLINE_STEPS - 1) / PATH_SPLINE_STEPS;
            for(int c = 0; c < chunks; c++) {
                int a = k0 + (int)floor((double)steps * c / chunks + 0.5),
                    b = k0 + (int)floor((double)steps * (c + 1) / chunks + 0.5);
                // Broken where it couldn't be solved.
                int from = a;
                for(int k = a; k <= b + 1; k++) {
                    bool end = (k > b) || !finite(y[k]);
                    if(!end) continue;
                    int to = k - 1;
                    if(to - from >= 1) {
                        Piece p;
                        for(int j = from; j <= to; j++) p.through.push_back(y[j]);
                        p.startHandle = y[from].Plus(rate(from).ScaledBy(1.0 / 3));
                        p.endHandle = y[to].Minus(rate(to).ScaledBy(1.0 / 3));
                        p.joinsLast = last && from == a;
                        pieces.push_back(p);
                        last = (to == b);
                    } else {
                        last = false;
                    }
                    from = k + 1;
                }
            }
        }
    }
    if(pieces.empty()) {
        Error(_("The points followed don't move along the moves."));
        return false;
    }
    hEntity workplane = Entity::FREE_IN_3D;
    if(Entity *w = SK.entity.FindByIdNoOops(g->activeWorkplane)) {
        if(w->IsWorkplane()) workplane = w->h;
    }

    // A sketch in 3d, as Group::MenuGroup makes one, after the group, and
    // active.
    GW.ClearSelection();
    UndoRemember();
    Group ng = {};
    ng.visible = true;
    ng.color = RGBi(100, 100, 100);
    ng.scale = 1;
    ng.type = Group::Type::DRAWING_3D;
    ng.name = "paths";
    bool afterActive = false;
    for(hGroup h : SK.groupOrder) {
        Group *gi = SK.GetGroup(h);
        if(afterActive) gi->order += 1;
        if(gi->h == hg) {
            ng.order = gi->order + 1;
            afterActive = true;
        }
    }
    SK.group.AddAndAssignId(&ng);
    SK.GetGroup(ng.h)->clean = false;
    GW.activeGroup = ng.h;
    GenerateAll();
    Group *paths = SK.GetGroup(ng.h);
    paths->Activate();
    hRequest before = {};
    for(const Piece &p : pieces) {
        hRequest hr = AddPathSpline(p.through, p.startHandle, p.endHandle, workplane);
        if(p.joinsLast && before.v) {
            // In the workplane they're in, if any, or the points being in it
            // would make one of the equations the same as theirs.
            Constraint c = {};
            c.group = ng.h;
            c.workplane = workplane;
            c.type = Constraint::Type::POINTS_COINCIDENT;
            c.ptA = before.entity(4 + SK.GetRequest(before)->extraPoints);
            c.ptB = hr.entity(1);
            Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
        }
        before = hr;
    }
    MarkGroupDirty(ng.h);
    GenerateAll(Generate::ALL);
    if(GW.window) TextWindow::ScreenSelectGroup(0, ng.h.v);
    ScheduleShowTW();
    return true;
}

} // namespace SolveSpace
