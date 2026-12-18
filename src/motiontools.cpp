//-----------------------------------------------------------------------------
// The motion tools, for synthesizing and tweaking the moves of the active
// group: design variables, the dimensions of the mechanism that they may
// vary; and sweeping one, to see the moves, and the paths, that each of a
// range of values would make.
//-----------------------------------------------------------------------------
#include <array>
#include <cstring>
#include <unordered_map>
#include <unordered_set>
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
    SetStatus("motion.sweep", ssprintf("design sweep: walking 1 of %d", count));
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
        StopDesignSweep();
        return false;
    }
    DesignSweepRun run = {};
    run.value = sw.from + (sw.to - sw.from) * (double)i / (double)(sw.count - 1);
    // The group's own moves; or each of its motion sets', those with moves,
    // all of which must work, the time that of them all together.
    std::vector<int> sets = { -1 };
    if(sw.everySet && g->motionSets.size() > 1) {
        sets.clear();
        for(int k = 0; k < (int)g->motionSets.size(); k++) {
            int n = 0;
            int taught = (k == g->activeMotionSet) ? g->posesTaught : g->motionSets[k].posesTaught;
            while(n < Group::MAX_POSES && (taught & (1 << n))) n++;
            if(n >= 2) sets.push_back(k);
        }
    }
    run.walked = run.solved = true;
    for(int k : sets) {
        PoseWalkResult r;
        bool walked = (k < 0) ? WalkPoseWith(sw.group, { { sw.var, -1, run.value } }, &r)
                              : WalkMotionSet(sw.group, k, { { sw.var, -1, run.value } }, &r);
        run.walked = run.walked && walked;
        run.solved = run.solved && walked && r.solved;
        run.pastLimit = run.pastLimit || (walked && r.PastAnyLimit());
        run.time += r.time;
        for(hEntity he : sw.points) {
            const std::vector<Vector> *path = r.PathOf(he);
            run.paths.push_back(path ? *path : std::vector<Vector>());
        }
    }
    sw.runs.push_back(std::move(run));
    DrawDesignSweep();
    if(sw.runs.size() >= (size_t)sw.count) {
        StopDesignSweep();
    } else {
        SetStatus("motion.sweep", ssprintf("design sweep: walking %d of %d",
                                           (int)sw.runs.size() + 1, sw.count));
    }
    return sw.running;
}

void SolveSpaceUI::StopDesignSweep() {
    designSweep.running = false;
    SetStatus("motion.sweep", "");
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

//-----------------------------------------------------------------------------
// A distance between two points made a signed one, along the line that one of
// them slides on, as a position along a rail is: so that it can be zero, and
// go on past, to the other side, which how far apart they are can't.
//-----------------------------------------------------------------------------

// The line it's along: the one given, or one that either of its points is
// constrained to be on.
hEntity SolveSpaceUI::RailOfDistance(hConstraint hc, hEntity line) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || c->type != Constraint::Type::PT_PT_DISTANCE || c->JointLeader()) {
        return Entity::NO_ENTITY;
    }
    if(Entity *e = SK.entity.FindByIdNoOops(line)) {
        return (e->type == Entity::Type::LINE_SEGMENT) ? e->h : Entity::NO_ENTITY;
    }
    for(const Constraint &o : SK.constraint) {
        if(o.type != Constraint::Type::PT_ON_LINE) continue;
        if(o.ptA != c->ptA && o.ptA != c->ptB) continue;
        Entity *e = SK.entity.FindByIdNoOops(o.entityA);
        if(e && e->type == Entity::Type::LINE_SEGMENT) return e->h;
    }
    return Entity::NO_ENTITY;
}

// What to do instead, for one that's asked to be zero or negative, which how
// far apart two points are can't be; or nothing, for anything else.
std::string SolveSpaceUI::HowToMakeSigned(hConstraint hc) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || c->type != Constraint::Type::PT_PT_DISTANCE || c->JointLeader()) return "";
    if(RailOfDistance(hc).v) {
        return _(" To let it be zero or past, as a position along a rail, make it signed: "
                 "right-click it, Make Signed Along Its Line.");
    }
    return _(" To let it be zero or past, as a position along a rail, make it signed: select "
             "it and the line it moves along, then Motion > Make Distance Signed Along Its "
             "Line.");
}

// From its first point to its second, along the line, as a projected
// distance is; at each pose of each motion set, from how far apart they were
// taught there, on the side they are now, or, for a line off the other point,
// as walked there. Its limits likewise; and then shown and typed with its
// sign.
bool SolveSpaceUI::MakeDistanceSigned(hConstraint hc, hEntity line) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || c->type != Constraint::Type::PT_PT_DISTANCE || c->JointLeader()) {
        Error(_("Choose a distance between two points, to measure along a line instead, "
                "with its sign."));
        return false;
    }
    line = RailOfDistance(hc, line);
    if(!line.v) {
        Error(_("Neither of its points is constrained to be on a line, to measure it along; "
                "select the line that it moves along too."));
        return false;
    }
    hGroup hg = c->group;
    Entity *l = SK.GetEntity(line);
    hEntity pa = c->ptA, pb = c->ptB, l0 = l->point[0], l1 = l->point[1];
    // The line's way, as its vector is, which the projected distance is along:
    // from its second point to its first.
    auto along = [](Vector a, Vector b, Vector p0, Vector p1) {
        Vector d = p0.Minus(p1);
        double m = d.Magnitude();
        if(m < LENGTH_EPS) return (double)NAN;
        return b.Minus(a).Dot(d.ScaledBy(1 / m));
    };
    auto now = [](hEntity he) { return SK.GetEntity(he)->PointGetNum(); };
    double s = along(now(pa), now(pb), now(l0), now(l1));
    if(!std::isfinite(s)) {
        Error(_("The line it would be measured along has no length."));
        return false;
    }
    // How far the line passes from the other point, which, as that slides
    // along it, is the same; and so, from how far apart they are, how far
    // along, on one side or the other.
    double d = c->MeasuredValue(), sign = (s < 0) ? -1 : 1;
    double offset2 = max(0.0, d * d - s * s);
    bool offRail = sqrt(offset2) > 1e3 * LENGTH_EPS;
    auto fromApart = [&](double v, double side) {
        return side * sqrt(max(0.0, v * v - offset2));
    };

    Group *g = SK.GetGroup(hg);
    int sets = g->MotionSetCount(), own = g->motionSets.empty() ? 0 : g->activeMotionSet;
    std::vector<std::vector<double>> values(sets);
    for(int i = 0; i < sets; i++) {
        g = SK.GetGroup(hg);
        const double *apart = NULL;
        int taught = 0;
        if(i == own) {
            apart = SK.GetConstraint(hc)->poseValue;
            taught = SK.GetConstraint(hc)->poseTaught;
        } else {
            for(const Group::MotionSetDimension &md : g->motionSets[i].dimensions) {
                if(md.constraint != hc.v) continue;
                apart = md.poseValue;
                taught = md.poseTaught;
            }
        }
        if(!apart) continue;
        std::vector<double> kept(apart, apart + Group::MAX_POSES);
        int poses = 0, of = (i == own) ? g->posesTaught : g->motionSets[i].posesTaught;
        while(poses < Group::MAX_POSES && (of & (1 << poses))) poses++;
        // Each pose's value its own, how far apart it was taught; only which
        // side, with the line off the other point, where the point may pass
        // across from it, from the walk: just before the pose, in the move
        // that arrives there, since the one leaving may not be the same there
        // if this is free in it.
        PoseWalkResult r;
        bool walked = offRail && poses >= 2 && WalkMotionSet(hg, i, {}, &r);
        auto at = [&](hEntity he, int k) {
            const std::vector<Vector> *path = walked ? r.PathOf(he) : NULL;
            if(!path) return now(he);
            if(k < 0 || k >= (int)path->size()) return Vector::From(NAN, NAN, NAN);
            return (*path)[k];
        };
        values[i].assign(Group::MAX_POSES, 0);
        for(int j = 0; j < Group::MAX_POSES; j++) {
            if(!(taught & (1 << j))) {
                values[i][j] = kept[j];
                continue;
            }
            double side = sign;
            if(walked && j < poses) {
                int k = (j == 0) ? min(1, (poses - 1) * r.steps) : j * r.steps - 1;
                double v = along(at(pa, k), at(pb, k), at(l0, k), at(l1, k));
                if(std::isfinite(v) && fabs(v) > 1e3 * LENGTH_EPS) side = (v < 0) ? -1 : 1;
            }
            values[i][j] = fromApart(kept[j], side);
        }
    }

    // Measured the way that it's positive now, so that what it shows doesn't
    // change: from the second point to the first, if that's the way.
    double flip = (s < 0) ? -1 : 1;
    UndoRemember();
    c = SK.GetConstraint(hc);
    c->type = Constraint::Type::PROJ_PT_DISTANCE;
    c->entityA = line;
    c->signedValue = 1;
    if(flip < 0) std::swap(c->ptA, c->ptB);
    c->valA = flip * s;
    for(int i = 0; i < sets; i++) {
        for(double &v : values[i]) v *= flip;
    }
    if(!values[own].empty()) {
        for(int j = 0; j < Group::MAX_POSES; j++) c->poseValue[j] = values[own][j];
    }
    g = SK.GetGroup(hg);
    for(int i = 0; i < (int)g->motionSets.size(); i++) {
        if(i == own || values[i].empty()) continue;
        for(Group::MotionSetDimension &md : g->motionSets[i].dimensions) {
            if(md.constraint != hc.v) continue;
            for(int j = 0; j < Group::MAX_POSES; j++) md.poseValue[j] = values[i][j];
        }
    }
    // Its limits on how far apart they may be, as how far along, on the side
    // it's on.
    if(c->limits & Constraint::LIMIT_MIN) c->limitMin = flip * fromApart(c->limitMin, sign);
    if(c->limits & Constraint::LIMIT_MAX) c->limitMax = flip * fromApart(c->limitMax, sign);
    ForgetPoseWalkCache();
    poseWalk.dirty = true;
    MarkGroupDirty(hg);
    GenerateAll();
    ScheduleShowTW();
    ScheduleShowMW();
    return true;
}

// A joint angle measured positive the other way round about its axis, the
// sketch left where it is: so its value, and every value it's kept at, at each
// pose of every motion set, as left by each, and where each pose has it, is
// negated; its least and most, the other way round; what it follows it by,
// and what follows it, it by, so that nothing coupled to it moves either.
bool SolveSpaceUI::FlipJointDirection(hConstraint hc) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->IsJointAngle()) return false;
    hGroup hg = c->group;
    StopPoseBlend(hg);
    UndoRemember();
    c = SK.GetConstraint(hc);
    c->jointAngle = -c->jointAngle;
    c->valA = -c->valA;
    for(int i = 0; i < Group::MAX_POSES; i++) c->poseValue[i] = -c->poseValue[i];
    hParam valP = c->h.param(0);
    if(Param *p = SK.param.FindByIdNoOops(valP)) p->val = -p->val;
    auto negateIn = [&](Group::Config *config) {
        for(auto &kept : *config) {
            if(kept.first == valP.v) kept.second = -kept.second;
        }
    };
    Group *g = SK.GetGroup(hg);
    for(int i = 0; i < Group::MAX_POSES; i++) negateIn(&g->poseConfig[i]);
    for(Group::MotionSet &ms : g->motionSets) {
        for(Group::MotionSetDimension &md : ms.dimensions) {
            if(md.constraint != hc.v) continue;
            for(int i = 0; i < Group::MAX_POSES; i++) md.poseValue[i] = -md.poseValue[i];
        }
        for(auto &kept : ms.values) {
            if(kept.first == hc.v) kept.second = -kept.second;
        }
        negateIn(&ms.params);
        for(int i = 0; i < Group::MAX_POSES; i++) negateIn(&ms.poseConfig[i]);
    }
    if(c->limits != 0) {
        double least = c->limitMin, most = c->limitMax;
        int limits = c->limits;
        c->limitMin = -most;
        c->limitMax = -least;
        c->limits = ((limits & Constraint::LIMIT_MIN) ? Constraint::LIMIT_MAX : 0) |
                    ((limits & Constraint::LIMIT_MAX) ? Constraint::LIMIT_MIN : 0);
    }
    if(c->jointLeader.v != 0) {
        c->jointRatio  = -c->jointRatio;
        c->jointOffset = -c->jointOffset;
    }
    for(Constraint &f : SK.constraint) {
        if(f.jointLeader == hc) f.jointRatio = -f.jointRatio;
    }
    if(designSweep.var == hc) {
        designSweep.from = -designSweep.from;
        designSweep.to   = -designSweep.to;
    }
    ForgetPoseWalkCache();
    poseWalk.dirty = true;
    MarkGroupDirty(hg);
    GenerateAll();
    ScheduleShowTW();
    ScheduleShowMW();
    return true;
}

//-----------------------------------------------------------------------------
// An arm drawn without dimensions, dimensioned as a chain from its base, so
// that it can be posed.
//-----------------------------------------------------------------------------

// The lines of the active group joined end to end from the base point, by
// coincident constraints, as drawing with snaps leaves them, dimensioned as a
// chain: a length for each link; a joint angle at each joint, the first from
// the reference, each after that from the link before; and where the base is,
// along the reference and across it. The reference is the line chosen with
// the base point, or else the line that the base slides on, or else the
// workplane's own across, from its origin. A planar chain of N links has 2N + 2
// coordinates and these are 2N + 2 dimensions, so it ends determined. Only
// what's missing is added: each that would be redundant with what's there is
// left out. A loop, or a curve in the chain, it refuses, since which joints
// drive a loop is a choice, as is where on a curve a joint is.
bool SolveSpaceUI::DimensionAsChain(hEntity base, hEntity reference) {
    hGroup hg = GW.activeGroup;
    Group *g = SK.GetGroup(hg);
    hEntity wrkpl = GW.ActiveWorkplane();
    Entity *bp = SK.entity.FindByIdNoOops(base);
    if(!bp || !bp->IsPoint()) {
        Error(_("Select the point that the arm's base is at, and, to measure its joints and "
                "where it is from a line, that line."));
        return false;
    }
    if(wrkpl == Entity::FREE_IN_3D) {
        Error(_("An arm is dimensioned as a chain in a workplane; activate one first."));
        return false;
    }
    if(g->PoseModeActive()) {
        Error(_("Turn pose mode off to dimension the arm, then teach its poses."));
        return false;
    }

    // Which points are one joint: those that coincident constraints join.
    std::map<uint32_t, uint32_t> parent;
    std::function<uint32_t(uint32_t)> find = [&](uint32_t v) -> uint32_t {
        auto it = parent.find(v);
        if(it == parent.end() || it->second == v) return v;
        return it->second = find(it->second);
    };
    std::map<uint32_t, hEntity> rails;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        if(c.type == Constraint::Type::POINTS_COINCIDENT) {
            uint32_t a = find(c.ptA.v), b = find(c.ptB.v);
            if(a != b) parent[a] = b;
        } else if(c.type == Constraint::Type::PT_ON_LINE) {
            rails[c.ptA.v] = c.entityA;
        }
    }
    auto railOf = [&](uint32_t joint) {
        for(const auto &r : rails) {
            if(find(r.first) == joint) return r.second;
        }
        return Entity::NO_ENTITY;
    };
    std::set<uint32_t> railLines;
    for(const auto &r : rails) railLines.insert(r.second.v);

    // The links: the group's lines, but for the reference and the lines that
    // points slide on.
    struct Link {
        hEntity  line;
        uint32_t end[2];
    };
    std::vector<Link> links;
    for(const Entity &e : SK.entity) {
        if(e.group != hg || e.type != Entity::Type::LINE_SEGMENT || !e.h.isFromRequest()) continue;
        if(e.h == reference || railLines.count(e.h.v)) continue;
        uint32_t a = find(e.point[0].v), b = find(e.point[1].v);
        if(a != b) links.push_back({ e.h, { a, b } });
    }

    // Out from the base, as a tree: each joint reached by the link before it.
    // A link to a joint already reached closes a loop.
    uint32_t root = find(base.v);
    std::map<uint32_t, int> reachedBy = { { root, -1 } };
    std::vector<int> order;
    std::vector<bool> used(links.size(), false);
    std::vector<uint32_t> queue = { root };
    hEntity closes = {};
    for(size_t q = 0; q < queue.size() && !closes.v; q++) {
        for(size_t i = 0; i < links.size(); i++) {
            if(used[i]) continue;
            int side = (links[i].end[0] == queue[q]) ? 0 : (links[i].end[1] == queue[q]) ? 1 : -1;
            if(side < 0) continue;
            used[i] = true;
            uint32_t next = links[i].end[1 - side];
            if(reachedBy.count(next)) {
                closes = links[i].line;
                break;
            }
            reachedBy[next] = (int)i;
            order.push_back((int)i);
            queue.push_back(next);
        }
    }
    if(closes.v) {
        GW.ClearSelection();
        GW.MakeSelected(closes);
        Error(_("The selected line closes a loop, as a four-bar or a parallel arm does, or "
                "the link it's part of is drawn as several lines. Which joints drive a loop is "
                "a choice, so dimension it yourself."));
        return false;
    }
    if(order.empty()) {
        Error(_("No lines are joined to that point. Draw the arm's links end to end from its "
                "base, snapping each to the end of the last."));
        return false;
    }
    for(const auto &r : reachedBy) {
        if(r.first == root || !railOf(r.first).v) continue;
        Error(_("A joint of the arm slides on a line, which closes a loop through the line; "
                "dimension that yourself."));
        return false;
    }
    // A curve in the chain: where on it would the joint be?
    for(const Entity &e : SK.entity) {
        if(e.group != hg || !e.h.isFromRequest() || e.IsPoint() ||
           e.type == Entity::Type::LINE_SEGMENT || e.type == Entity::Type::CIRCLE) continue;
        for(int i = (e.type == Entity::Type::ARC_OF_CIRCLE) ? 1 : 0;
            i < MAX_POINTS_IN_ENTITY; i++) {
            if(!e.point[i].v || !reachedBy.count(find(e.point[i].v))) continue;
            GW.ClearSelection();
            GW.MakeSelected(e.h);
            Error(_("The selected curve is joined to the arm; only straight links can be "
                    "dimensioned as a chain, so dimension it yourself."));
            return false;
        }
    }

    // The reference, and which way along it is forward. The workplane's own
    // across and up are along the normals of two of the reference planes, if
    // it's square to them.
    hEntity origin = {}, alongRef = {}, acrossRef = {};
    bool alongBack = false, acrossBack = false;
    if(!reference.v) reference = railOf(root);
    if(reference.v) {
        // From its second point to its first, as its vector is.
        origin = SK.GetEntity(reference)->point[1];
        alongRef = reference;
    } else {
        EntityBase *n = SK.GetEntity(wrkpl)->Normal();
        Vector u = n->NormalU(), v = n->NormalV();
        for(hRequest hr : { Request::HREQUEST_REFERENCE_XY, Request::HREQUEST_REFERENCE_YZ,
                            Request::HREQUEST_REFERENCE_ZX }) {
            hEntity hn = SK.GetEntity(hr.entity(0))->normal;
            Vector d = SK.GetEntity(hn)->NormalN();
            if(fabs(fabs(d.Dot(u)) - 1) < LENGTH_EPS) {
                alongRef = hn;
                alongBack = (d.Dot(u) < 0);
            }
            if(fabs(fabs(d.Dot(v)) - 1) < LENGTH_EPS) {
                acrossRef = hn;
                acrossBack = (d.Dot(v) < 0);
            }
        }
        if(!alongRef.v || !acrossRef.v) {
            Error(_("The workplane isn't square to the reference planes; select a line with "
                    "the base point, to measure the joints and where the base is from."));
            return false;
        }
        origin = SK.GetEntity(wrkpl)->point[0];
    }

    UndoRemember();
    g = SK.GetGroup(hg);
    // Whether each would be redundant needs the rank, which a group that allows
    // redundancy, or doesn't count its freedom, doesn't find.
    const bool allowRedundant = g->allowRedundant, suppressDof = g->suppressDofCalculation;
    g->allowRedundant = false;
    g->suppressDofCalculation = false;
    int added = 0, skipped = 0, madeJoint = 0;
    // In the group and its workplane, before it's measured.
    auto Fresh = [&]() {
        Constraint c = {};
        c.group = hg;
        c.workplane = wrkpl;
        return c;
    };
    auto tryAdd = [&](Constraint c) {
        int rankBefore, rankAfter;
        SolveResult before = TestRankForGroup(hg, &rankBefore);
        hConstraint hc = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
        SolveResult after = TestRankForGroup(hg, &rankAfter);
        if((before == SolveResult::OKAY && after == SolveResult::REDUNDANT_OKAY) ||
           (before == SolveResult::REDUNDANT_OKAY && after == SolveResult::REDUNDANT_OKAY &&
            rankBefore == rankAfter)) {
            Constraint::RemoveJustAdded(hc);
            skipped++;
        } else {
            added++;
        }
    };

    // Where the base is, along the reference and across it. From the origin,
    // the two would be labelled at the same place, half way to the base; so
    // the one across is drawn below them both, and the one up to their left,
    // by a tenth of the arm.
    double reach = 0;
    for(int i : order) {
        Entity *e = SK.GetEntity(links[i].line);
        reach += SK.GetEntity(e->point[0])->PointGetNum().Minus(
                 SK.GetEntity(e->point[1])->PointGetNum()).Magnitude();
    }
    Vector off = SK.GetEntity(base)->PointGetNum().Minus(SK.GetEntity(origin)->PointGetNum());
    EntityBase *wn = SK.GetEntity(wrkpl)->Normal();
    Vector wu = wn->NormalU(), wv = wn->NormalV();
    auto beside = [&](Vector dir) {
        double at = off.Dot(dir);
        return dir.ScaledBy(min(0.0, at) - 0.1 * reach - at / 2);
    };
    {
        Constraint c = Fresh();
        c.type = Constraint::Type::PROJ_PT_DISTANCE;
        c.ptA = alongBack ? base : origin;
        c.ptB = alongBack ? origin : base;
        c.entityA = alongRef;
        c.signedValue = 1;
        if(acrossRef.v) c.disp.offset = beside(wv);
        c.ModifyToSatisfy();
        tryAdd(c);
    }
    {
        Constraint c = Fresh();
        if(acrossRef.v) {
            c.type = Constraint::Type::PROJ_PT_DISTANCE;
            c.ptA = acrossBack ? base : origin;
            c.ptB = acrossBack ? origin : base;
            c.entityA = acrossRef;
            c.disp.offset = beside(wu);
        } else {
            c.type = Constraint::Type::PT_LINE_DISTANCE;
            c.ptA = base;
            c.entityA = reference;
        }
        c.signedValue = 1;
        c.ModifyToSatisfy();
        tryAdd(c);
    }

    // Each link: its length, then the joint angle where it starts, measured
    // from straight on past the link before, or from the reference, forward,
    // so that a straight arm is at zero.
    for(int i : order) {
        const Link &l = links[i];
        Entity *e = SK.GetEntity(l.line);
        hEntity p0 = e->point[0], p1 = e->point[1];
        uint32_t start = (reachedBy[l.end[0]] == i) ? l.end[1] : l.end[0];
        // Its vector is from its second point to its first, so it points back
        // if its first point is where it starts.
        bool back = (find(p0.v) == start);
        int before = reachedBy[start];
        hEntity from = alongRef;
        bool fromBack = alongBack;
        if(before >= 0) {
            from = links[before].line;
            fromBack = (find(SK.GetEntity(from)->point[0].v) != start);
        }
        {
            // Labelled off to the side of the link that the joint angle where
            // it starts isn't drawn on: to its left, turning left there.
            Constraint c = Fresh();
            c.type = Constraint::Type::PT_PT_DISTANCE;
            c.ptA = p0;
            c.ptB = p1;
            Vector n = wn->NormalN(),
                   ahead = e->VectorGetNum().ScaledBy(back ? -1 : 1),
                   was = SK.GetEntity(from)->VectorGetNum().ScaledBy(fromBack ? -1 : 1),
                   side = n.Cross(ahead);
            if(n.Dot(was.Cross(ahead)) < 0) side = side.ScaledBy(-1);
            if(side.Magnitude() > LENGTH_EPS) c.disp.offset = side.WithMagnitude(0.06 * reach);
            c.ModifyToSatisfy();
            tryAdd(c);
        }
        // One that's there already, as a plain angle, is made a joint angle.
        Constraint *was = NULL;
        for(Constraint &c : SK.constraint) {
            if(c.group != hg || c.type != Constraint::Type::ANGLE) continue;
            if((c.entityA == from && c.entityB == l.line) ||
               (c.entityA == l.line && c.entityB == from)) was = &c;
        }
        if(was) {
            if(was->jointAngle == 0) {
                was->jointAngle = 1;
                was->valA = 0;
                was->valP = {};
                was->ModifyToSatisfy();
                madeJoint++;
            } else {
                skipped++;
            }
            continue;
        }
        Constraint c = Fresh();
        c.type = Constraint::Type::ANGLE;
        c.entityA = from;
        c.entityB = l.line;
        c.other = (back != fromBack);
        c.jointAngle = 1;
        // Where it's drawn, for a reference that isn't a line there.
        c.ptA = (find(p0.v) == start) ? p0 : p1;
        c.valA = 0;
        c.ModifyToSatisfy();
        tryAdd(c);
    }

    g = SK.GetGroup(hg);
    g->allowRedundant = allowRedundant;
    g->suppressDofCalculation = suppressDof;
    MarkGroupDirty(hg);
    GenerateAll();
    g = SK.GetGroup(hg);

    std::string said = ssprintf(_("Dimensioned the arm as a chain of %d links"),
                                (int)order.size());
    if(!g->IsSolvedOkay()) {
        said += _(", but the group doesn't solve now; undo, and dimension it yourself.");
    } else if(g->solved.dof > 0) {
        said += ssprintf(_("; %d degrees of freedom are left, in what isn't the chain."),
                         g->solved.dof);
    } else {
        said += _("; it's fully determined, so teach its poses.");
    }
    said += ssprintf(_(" Added %d dimensions"), added);
    if(madeJoint > 0) said += ssprintf(_(", made %d angles joint angles"), madeJoint);
    if(skipped > 0) said += ssprintf(_(", and left out %d set already by what was there"),
                                     skipped);
    said += ".";
    Message("%s", said.c_str());
    ScheduleShowTW();
    ScheduleShowMW();
    return true;
}

//-----------------------------------------------------------------------------
// The space a group sweeps through, and the gap between two such.
//-----------------------------------------------------------------------------

// An entity's lines and curves, as short lines.
static std::vector<std::pair<Vector, Vector>> PiecesNow(hEntity he) {
    std::vector<std::pair<Vector, Vector>> pieces;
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
}

bool SolveSpaceUI::SweepOfGroup(hGroup hg, std::vector<SweptPiece> *pieces, int *steps,
                                bool *moved, int set) {
    pieces->clear();
    *steps = 0;
    *moved = false;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    // Not what's only there to construct the rest, nor obstacles, which
    // aren't of the mechanism.
    std::vector<hEntity> curves;
    for(const Entity &e : SK.entity) {
        if(e.group != hg || e.construction || e.obstacle) continue;
        if(e.IsPoint() || e.IsNormal() || e.IsWorkplane() || e.IsFace()) continue;
        curves.push_back(e.h);
    }
    if(curves.empty()) return false;
    // Another of its motion sets than its own, as that would move, if it has
    // the poses to.
    bool own = (set < 0 || g->motionSets.empty() || set == g->activeMotionSet);
    int poses = g->PoseCount();
    if(!own) {
        if(set >= (int)g->motionSets.size()) return false;
        poses = 0;
        while(poses < Group::MAX_POSES && (g->motionSets[set].posesTaught & (1 << poses))) {
            poses++;
        }
        if(poses < 2) return false;
    }
    if(own && !g->PoseModeActive()) {
        for(hEntity he : curves) {
            for(const auto &p : PiecesNow(he)) pieces->push_back({ p.first, p.second, -1, set });
        }
        return true;
    }
    // Walked as it is, as if it were the active group, with what's swept
    // kept at each step.
    int st = g->PoseSteps(), lastK = (poses - 1) * st;
    hGroup was = GW.activeGroup;
    GW.activeGroup = hg;
    sweepCollect.on = true;
    sweepCollect.curves = curves;
    sweepCollect.at.assign(lastK + 1, {});
    PoseWalkResult r;
    bool walked = own ? WalkPoseWith(hg, {}, &r) : WalkMotionSet(hg, set, {}, &r);
    GW.activeGroup = was;
    auto at = std::move(sweepCollect.at);
    sweepCollect.on = false;
    sweepCollect.curves.clear();
    sweepCollect.at.clear();
    if(!walked) return false;
    // Each curve at each step it was solved at; or once, if it doesn't move.
    int first = -1;
    for(int k = 0; k <= lastK && first < 0; k++) {
        if(at[k].size() == curves.size()) first = k;
    }
    if(first < 0) return false;
    for(size_t i = 0; i < curves.size(); i++) {
        const auto &start = at[first][i];
        bool moves = false;
        for(int k = first + 1; k <= lastK && !moves; k++) {
            if(at[k].size() != curves.size()) continue;
            const auto &now = at[k][i];
            if(now.size() != start.size()) {
                moves = true;
                break;
            }
            for(size_t j = 0; j < now.size() && !moves; j++) {
                moves = now[j].first.Minus(start[j].first).Magnitude() > 1e3 * LENGTH_EPS ||
                        now[j].second.Minus(start[j].second).Magnitude() > 1e3 * LENGTH_EPS;
            }
        }
        if(!moves) {
            for(const auto &p : start) pieces->push_back({ p.first, p.second, -1, set });
            continue;
        }
        for(int k = first; k <= lastK; k++) {
            if(at[k].size() != curves.size()) continue;
            for(const auto &p : at[k][i]) pieces->push_back({ p.first, p.second, k, set });
        }
    }
    *steps = st;
    *moved = true;
    return true;
}

bool SolveSpaceUI::SweepOfEverySet(hGroup hg, std::vector<SweptPiece> *pieces, int *steps,
                                   bool *moved) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    if(g->motionSets.size() < 2) return SweepOfGroup(hg, pieces, steps, moved);
    pieces->clear();
    *steps = 0;
    *moved = false;
    bool any = false;
    // But those marked as tests; the one it's in, even so.
    int count = (int)g->motionSets.size();
    for(int i = 0; i < count; i++) {
        if(g->motionSets[i].leftOut && i != g->activeMotionSet) continue;
        std::vector<SweptPiece> of;
        int st;
        bool mv;
        if(!SweepOfGroup(hg, &of, &st, &mv, i)) continue;
        g = SK.GetGroup(hg);
        pieces->insert(pieces->end(), of.begin(), of.end());
        any = true;
        *steps = max(*steps, st);
        *moved = *moved || mv;
    }
    return any;
}

namespace {
// The short lines of a sweep in a tree of boxes, each round those within it,
// to find what's nearest without trying each against each.
struct SegmentTree {
    struct Node {
        Vector lo, hi;
        int    left = -1, right = -1, first = 0, count = 0;
    };
    std::vector<Node>                                nodes;
    std::vector<int>                                 order;
    const std::vector<SolveSpaceUI::SweptPiece>     *pieces = NULL;

    void Build(const std::vector<SolveSpaceUI::SweptPiece> &p) {
        pieces = &p;
        order.resize(p.size());
        for(size_t i = 0; i < p.size(); i++) order[i] = (int)i;
        nodes.clear();
        if(!p.empty()) Make(0, (int)p.size());
    }
    int Make(int first, int count) {
        Node nd;
        nd.lo = Vector::From(VERY_POSITIVE, VERY_POSITIVE, VERY_POSITIVE);
        nd.hi = Vector::From(VERY_NEGATIVE, VERY_NEGATIVE, VERY_NEGATIVE);
        for(int i = first; i < first + count; i++) {
            const SolveSpaceUI::SweptPiece &s = (*pieces)[order[i]];
            for(const Vector &v : { s.a, s.b }) {
                nd.lo = Vector::From(min(nd.lo.x, v.x), min(nd.lo.y, v.y), min(nd.lo.z, v.z));
                nd.hi = Vector::From(max(nd.hi.x, v.x), max(nd.hi.y, v.y), max(nd.hi.z, v.z));
            }
        }
        int me = (int)nodes.size();
        nodes.push_back(nd);
        if(count <= 8) {
            nodes[me].first = first;
            nodes[me].count = count;
            return me;
        }
        Vector size = nd.hi.Minus(nd.lo);
        int axis = (size.x >= size.y && size.x >= size.z) ? 0 : (size.y >= size.z) ? 1 : 2;
        auto mid = [&](int i) {
            const SolveSpaceUI::SweptPiece &s = (*pieces)[i];
            return s.a.Plus(s.b).Element(axis);
        };
        std::nth_element(order.begin() + first, order.begin() + first + count / 2,
                         order.begin() + first + count,
                         [&](int a, int b) { return mid(a) < mid(b); });
        int l = Make(first, count / 2), r = Make(first + count / 2, count - count / 2);
        nodes[me].left = l;
        nodes[me].right = r;
        return me;
    }
};

double BoxGap(const SegmentTree::Node &a, const SegmentTree::Node &b) {
    double sum = 0;
    for(int i = 0; i < 3; i++) {
        double d = max(0.0, max(b.lo.Element(i) - a.hi.Element(i),
                                a.lo.Element(i) - b.hi.Element(i)));
        sum += d * d;
    }
    return sqrt(sum);
}

// The nearest places on two short lines, and how far apart they are.
double SegmentGap(Vector p1, Vector q1, Vector p2, Vector q2, Vector *c1, Vector *c2) {
    Vector d1 = q1.Minus(p1), d2 = q2.Minus(p2), r = p1.Minus(p2);
    double a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r);
    auto clamp = [](double x) { return max(0.0, min(1.0, x)); };
    double s, t;
    if(a <= 1e-24 && e <= 1e-24) {
        s = t = 0;
    } else if(a <= 1e-24) {
        s = 0;
        t = clamp(f / e);
    } else {
        double c = d1.Dot(r);
        if(e <= 1e-24) {
            t = 0;
            s = clamp(-c / a);
        } else {
            double b = d1.Dot(d2), denom = a * e - b * b;
            s = (denom > 1e-14 * a * e) ? clamp((b * f - c * e) / denom) : 0;
            t = (b * s + f) / e;
            if(t < 0) {
                t = 0;
                s = clamp(-c / a);
            } else if(t > 1) {
                t = 1;
                s = clamp((b - c) / a);
            }
        }
    }
    *c1 = p1.Plus(d1.ScaledBy(s));
    *c2 = p2.Plus(d2.ScaledBy(t));
    return c1->Minus(*c2).Magnitude();
}

// The least gap between all of one and all of the other: pairs of boxes
// further apart than the least found so far are left.
double LeastGap(const SegmentTree &A, const SegmentTree &B, int *ia, int *ib,
                Vector *ca, Vector *cb) {
    double best = VERY_POSITIVE;
    *ia = *ib = -1;
    if(A.nodes.empty() || B.nodes.empty()) return best;
    std::vector<std::pair<int, int>> stack = { { 0, 0 } };
    while(!stack.empty()) {
        std::pair<int, int> at = stack.back();
        stack.pop_back();
        const SegmentTree::Node &x = A.nodes[at.first], &y = B.nodes[at.second];
        if(BoxGap(x, y) >= best) continue;
        bool leafX = x.left < 0, leafY = y.left < 0;
        if(leafX && leafY) {
            for(int i = x.first; i < x.first + x.count; i++) {
                const SolveSpaceUI::SweptPiece &p = (*A.pieces)[A.order[i]];
                for(int j = y.first; j < y.first + y.count; j++) {
                    const SolveSpaceUI::SweptPiece &q = (*B.pieces)[B.order[j]];
                    Vector c1, c2;
                    double d = SegmentGap(p.a, p.b, q.a, q.b, &c1, &c2);
                    if(d < best) {
                        best = d;
                        *ia = A.order[i];
                        *ib = B.order[j];
                        *ca = c1;
                        *cb = c2;
                    }
                }
            }
            continue;
        }
        // The bigger of the two split, the nearer half tried first.
        Vector sx = x.hi.Minus(x.lo), sy = y.hi.Minus(y.lo);
        bool splitX = leafY || (!leafX && sx.MagSquared() >= sy.MagSquared());
        std::pair<int, int> one, two;
        if(splitX) {
            one = { x.left, at.second };
            two = { x.right, at.second };
        } else {
            one = { at.first, y.left };
            two = { at.first, y.right };
        }
        double d1 = BoxGap(A.nodes[one.first], B.nodes[one.second]),
               d2 = BoxGap(A.nodes[two.first], B.nodes[two.second]);
        if(d1 > d2) std::swap(one, two);
        stack.push_back(two);
        stack.push_back(one);
    }
    return best;
}

// How far along a ray, in the plane, from (px, py) in the direction
// (dx, dy), until it meets one of the short lines; or very far.
double RayHit(const SegmentTree &T, double px, double py, double dx, double dy) {
    double best = VERY_POSITIVE;
    if(T.nodes.empty()) return best;
    // Kept from one ray to the next, as many are cast for each move of the
    // mouse.
    static thread_local std::vector<int> stack;
    stack.assign(1, 0);
    while(!stack.empty()) {
        const SegmentTree::Node &n = T.nodes[stack.back()];
        stack.pop_back();
        double t0 = 0, t1 = best;
        bool miss = false;
        for(int i = 0; i < 2 && !miss; i++) {
            // A little wider, for what's on its edge but for rounding.
            double grow = 1e-9 * (1 + fabs(n.lo.Element(i)) + fabs(n.hi.Element(i)));
            double p = (i == 0) ? px : py, d = (i == 0) ? dx : dy,
                   lo = n.lo.Element(i) - grow, hi = n.hi.Element(i) + grow;
            if(fabs(d) < 1e-15) {
                if(p < lo || p > hi) miss = true;
                continue;
            }
            double a = (lo - p) / d, b = (hi - p) / d;
            if(a > b) std::swap(a, b);
            t0 = max(t0, a);
            t1 = min(t1, b);
            if(t0 > t1) miss = true;
        }
        if(miss) continue;
        if(n.left >= 0) {
            stack.push_back(n.left);
            stack.push_back(n.right);
            continue;
        }
        for(int i = n.first; i < n.first + n.count; i++) {
            const SolveSpaceUI::SweptPiece &s = (*T.pieces)[T.order[i]];
            double ex = s.b.x - s.a.x, ey = s.b.y - s.a.y, denom = dx * ey - dy * ex;
            double wx = s.a.x - px, wy = s.a.y - py, len = sqrt(ex * ex + ey * ey);
            if(fabs(denom) <= 1e-12 * len) {
                // Along the ray itself: met at its nearer end, ahead.
                if(fabs(wx * dy - wy * dx) > 1e-9 * (1 + len)) continue;
                double ta = wx * dx + wy * dy, tb = (s.b.x - px) * dx + (s.b.y - py) * dy;
                double near = min(ta, tb), far = max(ta, tb);
                if(far <= 1e-9) continue;
                double t = (near > 1e-9) ? near : 1e-9;
                if(t < best) best = t;
                continue;
            }
            double t = (wx * ey - wy * ex) / denom, u = (wx * dy - wy * dx) / denom;
            if(t > 1e-9 && u >= 0 && u <= 1 && t < best) best = t;
        }
    }
    return best;
}

// The sweeps as found, in trees: as they are, for the least gap; and laid
// flat in the plane the gap at the mouse is measured in.
SegmentTree mineTree, theirsTree, mineFlat, theirsFlat;
std::vector<SolveSpaceUI::SweptPiece> mineFlatPieces, theirsFlatPieces;
Vector flatOrigin, flatU, flatV;
bool flatInWorkplane = false;
}

void SolveSpaceUI::ClearSweepGap() {
    if(!sweepGap.overlay.empty()) GW.RemoveOverlay(sweepGap.overlay);
    hGroup other = sweepGap.other;
    bool everySet = sweepGap.everySet;
    sweepGap = {};
    sweepGap.other = other;
    sweepGap.everySet = everySet;
    mineTree = theirsTree = mineFlat = theirsFlat = SegmentTree();
    mineFlatPieces.clear();
    theirsFlatPieces.clear();
}

// Laid flat in the active group's workplane, if it has one, or else the plane
// of the screen, as it's seen now.
static void LayFlat() {
    auto &gap = SS.sweepGap;
    flatInWorkplane = false;
    Group *g = SK.group.FindByIdNoOops(gap.group);
    Entity *w = g ? SK.entity.FindByIdNoOops(g->activeWorkplane) : NULL;
    if(w && w->IsWorkplane()) {
        flatOrigin = w->WorkplaneGetOffset();
        Quaternion q = w->Normal()->NormalGetNum();
        flatU = q.RotationU();
        flatV = q.RotationV();
        flatInWorkplane = true;
    } else {
        flatOrigin = SS.GW.offset.ScaledBy(-1);
        flatU = SS.GW.projRight;
        flatV = SS.GW.projUp;
    }
    auto flat = [](const std::vector<SolveSpaceUI::SweptPiece> &from,
                   std::vector<SolveSpaceUI::SweptPiece> *to) {
        to->clear();
        for(const SolveSpaceUI::SweptPiece &p : from) {
            Vector a = p.a.Minus(flatOrigin), b = p.b.Minus(flatOrigin);
            to->push_back({ Vector::From(a.Dot(flatU), a.Dot(flatV), 0),
                            Vector::From(b.Dot(flatU), b.Dot(flatV), 0), p.step });
        }
    };
    flat(gap.mine, &mineFlatPieces);
    flat(gap.theirs, &theirsFlatPieces);
    mineFlat.Build(mineFlatPieces);
    theirsFlat.Build(theirsFlatPieces);
}

bool SolveSpaceUI::FindSweepGap(hGroup other) {
    Group *g = SK.group.FindByIdNoOops(GW.activeGroup);
    Group *o = SK.group.FindByIdNoOops(other);
    if(!g || !o || o->h == g->h) {
        Error(_("Choose another group to find the clearance to."));
        return false;
    }
    bool underMouse = sweepGap.underMouse;
    ClearSweepGap();
    sweepGap.underMouse = underMouse;
    sweepGap.group = g->h;
    sweepGap.other = other;
    auto sweep = [&](hGroup hg, std::vector<SweptPiece> *pieces, int *steps, bool *moved) {
        return sweepGap.everySet ? SweepOfEverySet(hg, pieces, steps, moved)
                                 : SweepOfGroup(hg, pieces, steps, moved);
    };
    if(!sweep(g->h, &sweepGap.mine, &sweepGap.mySteps, &sweepGap.myMoved) ||
       !sweep(other, &sweepGap.theirs, &sweepGap.theirSteps, &sweepGap.theirMoved)) {
        Error(_("Both groups need lines or curves, and those in pose mode moves that can be "
                "walked."));
        return false;
    }
    mineTree.Build(sweepGap.mine);
    theirsTree.Build(sweepGap.theirs);
    int ia, ib;
    sweepGap.least = LeastGap(mineTree, theirsTree, &ia, &ib, &sweepGap.at, &sweepGap.to);
    if(ia < 0 || ib < 0) return false;
    sweepGap.atStep = sweepGap.mine[ia].step;
    sweepGap.toStep = sweepGap.theirs[ib].step;
    sweepGap.atSet = sweepGap.mine[ia].set;
    sweepGap.toSet = sweepGap.theirs[ib].set;
    sweepGap.found = true;
    LayFlat();

    // Drawn over the sketch: both sweeps, faintly, as lines joined end to end
    // where they meet; and the least gap, in red.
    std::vector<GraphicsWindow::OverlayLine> lines;
    auto add = [&](const std::vector<SweptPiece> &pieces, RgbaColor color) {
        GraphicsWindow::OverlayLine line = { {}, color, 1 };
        for(const SweptPiece &p : pieces) {
            if(!line.points.empty() && line.points.back().Equals(p.a)) {
                line.points.push_back(p.b);
                continue;
            }
            if(line.points.size() > 1) lines.push_back(line);
            line.points = { p.a, p.b };
        }
        if(line.points.size() > 1) lines.push_back(line);
    };
    add(sweepGap.mine, RgbaColor::FromFloat(0.3f, 0.8f, 1.0f, 0.25f));
    add(sweepGap.theirs, RgbaColor::FromFloat(1.0f, 0.6f, 0.2f, 0.35f));
    RgbaColor red = RgbaColor::FromFloat(1.0f, 0.15f, 0.15f);
    lines.push_back({ { sweepGap.at, sweepGap.to }, red, 2.5 });
    sweepGap.overlay = "clearance between sweeps";
    GW.SetOverlay(sweepGap.overlay, std::move(lines), { { sweepGap.at, red }, { sweepGap.to, red } });
    ScheduleShowTW();
    return true;
}

// Along each way through p, from where it first meets the one sweep to where
// it first meets the other, the other way: the shortest of those, found among
// many ways round, then nearer between the two either side of the best.
bool SolveSpaceUI::SweepGapThrough(Vector p, Vector *from, Vector *to, double *length) {
    if(!sweepGap.found || mineFlat.nodes.empty() || theirsFlat.nodes.empty()) return false;
    Vector d = p.Minus(flatOrigin);
    double px = d.Dot(flatU), py = d.Dot(flatV);
    auto across = [&](double th, double *ta, double *tb) {
        double dx = cos(th), dy = sin(th);
        *ta = RayHit(mineFlat, px, py, dx, dy);
        *tb = RayHit(theirsFlat, px, py, -dx, -dy);
        return *ta + *tb;
    };
    const int WAYS = 360;
    double best = VERY_POSITIVE, bestTh = 0, ta, tb;
    for(int i = 0; i < WAYS; i++) {
        double th = 2 * PI * i / WAYS, l = across(th, &ta, &tb);
        if(l < best) {
            best = l;
            bestTh = th;
        }
    }
    if(best >= VERY_POSITIVE / 2) return false;
    double lo = bestTh - 2 * PI / WAYS, hi = bestTh + 2 * PI / WAYS;
    const double g = (sqrt(5.0) - 1) / 2;
    double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo),
           f1 = across(x1, &ta, &tb), f2 = across(x2, &ta, &tb);
    for(int i = 0; i < 30; i++) {
        if(f1 < f2) {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - g * (hi - lo);
            f1 = across(x1, &ta, &tb);
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + g * (hi - lo);
            f2 = across(x2, &ta, &tb);
        }
    }
    double th = (f1 < f2) ? x1 : x2;
    double l = across(th, &ta, &tb);
    if(l > best) {
        th = bestTh;
        l = across(th, &ta, &tb);
    }
    double dx = cos(th), dy = sin(th);
    auto at = [&](double x, double y) {
        return flatOrigin.Plus(flatU.ScaledBy(x)).Plus(flatV.ScaledBy(y));
    };
    *from = at(px + ta * dx, py + ta * dy);
    *to = at(px - tb * dx, py - tb * dy);
    *length = l;
    return true;
}

void SolveSpaceUI::UpdateSweepGapAtMouse(Point2d mouse) {
    auto &gap = sweepGap;
    bool was = gap.hovering;
    gap.hovering = false;
    if(gap.found && gap.underMouse && gap.group == GW.activeGroup) {
        // Seen otherwise, in 3d, laid flat again as it's seen now.
        if(!flatInWorkplane && (!flatU.Equals(GW.projRight) || !flatV.Equals(GW.projUp))) {
            LayFlat();
        }
        Vector q = GW.UnProjectPoint(mouse), n = flatU.Cross(flatV),
               view = GW.projRight.Cross(GW.projUp);
        bool parallel;
        Vector p = Vector::AtIntersectionOfPlaneAndLine(n, n.Dot(flatOrigin), q, q.Plus(view),
                                                        &parallel);
        if(!parallel) {
            gap.hovering = SweepGapThrough(p, &gap.chordFrom, &gap.chordTo, &gap.chord);
        }
    }
    if(gap.hovering || was) GW.Invalidate();
}

//-----------------------------------------------------------------------------
// The outline of all that the previewed lines and curves sweep through.
//-----------------------------------------------------------------------------

namespace {
// The nearest that a polyline comes, between two of its points, to a
// straight line between them; the points within tol of that are left out.
void Straighten(const std::vector<Point2d> &p, size_t from, size_t to, double tol,
                std::vector<char> *keep) {
    if(to <= from + 1) return;
    Point2d a = p[from], b = p[to];
    double far = -1;
    size_t at = from;
    for(size_t i = from + 1; i < to; i++) {
        double d = p[i].DistanceToLine(a, b.Minus(a), /*asSegment=*/true);
        if(d > far) {
            far = d;
            at = i;
        }
    }
    if(far <= tol) return;
    (*keep)[at] = 1;
    Straighten(p, from, at, tol, keep);
    Straighten(p, at, to, tol, keep);
}
}

// Filled into a grid of square cells, as what sweeps between one sample and
// the next, by each short line, is the four-sided shape between where its ends
// were and are; then the edges between filled and empty, traced round, which
// says which loops there are. Each point of them is then where those shapes'
// own edge is, exactly, as are the points between where it bends away: the
// grid's stairs never show, nor are its corners cut by a cell.
void SolveSpaceUI::SweptOutline(const std::vector<std::vector<std::pair<Vector, Vector>>> &frames,
                                const std::vector<int> &flags, Vector origin, Vector u,
                                Vector v, int cellsAcross, std::vector<std::vector<Vector>> *loops,
                                std::vector<char> *hole) {
    loops->clear();
    hole->clear();
    auto flat = [&](Vector p) {
        Vector d = p.Minus(origin);
        return Point2d::From(d.Dot(u), d.Dot(v));
    };
    auto usable = [&](size_t j) {
        return j < flags.size() && flags[j] != POSE_SAMPLE_FAILED &&
               flags[j] != POSE_SAMPLE_EXTRAPOLATED && flags[j] != POSE_SAMPLE_SKIPPED;
    };
    // The step before, or past those skipped, as while dragging, the last one
    // walked.
    auto before = [&](size_t j) {
        size_t i = j - 1;
        while(i > 0 && i < flags.size() && flags[i] == POSE_SAMPLE_SKIPPED) i--;
        return i;
    };
    // Across a pose that the group arrives at otherwise than it leaves too, as
    // the paths are drawn, in red, since that's to be put right anyway; and
    // the same is flagged where it only arrives off what defines the pose.
    auto joined = [&](size_t j) {
        return j > 0 && usable(before(j)) && frames[j].size() == frames[before(j)].size();
    };
    std::vector<std::pair<Point2d, Point2d>> lines;
    std::vector<std::array<Point2d, 3>> triangles;
    for(size_t j = 0; j < frames.size(); j++) {
        if(!usable(j)) continue;
        for(const auto &piece : frames[j]) lines.push_back({ flat(piece.first), flat(piece.second) });
        if(!joined(j)) continue;
        const auto &from = frames[before(j)];
        for(size_t k = 0; k < frames[j].size(); k++) {
            Point2d a0 = flat(from[k].first), b0 = flat(from[k].second),
                    a1 = flat(frames[j][k].first), b1 = flat(frames[j][k].second);
            triangles.push_back({ a0, b0, b1 });
            triangles.push_back({ a0, b1, a1 });
            // Where the ends went, which a thin shape's cells might miss.
            lines.push_back({ a0, a1 });
            lines.push_back({ b0, b1 });
        }
    }
    if(lines.empty()) return;
    Point2d lo = lines[0].first, hi = lo;
    for(const auto &l : lines) {
        for(const Point2d &p : { l.first, l.second }) {
            lo = Point2d::From(min(lo.x, p.x), min(lo.y, p.y));
            hi = Point2d::From(max(hi.x, p.x), max(hi.y, p.y));
        }
    }
    double size = max(hi.x - lo.x, hi.y - lo.y);
    if(size < LENGTH_EPS) return;
    // With empty cells all round, so that every outline closes.
    double h = size / max(cellsAcross, 8);
    int nx = (int)ceil((hi.x - lo.x) / h) + 5, ny = (int)ceil((hi.y - lo.y) / h) + 5;
    double ox = lo.x - 2 * h, oy = lo.y - 2 * h;
    std::vector<uint8_t> filled((size_t)nx * ny, 0);
    auto fill = [&](int i, int j) {
        if(i >= 0 && j >= 0 && i < nx && j < ny) filled[(size_t)j * nx + i] = 1;
    };
    auto cellOf = [&](Point2d p, int *i, int *j) {
        *i = (int)floor((p.x - ox) / h);
        *j = (int)floor((p.y - oy) / h);
    };
    for(const auto &l : lines) {
        Point2d d = l.second.Minus(l.first);
        int n = (int)ceil(d.Magnitude() / (h / 2)) + 1;
        for(int s = 0; s <= n; s++) {
            int i, j;
            cellOf(l.first.Plus(d.ScaledBy((double)s / n)), &i, &j);
            fill(i, j);
        }
    }
    for(const auto &t : triangles) {
        int i0, j0, i1, j1;
        cellOf(Point2d::From(min(t[0].x, min(t[1].x, t[2].x)), min(t[0].y, min(t[1].y, t[2].y))),
               &i0, &j0);
        cellOf(Point2d::From(max(t[0].x, max(t[1].x, t[2].x)), max(t[0].y, max(t[1].y, t[2].y))),
               &i1, &j1);
        auto side = [](Point2d a, Point2d b, Point2d p) {
            return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        };
        for(int j = max(j0, 0); j <= min(j1, ny - 1); j++) {
            for(int i = max(i0, 0); i <= min(i1, nx - 1); i++) {
                Point2d c = Point2d::From(ox + (i + 0.5) * h, oy + (j + 0.5) * h);
                double s0 = side(t[0], t[1], c), s1 = side(t[1], t[2], c), s2 = side(t[2], t[0], c);
                if((s0 >= 0 && s1 >= 0 && s2 >= 0) || (s0 <= 0 && s1 <= 0 && s2 <= 0)) {
                    filled[(size_t)j * nx + i] = 1;
                }
            }
        }
    }

    // Marching squares, between the cells' centres: where an edge between two
    // centres goes from filled to empty, the middle of it is on the outline,
    // joined to the next such within each square, filled on the left.
    auto at = [&](int i, int j) { return filled[(size_t)j * nx + i] != 0; };
    auto horizontal = [&](int i, int j) { return ((int64_t)j * nx + i) * 2; };
    auto vertical = [&](int i, int j) { return ((int64_t)j * nx + i) * 2 + 1; };
    std::unordered_map<int64_t, int64_t> next;
    for(int j = 0; j + 1 < ny; j++) {
        for(int i = 0; i + 1 < nx; i++) {
            int index = (at(i, j) ? 1 : 0) | (at(i + 1, j) ? 2 : 0) |
                        (at(i + 1, j + 1) ? 4 : 0) | (at(i, j + 1) ? 8 : 0);
            int64_t e0 = horizontal(i, j), e1 = vertical(i + 1, j),
                    e2 = horizontal(i, j + 1), e3 = vertical(i, j);
            auto join = [&](int64_t a, int64_t b) { next[a] = b; };
            switch(index) {
                case 1:  join(e0, e3); break;
                case 2:  join(e1, e0); break;
                case 3:  join(e1, e3); break;
                case 4:  join(e2, e1); break;
                // Corners filled across from each other, as joined: a line
                // along a slant fills cells that meet only at their corners.
                case 5:  join(e0, e1); join(e2, e3); break;
                case 6:  join(e2, e0); break;
                case 7:  join(e2, e3); break;
                case 8:  join(e3, e2); break;
                case 9:  join(e0, e2); break;
                case 10: join(e3, e0); join(e1, e2); break;
                case 11: join(e1, e2); break;
                case 12: join(e3, e1); break;
                case 13: join(e0, e1); break;
                case 14: join(e3, e0); break;
                default: break;
            }
        }
    }
    // The grid says which loops there are; where each point of them is, the
    // triangles say exactly. The triangles near the outline, filed by the
    // squares of a few cells each that they might cover.
    const int per = 2;
    int bx = nx / per + 1, by = ny / per + 1;
    std::vector<int> bucketOf((size_t)bx * by, -1);
    std::vector<std::vector<int>> buckets;
    for(const auto &n : next) {
        int64_t cell = n.first / 2;
        int i = (int)(cell % nx), j = (int)(cell / nx);
        for(int dj = -2; dj <= 2; dj++) {
            for(int di = -2; di <= 2; di++) {
                int a = (i + di) / per, b = (j + dj) / per;
                if(i + di < 0 || j + dj < 0 || a >= bx || b >= by) continue;
                int &k = bucketOf[(size_t)b * bx + a];
                if(k < 0) {
                    k = (int)buckets.size();
                    buckets.emplace_back();
                }
            }
        }
    }
    for(size_t t = 0; t < triangles.size(); t++) {
        const auto &tr = triangles[t];
        int i0, j0, i1, j1;
        cellOf(Point2d::From(min(tr[0].x, min(tr[1].x, tr[2].x)),
                             min(tr[0].y, min(tr[1].y, tr[2].y))), &i0, &j0);
        cellOf(Point2d::From(max(tr[0].x, max(tr[1].x, tr[2].x)),
                             max(tr[0].y, max(tr[1].y, tr[2].y))), &i1, &j1);
        for(int b = max(j0, 0) / per; b <= min(j1, ny - 1) / per; b++) {
            for(int a = max(i0, 0) / per; a <= min(i1, nx - 1) / per; a++) {
                int k = bucketOf[(size_t)b * bx + a];
                if(k >= 0) buckets[k].push_back((int)t);
            }
        }
    }
    // The triangles that might be within reach of a point, once each.
    std::vector<int> seen(triangles.size(), -1), near;
    int asked = 0;
    auto nearTo = [&](Point2d c, double reach) {
        asked++;
        near.clear();
        int i0, j0, i1, j1;
        cellOf(c.Minus(Point2d::From(reach, reach)), &i0, &j0);
        cellOf(c.Plus(Point2d::From(reach, reach)), &i1, &j1);
        for(int b = max(j0, 0) / per; b <= min(j1, ny - 1) / per; b++) {
            for(int a = max(i0, 0) / per; a <= min(i1, nx - 1) / per; a++) {
                int k = bucketOf[(size_t)b * bx + a];
                if(k < 0) continue;
                for(int t : buckets[k]) {
                    if(seen[t] == asked) continue;
                    seen[t] = asked;
                    const auto &tr = triangles[t];
                    double area = (tr[1].x - tr[0].x) * (tr[2].y - tr[0].y) -
                                  (tr[1].y - tr[0].y) * (tr[2].x - tr[0].x);
                    if(fabs(area) > 1e-12 * h * h) near.push_back(t);
                }
            }
        }
    };
    auto inside = [&](const std::array<Point2d, 3> &tr, Point2d p) {
        auto side = [](Point2d a, Point2d b, Point2d c) {
            return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        };
        double s0 = side(tr[0], tr[1], p), s1 = side(tr[1], tr[2], p), s2 = side(tr[2], tr[0], p);
        return (s0 >= 0 && s1 >= 0 && s2 >= 0) || (s0 <= 0 && s1 <= 0 && s2 <= 0);
    };
    // From c, covered, the way d goes, where the triangles near stop covering
    // it, within reach; false if they don't.
    std::vector<std::pair<double, double>> covered;
    auto leaving = [&](Point2d c, Point2d d, double reach, Point2d *edge) {
        covered.clear();
        for(int t : near) {
            const auto &tr = triangles[t];
            double area = (tr[1].x - tr[0].x) * (tr[2].y - tr[0].y) -
                          (tr[1].y - tr[0].y) * (tr[2].x - tr[0].x);
            double sign = (area > 0) ? 1 : -1, lo = 0, hi = reach;
            bool none = false;
            for(int q = 0; q < 3 && !none; q++) {
                Point2d a = tr[q], b = tr[(q + 1) % 3], ab = b.Minus(a), ac = c.Minus(a);
                double c0 = sign * (ab.x * ac.y - ab.y * ac.x),
                       c1 = sign * (ab.x * d.y - ab.y * d.x);
                if(fabs(c1) < 1e-300) {
                    if(c0 < 0) none = true;
                } else if(c1 > 0) {
                    lo = max(lo, -c0 / c1);
                } else {
                    hi = min(hi, -c0 / c1);
                }
            }
            if(!none && lo <= hi) covered.push_back({ lo, hi });
        }
        std::sort(covered.begin(), covered.end());
        double end = 0, eps = 1e-9 * h;
        for(const auto &span : covered) {
            if(span.first > end + eps) break;
            end = max(end, span.second);
        }
        if(end >= reach - eps) return false;
        *edge = c.Plus(d.ScaledBy(end));
        return true;
    };
    // The nearest to c that the triangles near cover, which, as c isn't
    // covered, is on the edge of what they do; false if none is.
    auto nearestCovered = [&](Point2d c, Point2d *edge) {
        double best = VERY_POSITIVE;
        for(int t : near) {
            const auto &tr = triangles[t];
            for(int q = 0; q < 3; q++) {
                Point2d a = tr[q], ab = tr[(q + 1) % 3].Minus(a);
                double s = ab.Dot(c.Minus(a)) / ab.MagSquared();
                Point2d p = a.Plus(ab.ScaledBy(max(0.0, min(1.0, s))));
                double d = p.DistanceTo(c);
                if(d < best) {
                    best = d;
                    *edge = p;
                }
            }
        }
        return best < VERY_POSITIVE;
    };
    // Where the edge of what's covered is, near c: if c is covered, going
    // out the way d does; or else the nearest covered, the way the edge goes,
    // whatever that is.
    auto edgeNear = [&](Point2d c, Point2d d, double reach, Point2d *edge) {
        nearTo(c, reach);
        bool covers = false;
        for(int t : near) {
            if(inside(triangles[t], c)) {
                covers = true;
                break;
            }
        }
        if(covers) return leaving(c, d, reach, edge);
        return nearestCovered(c, edge) && edge->DistanceTo(c) <= reach;
    };
    // Where an edge between two centres crosses the outline: on the edge of
    // what's covered, near its middle; or else, where only a line fills the
    // cell, its middle.
    auto pointOf = [&](int64_t e) {
        int64_t cell = e / 2;
        int i = (int)(cell % nx), j = (int)(cell / nx);
        double x = ox + (i + 0.5) * h, y = oy + (j + 0.5) * h;
        bool across = (e % 2 == 0);
        Point2d m = across ? Point2d::From(x + h / 2, y) : Point2d::From(x, y + h / 2);
        bool here = at(i, j);
        Point2d d = across ? Point2d::From(here ? 1 : -1, 0) : Point2d::From(0, here ? 1 : -1);
        Point2d edge;
        if(edgeNear(m, d, 2 * h, &edge)) return edge;
        return m;
    };
    // And between two points of it, where the edge bends away from the line
    // between them, the point of it nearest the middle, and so on between
    // those, till it's within so little of that line; what's covered being on
    // the left.
    const double within = h / 50;
    std::function<void(Point2d, Point2d, int, std::vector<Point2d> *)> between =
        [&](Point2d p, Point2d q, int depth, std::vector<Point2d> *out) {
        Point2d pq = q.Minus(p);
        double length = pq.Magnitude();
        if(depth <= 0 || length < within) return;
        Point2d n = Point2d::From(pq.y / length, -pq.x / length), m = p.Plus(pq.ScaledBy(0.5));
        Point2d b;
        if(!edgeNear(m, n, max(length, h), &b) || b.DistanceToLine(p, pq, true) <= within) return;
        between(p, b, depth - 1, out);
        out->push_back(b);
        between(b, q, depth - 1, out);
    };
    // In order, so that the same grid always gives the same loops.
    std::vector<int64_t> starts;
    for(const auto &n : next) starts.push_back(n.first);
    std::sort(starts.begin(), starts.end());
    std::unordered_set<int64_t> done;
    for(int64_t start : starts) {
        if(done.count(start)) continue;
        std::vector<Point2d> crossings;
        int64_t e = start;
        while(!done.count(e)) {
            done.insert(e);
            crossings.push_back(pointOf(e));
            auto it = next.find(e);
            if(it == next.end()) break;
            e = it->second;
        }
        if(e != start || crossings.size() < 3) continue;
        std::vector<Point2d> loop;
        for(size_t k = 0; k < crossings.size(); k++) {
            loop.push_back(crossings[k]);
            between(crossings[k], crossings[(k + 1) % crossings.size()], 6, &loop);
        }
        double area = 0;
        for(size_t k = 0; k < loop.size(); k++) {
            const Point2d &p = loop[k], &q = loop[(k + 1) % loop.size()];
            area += p.x * q.y - q.x * p.y;
        }
        area /= 2;
        // Not a hole of a cell or two, as left between samples by rounding.
        if(area < 0 && -area < 4 * h * h) continue;
        // Straightened where it's straight, from the point furthest from the
        // first, both ways.
        size_t far = 0;
        for(size_t k = 1; k < loop.size(); k++) {
            if(loop[k].DistanceTo(loop[0]) > loop[far].DistanceTo(loop[0])) far = k;
        }
        std::vector<Point2d> closed = loop;
        closed.push_back(loop[0]);
        std::vector<char> keep(closed.size(), 0);
        keep[0] = keep[far] = keep[closed.size() - 1] = 1;
        Straighten(closed, 0, far, within, &keep);
        Straighten(closed, far, closed.size() - 1, within, &keep);
        std::vector<Vector> out;
        for(size_t k = 0; k < closed.size(); k++) {
            if(!keep[k]) continue;
            out.push_back(origin.Plus(u.ScaledBy(closed[k].x)).Plus(v.ScaledBy(closed[k].y)));
        }
        // Nor what straightens to nothing, being less than a cell or two.
        if(out.size() < 4) continue;
        loops->push_back(std::move(out));
        hole->push_back(area < 0 ? 1 : 0);
    }
}

// Told by a few points along each, from end to end: where two keep the
// distances between those points the same at every step as at the first, they
// move as one. Joined together as found, so that each body's lines and curves
// need only be told against one of the others; and those that don't, mostly
// told at a step or two, the steps taken coarsely first.
int SolveSpaceUI::PreviewBodies(const std::vector<std::vector<std::pair<Vector, Vector>>> &frames,
                                const std::vector<std::vector<int>> &curvePieces,
                                const std::vector<int> &flags, std::vector<int> *bodyOf,
                                const std::vector<int> *defined) {
    bodyOf->clear();
    auto told = [&](size_t j) {
        if(j >= frames.size() || j >= curvePieces.size()) return false;
        size_t sum = 0;
        for(int n : curvePieces[j]) sum += (size_t)n;
        return sum == frames[j].size();
    };
    size_t curves = 0;
    for(size_t j = 0; j < frames.size(); j++) {
        if(told(j)) {
            curves = max(curves, curvePieces[j].size());
        }
    }
    if(curves == 0) return 0;
    std::vector<size_t> steps;
    for(size_t j = 0; j < frames.size(); j++) {
        if(j < flags.size() && flags[j] != POSE_SAMPLE_FAILED &&
           flags[j] != POSE_SAMPLE_EXTRAPOLATED && flags[j] != POSE_SAMPLE_SKIPPED && told(j) &&
           curvePieces[j].size() == curves) {
            steps.push_back(j);
        }
    }
    // Up to four points of each: its ends, and a third and two thirds along.
    const int most = 4;
    std::vector<int> pieces(curves, -1), at(curves, 0);
    std::vector<char> own(curves, steps.empty() ? 1 : 0);
    std::vector<Vector> points(steps.size() * curves * most);
    for(size_t s = 0; s < steps.size(); s++) {
        const auto &frame = frames[steps[s]];
        size_t start = 0;
        for(size_t m = 0; m < curves; m++) {
            int n = curvePieces[steps[s]][m];
            if(s == 0) pieces[m] = n;
            if(n != pieces[m] || n == 0) own[m] = 1;
            if(!own[m]) {
                int ks[most] = { 0, (n + 1) / 3, (2 * n + 1) / 3, n };
                int count = 0;
                for(int r = 0; r < most; r++) {
                    if(r > 0 && ks[r] == ks[r - 1]) continue;
                    int k = ks[r];
                    points[(s * curves + m) * most + count++] =
                        (k < n) ? frame[start + k].first : frame[start + n - 1].second;
                }
                at[m] = count;
            }
            start += (size_t)n;
        }
    }
    Vector lo = Vector::From(VERY_POSITIVE, VERY_POSITIVE, VERY_POSITIVE),
           hi = Vector::From(VERY_NEGATIVE, VERY_NEGATIVE, VERY_NEGATIVE);
    for(const Vector &p : points) {
        lo = Vector::From(min(lo.x, p.x), min(lo.y, p.y), min(lo.z, p.z));
        hi = Vector::From(max(hi.x, p.x), max(hi.y, p.y), max(hi.z, p.z));
    }
    double tol = max(10 * LENGTH_EPS, 1e-6 * hi.Minus(lo).Magnitude());
    std::vector<size_t> order;
    std::vector<char> taken(steps.size(), 0);
    size_t stride = 1;
    while(stride * 2 < steps.size()) stride *= 2;
    for(; stride >= 1; stride /= 2) {
        for(size_t s = stride; s < steps.size(); s += stride) {
            if(!taken[s]) order.push_back(s);
            taken[s] = 1;
        }
    }
    auto point = [&](size_t s, size_t m, int r) { return points[(s * curves + m) * most + r]; };
    auto together = [&](size_t a, size_t b) {
        for(size_t s : order) {
            for(int ra = 0; ra < at[a]; ra++) {
                for(int rb = 0; rb < at[b]; rb++) {
                    double first = point(0, a, ra).Minus(point(0, b, rb)).Magnitude(),
                           now = point(s, a, ra).Minus(point(s, b, rb)).Magnitude();
                    if(fabs(now - first) > tol) return false;
                }
            }
        }
        return true;
    };
    std::vector<size_t> root(curves);
    for(size_t m = 0; m < curves; m++) root[m] = m;
    auto find = [&](size_t m) {
        while(root[m] != m) m = root[m] = root[root[m]];
        return m;
    };
    // Those of a body made rigid, that body's, and of no other's: joined first,
    // and never to those of another, even by others that move with both.
    auto madeOf = [&](size_t m) {
        return (defined && m < defined->size()) ? (*defined)[m] : -1;
    };
    std::vector<int> rootMade(curves);
    for(size_t m = 0; m < curves; m++) rootMade[m] = madeOf(m);
    auto join = [&](size_t a, size_t b) {
        size_t ra = find(a), rb = find(b);
        if(ra == rb) return;
        if(rootMade[ra] >= 0 && rootMade[rb] >= 0 && rootMade[ra] != rootMade[rb]) return;
        root[rb] = ra;
        rootMade[ra] = max(rootMade[ra], rootMade[rb]);
    };
    for(size_t a = 0; a < curves; a++) {
        for(size_t b = a + 1; b < curves && madeOf(a) >= 0; b++) {
            if(madeOf(b) == madeOf(a)) join(a, b);
        }
    }
    for(size_t a = 0; a < curves; a++) {
        if(own[a]) continue;
        for(size_t b = a + 1; b < curves; b++) {
            if(own[b] || find(a) == find(b)) continue;
            int ma = rootMade[find(a)], mb = rootMade[find(b)];
            if(ma >= 0 && mb >= 0 && ma != mb) continue;
            if(together(a, b)) join(a, b);
        }
    }
    bodyOf->assign(curves, -1);
    std::vector<int> number(curves, -1);
    int bodies = 0;
    for(size_t m = 0; m < curves; m++) {
        size_t r = find(m);
        if(number[r] < 0) number[r] = bodies++;
        (*bodyOf)[m] = number[r];
    }
    return bodies;
}

// Of some lines and curves of a group, which body made rigid each is of, if
// any: all of whose points it holds; or -1.
static std::vector<int> RigidBodyOfEach(hGroup hg, const std::vector<hEntity> &curves) {
    std::vector<int> defined;
    std::vector<SolveSpaceUI::RigidBody> rigid = SolveSpaceUI::RigidBodiesOf(hg);
    for(hEntity hc : curves) {
        int of = -1;
        Entity *e = SK.entity.FindByIdNoOops(hc);
        int n = e ? ConstraintBase::CurvePoints(e) : 0;
        for(size_t b = 0; b < rigid.size() && n > 0 && of < 0; b++) {
            bool all = true;
            for(int i = 0; i < n; i++) {
                if(std::find(rigid[b].points.begin(), rigid[b].points.end(), e->point[i]) ==
                   rigid[b].points.end()) {
                    all = false;
                }
            }
            if(all) of = (int)b;
        }
        defined.push_back(of);
    }
    return defined;
}

// Of the active group's preview: in its workplane, or the plane of the screen.
void SolveSpaceUI::UpdatePoseEnvelope() {
    auto &env = poseEnvelope;
    Group *g = SK.group.FindByIdNoOops(posePreview.group);
    if(!env.shown || !g || g->h != GW.activeGroup || posePreview.frames.empty()) {
        env.loops.clear();
        env.hole.clear();
        env.body.clear();
        env.bodyCurves.clear();
        env.bodies = 0;
        env.key = 0;
        return;
    }
    Vector origin, u, v;
    Entity *w = SK.entity.FindByIdNoOops(g->activeWorkplane);
    if(w && w->IsWorkplane()) {
        origin = w->WorkplaneGetOffset();
        Quaternion q = w->Normal()->NormalGetNum();
        u = q.RotationU();
        v = q.RotationV();
    } else {
        origin = GW.offset.ScaledBy(-1);
        u = GW.projRight;
        v = GW.projUp;
    }
    // More coarsely while a drag changes it at every solve; finely again after.
    int cells = (GW.pending.operation == GraphicsWindow::Pending::DRAGGING_POINTS) ? 300 : 600;
    // What it's found from, so as to find it again only when that changes.
    uint64_t key = 1469598103934665603ULL ^ (uint64_t)cells ^ (env.perBody ? 1ULL << 32 : 0);
    auto mix = [&](double d) {
        uint64_t bits;
        memcpy(&bits, &d, sizeof(bits));
        key = (key ^ bits) * 1099511628211ULL;
    };
    for(const Vector &p : { origin, u, v }) {
        mix(p.x); mix(p.y); mix(p.z);
    }
    for(int f : posePreview.flags) mix((double)f);
    for(const auto &counts : posePreview.curvePieces) {
        mix((double)counts.size());
        for(int n : counts) mix((double)n);
    }
    for(const auto &frame : posePreview.frames) {
        mix((double)frame.size());
        for(const auto &piece : frame) {
            for(const Vector &p : { piece.first, piece.second }) {
                mix(p.x); mix(p.y); mix(p.z);
            }
        }
    }
    // And of the lines and curves, which body made rigid each is of, if any:
    // all of whose points it holds.
    std::vector<int> defined;
    if(env.perBody) {
        defined = RigidBodyOfEach(g->h, posePreview.curves);
        for(int of : defined) mix((double)of);
        // And which they are, of which the bodies are told.
        for(hEntity hc : posePreview.curves) mix((double)hc.v);
    }
    if(key == env.key) return;
    env.key = key;
    std::vector<int> bodyOf;
    int bodies = env.perBody ? PreviewBodies(posePreview.frames, posePreview.curvePieces,
                                             posePreview.flags, &bodyOf, &defined)
                             : 0;
    env.bodyCurves.clear();
    if(bodies == 0) {
        SweptOutline(posePreview.frames, posePreview.flags, origin, u, v, cells,
                     &env.loops, &env.hole);
        env.body.assign(env.loops.size(), 0);
        env.bodies = env.loops.empty() ? 0 : 1;
        return;
    }
    // Each body's own pieces at each step, as many as there are of them, and
    // its outline, to its own size; at a step not told piece by piece, none.
    env.loops.clear();
    env.hole.clear();
    env.body.clear();
    env.bodies = bodies;
    env.bodyCurves.assign(bodies, std::vector<hEntity>());
    for(size_t m = 0; m < bodyOf.size() && m < posePreview.curves.size(); m++) {
        env.bodyCurves[bodyOf[m]].push_back(posePreview.curves[m]);
    }
    const auto &frames = posePreview.frames;
    for(int b = 0; b < bodies; b++) {
        std::vector<std::vector<std::pair<Vector, Vector>>> own(frames.size());
        for(size_t j = 0; j < frames.size() && j < posePreview.curvePieces.size(); j++) {
            const std::vector<int> &counts = posePreview.curvePieces[j];
            size_t sum = 0;
            for(int n : counts) sum += (size_t)n;
            if(counts.size() != bodyOf.size() || sum != frames[j].size()) continue;
            size_t start = 0;
            for(size_t m = 0; m < counts.size(); m++) {
                size_t end = start + (size_t)counts[m];
                if(bodyOf[m] == b) {
                    own[j].insert(own[j].end(), frames[j].begin() + start, frames[j].begin() + end);
                }
                start = end;
            }
        }
        std::vector<std::vector<Vector>> loops;
        std::vector<char> hole;
        SweptOutline(own, posePreview.flags, origin, u, v, cells, &loops, &hole);
        for(size_t i = 0; i < loops.size(); i++) {
            env.loops.push_back(std::move(loops[i]));
            env.hole.push_back(hole[i]);
            env.body.push_back(b);
        }
    }
}

int SolveSpaceUI::PoseEnvelopeBodyOf(hEntity he) {
    const auto &env = poseEnvelope;
    for(size_t b = 0; b < env.bodyCurves.size(); b++) {
        const std::vector<hEntity> &of = env.bodyCurves[b];
        if(std::find(of.begin(), of.end(), he) != of.end()) return (int)b;
    }
    return -1;
}

hEntity SolveSpaceUI::PoseEnvelopeStandIn(int body) {
    const auto &env = poseEnvelope;
    if(body < 0 || body >= (int)env.bodyCurves.size()) return Entity::NO_ENTITY;
    hEntity first = Entity::NO_ENTITY;
    for(hEntity he : env.bodyCurves[body]) {
        Entity *e = SK.entity.FindByIdNoOops(he);
        if(!e || ConstraintBase::CurvePoints(e) <= 0) continue;
        if(!e->construction) return he;
        if(!first.v) first = he;
    }
    return first;
}

// What the bodies of a group are found from, as one number: how the sketch is
// made; the group's poses, how many, which are the same as which, and in how
// many steps it goes from each to the next; and its constraints, what each is
// and of what, how it takes part in the moves, and its values at the poses,
// or its own, for one that has none there, which it holds through them. Not
// where anything is now, nor S, nor what follows from those, nor the overlap
// rules, which the bodies are for.
uint64_t SolveSpaceUI::PoseBodiesKey(hGroup hg) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return 0;
    uint64_t key = 1469598103934665603ULL;
    auto mix = [&](uint64_t x) { key = (key ^ x) * 1099511628211ULL; };
    auto mixValue = [&](double d) {
        uint64_t bits;
        memcpy(&bits, &d, sizeof(bits));
        mix(bits);
    };
    mix(OverlapStructureStamp());
    mix(hg.v);
    int n = g->PoseCount();
    mix((uint64_t)n);
    mix((uint64_t)g->PoseSteps());
    mix((uint64_t)g->activeMotionSet);
    for(int i = 0; i < n; i++) mix(g->poseLink[i] ? (uint64_t)g->PoseRoot(i) + 1 : 0);
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || c.IsOverlapRule()) continue;
        for(uint64_t x : { (uint64_t)c.h.v, (uint64_t)c.type, (uint64_t)c.ptA.v,
                           (uint64_t)c.ptB.v, (uint64_t)c.entityA.v, (uint64_t)c.entityB.v,
                           (uint64_t)c.entityC.v, (uint64_t)c.entityD.v, (uint64_t)c.other,
                           (uint64_t)c.other2, (uint64_t)c.reference, (uint64_t)c.jointAngle,
                           (uint64_t)c.jointLeader.v, (uint64_t)c.jointPaused,
                           (uint64_t)c.poseTaught, (uint64_t)c.poseFree, (uint64_t)c.poseHeld,
                           (uint64_t)c.poseDefinesOn, (uint64_t)c.poseDefinesOff,
                           (uint64_t)c.followsCurve }) {
            mix(x);
        }
        mixValue(c.jointRatio);
        mixValue(c.jointOffset);
        for(int i = 0; i < n; i++) mixValue(c.poseValue[i]);
        // Its own value only where it has none at the poses, which would
        // otherwise go as S does.
        if(!c.HasAllPoses() && !c.reference && !c.jointLeader.v && !c.heldByRigid) {
            mixValue(c.valA);
        }
    }
    return key;
}

bool SolveSpaceUI::FindPoseBodies(hGroup hg) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || !g->PoseModeActive()) return false;
    PoseBodies &pb = poseBodies[hg.v];
    // As last found while the moves are being walked, or something's dragged;
    // and while what they're found from is the same.
    if(poseWalk.walking || sweepCollect.on || prodCollect.on || Dragging()) return pb.found;
    uint64_t key = PoseBodiesKey(hg);
    if(key != 0 && pb.key == key) return pb.found;

    // Its lines and curves, as short lines, at each step of a walk of the
    // moves from the first pose to the last, as if it were the active group.
    std::vector<hEntity> curves;
    SK.ForEachEntityOf(hg, [&](const Entity &e) {
        if(ConstraintBase::CurvePoints(&e) > 0) curves.push_back(e.h);
    });
    int lastK = (g->PoseCount() - 1) * g->PoseSteps();
    std::vector<std::vector<std::vector<std::pair<Vector, Vector>>>> at;
    bool walked = false;
    if(!curves.empty()) {
        hGroup was = GW.activeGroup;
        GW.activeGroup = hg;
        sweepCollect.on = true;
        sweepCollect.curves = curves;
        sweepCollect.at.assign(lastK + 1, {});
        PoseWalkResult r;
        walked = WalkPoseWith(hg, {}, &r);
        poseBodiesWalks++;
        GW.activeGroup = was;
        at = std::move(sweepCollect.at);
        sweepCollect.on = false;
        sweepCollect.curves.clear();
        sweepCollect.at.clear();
    }
    // At each step that was solved, all of them, piece by piece, as the
    // preview has them; and which of them move as one.
    size_t count = at.size();
    std::vector<std::vector<std::pair<Vector, Vector>>> frames(count);
    std::vector<std::vector<int>> pieces(count);
    std::vector<int> flags(count, POSE_SAMPLE_FAILED);
    int solved = 0;
    for(size_t k = 0; k < count; k++) {
        if(at[k].size() != curves.size()) continue;
        flags[k] = POSE_SAMPLE_OK;
        solved++;
        for(const auto &of : at[k]) {
            pieces[k].push_back((int)of.size());
            frames[k].insert(frames[k].end(), of.begin(), of.end());
        }
    }
    std::vector<int> bodyOf;
    std::vector<char> moving;
    bool found = false;
    if(walked && solved >= 2) {
        std::vector<int> defined = RigidBodyOfEach(hg, curves);
        int bodies = PreviewBodies(frames, pieces, flags, &bodyOf, &defined);
        found = bodies > 0;
        // And which of them move: any of whose lines and curves is, at any
        // step solved, in more or fewer pieces than at the first, or
        // anywhere else.
        moving.assign(bodies, 0);
        size_t first = count;
        for(size_t k = 0; k < count && first == count; k++) {
            if(flags[k] == POSE_SAMPLE_OK) first = k;
        }
        auto startsOf = [&](size_t k) {
            std::vector<size_t> starts(pieces[k].size() + 1, 0);
            for(size_t m = 0; m < pieces[k].size(); m++) {
                starts[m + 1] = starts[m] + (size_t)pieces[k][m];
            }
            return starts;
        };
        const double tol = 1e3 * LENGTH_EPS;
        std::vector<size_t> from = (first < count) ? startsOf(first) : std::vector<size_t>();
        for(size_t k = first + 1; k < count && found; k++) {
            if(flags[k] != POSE_SAMPLE_OK) continue;
            std::vector<size_t> at = startsOf(k);
            for(size_t m = 0; m < curves.size() && m < bodyOf.size(); m++) {
                if(moving[bodyOf[m]]) continue;
                size_t n0 = from[m + 1] - from[m], n1 = at[m + 1] - at[m];
                bool moved = (n0 != n1);
                for(size_t i = 0; i < n0 && !moved; i++) {
                    const auto &a = frames[first][from[m] + i], &b = frames[k][at[m] + i];
                    moved = a.first.Minus(b.first).Magnitude() > tol ||
                            a.second.Minus(b.second).Magnitude() > tol;
                }
                if(moved) moving[bodyOf[m]] = 1;
            }
        }
    }
    if(!found) {
        curves.clear();
        bodyOf.clear();
        moving.clear();
    }
    if(found != pb.found || curves != pb.curves || bodyOf != pb.bodyOf || moving != pb.moving) {
        pb.version = ++poseBodiesVersion;
    }
    pb.key = key;
    pb.found = found;
    pb.curves = std::move(curves);
    pb.bodyOf = std::move(bodyOf);
    pb.moving = std::move(moving);
    return found;
}

// The bodies of the group that a line or curve is of, as last found, and
// which of them it's of; or none, and why.
static const SolveSpaceUI::PoseBodies *BodiesWith(hEntity he, int *body, const char **why) {
    *why = NULL;
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(!e || ConstraintBase::CurvePoints(e) <= 0) {
        *why = "not a line or a curve";
        return NULL;
    }
    Group *g = SK.group.FindByIdNoOops(e->group);
    if(!g || !g->poseMode) {
        *why = "out of pose mode";
        return NULL;
    }
    if(g->PoseCount() < 2) {
        *why = "with fewer than two poses";
        return NULL;
    }
    auto it = SS.poseBodies.find(g->h.v);
    if(it == SS.poseBodies.end() || !it->second.found) {
        *why = "the moves not walked, or unable to be";
        return NULL;
    }
    const SolveSpaceUI::PoseBodies &pb = it->second;
    auto at = std::lower_bound(pb.curves.begin(), pb.curves.end(), he,
                               [](hEntity a, hEntity b) { return a.v < b.v; });
    if(at == pb.curves.end() || *at != he) {
        *why = "drawn since the moves were walked";
        return NULL;
    }
    *body = pb.bodyOf[at - pb.curves.begin()];
    return &pb;
}

bool SolveSpaceUI::PoseBodyOf(hEntity he, std::vector<hEntity> *curves, std::string *why) {
    if(curves) curves->clear();
    int body;
    const char *reason;
    const PoseBodies *pb = BodiesWith(he, &body, &reason);
    if(why) *why = reason ? reason : "";
    if(!pb) return false;
    for(size_t i = 0; curves && i < pb->curves.size(); i++) {
        if(pb->bodyOf[i] == body && SK.entity.FindByIdNoOops(pb->curves[i])) {
            curves->push_back(pb->curves[i]);
        }
    }
    return true;
}

uint64_t SolveSpaceUI::PoseBodyStamp(hEntity he) {
    int body;
    const char *reason;
    const PoseBodies *pb = BodiesWith(he, &body, &reason);
    return pb ? (pb->version << 24) + (uint64_t)body + 1 : 0;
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
    // Not moves that jump, or arrive at their poses otherwise than they're
    // defined, which a controller would follow as they are.
    if(!PoseMovesArriveAsDefined(hg, &why)) {
        Error(_("The moves don't arrive at their poses as they're defined, so they "
                "weren't exported:%s"), why.c_str());
        return false;
    }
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

// A sketch in 3d, as Group::MenuGroup makes one, right after the group, and
// made the active group; drawn in the workplane given, if any.
hGroup SolveSpaceUI::AddSketchGroupAfter(hGroup after, const std::string &name,
                                         hEntity workplane) {
    Group ng = {};
    ng.visible = true;
    ng.color = RGBi(100, 100, 100);
    ng.scale = 1;
    ng.type = Group::Type::DRAWING_3D;
    ng.name = name;
    ng.activeWorkplane = workplane;
    bool past = false;
    for(hGroup h : SK.groupOrder) {
        Group *gi = SK.GetGroup(h);
        if(past) gi->order += 1;
        if(gi->h == after) {
            ng.order = gi->order + 1;
            past = true;
        }
    }
    SK.AddGroupAndAssignId(&ng);
    SK.GetGroup(ng.h)->clean = false;
    GW.activeGroup = ng.h;
    GenerateAll();
    SK.GetGroup(ng.h)->Activate();
    return ng.h;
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

    GW.ClearSelection();
    UndoRemember();
    struct { hGroup h; } ng = { AddSketchGroupAfter(hg, "paths") };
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
