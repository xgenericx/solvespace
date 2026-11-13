//-----------------------------------------------------------------------------
// Rigid bodies: points and curves held in their shape, however they move as a
// whole, by where each is in a frame of the body's own; how free the shape of
// some is, by their own constraints; and dimensioned till it's determined.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

std::vector<SolveSpaceUI::RigidBody> SolveSpaceUI::RigidBodiesOf(hGroup hg) {
    std::vector<RigidBody> bodies;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || c.type != Constraint::Type::RIGID) continue;
        RigidBody *b = NULL;
        for(RigidBody &o : bodies) {
            if(o.first == c.ptB && o.second == c.entityA) b = &o;
        }
        if(!b) {
            bodies.push_back({});
            b = &bodies.back();
            b->workplane = c.workplane;
            b->first = c.ptB;
            b->second = c.entityA;
            b->third = c.entityB;
            b->points = { c.ptB, c.entityA };
        }
        b->constraints.push_back(c.h);
        if(c.ptA == c.entityA) b->label = c.h;
        if(c.ptA.v) {
            if(std::find(b->points.begin(), b->points.end(), c.ptA) == b->points.end()) {
                b->points.push_back(c.ptA);
            }
        } else if(c.entityC.v) {
            b->circles.push_back(c.entityC);
        }
    }
    return bodies;
}

// Of a rigid body, by any of its RIGID constraints, all that it holds: its
// lines and curves, all of whose points it holds, and its circles, whose
// radii it holds; and its points that are of none of those.
std::vector<hEntity> SolveSpaceUI::RigidBodyEntities(hConstraint hc) {
    std::vector<hEntity> held;
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || c->type != Constraint::Type::RIGID) return held;
    for(const RigidBody &b : RigidBodiesOf(c->group)) {
        if(std::find(b.constraints.begin(), b.constraints.end(), hc) == b.constraints.end()) {
            continue;
        }
        auto holds = [&](hEntity he) {
            return std::find(b.points.begin(), b.points.end(), he) != b.points.end();
        };
        std::vector<hEntity> onCurves;
        SK.ForEachEntityOf(c->group, [&](const Entity &e) {
            int n = ConstraintBase::CurvePoints(&e);
            if(n <= 0) return;
            bool all = true;
            if(e.type == Entity::Type::CIRCLE) {
                all = std::find(b.circles.begin(), b.circles.end(), e.h) != b.circles.end();
            } else {
                for(int i = 0; i < n && all; i++) all = holds(e.point[i]);
            }
            if(!all) return;
            held.push_back(e.h);
            for(int i = 0; i < n; i++) onCurves.push_back(e.point[i]);
        });
        for(hEntity he : b.points) {
            if(std::find(onCurves.begin(), onCurves.end(), he) == onCurves.end()) {
                held.push_back(he);
            }
        }
        break;
    }
    return held;
}

bool SolveSpaceUI::SelectRigidBodyOf(hConstraint hc) {
    std::vector<hEntity> held = RigidBodyEntities(hc);
    if(held.empty()) return false;
    GW.ClearSelection();
    for(hEntity he : held) GW.MakeSelected(he);
    GW.Invalidate();
    ScheduleShowTW();
    return true;
}

std::vector<hEntity> SolveSpaceUI::SelectedBodyEntities() {
    GW.GroupSelection();
    const auto &gs = GW.gs;
    std::vector<hEntity> entities;
    for(int i = 0; i < gs.points; i++) entities.push_back(gs.point[i]);
    for(int i = 0; i < gs.entities; i++) entities.push_back(gs.entity[i]);
    return entities;
}

bool SolveSpaceUI::GatherBody(const std::vector<hEntity> &entities, BodyParts *parts,
                              std::vector<hConstraint> *merged, bool quiet) {
    *parts = {};
    if(merged) merged->clear();
    hGroup hg = GW.activeGroup;
    auto fail = [&](const char *why, hEntity show) {
        if(!quiet) {
            if(show.v) {
                GW.ClearSelection();
                GW.MakeSelected(show);
            }
            Error("%s", why);
        }
        return false;
    };
    auto add = [](std::vector<hEntity> *to, hEntity he) {
        if(std::find(to->begin(), to->end(), he) == to->end()) to->push_back(he);
    };
    auto drawnHere = [&](const Entity *p) {
        return p->group == hg && (p->type == Entity::Type::POINT_IN_2D ||
                                  p->type == Entity::Type::POINT_IN_3D);
    };
    for(hEntity he : entities) {
        Entity *e = SK.entity.FindByIdNoOops(he);
        if(!e) continue;
        if(e->IsPoint()) {
            if(!drawnHere(e)) {
                return fail(_("Only points and curves drawn in the active group can be a body; "
                              "the selected point isn't."), he);
            }
            add(&parts->points, he);
            continue;
        }
        int n = ConstraintBase::CurvePoints(e);
        if(n == 0) {
            if(e->IsWorkplane() || e->IsNormal() || e->IsFace()) continue;
            return fail(_("Only points, lines, arcs, circles and cubics can be a body; the "
                          "selected entity isn't one."), he);
        }
        for(int i = 0; i < n; i++) {
            Entity *p = SK.entity.FindByIdNoOops(e->point[i]);
            if(e->group != hg || !p || !drawnHere(p)) {
                return fail(_("Only points and curves drawn in the active group can be a "
                              "body; the selected curve isn't."), he);
            }
            add(&parts->points, p->h);
        }
        add(&parts->curves, he);
    }
    // With all of any body that they're of already.
    if(merged) {
        for(const RigidBody &b : RigidBodiesOf(hg)) {
            bool of = false;
            for(hEntity p : b.points) {
                if(std::find(parts->points.begin(), parts->points.end(), p) != parts->points.end()) {
                    of = true;
                }
            }
            if(!of) continue;
            for(hEntity p : b.points) add(&parts->points, p);
            for(hEntity c : b.circles) add(&parts->curves, c);
            merged->insert(merged->end(), b.constraints.begin(), b.constraints.end());
        }
    }
    if(parts->points.size() < 2) {
        return fail(_("Select the lines and curves of the body, or at least two of its "
                      "points."), {});
    }
    // All in one workplane, or all free in 3d.
    hEntity wrkpl = {};
    bool flat = true, free = true;
    for(hEntity hp : parts->points) {
        Entity *p = SK.GetEntity(hp);
        if(p->type == Entity::Type::POINT_IN_2D) {
            free = false;
            if(!wrkpl.v) {
                wrkpl = p->workplane;
            } else if(p->workplane != wrkpl) {
                flat = false;
            }
        } else {
            flat = false;
        }
    }
    if(flat) {
        parts->workplane = wrkpl;
    } else if(free) {
        parts->workplane = Entity::FREE_IN_3D;
        for(hEntity hc : parts->curves) {
            Entity *e = SK.GetEntity(hc);
            if(e->type == Entity::Type::CIRCLE || e->type == Entity::Type::ARC_OF_CIRCLE) {
                return fail(_("A circle or arc drawn free in 3d can't be held rigid yet; draw "
                              "it in a workplane."), hc);
            }
        }
    } else {
        return fail(_("A body is all in one workplane, or all free in 3d; what's selected is "
                      "drawn partly in one and partly not, or in two."), {});
    }
    return true;
}

namespace {

typedef SolveSpaceUI::BodyParts BodyParts;

bool Has(const std::vector<hEntity> &list, hEntity he) {
    return std::find(list.begin(), list.end(), he) != list.end();
}

// Whether the body that the parts would be has all of a point or curve: a
// point, or all of a curve's points, and of a circle, its radius too.
bool PartsHold(const BodyParts &parts, hEntity he) {
    if(!he.v) return true;
    if(Has(parts.points, he)) return true;
    EntityBase *e = SK.entity.FindByIdNoOops(he);
    if(!e || e->IsPoint()) return false;
    int n = ConstraintBase::CurvePoints(e);
    if(n == 0) return false;
    if(e->type == Entity::Type::CIRCLE && !Has(parts.curves, he)) return false;
    for(int i = 0; i < n; i++) {
        if(!Has(parts.points, e->point[i])) return false;
    }
    return true;
}

// And of all that a constraint is of: as it's measured in the body's own
// plane, or in 3d, not projected into another.
bool PartsHoldAll(const BodyParts &parts, const ConstraintBase &c) {
    if(c.workplane != Entity::FREE_IN_3D && c.workplane != parts.workplane) return false;
    return PartsHold(parts, c.ptA) && PartsHold(parts, c.ptB) && PartsHold(parts, c.entityA) &&
           PartsHold(parts, c.entityB) && PartsHold(parts, c.entityC) &&
           PartsHold(parts, c.entityD);
}

// Where a point is, as its body is held: in its workplane, or in 3d.
Vector BodyCoords(hEntity he, hEntity wrkpl) {
    Entity *e = SK.GetEntity(he);
    if(wrkpl == Entity::FREE_IN_3D) return e->PointGetNum();
    ExprVector ev = e->PointGetExprsInWorkplane(wrkpl);
    return Vector::From(ev.x->Eval(), ev.y->Eval(), 0);
}

// Whether an arc keeps its end as far from its centre as its start, as it
// does unless it's copied, or its ends are joined into a whole circle.
bool ArcKeepsRadius(const Entity *arc) {
    if(SK.GetEntity(arc->point[0])->type != Entity::Type::POINT_IN_2D) return false;
    for(const Constraint &c : SK.constraint) {
        if(c.group == arc->group && c.type == Constraint::Type::POINTS_COINCIDENT &&
           ((c.ptA == arc->point[1] && c.ptB == arc->point[2]) ||
            (c.ptA == arc->point[2] && c.ptB == arc->point[1]))) {
            return false;
        }
    }
    return true;
}

// The frame a body is held in, as its RIGID equations have it.
struct Frame {
    Vector  a, e, n, side;
    double  span, lift;
    bool    in3d;

    Vector Local(Vector p) const {
        Vector q = p.Minus(a);
        double along = q.Dot(e) / span;
        if(!in3d) return Vector::From(along, (e.x * q.y - e.y * q.x) / span, 0);
        return Vector::From(along, q.Dot(side), q.Dot(n));
    }
};

// How it moves and turns as a whole, without changing shape: in a plane, two
// ways along and one round, or for one point, the two along; in 3d, three
// and three, or only two round, for points all in a line, or none, for one.
int WholeMotions(const BodyParts &parts) {
    bool in3d = (parts.workplane == Entity::FREE_IN_3D);
    std::vector<Vector> at;
    for(hEntity hp : parts.points) at.push_back(BodyCoords(hp, parts.workplane));
    size_t ia = 0, ib = 0;
    double span = 0;
    for(size_t i = 0; i < at.size(); i++) {
        for(size_t j = i + 1; j < at.size(); j++) {
            double d = at[i].Minus(at[j]).Magnitude();
            if(d > span) {
                span = d;
                ia = i;
                ib = j;
            }
        }
    }
    double tol = max(1e3 * LENGTH_EPS, 1e-6 * span);
    if(span < tol) return in3d ? 3 : 2;
    if(!in3d) return 3;
    for(const Vector &p : at) {
        if(p.DistanceToLine(at[ia], at[ib].Minus(at[ia])) > tol) return 6;
    }
    return 5;
}

// Rows of the Jacobian, as derivatives by the body's own parameters, kept as
// an orthonormal basis of those of them that aren't combinations of others.
struct ShapeRows {
    std::vector<hParam>                 columns;
    std::map<uint32_t, size_t>          columnOf;
    std::vector<std::vector<double>>    basis;

    void AddColumn(hParam hp) {
        if(!hp.v || columnOf.count(hp.v)) return;
        columnOf[hp.v] = columns.size();
        columns.push_back(hp);
    }
    std::vector<double> RowOf(const Expr *e) const {
        std::vector<double> r(columns.size(), 0);
        for(size_t k = 0; k < columns.size(); k++) {
            if(e->DependsOn(columns[k])) r[k] = e->PartialWrt(columns[k])->Eval();
        }
        return r;
    }
    // Added, if not within tol of what's there, as a fraction of its size.
    bool Add(std::vector<double> r, double tol) {
        double size = 0;
        for(double x : r) size += x * x;
        size = sqrt(size);
        if(!std::isfinite(size) || size < 1e-300) return false;
        for(int pass = 0; pass < 2; pass++) {
            for(const std::vector<double> &q : basis) {
                double d = 0;
                for(size_t k = 0; k < r.size(); k++) d += q[k] * r[k];
                for(size_t k = 0; k < r.size(); k++) r[k] -= d * q[k];
            }
        }
        double left = 0;
        for(double x : r) left += x * x;
        left = sqrt(left);
        if(!(left > tol * size)) return false;
        for(double &x : r) x /= left;
        basis.push_back(std::move(r));
        return true;
    }
};

// The parts' own parameters, and the rows of their own constraints, and of
// their curves, as those are; and how many independent rows would determine
// their shape.
void ShapeRowsOf(hGroup hg, const BodyParts &parts, ShapeRows *rows, int *needed) {
    for(hEntity hp : parts.points) {
        Entity *p = SK.GetEntity(hp);
        int n = (p->type == Entity::Type::POINT_IN_2D) ? 2 : 3;
        for(int k = 0; k < n; k++) rows->AddColumn(p->param[k]);
    }
    for(hEntity hc : parts.curves) {
        Entity *e = SK.GetEntity(hc);
        if(e->type == Entity::Type::CIRCLE) rows->AddColumn(SK.GetEntity(e->distance)->param[0]);
    }
    std::vector<const Constraint *> own;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        if(c.type != Constraint::Type::RIGID && !c.IsShapeInvariant()) continue;
        if(!PartsHoldAll(parts, c)) continue;
        own.push_back(&c);
        // With what's its own, as where along a line a point is.
        for(int i = 0; i < c.ParamCount(); i++) rows->AddColumn(c.ParamAt(i));
        if(c.ParamCount() == 0 && c.valP.v && !c.JointAngleHasParam()) rows->AddColumn(c.valP);
    }
    IdList<Equation, hEquation> eqs = {};
    // What a rigid body holds anyway, as it is, since its body may only be
    // partly of these.
    for(const Constraint *c : own) c->GenerateEquations(&eqs, /*forReference=*/c->heldByRigid);
    for(hEntity hc : parts.curves) SK.GetEntity(hc)->GenerateEquations(&eqs);
    for(const Equation &eq : eqs) rows->Add(rows->RowOf(eq.e), 1e-9);
    eqs.Clear();
    *needed = (int)rows->columns.size() - WholeMotions(parts);
}

} // namespace

bool SolveSpaceUI::MakeRigid(const std::vector<hEntity> &entities) {
    hGroup hg = GW.activeGroup;
    BodyParts parts;
    std::vector<hConstraint> merged;
    if(!GatherBody(entities, &parts, &merged, /*quiet=*/false)) return false;

    // A joint within it, or what changes between the poses: it isn't rigid.
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || c.type == Constraint::Type::RIGID || !PartsHoldAll(parts, c)) continue;
        bool changes = false;
        Group *g = SK.GetGroup(hg);
        if(c.HasAllPoses()) {
            for(int i = 1; i < g->PoseCount(); i++) {
                if(fabs(c.poseValue[i] - c.poseValue[0]) > 1e-9 * (1 + fabs(c.poseValue[0]))) {
                    changes = true;
                }
            }
        }
        if(c.IsJointAngle() || c.JointLeader() || changes) {
            GW.ClearSelection();
            GW.MakeSelected(c.h);
            Error(_("The selected dimension is within what would be rigid, and it's a joint, or "
                    "it changes between the poses, which a rigid body can't. Make each link "
                    "rigid on its own, and leave the joints between them."));
            return false;
        }
    }

    std::vector<Constraint> made;
    const char *why = NULL;
    if(!RigidConstraintsFor(hg, parts, &made, &why)) {
        Error("%s", why);
        return false;
    }

    // Made, unless it's held in its shape by what it's joined to as well, and
    // so would be redundant; which the rank tells, that a group that allows
    // redundancy, or doesn't count its freedom, doesn't find.
    UndoRemember();
    Group *g = SK.GetGroup(hg);
    const bool allowRedundant = g->allowRedundant, suppressDof = g->suppressDofCalculation;
    g->allowRedundant = false;
    g->suppressDofCalculation = false;
    int rankBefore = 0, rankAfter = 0;
    SolveResult before = TestRankForGroup(hg, &rankBefore);
    std::vector<Constraint> removed;
    for(hConstraint hc : merged) {
        removed.push_back(*SK.GetConstraint(hc));
        SK.constraint.RemoveById(hc);
    }
    std::vector<hConstraint> added;
    for(Constraint &c : made) added.push_back(Constraint::AddConstraint(&c, /*rememberForUndo=*/false));
    SolveResult after = TestRankForGroup(hg, &rankAfter);
    g = SK.GetGroup(hg);
    g->allowRedundant = allowRedundant;
    g->suppressDofCalculation = suppressDof;
    if(after == SolveResult::REDUNDANT_OKAY && before == SolveResult::OKAY) {
        for(hConstraint hc : added) Constraint::RemoveJustAdded(hc);
        for(Constraint &c : removed) SK.constraint.Add(&c);
        MarkGroupDirty(hg);
        GenerateAll();
        Error(_("Holding that rigid would overconstrain the sketch: what it's joined to holds "
                "its shape as well, as where it's pinned at two places to what doesn't move. "
                "Make rigid only what's free to change its shape."));
        return false;
    }
    ForgetPoseWalkCache();
    poseWalk.dirty = true;
    MarkGroupDirty(hg);
    GenerateAll();
    ScheduleShowTW();
    ScheduleShowMW();
    return true;
}

bool SolveSpaceUI::RigidConstraintsFor(hGroup hg, const BodyParts &parts,
                                       std::vector<Constraint> *made, const char **why) {
    const hEntity wrkpl = parts.workplane;
    const bool in3d = (wrkpl == Entity::FREE_IN_3D);
    // Its frame: from the two of its points furthest apart, and in 3d, toward
    // the one furthest from the line between them. Not from the end of an
    // arc, which holds only where it is the way the arc goes, if there are
    // two others to be had.
    std::vector<Vector> at;
    for(hEntity hp : parts.points) at.push_back(BodyCoords(hp, wrkpl));
    std::set<uint32_t> arcEnds;
    std::vector<Entity *> arcs;
    for(hEntity hc : parts.curves) {
        Entity *e = SK.GetEntity(hc);
        if(e->type != Entity::Type::ARC_OF_CIRCLE || !ArcKeepsRadius(e)) continue;
        arcs.push_back(e);
        arcEnds.insert(e->point[1].v);
        arcEnds.insert(e->point[2].v);
    }
    std::vector<size_t> eligible;
    for(size_t i = 0; i < parts.points.size(); i++) {
        if(!arcEnds.count(parts.points[i].v)) eligible.push_back(i);
    }
    size_t ia = 0, ib = 0;
    double span = -1;
    if(eligible.size() >= 2) {
        for(size_t i = 0; i < eligible.size(); i++) {
            for(size_t j = i + 1; j < eligible.size(); j++) {
                double d = at[eligible[i]].Minus(at[eligible[j]]).Magnitude();
                if(d > span) {
                    span = d;
                    ia = eligible[i];
                    ib = eligible[j];
                }
            }
        }
    } else {
        ia = eligible.empty() ? 0 : eligible[0];
        for(size_t j = 0; j < at.size(); j++) {
            double d = at[ia].Minus(at[j]).Magnitude();
            if(j != ia && d > span) {
                span = d;
                ib = j;
            }
        }
    }
    if(span < 1e3 * LENGTH_EPS) {
        *why = _("Its points are all in one place, so there's no shape to hold.");
        return false;
    }
    Frame frame = {};
    frame.in3d = in3d;
    frame.a = at[ia];
    frame.e = at[ib].Minus(at[ia]);
    frame.span = span;
    size_t ic = 0;
    if(in3d) {
        double off = -1;
        for(size_t k = 0; k < at.size(); k++) {
            double d = at[k].DistanceToLine(frame.a, frame.e);
            if(d > off) {
                off = d;
                ic = k;
            }
        }
        if(off < max(1e3 * LENGTH_EPS, 1e-6 * span)) {
            *why = _("Its points are all in a line in 3d, which turns about the line without "
                     "changing shape; hold it with lengths instead, or draw it in a "
                     "workplane.");
            return false;
        }
        Vector out = frame.e.Cross(at[ic].Minus(frame.a));
        frame.lift = out.Magnitude() / span;
        frame.n = out.ScaledBy(1 / (span * frame.lift));
        frame.side = frame.n.Cross(frame.e).ScaledBy(1 / span);
    }
    hEntity first = parts.points[ia], second = parts.points[ib],
            third = in3d ? parts.points[ic] : Entity::NO_ENTITY;
    // Of each arc, the end that's neither of those.
    std::map<uint32_t, Entity *> endOf;
    for(Entity *arc : arcs) {
        hEntity end = (arc->point[2] != first && arc->point[2] != second) ? arc->point[2]
                                                                          : arc->point[1];
        endOf[end.v] = arc;
    }

    auto fresh = [&]() {
        Constraint c = {};
        c.group = hg;
        c.workplane = wrkpl;
        c.type = Constraint::Type::RIGID;
        c.ptB = first;
        c.entityA = second;
        c.entityB = third;
        c.rigid[Constraint::RIGID_SPAN] = span;
        c.rigid[Constraint::RIGID_LIFT] = in3d ? frame.lift : 0;
        return c;
    };
    for(size_t i = 0; i < parts.points.size(); i++) {
        if(i == ia) continue;
        Constraint c = fresh();
        c.ptA = parts.points[i];
        if(i == ib) {
            c.valA = span;
        } else {
            Vector local = frame.Local(at[i]);
            c.valA = local.x;
            c.rigid[Constraint::RIGID_ACROSS] = local.y;
            c.rigid[Constraint::RIGID_OUT] = local.z;
            auto arc = endOf.find(c.ptA.v);
            if(arc != endOf.end()) {
                Vector centre = frame.Local(BodyCoords(arc->second->point[0], wrkpl));
                Vector radial = local.Minus(centre);
                c.entityC = arc->second->h;
                c.rigid[Constraint::RIGID_TANGENT] = atan2(radial.x, -radial.y);
            }
        }
        made->push_back(c);
    }
    for(hEntity hc : parts.curves) {
        Entity *e = SK.GetEntity(hc);
        if(e->type != Entity::Type::CIRCLE) continue;
        Constraint c = fresh();
        c.entityC = hc;
        c.valA = e->CircleGetRadiusNum();
        made->push_back(c);
    }
    return true;
}

int SolveSpaceUI::Unrigid(const std::vector<hEntity> &entities,
                          const std::vector<hConstraint> &constraints) {
    hGroup hg = GW.activeGroup;
    std::set<uint32_t> points;
    for(hEntity he : entities) {
        Entity *e = SK.entity.FindByIdNoOops(he);
        if(!e) continue;
        if(e->IsPoint()) {
            points.insert(he.v);
            continue;
        }
        int n = ConstraintBase::CurvePoints(e);
        for(int i = 0; i < n; i++) points.insert(e->point[i].v);
    }
    std::vector<hConstraint> remove;
    int bodies = 0;
    for(const RigidBody &b : RigidBodiesOf(hg)) {
        bool of = false;
        for(hEntity p : b.points) {
            if(points.count(p.v)) of = true;
        }
        for(hConstraint hc : constraints) {
            if(std::find(b.constraints.begin(), b.constraints.end(), hc) != b.constraints.end()) {
                of = true;
            }
        }
        if(!of) continue;
        bodies++;
        remove.insert(remove.end(), b.constraints.begin(), b.constraints.end());
    }
    if(bodies == 0) return 0;
    UndoRemember();
    for(hConstraint hc : remove) SK.constraint.RemoveById(hc);
    ForgetPoseWalkCache();
    poseWalk.dirty = true;
    MarkGroupDirty(hg);
    GenerateAll();
    ScheduleShowTW();
    ScheduleShowMW();
    return bodies;
}

// As many points as a body's shape is found for, at most, its rank being
// found densely: far more than any link has, and few enough to be quick.
static const size_t MOST_BODY_POINTS = 100;

int SolveSpaceUI::ShapeFreedoms(const std::vector<hEntity> &entities) {
    BodyParts parts;
    if(!GatherBody(entities, &parts, NULL, /*quiet=*/true)) return -1;
    if(parts.points.size() > MOST_BODY_POINTS) return -1;
    ShapeRows rows;
    int needed;
    ShapeRowsOf(GW.activeGroup, parts, &rows, &needed);
    return max(0, needed - (int)rows.basis.size());
}

int SolveSpaceUI::FullyDimension(const std::vector<hEntity> &entities) {
    hGroup hg = GW.activeGroup;
    BodyParts parts;
    if(!GatherBody(entities, &parts, NULL, /*quiet=*/false)) return -1;
    if(parts.points.size() > MOST_BODY_POINTS) {
        Error(_("That's more than a hundred points; dimension a link at a time."));
        return -1;
    }
    for(const RigidBody &b : RigidBodiesOf(hg)) {
        for(hEntity p : b.points) {
            if(!Has(parts.points, p)) continue;
            GW.ClearSelection();
            GW.MakeSelected(b.label);
            Error(_("That's rigid already, which holds its shape; unrigid it first to "
                    "dimension it instead."));
            return -1;
        }
    }
    ShapeRows rows;
    int needed;
    ShapeRowsOf(hg, parts, &rows, &needed);
    if((int)rows.basis.size() >= needed) return 0;

    // What might be added, in turn: the lengths of its lines, the radii of
    // its circles and arcs, the angles where its lines meet, not where they
    // nearly line up, which tells little; then the distances between its
    // points, the furthest apart first, which tell the most.
    std::vector<Constraint> candidates;
    auto fresh = [&](Constraint::Type type) {
        Constraint c = {};
        c.group = hg;
        c.workplane = parts.workplane;
        c.type = type;
        return c;
    };
    std::vector<Entity *> lines;
    for(hEntity hc : parts.curves) {
        Entity *e = SK.GetEntity(hc);
        if(e->type == Entity::Type::LINE_SEGMENT) {
            lines.push_back(e);
            Constraint c = fresh(Constraint::Type::PT_PT_DISTANCE);
            c.ptA = e->point[0];
            c.ptB = e->point[1];
            candidates.push_back(c);
        }
    }
    for(hEntity hc : parts.curves) {
        Entity *e = SK.GetEntity(hc);
        if(e->type != Entity::Type::CIRCLE && e->type != Entity::Type::ARC_OF_CIRCLE) continue;
        Constraint c = fresh(Constraint::Type::DIAMETER);
        c.entityA = hc;
        candidates.push_back(c);
    }
    // Which points are one, by coincident constraints.
    std::map<uint32_t, uint32_t> parent;
    std::function<uint32_t(uint32_t)> find = [&](uint32_t v) -> uint32_t {
        auto it = parent.find(v);
        if(it == parent.end() || it->second == v) return v;
        return it->second = find(it->second);
    };
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || c.type != Constraint::Type::POINTS_COINCIDENT) continue;
        uint32_t a = find(c.ptA.v), b = find(c.ptB.v);
        if(a != b) parent[a] = b;
    }
    auto coords = [&](hEntity hp) { return BodyCoords(hp, parts.workplane); };
    for(size_t i = 0; i < lines.size(); i++) {
        for(size_t j = i + 1; j < lines.size(); j++) {
            bool meet = false;
            for(int s = 0; s < 2; s++) {
                for(int t = 0; t < 2; t++) {
                    if(find(lines[i]->point[s].v) == find(lines[j]->point[t].v)) meet = true;
                }
            }
            if(!meet) continue;
            Vector da = coords(lines[i]->point[1]).Minus(coords(lines[i]->point[0])),
                   db = coords(lines[j]->point[1]).Minus(coords(lines[j]->point[0]));
            double size = da.Magnitude() * db.Magnitude();
            if(size < LENGTH_EPS || da.Cross(db).Magnitude() / size < 0.1) continue;
            Constraint c = fresh(Constraint::Type::ANGLE);
            c.entityA = lines[i]->h;
            c.entityB = lines[j]->h;
            candidates.push_back(c);
        }
    }
    struct Apart {
        hEntity a, b;
        double  d;
    };
    std::vector<Apart> pairs;
    for(size_t i = 0; i < parts.points.size(); i++) {
        for(size_t j = i + 1; j < parts.points.size(); j++) {
            hEntity a = parts.points[i], b = parts.points[j];
            if(find(a.v) == find(b.v)) continue;
            double d = coords(a).Minus(coords(b)).Magnitude();
            if(d > 1e3 * LENGTH_EPS) pairs.push_back({ a, b, d });
        }
    }
    std::stable_sort(pairs.begin(), pairs.end(),
                     [](const Apart &x, const Apart &y) { return x.d > y.d; });
    for(const Apart &p : pairs) {
        Constraint c = fresh(Constraint::Type::PT_PT_DISTANCE);
        c.ptA = p.a;
        c.ptB = p.b;
        candidates.push_back(c);
    }

    // Each that tells something its own constraints don't, and that what
    // it's joined to doesn't either, which the rank of the whole group
    // tells: first those that tell it clearly, then any that tell it at all.
    UndoRemember();
    Group *g = SK.GetGroup(hg);
    const bool allowRedundant = g->allowRedundant, suppressDof = g->suppressDofCalculation;
    g->allowRedundant = false;
    g->suppressDofCalculation = false;
    int rankNow = 0;
    SolveResult now = TestRankForGroup(hg, &rankNow);
    std::vector<char> tried(candidates.size(), 0);
    int added = 0;
    for(double tol : { 1e-3, 1e-8 }) {
        for(size_t i = 0; i < candidates.size(); i++) {
            if((int)rows.basis.size() >= needed) break;
            if(tried[i]) continue;
            Constraint c = candidates[i];
            c.ModifyToSatisfy();
            IdList<Equation, hEquation> eqs = {};
            c.GenerateEquations(&eqs, /*forReference=*/true);
            std::vector<double> row;
            if(eqs.n == 1) {
                for(const Equation &eq : eqs) row = rows.RowOf(eq.e);
            }
            eqs.Clear();
            if(row.empty() || !rows.Add(row, tol)) continue;
            tried[i] = 1;
            hConstraint hc = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
            int rankAfter = 0;
            SolveResult after = TestRankForGroup(hg, &rankAfter);
            if((now == SolveResult::OKAY && after == SolveResult::REDUNDANT_OKAY) ||
               (now == SolveResult::REDUNDANT_OKAY && after == SolveResult::REDUNDANT_OKAY &&
                rankAfter == rankNow)) {
                Constraint::RemoveJustAdded(hc);
            } else {
                added++;
                now = after;
                rankNow = rankAfter;
            }
        }
    }
    g = SK.GetGroup(hg);
    g->allowRedundant = allowRedundant;
    g->suppressDofCalculation = suppressDof;
    if(added > 0) {
        ForgetPoseWalkCache();
        poseWalk.dirty = true;
        MarkGroupDirty(hg);
        GenerateAll();
        ScheduleShowTW();
        ScheduleShowMW();
    }
    return added;
}

} // namespace SolveSpace
