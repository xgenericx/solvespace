//-----------------------------------------------------------------------------
// Implementation of the Constraint menu, to create new constraints in
// the sketch.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

std::string Constraint::Name() const {
    // What an obstacle keeps by itself, by the obstacle, as its handle comes
    // and goes with it.
    if(IsObstacleRule()) {
        Entity *e = SK.entity.FindByIdNoOops(entityB);
        return (type == Type::OVERLAP_INSIDE ? "work area " : "obstacle ") +
               (e ? e->DescriptionString() : std::string("(gone)"));
    }
    return alias.empty() ? ssprintf("c%03x", h.v) : alias;
}

std::string Constraint::NameOf(hConstraint hc) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    return c ? c->Name() : ssprintf("c%03x", hc.v);
}

// A letter or an underscore, then up to 31 letters, digits, underscores,
// dots and dashes; and not like the name of a constraint without one, as
// c1f, which would be confused with it.
bool Constraint::IsValidAlias(const std::string &alias, std::string *why) {
    if(alias.empty() || alias.size() > 32) {
        *why = _("An alias must be from 1 to 32 characters long.");
        return false;
    }
    if(!(isalpha((unsigned char)alias[0]) || alias[0] == '_')) {
        *why = _("An alias must start with a letter or an underscore.");
        return false;
    }
    for(char ch : alias) {
        if(!(isalnum((unsigned char)ch) || ch == '_' || ch == '.' || ch == '-')) {
            *why = _("An alias can only have letters, digits, underscores, dots and dashes.");
            return false;
        }
    }
    if(tolower((unsigned char)alias[0]) == 'c' && alias.size() > 1 &&
       alias.find_first_not_of("0123456789abcdefABCDEF", 1) == std::string::npos) {
        *why = _("An alias can't look like a constraint's own name, as c007 does.");
        return false;
    }
    return true;
}

// A point, or a curve, as a run of pieces, each from 0 to 1, as one run from
// 0 to how many pieces there are.
namespace {
struct Along {
    bool                point = false;
    Vector              p;
    std::vector<SBezier> pieces;
    double Length() const { return point ? 0 : (double)pieces.size(); }
    Vector At(double u) const {
        if(point) return p;
        int i = max(0, min((int)pieces.size() - 1, (int)floor(u)));
        return pieces[i].PointAt(max(0.0, min(1.0, u - i)));
    }
};
}
static bool AlongOf(hEntity he, Along *along) {
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(!e) return false;
    if(e->IsPoint()) {
        along->point = true;
        along->p = e->PointGetNum();
        return true;
    }
    SBezierList sbl = {};
    e->GenerateBezierCurves(&sbl);
    for(const SBezier &sb : sbl.l) along->pieces.push_back(sb);
    sbl.Clear();
    return !along->pieces.empty();
}

double ConstraintBase::ClearanceBetween(hEntity ha, hEntity hb, Vector *pa, Vector *pb) {
    Along a, b;
    if(!AlongOf(ha, &a) || !AlongOf(hb, &b)) return NAN;
    // The nearest of many places along each.
    const int EACH = 24;
    auto places = [&](const Along &c) {
        std::vector<double> u;
        if(c.point) return std::vector<double>{ 0 };
        int n = (int)(c.Length() * EACH);
        for(int i = 0; i <= n; i++) u.push_back(c.Length() * i / n);
        return u;
    };
    std::vector<double> ua = places(a), ub = places(b);
    std::vector<Vector> at, bt;
    for(double u : ua) at.push_back(a.At(u));
    for(double u : ub) bt.push_back(b.At(u));
    size_t ia = 0, ib = 0;
    double best = VERY_POSITIVE;
    for(size_t i = 0; i < at.size(); i++) {
        for(size_t j = 0; j < bt.size(); j++) {
            double d = at[i].Minus(bt[j]).MagSquared();
            if(d < best) {
                best = d;
                ia = i;
                ib = j;
            }
        }
    }
    // Then nearer again, along both at once: each step as far along each as
    // takes the one place to the other, by the way each goes there, damped
    // where that doesn't get nearer; which finds where they cross exactly.
    double u = ua[ia], v = ub[ib];
    auto gap = [&](double x, double y) { return a.At(x).Minus(b.At(y)); };
    auto along = [](const Along &c, double x) {
        if(c.point) return Vector::From(0, 0, 0);
        const double h = 1e-6;
        double lo = max(0.0, x - h), hi = min(c.Length(), x + h);
        return c.At(hi).Minus(c.At(lo)).ScaledBy(1 / (hi - lo));
    };
    double damping = 1e-3;
    for(int i = 0; i < 100; i++) {
        Vector r = gap(u, v);
        double f = r.MagSquared();
        if(f < 1e-30) break;
        Vector du = along(a, u), dv = along(b, v).ScaledBy(-1);
        double aa = du.Dot(du), ab = du.Dot(dv), bb = dv.Dot(dv);
        double ra = -du.Dot(r), rb = -dv.Dot(r);
        double m = max(aa, bb);
        if(m <= 0) break;
        double a11 = aa + damping * m, a22 = bb + damping * m, det = a11 * a22 - ab * ab;
        if(fabs(det) < 1e-300) {
            damping *= 10;
            continue;
        }
        double x = u + (ra * a22 - rb * ab) / det, y = v + (rb * a11 - ra * ab) / det;
        x = max(0.0, min(a.Length(), x));
        y = max(0.0, min(b.Length(), y));
        if(gap(x, y).MagSquared() < f) {
            u = x;
            v = y;
            damping = max(1e-12, damping / 4);
        } else {
            damping *= 8;
            if(damping > 1e12) break;
        }
    }
    Vector p = a.At(u), q = b.At(v);
    if(pa) *pa = p;
    if(pb) *pb = q;
    return p.Minus(q).Magnitude();
}

std::string Constraint::DescriptionString() const {
    if(IsObstacleRule()) return Name();
    if(!alias.empty()) return alias;
    return HandleDescription();
}

std::string Constraint::HandleDescription() const {
    std::string s;
    switch(type) {
        case Type::POINTS_COINCIDENT:   s = C_("constr-name", "pts-coincident"); break;
        case Type::PT_PT_DISTANCE:      s = C_("constr-name", "pt-pt-distance"); break;
        case Type::CLEARANCE:           s = C_("constr-name", "clearance"); break;
        case Type::PT_LINE_DISTANCE:    s = C_("constr-name", "pt-line-distance"); break;
        case Type::PT_PLANE_DISTANCE:   s = C_("constr-name", "pt-plane-distance"); break;
        case Type::PT_FACE_DISTANCE:    s = C_("constr-name", "pt-face-distance"); break;
        case Type::PROJ_PT_DISTANCE:    s = C_("constr-name", "proj-pt-pt-distance"); break;
        case Type::PT_IN_PLANE:         s = C_("constr-name", "pt-in-plane"); break;
        case Type::PT_ON_LINE:          s = C_("constr-name", "pt-on-line"); break;
        case Type::PT_ON_FACE:          s = C_("constr-name", "pt-on-face"); break;
        case Type::EQUAL_LENGTH_LINES:  s = C_("constr-name", "eq-length"); break;
        case Type::EQ_LEN_PT_LINE_D:    s = C_("constr-name", "eq-length-and-pt-ln-dist"); break;
        case Type::EQ_PT_LN_DISTANCES:  s = C_("constr-name", "eq-pt-line-distances"); break;
        case Type::LENGTH_RATIO:        s = C_("constr-name", "length-ratio"); break;
        case Type::ARC_ARC_LEN_RATIO:   s = C_("constr-name", "arc-arc-length-ratio"); break;
        case Type::ARC_LINE_LEN_RATIO:  s = C_("constr-name", "arc-line-length-ratio"); break;
        case Type::LENGTH_DIFFERENCE:   s = C_("constr-name", "length-difference"); break;
        case Type::ARC_ARC_DIFFERENCE:  s = C_("constr-name", "arc-arc-len-difference"); break;
        case Type::ARC_LINE_DIFFERENCE: s = C_("constr-name", "arc-line-len-difference"); break;
        case Type::SYMMETRIC:           s = C_("constr-name", "symmetric"); break;
        case Type::SYMMETRIC_HORIZ:     s = C_("constr-name", "symmetric-h"); break;
        case Type::SYMMETRIC_VERT:      s = C_("constr-name", "symmetric-v"); break;
        case Type::SYMMETRIC_LINE:      s = C_("constr-name", "symmetric-line"); break;
        case Type::AT_MIDPOINT:         s = C_("constr-name", "at-midpoint"); break;
        case Type::HORIZONTAL:          s = C_("constr-name", "horizontal"); break;
        case Type::VERTICAL:            s = C_("constr-name", "vertical"); break;
        case Type::DIAMETER:            s = C_("constr-name", "diameter"); break;
        case Type::PT_ON_CIRCLE:        s = C_("constr-name", "pt-on-circle"); break;
        case Type::SAME_ORIENTATION:    s = C_("constr-name", "same-orientation"); break;
        case Type::ANGLE:
            s = jointAngle ? C_("constr-name", "joint-angle") : C_("constr-name", "angle");
            break;
        case Type::PARALLEL:            s = C_("constr-name", "parallel"); break;
        case Type::ARC_LINE_TANGENT:    s = C_("constr-name", "arc-line-tangent"); break;
        case Type::CUBIC_LINE_TANGENT:  s = C_("constr-name", "cubic-line-tangent"); break;
        case Type::CURVE_CURVE_TANGENT: s = C_("constr-name", "curve-curve-tangent"); break;
        case Type::PERPENDICULAR:       s = C_("constr-name", "perpendicular"); break;
        case Type::EQUAL_RADIUS:        s = C_("constr-name", "eq-radius"); break;
        case Type::EQUAL_ANGLE:         s = C_("constr-name", "eq-angle"); break;
        case Type::EQUAL_LINE_ARC_LEN:  s = C_("constr-name", "eq-line-len-arc-len"); break;
        case Type::WHERE_DRAGGED:       s = C_("constr-name", "lock-where-dragged"); break;
        case Type::PT_ON_CUBIC:         s = C_("constr-name", "pt-on-cubic"); break;
        case Type::CUBIC_LINE_TANGENT_AT: s = C_("constr-name", "cubic-line-tangent-at"); break;
        case Type::CUBIC_LINE_NORMAL:   s = C_("constr-name", "cubic-line-normal"); break;
        case Type::CUBIC_CIRCLE_TANGENT: s = C_("constr-name", "cubic-circle-tangent"); break;
        case Type::CUBIC_CUBIC_TANGENT: s = C_("constr-name", "cubic-cubic-tangent"); break;
        case Type::RIGID:               s = C_("constr-name", "rigid"); break;
        case Type::OVERLAP_INSIDE:      s = C_("constr-name", "inside"); break;
        case Type::OVERLAP_OVERLAPS:    s = C_("constr-name", "overlapping"); break;
        case Type::OVERLAP_APART:       s = C_("constr-name", "apart"); break;
        case Type::OVERLAP_NOT_INSIDE:  s = C_("constr-name", "not-inside"); break;
        case Type::COMMENT:             s = C_("constr-name", "comment"); break;
        default:                        s = "???"; break;
    }

    return ssprintf("c%03x-%s", h.v, s.c_str());
}

#ifndef LIBRARY

//-----------------------------------------------------------------------------
// Delete all constraints with the specified type, entityA, ptA. We use this
// when auto-removing constraints that would become redundant.
//-----------------------------------------------------------------------------
void Constraint::DeleteAllConstraintsFor(Constraint::Type type, hEntity entityA, hEntity ptA)
{
    SK.constraint.ClearTags();
    for(auto &constraint : SK.constraint) {
        ConstraintBase *ct = &constraint;
        if(ct->type != type) continue;

        if(ct->entityA != entityA) continue;
        if(ct->ptA != ptA) continue;
        ct->tag = 1;
    }
    SK.constraint.RemoveTagged();
    // And no need to do anything special, since nothing
    // ever depends on a constraint. But do clear the
    // hover, in case the just-deleted constraint was
    // hovered.
    SS.GW.hover.Clear();
}

hConstraint Constraint::AddConstraint(Constraint *c, bool rememberForUndo) {
    if(rememberForUndo) SS.UndoRemember();

    hConstraint hc = SK.constraint.AddAndAssignId(c);
    SK.GetConstraint(hc)->Generate(&SK.param);
    // With its own parameters, if it has any, from where everything is.
    SK.GetConstraint(hc)->SeedParams();

    SS.MarkGroupDirty(c->group);
    SK.GetGroup(c->group)->dofCheckOk = false;
    return c->h;
}

void Constraint::RemoveJustAdded(hConstraint hc) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return;
    int n = max(8, c->ParamCount());
    SK.constraint.RemoveById(hc);
    for(int k = 0; k <= n; k++) {
        if(SK.param.FindByIdNoOops(hc.param(k))) SK.param.RemoveById(hc.param(k));
    }
}

hConstraint Constraint::Constrain(Constraint::Type type, hEntity ptA, hEntity ptB,
                                  hEntity entityA, hEntity entityB,
                                  bool other, bool other2)
{
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = type;
    c.ptA = ptA;
    c.ptB = ptB;
    c.entityA = entityA;
    c.entityB = entityB;
    c.other = other;
    c.other2 = other2;
    return AddConstraint(&c, /*rememberForUndo=*/false);
}

hConstraint Constraint::TryConstrain(Constraint::Type type, hEntity ptA, hEntity ptB,
                                     hEntity entityA, hEntity entityB,
                                     bool other, bool other2) {
    int rankBefore, rankAfter;
    SolveResult howBefore = SS.TestRankForGroup(SS.GW.activeGroup, &rankBefore);
    hConstraint hc = Constrain(type, ptA, ptB, entityA, entityB, other, other2);
    SolveResult howAfter = SS.TestRankForGroup(SS.GW.activeGroup, &rankAfter);
    // There are two cases where the constraint is clearly redundant:
    //   * If the group wasn't overconstrained and now it is;
    //   * If the group was overconstrained, and adding the constraint doesn't change rank at all.
    if((howBefore == SolveResult::OKAY && howAfter == SolveResult::REDUNDANT_OKAY) ||
       (howBefore == SolveResult::REDUNDANT_OKAY && howAfter == SolveResult::REDUNDANT_OKAY &&
            rankBefore == rankAfter)) {
        RemoveJustAdded(hc);
        hc = {};
    }
    return hc;
}

hConstraint Constraint::ConstrainCoincident(hEntity ptA, hEntity ptB) {
    return Constrain(Type::POINTS_COINCIDENT, ptA, ptB,
        Entity::NO_ENTITY, Entity::NO_ENTITY, /*other=*/false, /*other2=*/false);
}

// Whether an end of one is where an end of the other is, for those tangent at
// their ends; a closed spline, or a circle, has none.
static bool ShareAnEndpoint(hEntity ha, hEntity hb) {
    Entity *a = SK.GetEntity(ha), *b = SK.GetEntity(hb);
    if(!a->HasEndpoints() || !b->HasEndpoints()) return false;
    for(Vector pa : { a->EndpointStart(), a->EndpointFinish() }) {
        for(Vector pb : { b->EndpointStart(), b->EndpointFinish() }) {
            if(pa.Equals(pb)) return true;
        }
    }
    return false;
}

bool Constraint::ConstrainArcLineTangent(Constraint *c, Entity *line, Entity *arc,
                                         Entity *arcendpoint) {
    Vector l0 = SK.GetEntity(line->point[0])->PointGetNum(),
           l1 = SK.GetEntity(line->point[1])->PointGetNum();
    Vector a1 = SK.GetEntity(arc->point[1])->PointGetNum(),
           a2 = SK.GetEntity(arc->point[2])->PointGetNum();
    if(l0.Equals(a1) || l1.Equals(a1)) {
        c->other = false;
    } else if(l0.Equals(a2) || l1.Equals(a2)) {
        c->other = true;
    } else if(nullptr != arcendpoint) {
        Vector p = arcendpoint->PointGetNum();
        if(a1.Equals(p)) {
            c->other = false;
        } else if(a2.Equals(p)) {
            c->other = true;
        } else {
            Error(_("The point you selected does not belong to the arc. "
                    "The arc and line segment do not share an end point.\n\n"
                    "Select the end point of the arc at which you want "
                    "it to be tangent to the line."));
            return false;
        }
    } else {
        Error(_("The tangent arc and line segment must share an "
                "endpoint. Constrain them with Constrain -> "
                "On Point before constraining tangent.\n\n"
                "Alternatively select the end point of the arc "
                "at which you want it to be tangent to the line."));
        return false;
    }
    return true;
}

bool Constraint::ConstrainCubicLineTangent(Constraint *c, Entity *line, Entity *cubic,
                                           Entity *curveendpoint) {
    Vector l0 = SK.GetEntity(line->point[0])->PointGetNum(),
           l1 = SK.GetEntity(line->point[1])->PointGetNum();
    Vector as = cubic->CubicGetStartNum(),
           af = cubic->CubicGetFinishNum();

    if(l0.Equals(as) || l1.Equals(as)) {
        c->other = false;
    } else if(l0.Equals(af) || l1.Equals(af)) {
        c->other = true;
    } else if(nullptr != curveendpoint) {
        Vector p = curveendpoint->PointGetNum();
        if(as.Equals(p)) {
            c->other = false;
        } else if(af.Equals(p)) {
            c->other = true;
        } else {
            Error(_("The point you selected is not an end point of the cubic spline. "
                    "The spline and line segment do not share an end point.\n\n"
                    "Select the end point of the spline at which you want "
                    "it to be tangent to the line."));
            return false;
        }
    } else {
        Error(_("The tangent cubic spline and line segment must share an "
                "endpoint. Constrain them with Constrain -> "
                "On Point before constraining tangent.\n\n"
                "Alternatively select the end point of the cubic spline "
                "at which you want it to be tangent to the line."));
        return false;
    }
    return true;
}

bool Constraint::ConstrainCurveCurveTangent(Constraint *c, Entity *eA, Entity *eB, Entity *epA,
                                            Entity *epB) {
    Vector as = eA->EndpointStart(),
           af = eA->EndpointFinish(),
           bs = eB->EndpointStart(),
           bf = eB->EndpointFinish();
    if(as.Equals(bs)) {
        c->other = false;
        c->other2 = false;
    } else if(as.Equals(bf)) {
        c->other = false;
        c->other2 = true;
    } else if(af.Equals(bs)) {
        c->other = true;
        c->other2 = false;
    } else if(af.Equals(bf)) {
        c->other = true;
        c->other2 = true;
    } else if((nullptr != epA) && (nullptr != epB)) {
        Vector pa = epA->PointGetNum(),
               pb = epB->PointGetNum();
        if((as.Equals(pa) && bs.Equals(pb)) || (as.Equals(pb) && bs.Equals(pa))) {
            c->other  = false;
            c->other2 = false;
        } else if((as.Equals(pa) && bf.Equals(pb)) || (as.Equals(pb) && bf.Equals(pa))) {
            c->other  = false;
            c->other2 = true;
        } else if((af.Equals(pa) && bs.Equals(pb)) || (af.Equals(pb) && bs.Equals(pa))) {
            c->other  = true;
            c->other2 = false;
        } else if((af.Equals(pa) && bf.Equals(pb)) || (af.Equals(pb) && bf.Equals(pa))) {
            c->other  = true;
            c->other2 = true;
        } else {
            Error(_("The points you selected are not end points of the two curves. "
                    "The curves do not share an end point.\n\n"
                    "Select the end points of both curves at which you want "
                    "them to be tangent to each other."));
            return false;
        }
    } else {
        Error(_("The curves must share an endpoint. Constrain them "
                "with Constrain -> On Point before constraining "
                "tangent.\n\n"
                "Alternatively select the end points of both "
                "curves at which you want the curves to be tangent."));
                return false;
    }
    return true;
}

//-----------------------------------------------------------------------------
// With a joint angle selected first, make the other selected dimensions follow
// it: by the ratio of their values to its angle for the length ratio command,
// or, for other joint angles, by the difference for the length difference
// command. Each keeps the value it has, so nothing moves.
//
// A selected line segment follows it by how far its end is from its start,
// along the direction it has now: a signed distance, so that the end can move
// back through the start and out the other side, which its length, never
// negative and with no direction at zero, can't. That direction is kept by a
// construction line, a rail, locked where the line segment is now.
//-----------------------------------------------------------------------------
static void CoupleToJointAngle(bool byOffset) {
    auto const &gs = SS.GW.gs;
    Constraint *leader = SK.GetConstraint(gs.constraint[0]);
    if(!leader->IsJointAngle()) {
        Error(_("To make dimensions follow a joint angle, select the joint "
                "angle first, then the dimensions, or line segments, that "
                "follow it."));
        return;
    }
    if(gs.constraints + gs.lineSegments < 2 || gs.n != gs.lineSegments) {
        Error(_("Select a joint angle first, then one or more dimensions, or "
                "line segments, to follow it."));
        return;
    }
    double theta = leader->JointAngleValue();
    if(!byOffset && fabs(theta) < 1e-6) {
        Error(_("A dimension can't be kept in proportion to a joint angle of "
                "zero. Turn the joint first, or use Length / Arc Difference "
                "to keep it at a fixed offset instead."));
        return;
    }

    // The dimensions to couple: those selected, and those of the lines.
    std::vector<hConstraint> followers;
    for(size_t i = 1; i < gs.constraint.size(); i++) {
        Constraint *c = SK.GetConstraint(gs.constraint[i]);
        if(!c->HasLabel() || c->type == Constraint::Type::COMMENT) {
            Error(_("Only a dimension can follow a joint angle."));
            return;
        }
        if(byOffset && !c->IsJointAngle()) {
            Error(_("Only a joint angle can follow another at a fixed offset; "
                    "use Length / Arc Ratio for other dimensions."));
            return;
        }
        // Don't let joint angles follow each other round in a circle.
        for(ConstraintBase *up = leader; up; up = up->JointLeader()) {
            if(up->h == c->h) {
                Error(_("A joint angle can't follow a dimension that follows it."));
                return;
            }
        }
        // Nor one that a drive set drives, which drives only as its set does.
        if(c->InDriveSet()) {
            Error(_("“%s” is in a drive set, which drives it as the set does; take it out "
                    "of its drive sets first."), c->Name().c_str());
            return;
        }
        followers.push_back(c->h);
    }
    if(byOffset && gs.lineSegments > 0) {
        Error(_("Only a joint angle can follow another at a fixed offset; "
                "use Length / Arc Ratio for line segments."));
        return;
    }
    // Nor a line whose length is in a drive set, which would only measure.
    for(hEntity he : gs.entity) {
        hEntity start = SK.GetEntity(he)->point[0], end = SK.GetEntity(he)->point[1];
        for(const Constraint &c : SK.constraint) {
            if(c.type == Constraint::Type::PT_PT_DISTANCE && c.group == SS.GW.activeGroup &&
               ((c.ptA == start && c.ptB == end) || (c.ptA == end && c.ptB == start)) &&
               c.InDriveSet()) {
                Error(_("The length of that line, “%s”, is in a drive set, which drives it as "
                        "the set does; take it out of its drive sets first."),
                      c.Name().c_str());
                return;
            }
        }
    }

    SS.UndoRemember();
    std::vector<hEntity> lines = gs.entity;
    for(hEntity he : lines) {
        hEntity start = SK.GetEntity(he)->point[0],
                end   = SK.GetEntity(he)->point[1];
        Vector ps = SK.GetEntity(start)->PointGetNum(),
               pe = SK.GetEntity(end)->PointGetNum();

        // A length dimension would now fight the distance; keep it, but only
        // as a measurement.
        for(Constraint &c : SK.constraint) {
            if(c.type == Constraint::Type::PT_PT_DISTANCE && c.group == SS.GW.activeGroup &&
               ((c.ptA == start && c.ptB == end) || (c.ptA == end && c.ptB == start))) {
                c.reference = true;
            }
        }

        // The rail, pointing from start to end, so that the distance starts
        // out positive.
        hRequest rail = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
        SK.GetRequest(rail)->construction = true;
        SK.GetEntity(rail.entity(1))->PointForceTo(pe);
        SK.GetEntity(rail.entity(2))->PointForceTo(ps);
        for(int i : { 1, 2 }) {
            Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, rail.entity(i),
                                  Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
        }

        Constraint c = {};
        c.group = SS.GW.activeGroup;
        c.workplane = SS.GW.ActiveWorkplane();
        c.type = Constraint::Type::PROJ_PT_DISTANCE;
        c.ptA = start;
        c.ptB = end;
        c.entityA = rail.entity(0);
        c.ModifyToSatisfy();
        followers.push_back(Constraint::AddConstraint(&c, /*rememberForUndo=*/false));
    }

    // Adding the lengths may have moved the constraints in memory.
    leader = SK.GetConstraint(gs.constraint[0]);
    for(hConstraint hc : followers) {
        Constraint *c = SK.GetConstraint(hc);
        c->reference = false;
        c->jointLeader = leader->h;
        if(byOffset) {
            c->jointRatio = 1;
            c->jointOffset = c->JointAngleValue() - theta;
        } else {
            c->jointRatio = c->valA / theta;
            c->jointOffset = 0;
        }
    }
    SS.MarkGroupDirty(leader->group);
    SK.GetGroup(leader->group)->dofCheckOk = false;
    SS.GW.ClearSelection();
}

//-----------------------------------------------------------------------------
// Stop a dimension following its joint angle for now, holding the value it has;
// or start it following again. Either way nothing moves: it follows again at the
// same ratio, but from where both are now, as for gears taken out of mesh,
// turned, and put back.
//-----------------------------------------------------------------------------
void Constraint::ToggleFollowing(hConstraint hc) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || c->jointLeader.v == 0) return;

    if(!c->jointPaused) {
        SS.UndoRemember();
        c->jointPaused = 1;
    } else {
        Constraint *leader = SK.constraint.FindByIdNoOops(c->jointLeader);
        if(!leader || !leader->IsJointAngle()) {
            Error(_("The joint angle that this dimension followed no longer "
                    "exists."));
            return;
        }
        SS.UndoRemember();
        c->jointPaused = 0;
        c->reference = false;
        c->jointOffset = c->valA - c->jointRatio * leader->JointAngleValue();
    }
    SS.MarkGroupDirty(c->group);
    SK.GetGroup(c->group)->dofCheckOk = false;
}

void Constraint::MenuConstrain(Command id) {
    std::vector<Constraint> newcons;

    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();

    SS.GW.GroupSelection();
    auto const &gs = SS.GW.gs;

    switch(id) {
        case Command::DISTANCE_DIA:
        case Command::REF_DISTANCE: {
            if(gs.points == 2 && gs.n == 2) {
                c.type = Type::PT_PT_DISTANCE;
                c.ptA = gs.point[0];
                c.ptB = gs.point[1];
            } else if(gs.lineSegments == 1 && gs.n == 1) {
                c.type = Type::PT_PT_DISTANCE;
                Entity *e = SK.GetEntity(gs.entity[0]);
                c.ptA = e->point[0];
                c.ptB = e->point[1];
            } else if(gs.vectors == 1 && gs.points == 2 && gs.n == 3) {
                c.type = Type::PROJ_PT_DISTANCE;
                c.ptA = gs.point[0];
                c.ptB = gs.point[1];
                c.entityA = gs.vector[0];
            } else if(gs.workplanes == 1 && gs.points == 1 && gs.n == 2) {
                c.type = Type::PT_PLANE_DISTANCE;
                c.ptA = gs.point[0];
                c.entityA = gs.entity[0];
            } else if(gs.lineSegments == 1 && gs.points == 1 && gs.n == 2) {
                c.type = Type::PT_LINE_DISTANCE;
                c.ptA = gs.point[0];
                c.entityA = gs.entity[0];
            } else if(gs.faces == 1 && gs.points == 1 && gs.n == 2) {
                c.type = Type::PT_FACE_DISTANCE;
                c.ptA = gs.point[0];
                c.entityA = gs.face[0];
            } else if(gs.circlesOrArcs == 1 && gs.n == 1) {
                c.type = Type::DIAMETER;
                c.entityA = gs.entity[0];
                Entity* arc = SK.GetEntity(gs.entity[0]);
                if ((arc->type == EntityBase::Type::ARC_OF_CIRCLE)
                    && (!SS.arcDimDefaultDiameter))
                {
                  c.other = true;
                }
            } else {
                Error(_("Bad selection for distance / diameter constraint. This "
                        "constraint can apply to:\n\n"
                        "    * two points (distance between points)\n"
                        "    * a line segment (length)\n"
                        "    * two points and a line segment or normal (projected distance)\n"
                        "    * a workplane and a point (minimum distance)\n"
                        "    * a line segment and a point (minimum distance)\n"
                        "    * a plane face and a point (minimum distance)\n"
                        "    * a circle or an arc (diameter)\n"));
                return;
            }
            if(c.type == Type::PT_PT_DISTANCE || c.type == Type::PROJ_PT_DISTANCE) {
                Vector n = SS.GW.projRight.Cross(SS.GW.projUp);
                Vector a = SK.GetEntity(c.ptA)->PointGetNum();
                Vector b = SK.GetEntity(c.ptB)->PointGetNum();
                c.disp.offset = n.Cross(a.Minus(b));
                c.disp.offset = (c.disp.offset).WithMagnitude(50/SS.GW.scale);
            } else {
                c.disp.offset = {};
            }

            if(id == Command::REF_DISTANCE) {
                c.reference = true;
            }

            c.valA = 0;
            c.ModifyToSatisfy();
            AddConstraint(&c);
            newcons.push_back(c);
            break;
        }

        case Command::ON_ENTITY:
            if(gs.points >= 2 && gs.points == gs.n) {
                c.type = Type::POINTS_COINCIDENT;
                c.ptA = gs.point[0];
                for(int k = 1; k < gs.points; k++) {
                    c.ptB = gs.point[k];
                    newcons.push_back(c);
                }
            } else if(gs.points == 1 && gs.workplanes == 1 && gs.n == 2) {
                c.type = Type::PT_IN_PLANE;
                c.ptA = gs.point[0];
                c.entityA = gs.entity[0];
                newcons.push_back(c);
            } else if(gs.points == 1 && gs.lineSegments == 1 && gs.n == 2) {
                c.type = Type::PT_ON_LINE;
                c.ptA = gs.point[0];
                c.entityA = gs.entity[0];
                newcons.push_back(c);
            } else if(gs.points == 1 && gs.circlesOrArcs == 1 && gs.n == 2) {
                c.type = Type::PT_ON_CIRCLE;
                c.ptA = gs.point[0];
                c.entityA = gs.entity[0];
                newcons.push_back(c);
            } else if(gs.points == 1 && gs.cubics + gs.periodicCubics == 1 && gs.n == 2) {
                c.type = Type::PT_ON_CUBIC;
                c.ptA = gs.point[0];
                c.entityA = gs.entity[0];
                newcons.push_back(c);
            } else if(gs.points == 1 && gs.faces >= 1 && gs.n == gs.points+gs.faces) {
                c.type = Type::PT_ON_FACE;
                c.ptA = gs.point[0];
                for (int k=0; k<gs.faces; k++) {
                    c.entityA = gs.face[k];
                    newcons.push_back(c);
                }
            } else {
                Error(_("Bad selection for on point / curve / plane constraint. "
                        "This constraint can apply to:\n\n"
                        "    * two or more points (points coincident)\n"
                        "    * a point and a workplane (point in plane)\n"
                        "    * a point and a line segment (point on line)\n"
                        "    * a point and a circle or arc (point on curve)\n"
                        "    * a point and a cubic spline (point on curve)\n"
                        "    * a point and one to three plane faces (point on face(s))\n"));
                return;
            }
            for (auto&& nc : newcons)
              AddConstraint(&nc);
            break;

        case Command::EQUAL:
            if(gs.lineSegments >= 2 && gs.lineSegments == gs.n) {
                c.type = Type::EQUAL_LENGTH_LINES;
                c.entityA = gs.entity[0];
                for (std::vector<hEntity>::size_type k = 1;k < gs.entity.size(); ++k){
                    c.entityB = gs.entity[k];
                    newcons.push_back(c);
                }
            } else if(gs.lineSegments == 2 && gs.points == 2 && gs.n == 4) {
                c.type = Type::EQ_PT_LN_DISTANCES;
                c.entityA = gs.entity[0];
                c.ptA = gs.point[0];
                c.entityB = gs.entity[1];
                c.ptB = gs.point[1];
                newcons.push_back(c);
            } else if(gs.lineSegments == 1 && gs.points == 2 && gs.n == 3) {
                // The same line segment for the distances, but different
                // points.
                c.type = Type::EQ_PT_LN_DISTANCES;
                c.entityA = gs.entity[0];
                c.ptA = gs.point[0];
                c.entityB = gs.entity[0];
                c.ptB = gs.point[1];
                newcons.push_back(c);
            } else if(gs.lineSegments == 2 && gs.points == 1 && gs.n == 3) {
                c.type = Type::EQ_LEN_PT_LINE_D;
                c.entityA = gs.entity[0];
                c.entityB = gs.entity[1];
                c.ptA = gs.point[0];
                newcons.push_back(c);
            } else  if(gs.circlesOrArcs >= 2 && gs.circlesOrArcs == gs.n) {
                c.type = Type::EQUAL_RADIUS;
                c.entityA = gs.entity[0];
                for (std::vector<hEntity>::size_type k = 1;k < gs.entity.size(); ++k){
                    c.entityB = gs.entity[k];
                    newcons.push_back(c);
                }
            } else if(gs.arcs == 1 && gs.lineSegments == 1 && gs.n == 2) {
                c.type = Type::EQUAL_LINE_ARC_LEN;
                if(SK.GetEntity(gs.entity[0])->type == Entity::Type::ARC_OF_CIRCLE) {
                    c.entityA = gs.entity[1];
                    c.entityB = gs.entity[0];
                } else {
                    c.entityA = gs.entity[0];
                    c.entityB = gs.entity[1];
                }
                newcons.push_back(c);
            } else {
                Error(_("Bad selection for equal length / radius constraint. "
                        "This constraint can apply to:\n\n"
                        "    * two or more line segments (equal length)\n"
                        "    * two line segments and two points "
                                "(equal point-line distances)\n"
                        "    * a line segment and two points "
                                "(equal point-line distances)\n"
                        "    * a line segment, and a point and line segment "
                                "(point-line distance equals length)\n"
                        "    * two or more circles or arcs (equal radius)\n"
                        "    * a line segment and an arc "
                                "(line segment length equals arc length)\n"));
                return;
            }
            SS.UndoRemember();
            for (auto&& nc : newcons){
                if(nc.type == Type::EQUAL_ANGLE) {
                    // Infer the nearest supplementary angle from the sketch.
                    Vector a1 = SK.GetEntity(c.entityA)->VectorGetNum(),
                            b1 = SK.GetEntity(c.entityB)->VectorGetNum(),
                            a2 = SK.GetEntity(c.entityC)->VectorGetNum(),
                            b2 = SK.GetEntity(c.entityD)->VectorGetNum();
                    double d1 = a1.Dot(b1), d2 = a2.Dot(b2);

                    if(d1*d2 < 0) {
                        nc.other = true;
                    }
                }
                AddConstraint(&nc, /*rememberForUndo=*/false);
            }
            break;

        case Command::RATIO: {
            // Just a dimension that follows a joint angle: stop or start it.
            if(gs.constraints == 1 && gs.n == 0 &&
               SK.GetConstraint(gs.constraint[0])->jointLeader.v != 0) {
                ToggleFollowing(gs.constraint[0]);
                SS.GW.ClearSelection();
                return;
            }
            if(gs.constraints > 0) {
                CoupleToJointAngle(/*byOffset=*/false);
                return;
            }
            if(gs.lineSegments + gs.arcs < 2 || gs.lineSegments + gs.arcs != gs.n) {
                Error(_("Bad selection for length ratio constraint. This "
                        "constraint can apply to:\n\n"
                        "    * two or more line segments\n"
                        "    * two or more arcs\n"
                        "    * any mix of two or more arcs and line segments\n"));
                return;
            }

            // Lock the ratio of every selected element to a single reference
            // element. ARC_LINE_LEN_RATIO is arc length / line length, so if
            // any arc is selected use the first one as the reference; then
            // every ratio reads as reference / other.
            hEntity ref = gs.entity[0];
            for(hEntity he : gs.entity) {
                if(SK.GetEntity(he)->type == Entity::Type::ARC_OF_CIRCLE) {
                    ref = he;
                    break;
                }
            }
            Entity *eRef = SK.GetEntity(ref);
            bool refIsArc = (eRef->type == Entity::Type::ARC_OF_CIRCLE);

            SS.UndoRemember();
            for(hEntity he : gs.entity) {
                if(he == ref) continue;
                Entity *e = SK.GetEntity(he);
                bool isArc = (e->type == Entity::Type::ARC_OF_CIRCLE);
                c.disp.offset = Vector::From(0, 0, 0);
                if(!refIsArc) {
                    c.type = Type::LENGTH_RATIO;
                    c.entityA = ref;
                    c.entityB = he;
                } else if(!isArc) {
                    c.type = Type::ARC_LINE_LEN_RATIO;
                    c.entityA = he;
                    c.entityB = ref;
                } else {
                    c.type = Type::ARC_ARC_LEN_RATIO;
                    c.entityA = ref;
                    c.entityB = he;
                    // The label is drawn at the center of the reference arc,
                    // so with several of them they would all pile up there.
                    // Start each one at the center of its own arc instead.
                    if(gs.n > 2) {
                        c.disp.offset = SK.GetEntity(e->point[0])->PointGetNum().Minus(
                                        SK.GetEntity(eRef->point[0])->PointGetNum());
                    }
                }

                c.valA = 0;
                c.ModifyToSatisfy();
                AddConstraint(&c, /*rememberForUndo=*/false);
                newcons.push_back(c);
            }
            break;
        }

        case Command::DIFFERENCE:
            if(gs.constraints == 1 && gs.n == 0 &&
               SK.GetConstraint(gs.constraint[0])->jointLeader.v != 0) {
                ToggleFollowing(gs.constraint[0]);
                SS.GW.ClearSelection();
                return;
            }
            if(gs.constraints > 0) {
                CoupleToJointAngle(/*byOffset=*/true);
                return;
            }
            if(gs.lineSegments == 2 && gs.n == 2) {
                c.type = Type::LENGTH_DIFFERENCE;
                c.entityA = gs.entity[0];
                c.entityB = gs.entity[1];
            }
            else if(gs.arcs == 2 && gs.n == 2) {
                c.type = Type::ARC_ARC_DIFFERENCE;
                c.entityA = gs.entity[0];
                c.entityB = gs.entity[1];
            }
            else if(gs.lineSegments == 1 && gs.arcs == 1 && gs.n == 2) {
                c.type = Type::ARC_LINE_DIFFERENCE;
                if(SK.GetEntity(gs.entity[0])->type == Entity::Type::ARC_OF_CIRCLE) {
                    c.entityA = gs.entity[1];
                    c.entityB = gs.entity[0];
                } else {
                    c.entityA = gs.entity[0];
                    c.entityB = gs.entity[1];
                }
            } else {
                Error(_("Bad selection for length difference constraint. This "
                        "constraint can apply to:\n\n"
                        "    * two line segments\n"
                        "    * two arcs\n"
                        "    * one arc and one line segment\n"));
                return;
            }

            c.valA = 0;
            c.ModifyToSatisfy();
            AddConstraint(&c);
            newcons.push_back(c);
            break;

        case Command::AT_MIDPOINT:
            if(gs.lineSegments == 1 && gs.points == 1 && gs.n == 2) {
                c.type = Type::AT_MIDPOINT;
                c.entityA = gs.entity[0];
                c.ptA = gs.point[0];

                // If a point is at-midpoint, then no reason to also constrain
                // it on-line; so auto-remove that.  Handle as one undo group.
                SS.UndoRemember();
                DeleteAllConstraintsFor(Type::PT_ON_LINE, c.entityA, c.ptA);
                AddConstraint(&c, /*rememberForUndo=*/false);
                newcons.push_back(c);
                break;
            } else if(gs.lineSegments == 1 && gs.workplanes == 1 && gs.n == 2) {
                c.type = Type::AT_MIDPOINT;
                int i = SK.GetEntity(gs.entity[0])->IsWorkplane() ? 1 : 0;
                c.entityA = gs.entity[i];
                c.entityB = gs.entity[1-i];
                AddConstraint(&c);
                newcons.push_back(c);
            } else {
                Error(_("Bad selection for at midpoint constraint. This "
                        "constraint can apply to:\n\n"
                        "    * a line segment and a point "
                              "(point at midpoint)\n"
                        "    * a line segment and a workplane "
                              "(line's midpoint on plane)\n"));
                return;
            }

            break;

        case Command::SYMMETRIC:
            if(gs.points == 2 &&
                                ((gs.workplanes == 1 && gs.n == 3) ||
                                 (gs.n == 2)))
            {
                if(gs.entities > 0)
                    c.entityA = gs.entity[0];
                c.ptA = gs.point[0];
                c.ptB = gs.point[1];
                c.type = Type::SYMMETRIC;
            } else if(gs.lineSegments == 1 &&
                                ((gs.workplanes == 1 && gs.n == 2) ||
                                 (gs.n == 1)))
            {
                Entity *line;
                if(SK.GetEntity(gs.entity[0])->IsWorkplane()) {
                    line = SK.GetEntity(gs.entity[1]);
                    c.entityA = gs.entity[0];
                } else {
                    line = SK.GetEntity(gs.entity[0]);
                }
                c.ptA = line->point[0];
                c.ptB = line->point[1];
                c.type = Type::SYMMETRIC;
            } else if(SS.GW.LockedInWorkplane()
                        && gs.lineSegments == 2 && gs.n == 2)
            {
                Entity *l0 = SK.GetEntity(gs.entity[0]),
                       *l1 = SK.GetEntity(gs.entity[1]);

                if((l1->group != SS.GW.activeGroup) ||
                   (l1->construction && !(l0->construction)))
                {
                    swap(l0, l1);
                }
                c.ptA = l1->point[0];
                c.ptB = l1->point[1];
                c.entityA = l0->h;
                c.type = Type::SYMMETRIC_LINE;
            } else if(SS.GW.LockedInWorkplane()
                        && gs.lineSegments == 1 && gs.points == 2 && gs.n == 3)
            {
                c.ptA = gs.point[0];
                c.ptB = gs.point[1];
                c.entityA = gs.entity[0];
                c.type = Type::SYMMETRIC_LINE;
            } else {
                Error(_("Bad selection for symmetric constraint. This constraint "
                        "can apply to:\n\n"
                        "    * two points or a line segment "
                            "(symmetric about workplane's coordinate axis)\n"
                        "    * line segment, and two points or a line segment "
                            "(symmetric about line segment)\n"
                        "    * workplane, and two points or a line segment "
                            "(symmetric about workplane)\n"));
                return;
            }
            // We may remove constraints so remember manually
            if(c.entityA == Entity::NO_ENTITY) {
                // Horizontal / vertical symmetry, implicit symmetry plane
                // normal to the workplane
                if(c.workplane == Entity::FREE_IN_3D) {
                    Error(_("A workplane must be active when constraining "
                            "symmetric without an explicit symmetry plane."));
                    return;
                }
                Vector pa = SK.GetEntity(c.ptA)->PointGetNum();
                Vector pb = SK.GetEntity(c.ptB)->PointGetNum();
                Vector dp = pa.Minus(pb);
                EntityBase *norm = SK.GetEntity(c.workplane)->Normal();;
                Vector u = norm->NormalU(), v = norm->NormalV();
                if(fabs(dp.Dot(u)) > fabs(dp.Dot(v))) {
                    c.type = Type::SYMMETRIC_HORIZ;
                } else {
                    c.type = Type::SYMMETRIC_VERT;
                }
                if(gs.lineSegments == 1) {
                    // If this line segment is already constrained horiz or
                    // vert, then auto-remove that redundant constraint.
                    // Handle as one undo group.
                    SS.UndoRemember();
                    DeleteAllConstraintsFor(Type::HORIZONTAL, (gs.entity[0]),
                        Entity::NO_ENTITY);
                    DeleteAllConstraintsFor(Type::VERTICAL, (gs.entity[0]),
                        Entity::NO_ENTITY);
                    AddConstraint(&c, /*rememberForUndo=*/false);
                    newcons.push_back(c);
                    break;
                }
            }
            AddConstraint(&c);
            newcons.push_back(c);
            break;

        case Command::VERTICAL:
        case Command::HORIZONTAL: {
            if(id == Command::HORIZONTAL) {
                c.type = Type::HORIZONTAL;
            } else {
                c.type = Type::VERTICAL;
            }
            if(c.workplane == Entity::FREE_IN_3D) {
                Error(_("Activate a workplane (with Sketch -> In Workplane) before "
                        "applying a horizontal or vertical constraint."));
                return;
            }
            if(gs.lineSegments > 0 && gs.lineSegments == gs.n) {
                for (auto enti : gs.entity){
                    c.entityA = enti;
                    newcons.push_back(c);
                }
            } else if(gs.points >= 2 && gs.n == gs.points) {
                c.ptA = gs.point[0];
                for (int k = 1; k<gs.points; k++) {
                  c.ptB = gs.point[k];
                  newcons.push_back(c);
                }
            } else {
                Error(_("Bad selection for horizontal / vertical constraint. "
                        "This constraint can apply to:\n\n"
                        "    * two or more points\n"
                        "    * one or more line segments\n"));
                return;
            }
            SS.UndoRemember();
            for (auto && nc: newcons)
                AddConstraint(&nc, /*rememberForUndo=*/false);
            break;
        }

        case Command::ORIENTED_SAME: {
            if(gs.anyNormals == 2 && gs.n == 2) {
                c.type = Type::SAME_ORIENTATION;
                c.entityA = gs.anyNormal[0];
                c.entityB = gs.anyNormal[1];
            } else {
                Error(_("Bad selection for same orientation constraint. This "
                        "constraint can apply to:\n\n"
                        "    * two normals\n"));
                return;
            }
            SS.UndoRemember();

            Entity *nfree = SK.GetEntity(c.entityA);
            Entity *nref  = SK.GetEntity(c.entityB);
            if(nref->group == SS.GW.activeGroup) {
                swap(nref, nfree);
            }
            if(nfree->group == SS.GW.activeGroup && nref->group != SS.GW.activeGroup) {
                // nfree is free, and nref is locked (since it came from a
                // previous group); so let's force nfree aligned to nref,
                // and make convergence easy
                Vector ru = nref ->NormalU(), rv = nref ->NormalV();
                Vector fu = nfree->NormalU(), fv = nfree->NormalV();

                if(fabs(fu.Dot(ru)) < fabs(fu.Dot(rv))) {
                    // There might be an odd*90 degree rotation about the
                    // normal vector; allow that, since the numerical
                    // constraint does
                    swap(ru, rv);
                }
                fu = fu.Dot(ru) > 0 ? ru : ru.ScaledBy(-1);
                fv = fv.Dot(rv) > 0 ? rv : rv.ScaledBy(-1);

                nfree->NormalForceTo(Quaternion::From(fu, fv));
            }
            AddConstraint(&c, /*rememberForUndo=*/false);
            newcons.push_back(c);
            break;
        }

        case Command::OTHER_ANGLE:
            if(gs.constraints == 1 && gs.n == 0) {
                Constraint *c = SK.GetConstraint(gs.constraint[0]);
                if(c->type == Type::ANGLE && c->jointAngle != 0) {
                    // Step through the four ways of measuring it that leave
                    // the sketch where it is: from straight on past the first
                    // line or from back along it, and either way round. With
                    // the axis as it started, measure it from the other line
                    // and the other way round, which makes it 180 minus what
                    // it was, the obtuse angle for the acute one; else just
                    // reverse the axis, which negates it. So 36 goes to 144,
                    // -144, -36, and back to 36. Each keeps counting turns;
                    // measuring it from a turn round would change that, which
                    // those following it would feel, so that isn't one.
                    bool supplement = (c->jointAngle > 0);
                    // Measuring from the other line changes it by half a
                    // turn, towards zero, so as not to count one more turn.
                    double half = (c->valA >= 0) ? 180 : -180;
                    auto remeasure = [&](double v) { return supplement ? half - v : -v; };
                    SS.UndoRemember();
                    if(supplement) c->other = !c->other;
                    c->jointAngle = -c->jointAngle;
                    c->valA = remeasure(c->valA);
                    // Its poses are measured the same way as its value.
                    for(int i = 0; i < Group::MAX_POSES; i++) {
                        if(c->poseTaught & (1 << i)) c->poseValue[i] = remeasure(c->poseValue[i]);
                    }
                    if(Param *p = SK.param.FindByIdNoOops(c->valP)) p->val = remeasure(p->val);
                    // And nothing coupled to it moves either. If it follows a
                    // joint angle by k*theta + c, it now follows it by that
                    // remeasured; and those that follow it by k*theta + c
                    // follow it by k*theta' + c, with theta' remeasured.
                    if(c->jointLeader.v != 0) {
                        c->jointRatio  = -c->jointRatio;
                        c->jointOffset = remeasure(c->jointOffset);
                    }
                    for(Constraint &f : SK.constraint) {
                        if(f.jointLeader != c->h) continue;
                        if(supplement) f.jointOffset += half * f.jointRatio;
                        f.jointRatio = -f.jointRatio;
                    }
                    SS.MarkGroupDirty(c->group);
                    break;
                }
                if(c->type == Type::ANGLE) {
                    SS.UndoRemember();
                    c->other = !(c->other);
                    // Measured from back along the first line, and the other
                    // way round, which leaves the sketch as it is.
                    if(c->KeepsSense()) c->sense = -c->sense;
                    c->ModifyToSatisfy();
                    break;
                }
                if(c->type == Type::EQUAL_ANGLE) {
                    SS.UndoRemember();
                    c->other = !(c->other);
                    SS.MarkGroupDirty(c->group);
                    break;
                }
            }
            Error(_("Must select an angle constraint."));
            return;

        // A parallel, a perpendicular, or an angle, kept the other way round
        // from now on: so the sketch is solved that way, the mirror image.
        case Command::FLIP_WAY_ROUND:
            if(gs.constraints == 1 && gs.n == 0) {
                Constraint *c = SK.GetConstraint(gs.constraint[0]);
                if(c->CanKeepSense()) {
                    SS.UndoRemember();
                    if(c->sense == 0) c->sense = c->SenseNow();
                    c->sense = -c->sense;
                    SS.MarkGroupDirty(c->group);
                    break;
                }
            }
            Error(_("Must select a parallel, perpendicular or angle constraint in a "
                    "workplane, other than a joint angle, to flip the other way "
                    "round."));
            return;

        case Command::JOINT_ANGLE:
            if(gs.constraints == 1 && (gs.n == 0 || gs.n == 1)) {
                Constraint *c = SK.GetConstraint(gs.constraint[0]);
                if(c->type == Type::ANGLE) {
                    // A joint angle turns about an axis: in a workplane, its
                    // normal; in 3d, a line segment or a normal, or the normal
                    // of a workplane, selected with the angle.
                    hEntity axis = {};
                    if(gs.n == 1 && gs.vectors == 1) {
                        axis = gs.vector[0];
                    } else if(gs.n == 1 && gs.workplanes == 1) {
                        axis = SK.GetEntity(gs.entity[0])->normal;
                    } else if(gs.n == 1) {
                        Error(_("A joint angle turns about a line segment, a normal, "
                                "or the normal of a workplane."));
                        return;
                    }
                    if(c->workplane != Entity::FREE_IN_3D && axis.v != 0) {
                        Error(_("A joint angle in a workplane turns about the "
                                "workplane's normal; select just the angle."));
                        return;
                    }
                    if(axis == c->entityA || axis == c->entityB) {
                        Error(_("A joint angle can't turn about one of its own "
                                "lines; select another as its axis."));
                        return;
                    }
                    if(c->workplane == Entity::FREE_IN_3D && axis.v == 0 &&
                       c->jointAngle == 0 && c->entityC.v == 0) {
                        Error(_("In 3d, a joint angle turns about an axis: select "
                                "the angle and the line segment, normal or "
                                "workplane that it turns about, then choose "
                                "Joint Angle."));
                        return;
                    }
                    // Either way, the value is chosen to match the sketch as
                    // it is, so that nothing moves; and it is measured
                    // between the same two directions as it was, so that it
                    // reads the same, just signed: an acute angle stays acute.
                    // In 3d, with a new axis it's a joint angle about that,
                    // or without, it's toggled, keeping the one it had.
                    SS.UndoRemember();
                    if(c->jointAngle != 0 && axis.v == 0) {
                        c->jointAngle = 0;
                    } else {
                        if(axis.v != 0) c->entityC = axis;
                        c->jointAngle = 1;
                        // Within a turn of zero, not of whatever it was
                        // the last time it was a joint angle.
                        c->valA = 0;
                        c->valP = {};
                    }
                    // Which way round it's kept taken again, as it is, as a
                    // plain angle; a joint angle is signed of itself.
                    c->sense = 0;
                    c->ModifyToSatisfy();
                    SS.MarkGroupDirty(c->group);
                    break;
                }
            }
            Error(_("Must select an angle constraint."));
            return;

        case Command::REFERENCE:
            if(gs.constraints == 1 && gs.n == 0) {
                Constraint *c = SK.GetConstraint(gs.constraint[0]);
                // In pose mode, one taking part in the moves is made free in
                // the move, or held, rather than a reference.
                if(c->CanChoosePoseDriver()) {
                    SS.SetPoseState(c->h, c->PoseStateInChosenMove() == POSE_FREE ?
                                          POSE_HELD : POSE_FREE);
                    break;
                }
                if(c->type == Type::CLEARANCE) {
                    Error(_("A clearance only measures, so it's always a reference."));
                    return;
                }
                if(SS.DriveSetsDecide(c->h)) return;
                if(c->HasLabel() && c->type != Type::COMMENT) {
                    SS.UndoRemember();
                    (c->reference) = !(c->reference);
                    // Kept the way round it is when it next drives.
                    c->sense = 0;
                    SS.MarkGroupDirty(c->group, /*onlyThis=*/true);
                    break;
                }
            }
            Error(_("Must select a constraint with associated label."));
            return;

        case Command::CLEARANCE: {
            // Between any two points or curves, as many as are selected; drawn
            // beside the line between their nearest places.
            std::vector<hEntity> two;
            for(hEntity he : gs.point) two.push_back(he);
            for(hEntity he : gs.entity) {
                Entity *e = SK.GetEntity(he);
                if(e->IsPoint() || std::find(two.begin(), two.end(), he) != two.end()) continue;
                two.push_back(he);
            }
            if(two.size() != 2 || gs.n != 2 ||
               !std::isfinite(ConstraintBase::ClearanceBetween(two[0], two[1]))) {
                Error(_("Bad selection for clearance. This constraint can apply to:\n\n"
                        "    * two points, line segments, circles, arcs or cubics, in any "
                        "mix (the least distance between them)\n"));
                return;
            }
            c.type = Type::CLEARANCE;
            c.entityA = two[0];
            c.entityB = two[1];
            c.reference = true;
            c.ModifyToSatisfy();
            AddConstraint(&c);
            newcons.push_back(c);
            break;
        }

        // Between two things, each a point or a curve, or what it's part of,
        // the first and second as selected; or a body picked from the
        // envelope, as the whole body that the curve standing for it moves
        // with.
        case Command::KEEP_INSIDE:
        case Command::KEEP_OVERLAPPING:
        case Command::KEEP_APART:
        case Command::KEEP_NOT_INSIDE: {
            std::vector<hEntity> two;
            std::vector<int> whole;
            for(const GraphicsWindow::Selection &s : SS.GW.selection) {
                Entity *e = SK.entity.FindByIdNoOops(s.entity);
                if(!e || s.constraint.v) continue;
                bool shape = e->IsPoint() || e->type == Entity::Type::LINE_SEGMENT ||
                             e->type == Entity::Type::CIRCLE ||
                             e->type == Entity::Type::ARC_OF_CIRCLE ||
                             e->type == Entity::Type::CUBIC ||
                             e->type == Entity::Type::CUBIC_PERIODIC;
                if(shape && std::find(two.begin(), two.end(), e->h) == two.end()) {
                    two.push_back(e->h);
                    whole.push_back((s.body && !e->IsPoint()) ? 1 : 0);
                }
            }
            if(two.size() != 2 || gs.n != 2) {
                Error(_("Bad selection for an overlap rule. Select two things, each a point, "
                        "a line segment, a circle, an arc or a cubic, or a body picked from "
                        "the envelope of the moves, one of each body: the first, then the "
                        "second. Each counts as what it's part of, a closed loop, filled, or a "
                        "rigid body, unless that's turned off on the rule's page."));
                return;
            }
            c.type = (id == Command::KEEP_INSIDE)      ? Type::OVERLAP_INSIDE :
                     (id == Command::KEEP_OVERLAPPING) ? Type::OVERLAP_OVERLAPS :
                     (id == Command::KEEP_APART)       ? Type::OVERLAP_APART :
                                                         Type::OVERLAP_NOT_INSIDE;
            c.entityA = two[0];
            c.entityB = two[1];
            c.wholeBody = whole[0];
            c.wholeBody2 = whole[1];
            c.valA = 0;
            // Which bodies those are, as the moves have them now.
            SS.FindPoseBodiesFor(c);
            if(SolveSpaceUI::OverlapNeedsRegion(c.type) && !SS.OverlapSideIsRegion(c, true)) {
                Error(_("For the first to be inside the second, or not, the second must be "
                        "closed, to fill: a circle, a closed loop of curves, or a rigid body "
                        "with one; in a workplane."));
                return;
            }
            AddConstraint(&c);
            newcons.push_back(c);
            break;
        }

        case Command::ANGLE:
        case Command::REF_ANGLE: {
            if(gs.vectors == 3 && gs.n == 3) {
                c.type = Type::EQUAL_ANGLE;
                c.entityA = gs.vector[0];
                c.entityB = gs.vector[1];
                c.entityC = gs.vector[1];
                c.entityD = gs.vector[2];
            } else if(gs.vectors == 4 && gs.n == 4) {
                c.type = Type::EQUAL_ANGLE;
                c.entityA = gs.vector[0];
                c.entityB = gs.vector[1];
                c.entityC = gs.vector[2];
                c.entityD = gs.vector[3];
            } else if(gs.vectors == 2 && gs.n == 2) {
                c.type = Type::ANGLE;
                c.entityA = gs.vector[0];
                c.entityB = gs.vector[1];
                c.valA = 0;
            } else {
                Error(_("Bad selection for angle constraint. This constraint "
                        "can apply to:\n\n"
                        "Angle between:\n"
                        "    * two line segments\n"
                        "    * a line segment and a normal\n"
                        "    * two normals\n"
                        "\nEqual angles:\n"
                        "    * four line segments or normals "
                        "(equal angle between A,B and C,D)\n"
                        "    * three line segments or normals "
                        "(equal angle between A,B and B,C)\n"));
                return;
            }

            Entity *ea = SK.GetEntity(c.entityA),
                   *eb = SK.GetEntity(c.entityB);
            if(ea->type == Entity::Type::LINE_SEGMENT &&
               eb->type == Entity::Type::LINE_SEGMENT)
            {
                Vector a0 = SK.GetEntity(ea->point[0])->PointGetNum(),
                       a1 = SK.GetEntity(ea->point[1])->PointGetNum(),
                       b0 = SK.GetEntity(eb->point[0])->PointGetNum(),
                       b1 = SK.GetEntity(eb->point[1])->PointGetNum();
                if(a0.Equals(b0) || a1.Equals(b1)) {
                    // okay, vectors should be drawn in same sense
                } else if(a0.Equals(b1) || a1.Equals(b0)) {
                    // vectors are in opposite sense
                    c.other = true;
                } else {
                    // no shared point; not clear which intersection to draw
                }
            }

            if(id == Command::REF_ANGLE) {
                c.reference = true;
            }

            c.ModifyToSatisfy();
            AddConstraint(&c);
            newcons.push_back(c);
            break;
        }

        case Command::PARALLEL:
            if(gs.faces == 2 && gs.n == 2) {
                c.type = Type::PARALLEL;
                c.entityA = gs.face[0];
                c.entityB = gs.face[1];            
                newcons.push_back(c);
            } else if(gs.vectors > 1 && gs.vectors == gs.n) {
                c.type = Type::PARALLEL;
                c.entityA = gs.vector[0];
                for (std::vector<hEntity>::size_type k = 1; k < gs.vector.size();++k ){
                    c.entityB = gs.vector[k];
                    newcons.push_back(c);
                }
            } else if(gs.lineSegments == 1 && gs.cubics + gs.periodicCubics == 1 &&
                      gs.n == 2 && !ShareAnEndpoint(gs.entity[0], gs.entity[1])) {
                // Tangent anywhere along a spline, where it touches it; the
                // spline first.
                c.type = Type::CUBIC_LINE_TANGENT_AT;
                c.entityA = gs.entity[0];
                c.entityB = gs.entity[1];
                if(SK.GetEntity(c.entityA)->type == Entity::Type::LINE_SEGMENT) {
                    swap(c.entityA, c.entityB);
                }
                newcons.push_back(c);
            } else if(gs.circlesOrArcs == 1 && gs.cubics + gs.periodicCubics == 1 &&
                      gs.n == 2 && !ShareAnEndpoint(gs.entity[0], gs.entity[1])) {
                // Likewise a circle or an arc.
                c.type = Type::CUBIC_CIRCLE_TANGENT;
                c.entityA = gs.entity[0];
                c.entityB = gs.entity[1];
                if(SK.GetEntity(c.entityA)->IsCircle()) {
                    swap(c.entityA, c.entityB);
                }
                newcons.push_back(c);
            } else if(gs.cubics + gs.periodicCubics == 2 && gs.n == 2 &&
                      !ShareAnEndpoint(gs.entity[0], gs.entity[1])) {
                // And another spline.
                c.type = Type::CUBIC_CUBIC_TANGENT;
                c.entityA = gs.entity[0];
                c.entityB = gs.entity[1];
                newcons.push_back(c);
            } else if(gs.lineSegments == 1 && gs.arcs == 1 &&
                      (gs.n == 2 || (gs.points == 1 && gs.n == 3))) {
                Entity *line = SK.GetEntity(gs.entity[0]),
                       *arc  = SK.GetEntity(gs.entity[1]);
                if(line->type == Entity::Type::ARC_OF_CIRCLE) {
                    swap(line, arc);
                }
                if(!ConstrainArcLineTangent(
                       &c, line, arc, (1 == gs.points) ? SK.GetEntity(gs.point[0]) : nullptr)) {
                    return;
                }
                c.type = Type::ARC_LINE_TANGENT;
                c.entityA = arc->h;
                c.entityB = line->h;
                newcons.push_back(c);
            } else if(gs.lineSegments == 1 && gs.cubics == 1 &&
                      (gs.n == 2 || (gs.points == 1 && gs.n == 3))) {
                Entity *line  = SK.GetEntity(gs.entity[0]),
                       *cubic = SK.GetEntity(gs.entity[1]);
                if(line->type == Entity::Type::CUBIC) {
                    swap(line, cubic);
                }
                if(!ConstrainCubicLineTangent(
                       &c, line, cubic, (1 == gs.points) ? SK.GetEntity(gs.point[0]) : nullptr)) {
                    return;
                }
                c.type = Type::CUBIC_LINE_TANGENT;
                c.entityA = cubic->h;
                c.entityB = line->h;
                newcons.push_back(c);
            } else if(gs.cubics + gs.arcs == 2 && (gs.n == 2 || (gs.points == 2 && gs.n == 4))) {
                if(!SS.GW.LockedInWorkplane()) {
                    Error(_("Curve-curve tangency must apply in workplane."));
                    return;
                }
                Entity *eA = SK.GetEntity(gs.entity[0]),
                       *eB = SK.GetEntity(gs.entity[1]);
                if(!ConstrainCurveCurveTangent(
                       &c, eA, eB, (2 == gs.points) ? SK.GetEntity(gs.point[0]) : nullptr,
                       (2 == gs.points) ? SK.GetEntity(gs.point[1]) : nullptr)) {
                    return;
                }
                c.type = Type::CURVE_CURVE_TANGENT;
                c.entityA = eA->h;
                c.entityB = eB->h;
                newcons.push_back(c);
            } else {
                Error(_("Bad selection for parallel / tangent constraint. This "
                        "constraint can apply to:\n\n"
                        "    * two faces\n"
                        "    * two or more line segments (parallel)\n"
                        "    * one or more line segments and one or more normals (parallel)\n"
                        "    * two or more normals (parallel)\n"
                        "    * two line segments, arcs, or beziers, that share "
                              "an endpoint (tangent)\n"
                        "    * two line segments, arcs, or beziers, that do not share "
                              "an endpoint and the end point(s) of the curve(s) (tangent)\n"
                        "    * a bezier and a line segment, circle, arc, or another "
                              "bezier, that do not share an endpoint (tangent anywhere "
                              "along the bezier)\n"));
                        return;
            }
            SS.UndoRemember();
            for (auto&& nc:newcons)
                AddConstraint(&nc, /*rememberForUndo=*/false);
            break;

        case Command::PERPENDICULAR:
            if(gs.faces == 2 && gs.n == 2) {
                c.type = Type::PERPENDICULAR;
                c.entityA = gs.face[0];
                c.entityB = gs.face[1];            
            } else if(gs.vectors == 2 && gs.n == 2) {
                c.type = Type::PERPENDICULAR;
                c.entityA = gs.vector[0];
                c.entityB = gs.vector[1];
            } else if(gs.lineSegments == 1 && gs.cubics + gs.periodicCubics == 1 && gs.n == 2) {
                // Square to a spline where it meets it, anywhere along it; the
                // spline first.
                c.type = Type::CUBIC_LINE_NORMAL;
                c.entityA = gs.entity[0];
                c.entityB = gs.entity[1];
                if(SK.GetEntity(c.entityA)->type == Entity::Type::LINE_SEGMENT) {
                    swap(c.entityA, c.entityB);
                }
            } else {
                Error(_("Bad selection for perpendicular constraint. This "
                        "constraint can apply to:\n\n"
                        "    * two faces\n"
                        "    * two line segments\n"
                        "    * a line segment and a normal\n"
                        "    * two normals\n"
                        "    * a line segment and a bezier (normal to the bezier "
                              "where it meets it)\n"));
                return;
            }
            AddConstraint(&c);
            newcons.push_back(c);
            break;

        case Command::WHERE_DRAGGED:
            if(gs.points == 1 && gs.n == 1) {
                c.type = Type::WHERE_DRAGGED;
                c.ptA = gs.point[0];
            } else {
                Error(_("Bad selection for lock point where dragged constraint. "
                        "This constraint can apply to:\n\n"
                        "    * a point\n"));
                return;
            }
            AddConstraint(&c);
            newcons.push_back(c);
            break;

        case Command::COMMENT:
            if(gs.points == 1 && gs.n == 1) {
                c.type = Type::COMMENT;
                c.ptA = gs.point[0];
                c.group       = SS.GW.activeGroup;
                c.workplane   = SS.GW.ActiveWorkplane();
                c.comment     = _("NEW COMMENT -- DOUBLE-CLICK TO EDIT");
                AddConstraint(&c);
                newcons.push_back(c);
            } else {
                SS.GW.pending.operation = GraphicsWindow::Pending::COMMAND;
                SS.GW.pending.command = Command::COMMENT;
                SS.GW.pending.description = _("click center of comment text");
                SS.ScheduleShowTW();
            }
            break;

        default: ssassert(false, "Unexpected menu ID");
    }
    for (auto nc:newcons){
        for(const Constraint &cc : SK.constraint) {
            if(nc.h != cc.h && nc.Equals(cc)) {
                // Oops, we already have this exact constraint. Remove the one we just added.
                RemoveJustAdded(nc.h);
                SS.GW.ClearSelection();
                // And now select the old one, to give feedback.
                SS.GW.MakeSelected(cc.h);
                return;
            }
        }

        if(SK.constraint.FindByIdNoOops(nc.h)) {
            Constraint *constraint = SK.GetConstraint(nc.h);
            if(SS.TestRankForGroup(nc.group) == SolveResult::REDUNDANT_OKAY &&
                    !SK.GetGroup(SS.GW.activeGroup)->allowRedundant &&
                    constraint->HasLabel()) {
                constraint->reference = true;
            }
        }

        if((id == Command::DISTANCE_DIA || id == Command::ANGLE ||
            id == Command::RATIO || id == Command::DIFFERENCE) &&
                SS.immediatelyEditDimension &&
                // Only one dimension can be edited at a time, so don't open
                // an edit box when several ratios were created at once.
                !(id == Command::RATIO && newcons.size() > 1)) {
            SS.GW.EditConstraint(nc.h);
        }
    }

    SS.GW.ClearSelection();
}

#endif /* ! LIBRARY */

} // namespace SolveSpace
