//-----------------------------------------------------------------------------
// Given a constraint, generate one or more equations in our symbolic algebra
// system to represent that constraint; also various geometric helper
// functions for that.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

const hConstraint ConstraintBase::NO_CONSTRAINT = { 0 };

bool ConstraintBase::HasLabel() const {
    switch(type) {
        case Type::PT_LINE_DISTANCE:
        case Type::PT_PLANE_DISTANCE:
        case Type::PT_FACE_DISTANCE:
        case Type::PT_PT_DISTANCE:
        case Type::PROJ_PT_DISTANCE:
        case Type::DIAMETER:
        case Type::LENGTH_RATIO:
        case Type::ARC_ARC_LEN_RATIO:  
        case Type::ARC_LINE_LEN_RATIO: 
        case Type::LENGTH_DIFFERENCE:
        case Type::ARC_ARC_DIFFERENCE: 
        case Type::ARC_LINE_DIFFERENCE:
        case Type::ANGLE:
        case Type::CLEARANCE:
        case Type::OVERLAP_INSIDE:
        case Type::OVERLAP_OVERLAPS:
        case Type::OVERLAP_APART:
        case Type::OVERLAP_NOT_INSIDE:
        case Type::COMMENT:
            return true;

        default:
            return false;
    }
}

bool ConstraintBase::IsProjectible() const {
    switch(type) {
        case Type::POINTS_COINCIDENT:
        case Type::PT_PT_DISTANCE:
        case Type::PT_LINE_DISTANCE:
        case Type::PT_ON_LINE:
        case Type::EQUAL_LENGTH_LINES:
        case Type::EQ_LEN_PT_LINE_D:
        case Type::EQ_PT_LN_DISTANCES:
        case Type::EQUAL_ANGLE:
        case Type::LENGTH_RATIO:
        case Type::ARC_ARC_LEN_RATIO:  
        case Type::ARC_LINE_LEN_RATIO: 
        case Type::LENGTH_DIFFERENCE:
        case Type::ARC_ARC_DIFFERENCE: 
        case Type::ARC_LINE_DIFFERENCE:
        case Type::SYMMETRIC:
        case Type::SYMMETRIC_HORIZ:
        case Type::SYMMETRIC_VERT:
        case Type::SYMMETRIC_LINE:
        case Type::AT_MIDPOINT:
        case Type::HORIZONTAL:
        case Type::VERTICAL:
        case Type::ANGLE:
        case Type::PARALLEL:
        case Type::PERPENDICULAR:
        case Type::WHERE_DRAGGED:
        case Type::COMMENT:
        case Type::PT_ON_CUBIC:
        case Type::CUBIC_LINE_TANGENT_AT:
        case Type::CUBIC_LINE_NORMAL:
        case Type::CUBIC_CUBIC_TANGENT:
            return true;

        case Type::CLEARANCE:
        case Type::PT_PLANE_DISTANCE:
        case Type::PT_FACE_DISTANCE:
        case Type::PROJ_PT_DISTANCE:
        case Type::PT_IN_PLANE:
        case Type::PT_ON_FACE:
        case Type::EQUAL_LINE_ARC_LEN:
        case Type::DIAMETER:
        case Type::PT_ON_CIRCLE:
        case Type::SAME_ORIENTATION:
        case Type::CUBIC_LINE_TANGENT:
        case Type::CURVE_CURVE_TANGENT:
        case Type::ARC_LINE_TANGENT:
        case Type::EQUAL_RADIUS:
        case Type::CUBIC_CIRCLE_TANGENT:
        case Type::RIGID:
        case Type::OVERLAP_INSIDE:
        case Type::OVERLAP_OVERLAPS:
        case Type::OVERLAP_APART:
        case Type::OVERLAP_NOT_INSIDE:
            return false;
    }
    ssassert(false, "Impossible");
}

ExprVector ConstraintBase::VectorsParallel3d(ExprVector a, ExprVector b, hParam p) {
    return a.Minus(b.ScaledBy(Expr::From(p)));
}

Expr *ConstraintBase::PointLineDistance(hEntity wrkpl, hEntity hpt, hEntity hln)
{
    EntityBase *ln = SK.GetEntity(hln);
    EntityBase *a = SK.GetEntity(ln->point[0]);
    EntityBase *b = SK.GetEntity(ln->point[1]);

    EntityBase *p = SK.GetEntity(hpt);

    if(wrkpl == EntityBase::FREE_IN_3D) {
        ExprVector ep = p->PointGetExprs();

        ExprVector ea = a->PointGetExprs();
        ExprVector eb = b->PointGetExprs();
        ExprVector eab = ea.Minus(eb);
        Expr *m = eab.Magnitude();

        return ((eab.Cross(ea.Minus(ep))).Magnitude())->Div(m);
    } else {
        Expr *ua, *va, *ub, *vb;
        a->PointGetExprsInWorkplane(wrkpl, &ua, &va);
        b->PointGetExprsInWorkplane(wrkpl, &ub, &vb);

        Expr *du = ua->Minus(ub);
        Expr *dv = va->Minus(vb);

        Expr *u, *v;
        p->PointGetExprsInWorkplane(wrkpl, &u, &v);

        Expr *m = ((du->Square())->Plus(dv->Square()))->Sqrt();

        Expr *proj = (dv->Times(ua->Minus(u)))->Minus(
                     (du->Times(va->Minus(v))));

        return proj->Div(m);
    }
}

Expr *ConstraintBase::PointPlaneDistance(ExprVector p, hEntity hpl) {
    ExprVector n;
    Expr *d;
    SK.GetEntity(hpl)->WorkplaneGetPlaneExprs(&n, &d);
    return (p.Dot(n))->Minus(d);
}

Expr *ConstraintBase::Distance(hEntity wrkpl, hEntity hpa, hEntity hpb) {
    EntityBase *pa = SK.GetEntity(hpa);
    EntityBase *pb = SK.GetEntity(hpb);
    ssassert(pa->IsPoint() && pb->IsPoint(),
             "Expected two points to measure projected distance between");

    if(wrkpl == EntityBase::FREE_IN_3D) {
        // This is true distance
        ExprVector ea, eb, eab;
        ea = pa->PointGetExprs();
        eb = pb->PointGetExprs();
        eab = ea.Minus(eb);

        return eab.Magnitude();
    } else {
        // This is projected distance, in the given workplane.
        Expr *au, *av, *bu, *bv;

        pa->PointGetExprsInWorkplane(wrkpl, &au, &av);
        pb->PointGetExprsInWorkplane(wrkpl, &bu, &bv);

        Expr *du = au->Minus(bu);
        Expr *dv = av->Minus(bv);

        return ((du->Square())->Plus(dv->Square()))->Sqrt();
    }
}

//-----------------------------------------------------------------------------
// Return the cosine of the angle between two vectors. If a workplane is
// specified, then it's the cosine of their projections into that workplane.
//-----------------------------------------------------------------------------
Expr *ConstraintBase::DirectionCosine(hEntity wrkpl,
                                      ExprVector ae, ExprVector be)
{
    if(wrkpl == EntityBase::FREE_IN_3D) {
        Expr *mags = (ae.Magnitude())->Times(be.Magnitude());
        return (ae.Dot(be))->Div(mags);
    } else {
        EntityBase *w = SK.GetEntity(wrkpl);
        ExprVector u = w->Normal()->NormalExprsU();
        ExprVector v = w->Normal()->NormalExprsV();
        Expr *ua = u.Dot(ae);
        Expr *va = v.Dot(ae);
        Expr *ub = u.Dot(be);
        Expr *vb = v.Dot(be);
        Expr *maga = (ua->Square()->Plus(va->Square()))->Sqrt();
        Expr *magb = (ub->Square()->Plus(vb->Square()))->Sqrt();
        Expr *dot = (ua->Times(ub))->Plus(va->Times(vb));
        return dot->Div(maga->Times(magb));
    }
}

ExprVector ConstraintBase::PointInThreeSpace(hEntity workplane,
                                             Expr *u, Expr *v)
{
    EntityBase *w = SK.GetEntity(workplane);

    ExprVector ub = w->Normal()->NormalExprsU();
    ExprVector vb = w->Normal()->NormalExprsV();
    ExprVector ob = w->WorkplaneGetOffsetExprs();

    return (ub.ScaledBy(u)).Plus(vb.ScaledBy(v)).Plus(ob);
}

// The signed angle, in degrees within (-180, 180], from the vector of entityA
// (reversed if other) to the vector of entityB, about the joint axis: in a
// workplane, its normal; in 3d, the vector of entityC. By the right hand rule,
// of what's perpendicular to the axis: a x b along the axis for the sine,
// and the dot product of what's left of each, off the axis, for the cosine.
double ConstraintBase::JointAngleMeasured() const {
    Vector a = SK.GetEntity(entityA)->VectorGetNum();
    Vector b = SK.GetEntity(entityB)->VectorGetNum();
    if(other) a = a.ScaledBy(-1);
    double phi;
    if(workplane == EntityBase::FREE_IN_3D) {
        Vector n = SK.GetEntity(entityC)->VectorGetNum().WithMagnitude(1);
        double sine = n.Dot(a.Cross(b)), cosine = a.Dot(b) - a.Dot(n) * b.Dot(n);
        phi = atan2(sine, cosine)*180/PI;
    } else {
        EntityBase *w = SK.GetEntity(workplane)->Normal();
        Vector u = w->NormalU(), v = w->NormalV();
        double ua = u.Dot(a), va = v.Dot(a), ub = u.Dot(b), vb = v.Dot(b);
        phi = atan2(ua*vb - va*ub, ua*ub + va*vb)*180/PI;
    }
    return (jointAngle < 0) ? -phi : phi;
}

// A joint angle turns about an axis: in a workplane, its normal; in 3d, an axis
// chosen for it, in entityC.
bool ConstraintBase::IsJointAngle() const {
    return type == Type::ANGLE && jointAngle != 0 &&
           (workplane != EntityBase::FREE_IN_3D || entityC.v != 0);
}

// Whether the joint angle is solved for, as a parameter. A reference joint
// angle isn't, so that it can't disturb the geometry at all; it just measures
// it, after the solve, counting turns from the value it had.
bool ConstraintBase::JointAngleHasParam() const {
    if(!IsJointAngle()) return false;
    if(Group *g = SK.group.FindByIdNoOops(group)) {
        if(g->allDimsReference) return false;
    }
    // One taking part in moves between poses is, whether it drives the move
    // that its group is in or only measures during it, so that its parameter
    // is there whichever move is solved for; and while a pose is edited too,
    // since the moves are still walked then, for the paths.
    if(Group *g = SK.group.FindByIdNoOops(group)) {
        if(g->PoseModeActive() && HasAllPoses()) return true;
    }
    // A reference one that others follow is solved for too, since they need
    // its angle in the solve; and one with limits, which a solve can hold it
    // at.
    if(reference) return IsJointLeader() || limits != 0;
    return true;
}

// The joint angle as the solver last found it, or else as its value.
double ConstraintBase::JointAngleValue() const {
    if(JointAngleHasParam() && valP.v != 0) {
        if(Param *p = SK.param.FindByIdNoOops(valP)) return p->val;
    }
    return valA;
}

bool ConstraintBase::IsJointLeader() const {
    if(!IsJointAngle()) return false;
    for(const ConstraintBase &c : SK.constraint) {
        if(c.jointLeader == h && !c.reference && !c.jointPaused) return true;
    }
    return false;
}

// The joint angle that this dimension follows, if any.
ConstraintBase *ConstraintBase::JointLeader() const {
    if(jointLeader.v == 0 || reference || jointPaused) return NULL;
    ConstraintBase *leader = SK.constraint.FindByIdNoOops(jointLeader);
    if(!leader || !leader->IsJointAngle()) return NULL;
    return leader;
}

// Whether it follows at a fixed offset from its leader, as made by the length
// difference command, rather than in proportion, by the length ratio command.
bool ConstraintBase::FollowsByOffset() const {
    return EXACT(jointRatio == 1.0) && IsJointAngle();
}

double ConstraintBase::FollowedValue() const {
    ConstraintBase *leader = JointLeader();
    if(!leader) return valA;
    return jointRatio * leader->JointAngleValue() + jointOffset;
}

// The value that the dimension holds its measurement to: its own value, the
// one that it follows from a joint angle, or, driving a move between its
// group's poses, the one it has at the group's S, going in proportion from
// its value in the pose that the move is from to that in the one it goes to.
// Whether its group is solved as only what defines a pose says, and if so,
// which pose; one that takes part in the moves, but not a design variable,
// which is the mechanism's.
bool ConstraintBase::InDefinitionCheck(int *index) const {
    Group *g = SK.group.FindByIdNoOops(group);
    if(!g || g->poseDefinitionCheck <= 0 || designVar || !HasAllPoses()) return false;
    *index = g->poseDefinitionCheck - 1;
    return true;
}

bool ConstraintBase::curveByLength = false;
bool ConstraintBase::smoothThroughPoses = false;

// PROTOTYPE (A2): the tangent at pose i, per unit of S, Catmull-Rom; none at
// the first and last.
static double PoseTangent(const ConstraintBase *c, int i, int n) {
    if(i <= 0 || i >= n - 1) return 0;
    return (c->poseValue[i + 1] - c->poseValue[i - 1]) / 2;
}
static void HermiteWeights(double t, double *h00, double *h10, double *h01, double *h11) {
    double t2 = t * t, t3 = t2 * t;
    *h00 = 2 * t3 - 3 * t2 + 1;
    *h10 = t3 - 2 * t2 + t;
    *h01 = -2 * t3 + 3 * t2;
    *h11 = t3 - t2;
}

// PROTOTYPE (A1): length along a spline from t = 0, from a table of it at
// fine steps of t, kept for as long as the spline is where it was.
struct LengthTable {
    hEntity             curve;
    std::vector<Vector> at;
    std::vector<double> t, L;
};
static const LengthTable &LengthsOf(const EntityBase *cubic) {
    static LengthTable table;
    int n = cubic->CubicSegments();
    std::vector<Vector> at;
    for(int k = 0; k <= n; k++) at.push_back(cubic->CubicAtNum(k));
    for(int k = 0; k < n; k++) at.push_back(cubic->CubicAtNum(k + 0.5, 1));
    bool same = table.curve == cubic->h && table.at.size() == at.size();
    for(size_t i = 0; same && i < at.size(); i++) same = table.at[i].Equals(at[i], 1e-12);
    if(same) return table;
    table.curve = cubic->h;
    table.at = at;
    table.t.clear();
    table.L.clear();
    const int PER = 256;
    double sum = 0;
    Vector before = cubic->CubicAtNum(0);
    for(int i = 0; i <= n * PER; i++) {
        double t = (double)i / PER;
        Vector p = cubic->CubicAtNum(t);
        sum += p.Minus(before).Magnitude();
        before = p;
        table.t.push_back(t);
        table.L.push_back(sum);
    }
    return table;
}
static double CurveLengthTo(const EntityBase *cubic, double t) {
    const LengthTable &lt = LengthsOf(cubic);
    t = max(0.0, min(lt.t.back(), t));
    size_t i = std::upper_bound(lt.t.begin(), lt.t.end(), t) - lt.t.begin();
    if(i == 0) return 0;
    if(i >= lt.t.size()) return lt.L.back();
    double f = (t - lt.t[i - 1]) / (lt.t[i] - lt.t[i - 1]);
    return lt.L[i - 1] + f * (lt.L[i] - lt.L[i - 1]);
}
static double CurveTAtLength(const EntityBase *cubic, double L, double lo, double hi) {
    const LengthTable &lt = LengthsOf(cubic);
    L = max(0.0, min(lt.L.back(), L));
    size_t i = std::upper_bound(lt.L.begin(), lt.L.end(), L) - lt.L.begin();
    if(i == 0) return 0;
    if(i >= lt.L.size()) return lt.t.back();
    double f = (L - lt.L[i - 1]) / (lt.L[i] - lt.L[i - 1]);
    return lt.t[i - 1] + f * (lt.t[i] - lt.t[i - 1]);
}

Expr *ConstraintBase::ValueExpr() const {
    int definitionOf;
    if(InDefinitionCheck(&definitionOf)) {
        bool held = !DefinesPose(definitionOf) && !reference;
        return Expr::From(held ? valA : poseValue[definitionOf]);
    }
    if(limitHeld) return Expr::From(LimitHeldValue());
    if(FollowsCurve() && curveByLength && IsPoseDriver()) {
        // At the S being solved for, which is solved alone, so fixed: the t
        // as far along by length as S is between the poses' t; and how fast
        // that changes, so as near for an S near it.
        Group *g = SK.GetGroup(group);
        double s0 = PoseSValue();
        int k = g->PoseSegment(s0);
        EntityBase *cubic = SK.GetEntity(entityA);
        double L0 = CurveLengthTo(cubic, poseValue[k]), L1 = CurveLengthTo(cubic, poseValue[k + 1]);
        double lo = min(poseValue[k], poseValue[k + 1]) - 1,
               hi = max(poseValue[k], poseValue[k + 1]) + 1;
        auto tAt = [&](double s) {
            return CurveTAtLength(cubic, L0 + (s - k) * (L1 - L0), lo, hi);
        };
        double t0 = tAt(s0), h = 1e-5, dt = (tAt(s0 + h) - tAt(s0 - h)) / (2 * h);
        Expr *ds = Expr::From(g->PoseSParam())->Minus(Expr::From(s0));
        return Expr::From(t0)->Plus(ds->Times(Expr::From(dt)));
    }
    if(ConstraintBase *leader = JointLeader()) {
        Expr *theta = leader->JointAngleHasParam() ? Expr::From(leader->valP)
                                                   : Expr::From(leader->valA);
        return theta->Times(Expr::From(jointRatio))->Plus(Expr::From(jointOffset));
    }
    double blended;
    if(BlendDriven(&blended)) return Expr::From(blended);
    if(IsPoseDriver()) {
        Group *g = SK.GetGroup(group);
        int k = g->PoseSegment(PoseSValue());
        Expr *t = Expr::From(g->PoseSParam())->Minus(Expr::From((double)k));
        if(smoothThroughPoses) {
            int n = g->PoseCount();
            Expr *t2 = t->Times(t), *t3 = t2->Times(t);
            double m0 = PoseTangent(this, k, n), m1 = PoseTangent(this, k + 1, n);
            double v0 = poseValue[k], v1 = poseValue[k + 1];
            // v0 h00 + m0 h10 + v1 h01 + m1 h11, gathered by powers of t.
            double c3 = 2 * v0 + m0 - 2 * v1 + m1, c2 = -3 * v0 - 2 * m0 + 3 * v1 - m1,
                   c1 = m0, c0 = v0;
            return Expr::From(c0)->Plus(t->Times(Expr::From(c1)))
                ->Plus(t2->Times(Expr::From(c2)))->Plus(t3->Times(Expr::From(c3)));
        }
        return Expr::From(poseValue[k])->Plus(
               t->Times(Expr::From(poseValue[k + 1] - poseValue[k])));
    }
    if(IsReferenceHeldAtPose()) return Expr::From(HeldPoseValue());
    return Expr::From(valA);
}

// Whether it can move between poses: a dimension that doesn't follow a joint
// angle. Not a plain angle, which is solved by its cosine, and so could turn
// to its mirror image on the way; nor one in a group where all of them are
// only measurements.
bool ConstraintBase::CanBePosed() const {
    if(FollowsCurve()) return true;
    if(!HasLabel() || type == Type::COMMENT) return false;
    // A clearance only ever measures; nor is an overlap rule a value.
    if(type == Type::CLEARANCE || IsOverlapRule()) return false;
    if(type == Type::ANGLE && jointAngle == 0) return false;
    if(JointLeader()) return false;
    if(Group *g = SK.group.FindByIdNoOops(group)) {
        if(g->allDimsReference) return false;
    }
    return true;
}

// Whether it can be locked against a drag that shapes a pose, which only holds
// it as it is, and needs no value at each pose: what can be posed, and a plain
// angle, as the way a tool points can be measured, though it can't be posed.
bool ConstraintBase::CanBeLockedWhileShaping() const {
    if(CanBePosed()) return true;
    if(type != Type::ANGLE || JointLeader()) return false;
    Group *g = SK.group.FindByIdNoOops(group);
    return g && !g->allDimsReference;
}

// Whether it has been taught a value in every pose of its group, and can move
// between them.
bool ConstraintBase::HasAllPoses() const {
    Group *g = SK.group.FindByIdNoOops(group);
    if(!g || g->PoseCount() == 0) return false;
    int all = (1 << g->PoseCount()) - 1;
    if((poseTaught & all) != all) return false;
    return CanBePosed();
}

// Whether it is taking part in its group's moves between poses now: the group
// is in pose mode, not being shaped into one, and it has a value in each.
bool ConstraintBase::IsPosed() const {
    Group *g = SK.group.FindByIdNoOops(group);
    if(!g || !g->PosesMove()) return false;
    return HasAllPoses();
}

// Whether, taking part in the moves, it drives the one that S = s is in: its
// value is then set by S, going from its value in the pose that the move is
// from to that in the one it goes to. Each pose has the choice for the move
// to it. If not, it's held at its own value through the move, or free, only
// measuring, as chosen for the move.
bool ConstraintBase::DrivesAtPose(double s) const {
    int to = SK.GetGroup(group)->PoseSegment(s) + 1;
    return !(poseFree & (1 << to));
}

bool ConstraintBase::IsPoseDriver() const {
    return IsPosed() && DrivesAtPose(PoseSValue());
}

// Its own value, which one that isn't a reference is held at, is the same
// whatever has been solved; but a reference's is what it last measured, which
// would be wherever the group was, and so be different for every way it got
// there.
bool ConstraintBase::IsReferenceHeldAtPose() const {
    if(!reference || !IsPosed()) return false;
    int to = SK.GetGroup(group)->PoseSegment(PoseSValue()) + 1;
    return PoseStateIn(to) == POSE_HELD;
}

double ConstraintBase::HeldPoseValue() const {
    return poseValue[SK.GetGroup(group)->PoseSegment(PoseSValue())];
}

// By default, a joint angle, which tells which way the group is, as which
// way an elbow bends, and how many turns it's made; and what drives the move
// to the pose, or for the first, which no move goes to, the move from it. Not
// a design variable, which is the same at every pose, as the mechanism is.
bool ConstraintBase::DefinesPoseByDefault(int index) const {
    Group *g = SK.group.FindByIdNoOops(group);
    if(!g || index < 0 || index >= g->PoseCount() || !HasAllPoses() || designVar) return false;
    if(IsJointAngle()) return true;
    if(g->PoseCount() < 2) return false;
    int to = (index == 0) ? 1 : index;
    return !(poseFree & (1 << to));
}

bool ConstraintBase::DefinesPose(int index) const {
    Group *g = SK.group.FindByIdNoOops(group);
    if(!g || index < 0 || index >= g->PoseCount() || !HasAllPoses() || designVar) return false;
    int bit = 1 << g->PoseRoot(index);
    if(poseDefinesOn & bit) return true;
    if(poseDefinesOff & bit) return false;
    return DefinesPoseByDefault(index);
}

// Any dimension with a value at every pose; not a design variable, which is
// the mechanism's, the same at every pose, nor an overlap rule, which is what
// a prod keeps. At a pose between two moves driven otherwise, as one by the
// tip arriving and one by the joints leaving, the pose is changed as one, by
// what the move from it goes from, the joints; and what only the move to it
// goes to, the tip, follows, as the pose then is (SolveSpaceUI::PoseAsLeft),
// soft to follow, or hard to keep where it is.
bool ConstraintBase::CanBeSoftAtPose(int index) const {
    Group *g = SK.group.FindByIdNoOops(group);
    if(!g || index < 0 || index >= g->PoseCount() || !HasAllPoses()) return false;
    if(designVar || IsOverlapRule() || !HasLabel() || type == Type::COMMENT) return false;
    return true;
}

// Whether, at a pose between two moves, it drives the move to it but only
// measures in the move from it, and so follows what that goes from.
bool ConstraintBase::ArrivesOnlyAt(int index) const {
    Group *g = SK.group.FindByIdNoOops(group);
    if(!g || !HasAllPoses()) return false;
    int n = g->PoseCount(), root = g->PoseRoot(index);
    for(int q = 1; q + 1 < n; q++) {
        if(g->PoseRoot(q) != root) continue;
        if(PoseStateIn(q) == POSE_DRIVES && PoseStateIn(q + 1) == POSE_FREE) return true;
    }
    return false;
}

// By default, whatever the pose's lock: where it only measures, free in the
// move to the pose and in the move from it, soft, unless it's chosen as part
// of what the pose is, but for a joint angle, which is so by default only to
// tell which way it's bent. And what the moves take from the pose, driving a
// move to or from it, or a reference held from it: soft if it's a joint
// angle, or if it moves, not the same at every pose; but hard if it's the
// same at every pose, as a link's length is, which changed at one pose only
// would stretch the link through the moves. What's held at its own value is
// hard. Of a pose linked to others, as at any of them.
bool ConstraintBase::SoftAtPoseByDefault(int index) const {
    if(!CanBeSoftAtPose(index)) return false;
    Group *g = SK.GetGroup(group);
    int n = g->PoseCount(), root = g->PoseRoot(index);
    bool measures = true, used = false;
    for(int q = 0; q < n; q++) {
        if(g->PoseRoot(q) != root) continue;
        for(int to : { q, q + 1 }) {
            if(to < 1 || to >= n) continue;
            int state = PoseStateIn(to);
            if(state != POSE_FREE) measures = false;
            if(state == POSE_DRIVES || (state == POSE_HELD && reference && to == q + 1)) {
                used = true;
            }
        }
    }
    if(measures) return IsJointAngle() || !DefinesPose(index);
    if(!used) return false;
    if(IsJointAngle()) return true;
    for(int q = 1; q < n; q++) {
        if(fabs(poseValue[q] - poseValue[0]) > 1e-9 * (1 + fabs(poseValue[0]))) return true;
    }
    return false;
}

// And one locked against drags is hard: a prod is a drag too; and so is
// everything at a pose chosen to be locked. Otherwise as chosen at the pose,
// even where it's locked by default, as the first and last are; or if not,
// as it is with nothing chosen.
bool ConstraintBase::SoftAtPose(int index) const {
    if(!CanBeSoftAtPose(index)) return false;
    if(LockedAgainstProds()) return false;
    const Group *g = SK.GetGroup(group);
    if(g->PoseLockChosen(index) == 1) return false;
    int bit = 1 << g->PoseRoot(index);
    if(poseSoftOn & bit) return true;
    if(poseSoftOff & bit) return false;
    return SoftAtPoseUnchosen(index);
}

// With nothing chosen at the pose: hard where the pose is locked, by
// default or as chosen; or else by default. But where it's locked only by
// default, as the first and last are, and something there has been ticked
// soft by hand, which is to change, what only measures there is as by
// default: soft, to go where that takes it, unless it's part of what the
// pose is. What the moves take from the pose, unticked, stays as locked.
bool ConstraintBase::SoftAtPoseUnchosen(int index) const {
    if(!CanBeSoftAtPose(index)) return false;
    const Group *g = SK.GetGroup(group);
    if(g->PoseLocked(index)) {
        if(g->PoseLockChosen(index) == 1 || !OnlyMeasuresAtPose(index)) return false;
        int bit = 1 << g->PoseRoot(index);
        bool ticked = false;
        for(const ConstraintBase &c : SK.constraint) {
            ticked = ticked || (c.group == group && (c.poseSoftOn & bit));
        }
        if(!ticked) return false;
    }
    return SoftAtPoseByDefault(index);
}

// Whether it only measures at the pose: free in the move to it, and in the
// move from it; of a pose linked to others, at all of them.
bool ConstraintBase::OnlyMeasuresAtPose(int index) const {
    const Group *g = SK.GetGroup(group);
    int n = g->PoseCount(), root = g->PoseRoot(index);
    for(int q = 0; q < n; q++) {
        if(g->PoseRoot(q) != root) continue;
        for(int to : { q, q + 1 }) {
            if(to >= 1 && to < n && PoseStateIn(to) != POSE_FREE) return false;
        }
    }
    return true;
}

// The pose that the move goes to whose drivers can be chosen now: the move
// that S is in, which at a pose is the move there, which the pose has the
// drivers of; and the same while the pose is being edited.
int ConstraintBase::PoseDriversTo() const {
    return SK.GetGroup(group)->PoseDriversTo(PoseSValue());
}

// Whether it can be chosen to drive that move: it takes part in the moves.
bool ConstraintBase::CanChoosePoseDriver() const {
    Group *g = SK.group.FindByIdNoOops(group);
    return g && g->PoseModeActive() && HasAllPoses();
}

// Whether it's chosen to drive that move.
bool ConstraintBase::DrivesChosenMove() const {
    return CanChoosePoseDriver() && !(poseFree & (1 << PoseDriversTo()));
}

// What it does in the move to the pose at index: drives it, set by S; or is
// held at its own value through it; or is free, only measuring.
int ConstraintBase::PoseStateIn(int to) const {
    int bit = 1 << to;
    if(!(poseFree & bit)) return POSE_DRIVES;
    return (poseHeld & bit) ? POSE_HELD : POSE_FREE;
}

// Whether it can be watched through the moves: anything with a value.
bool ConstraintBase::CanBeWatched() const {
    return HasLabel() && type != Type::COMMENT && !IsOverlapRule();
}

// Whether it can be a design variable: a dimension that sets something, as a
// link's length does; not one that only measures, nor follows a joint angle,
// nor moves the group between its poses, having another value at one.
bool ConstraintBase::CanBeDesignVariable() const {
    if(!HasLabel() || type == Type::COMMENT || type == Type::CLEARANCE) return false;
    if(IsOverlapRule()) return false;
    if(reference || JointLeader()) return false;
    // Nor one of a drive set, which drives the mechanism only as its set does.
    if(InDriveSet()) return false;
    Group *g = SK.group.FindByIdNoOops(group);
    if(!g || !HasAllPoses()) return true;
    int n = g->PoseCount();
    for(int i = 1; i < n; i++) {
        if(fabs(poseValue[i] - poseValue[0]) > 1e-9 * (1 + fabs(poseValue[0]))) return false;
    }
    return true;
}

bool ConstraintBase::CanBeInDriveSet() const {
    if(!CanBePosed() || FollowsCurve()) return false;
    return jointLeader.v == 0 && !designVar && !heldByRigid;
}

bool ConstraintBase::InDriveSet() const {
    Group *g = SK.group.FindByIdNoOops(group);
    return g && g->InDriveSets(h.v);
}

void ConstraintBase::DesignRange(double now, double *lo, double *hi) const {
    double around = (fabs(now) > LENGTH_EPS) ? fabs(now) / 5 :
                    (type == Type::ANGLE) ? 10 : 1;
    *lo = (limits & LIMIT_MIN) ? limitMin : now - around;
    *hi = (limits & LIMIT_MAX) ? limitMax : now + around;
    // Of how much, as a length is, never less than none.
    if(AsLimited(-1) != -1 && type != Type::ANGLE) *lo = max(*lo, 0.0);
}

int ConstraintBase::TimedStateIn(int to) const {
    if(!HasAllPoses()) return POSE_FREE;
    return PoseStateIn(to);
}

// And in the move that its drivers are chosen for now.
int ConstraintBase::PoseStateInChosenMove() const {
    return PoseStateIn(PoseDriversTo());
}

// Whether a drag that shapes its group into a pose leaves it free: what drives
// the move to the pose; or before there are two poses, and so no moves, the
// joint angles. What's held stays held.
bool ConstraintBase::IsPoseEditable() const {
    if(!CanBePosed()) return false;
    if(CanChoosePoseDriver()) return DrivesChosenMove();
    return IsJointAngle() && !SK.GetGroup(group)->PoseModeActive();
}

// Whether it's left free by a drag that shapes its group into a pose, so
// that the drag can turn the joints that it would otherwise hold; unless
// it's locked against that.
bool ConstraintBase::FreeWhileShaping() const {
    Group *g = SK.group.FindByIdNoOops(group);
    return g && g->poseEditDrag && IsPoseEditable() && !poseLocked;
}

// Whether a drag that shapes its group into a pose keeps it as it is, being
// locked against that, though it would otherwise be left free, or measure.
bool ConstraintBase::LockedWhileShaping() const {
    Group *g = SK.group.FindByIdNoOops(group);
    return poseLocked && g && g->poseEditDrag && CanBeLockedWhileShaping();
}

// Of one rigid body: those with the same frame, from the same first point
// toward the same second.
bool ConstraintBase::SameRigidBody(const ConstraintBase &c) const {
    return type == Type::RIGID && c.type == Type::RIGID && group == c.group &&
           ptB == c.ptB && entityA == c.entityA;
}

void ConstraintBase::TagWholeRigidBodies() {
    std::vector<ConstraintBase> tagged;
    for(const ConstraintBase &c : SK.constraint) {
        if(c.tag && c.type == Type::RIGID) tagged.push_back(c);
    }
    for(ConstraintBase &m : SK.constraint) {
        for(const ConstraintBase &c : tagged) {
            if(m.SameRigidBody(c)) m.tag = 1;
        }
    }
}

// What a body keeps the same however it moves, of its own points and curves:
// how far apart they are, and at what angles, where they touch, and the like.
// Not how it's turned, nor where it is, nor a joint, which is a choice to turn.
bool ConstraintBase::IsShapeInvariant() const {
    switch(type) {
        case Type::POINTS_COINCIDENT:
        case Type::PT_PT_DISTANCE:
        case Type::PT_LINE_DISTANCE:
        case Type::PT_ON_LINE:
        case Type::EQUAL_LENGTH_LINES:
        case Type::LENGTH_RATIO:
        case Type::EQ_LEN_PT_LINE_D:
        case Type::EQ_PT_LN_DISTANCES:
        case Type::EQUAL_ANGLE:
        case Type::EQUAL_LINE_ARC_LEN:
        case Type::LENGTH_DIFFERENCE:
        case Type::SYMMETRIC_LINE:
        case Type::AT_MIDPOINT:
        case Type::DIAMETER:
        case Type::PT_ON_CIRCLE:
        case Type::PARALLEL:
        case Type::PERPENDICULAR:
        case Type::ARC_LINE_TANGENT:
        case Type::CUBIC_LINE_TANGENT:
        case Type::CURVE_CURVE_TANGENT:
        case Type::EQUAL_RADIUS:
        case Type::ARC_ARC_LEN_RATIO:
        case Type::ARC_LINE_LEN_RATIO:
        case Type::ARC_ARC_DIFFERENCE:
        case Type::ARC_LINE_DIFFERENCE:
        case Type::PT_ON_CUBIC:
        case Type::CUBIC_LINE_TANGENT_AT:
        case Type::CUBIC_LINE_NORMAL:
        case Type::CUBIC_CIRCLE_TANGENT:
        case Type::CUBIC_CUBIC_TANGENT:
            return !JointLeader();
        case Type::ANGLE:
            return jointAngle == 0 && !JointLeader();
        default:
            return false;
    }
}

// The points that a line, arc, circle or cubic is drawn by, which a rigid
// body holds it by; none for anything else.
int ConstraintBase::CurvePoints(const EntityBase *e) {
    switch(e->type) {
        case EntityBase::Type::LINE_SEGMENT:   return 2;
        case EntityBase::Type::ARC_OF_CIRCLE:  return 3;
        case EntityBase::Type::CIRCLE:         return 1;
        case EntityBase::Type::CUBIC:          return min(4 + e->extraPoints, MAX_POINTS_IN_ENTITY);
        case EntityBase::Type::CUBIC_PERIODIC: return min(3 + e->extraPoints, MAX_POINTS_IN_ENTITY);
        default:                               return 0;
    }
}

// Before each solve: which of the group's constraints its rigid bodies hold,
// all of whose points and curves are a body's own. A body's own curves are
// those all of whose points it holds, and a circle, its radius too.
void ConstraintBase::MarkHeldByRigid(hGroup hg) {
    struct Body {
        uint32_t                first, second;
        hEntity                 workplane;
        std::set<uint32_t>      points, radii;
    };
    std::vector<Body> bodies;
    bool any = false;
    for(ConstraintBase &c : SK.constraint) {
        if(c.group != hg) continue;
        c.heldByRigid = false;
        if(c.type == Type::RIGID) any = true;
    }
    if(!any) return;
    for(const ConstraintBase &c : SK.constraint) {
        if(c.group != hg || c.type != Type::RIGID) continue;
        Body *body = NULL;
        for(Body &b : bodies) {
            if(b.first == c.ptB.v && b.second == c.entityA.v) body = &b;
        }
        if(!body) {
            bodies.push_back({ c.ptB.v, c.entityA.v, c.workplane, {}, {} });
            body = &bodies.back();
            body->points.insert(c.ptB.v);
            body->points.insert(c.entityA.v);
        }
        if(c.ptA.v) {
            body->points.insert(c.ptA.v);
        } else if(c.entityC.v) {
            body->radii.insert(c.entityC.v);
        }
        if(c.entityB.v) body->points.insert(c.entityB.v);
    }
    auto holds = [&](const Body &b, hEntity he) {
        if(!he.v) return true;
        if(b.points.count(he.v)) return true;
        EntityBase *e = SK.entity.FindByIdNoOops(he);
        if(!e || e->IsPoint()) return false;
        int n = CurvePoints(e);
        if(n == 0) return false;
        if(e->type == EntityBase::Type::CIRCLE && !b.radii.count(he.v)) return false;
        for(int i = 0; i < n; i++) {
            if(!b.points.count(e->point[i].v)) return false;
        }
        return true;
    };
    for(ConstraintBase &c : SK.constraint) {
        if(c.group != hg || c.type == Type::RIGID || !c.IsShapeInvariant()) continue;
        for(const Body &b : bodies) {
            // As measured in the body's own plane, or in 3d; not as projected
            // into some other plane, which turning the body changes.
            if(c.workplane != EntityBase::FREE_IN_3D && c.workplane != b.workplane) continue;
            if(holds(b, c.ptA) && holds(b, c.ptB) && holds(b, c.entityA) &&
               holds(b, c.entityB) && holds(b, c.entityC) && holds(b, c.entityD)) {
                c.heldByRigid = true;
                break;
            }
        }
    }
}

// A horizontal or a vertical one too, as a parallel to the workplane's axis,
// but only in a group with poses or motion sets, where it's moved far and
// solved again: elsewhere, as in a drawing of thousands of them, it's kept as
// it was, solved by substitution, which is far quicker.
bool ConstraintBase::CanKeepSense() const {
    if(workplane == EntityBase::FREE_IN_3D) return false;
    switch(type) {
        case Type::PARALLEL:
        case Type::PERPENDICULAR:   return true;
        case Type::ANGLE:           return !IsJointAngle();
        case Type::HORIZONTAL:
        case Type::VERTICAL: {
            Group *g = SK.group.FindByIdNoOops(group);
            return g && (g->poseMode || g->posesTaught != 0 || !g->motionSets.empty());
        }
        default:                    return false;
    }
}

bool ConstraintBase::KeepsSense() const {
    return sense != 0 && CanKeepSense();
}

// The two directions it's between, in the workplane: for a horizontal or a
// vertical one, its axis, and its line, or from its first point to its second.
void ConstraintBase::SenseVectors(ExprVector *a, ExprVector *b) const {
    if(type == Type::HORIZONTAL || type == Type::VERTICAL) {
        hEntity ha = ptA, hb = ptB;
        if(entityA.v) {
            EntityBase *e = SK.GetEntity(entityA);
            ha = e->point[0];
            hb = e->point[1];
        }
        Expr *au, *av, *bu, *bv;
        SK.GetEntity(ha)->PointGetExprsInWorkplane(workplane, &au, &av);
        SK.GetEntity(hb)->PointGetExprsInWorkplane(workplane, &bu, &bv);
        bool across = (type == Type::VERTICAL);
        *a = ExprVector::From(across ? 0.0 : 1.0, across ? 1.0 : 0.0, 0.0);
        *b = ExprVector::From(bu->Minus(au), bv->Minus(av), Expr::From(0.0));
        return;
    }
    *a = SK.GetEntity(entityA)->VectorGetExprsInWorkplane(workplane);
    *b = SK.GetEntity(entityB)->VectorGetExprsInWorkplane(workplane);
    if(other && type != Type::PARALLEL) *a = a->ScaledBy(Expr::From(-1));
}

double ConstraintBase::TurnedNow() const {
    ExprVector a, b;
    SenseVectors(&a, &b);
    double ax = a.x->Eval(), ay = a.y->Eval(), bx = b.x->Eval(), by = b.y->Eval();
    return atan2(ax * by - ay * bx, ax * bx + ay * by);
}

// Of the two ways, the one nearer to how it's turned: for an angle, at its
// value, which may be past a half turn.
int ConstraintBase::SenseNow() const {
    double turned = TurnedNow();
    auto off = [&](double by) { return fabs(remainder(turned - by, 2 * PI)); };
    if(type == Type::PARALLEL || type == Type::HORIZONTAL || type == Type::VERTICAL) {
        return (off(0) <= off(PI)) ? 1 : -1;
    }
    double by = (type == Type::PERPENDICULAR) ? PI / 2 : valA * PI / 180;
    return (off(by) <= off(-by)) ? 1 : -1;
}

void ConstraintBase::TakeSenses(hGroup hg) {
    for(ConstraintBase &c : SK.constraint) {
        if(c.group != hg || c.sense != 0 || c.reference || !c.CanKeepSense()) continue;
        c.sense = c.SenseNow();
    }
}

// The angle past, as the sine of it over the cosine, each times the lengths of
// the two vectors, which atan2 takes as they are: so smooth all round, even
// where it's half a turn past, where its derivative is as anywhere, and so is
// solved back round from there.
Expr *ConstraintBase::TurnedPast(Expr *c, Expr *s) const {
    ExprVector a, b;
    SenseVectors(&a, &b);
    Expr *cross = (a.x->Times(b.y))->Minus(a.y->Times(b.x)),
         *dot   = (a.x->Times(b.x))->Plus(a.y->Times(b.y));
    Expr *sinPast = (cross->Times(c))->Minus(dot->Times(s)),
         *cosPast = (dot->Times(c))->Plus(cross->Times(s));
    return sinPast->Atan2(cosPast);
}

// Whether it only measures, generating no equations: if a drag that shapes a
// pose leaves it free, and not if that keeps it as it is; or as it would
// without the drag.
bool ConstraintBase::ActsAsReference() const {
    if(heldByRigid) return true;
    int definitionOf;
    if(!InDefinitionCheck(&definitionOf) && !limitHeld) {
        if(FreeWhileShaping()) return true;
        if(LockedWhileShaping()) return false;
    }
    return ActsAsReferenceApartFromDrag();
}

// Taking part in the moves between poses, if it's free in the move that its
// group is in, or while a pose is edited, the move to that pose; or else if
// it's a reference dimension.
bool ConstraintBase::ActsAsReferenceApartFromDrag() const {
    // What a rigid body holds anyway only measures.
    if(heldByRigid) return true;
    // Solved as only what defines a pose says: that, and what's held, which
    // is the mechanism as much as its lengths; the rest only measures.
    int definitionOf;
    if(InDefinitionCheck(&definitionOf)) {
        if(DefinesPose(definitionOf)) return false;
        return PoseStateIn(definitionOf == 0 ? 1 : definitionOf) != POSE_HELD;
    }
    // Held at a limit, it's held there.
    if(limitHeld) return false;
    // Where two moves are blended, the joints drive; of the rest, those held
    // through both moves are held, and the others only measure.
    Group *g = SK.group.FindByIdNoOops(group);
    if(g && g->poseBlendAt > 0 && CanChoosePoseDriver()) {
        if(BlendDriven(NULL)) return false;
        int at = g->poseBlendAt;
        return !(PoseStateIn(at) == POSE_HELD && PoseStateIn(at + 1) == POSE_HELD);
    }
    if(CanChoosePoseDriver()) return PoseStateInChosenMove() == POSE_FREE;
    return reference;
}

bool ConstraintBase::CanBeLimited() const {
    return HasLabel() && type != Type::COMMENT && !IsOverlapRule();
}

bool ConstraintBase::CanBeHeldAtLimit() const {
    // Not a clearance, which has no equation to hold it by.
    return limits != 0 && CanBeLimited() && !JointLeader() && type != Type::CLEARANCE;
}

// What can be negative is limited with its sign: a joint angle, and a signed
// distance; what can't, nor a plain angle, by how much it is.
bool ConstraintBase::IsSignedDistance() const {
    if(JointLeader()) return false;
    return (type == Type::PT_LINE_DISTANCE && workplane != Entity::FREE_IN_3D) ||
           type == Type::PT_PLANE_DISTANCE || type == Type::PT_FACE_DISTANCE ||
           type == Type::PROJ_PT_DISTANCE;
}

double ConstraintBase::AsLimited(double value) const {
    bool sign = IsJointAngle() ||
                (type == Type::PT_LINE_DISTANCE && workplane != Entity::FREE_IN_3D) ||
                type == Type::PT_PLANE_DISTANCE || type == Type::PT_FACE_DISTANCE ||
                type == Type::PROJ_PT_DISTANCE || JointLeader();
    return sign ? value : fabs(value);
}

bool ConstraintBase::LimitsAllow(double value) const {
    double v = AsLimited(value);
    // Not quite past it, after solving to the limit.
    double slack = 1e-7 * std::max(1.0, fabs(v));
    if((limits & LIMIT_MIN) && v < limitMin - slack) return false;
    if((limits & LIMIT_MAX) && v > limitMax + slack) return false;
    return true;
}

int ConstraintBase::PastLimits() const {
    // An overlap rule, as broken, as past its one limit.
    if(IsOverlapRule()) return overlapBroken ? 1 : 0;
    if(limits == 0 || LimitsAllow(valA)) return 0;
    double v = AsLimited(valA);
    if((limits & LIMIT_MAX) && v > limitMax) return 1;
    return -1;
}

// The value it's held to at its limit, as its own value is: with the sign it
// has now, for what's limited by how much it is.
double ConstraintBase::LimitHeldValue() const {
    double bound = (limitHeld == LIMIT_MIN) ? limitMin : limitMax;
    if(AsLimited(-1) == 1 && valA < 0) return -bound;
    return bound;
}

// While its group is held where two moves are blended, whether it's one of
// the joints driven there, and to what.
bool ConstraintBase::BlendDriven(double *value) const {
    Group *g = SK.group.FindByIdNoOops(group);
    if(!g || g->poseBlendAt <= 0) return false;
    for(const auto &joint : g->poseBlendJoints) {
        if(joint.first != h) continue;
        if(value) *value = joint.second;
        return true;
    }
    return false;
}

// Its group's S: where it was put, or while it's dragged, where the solver
// has it; which decides which move between poses the group is in.
double ConstraintBase::PoseSValue() const {
    Group *g = SK.GetGroup(group);
    if(g->poseSFree) {
        if(Param *p = SK.param.FindByIdNoOops(g->PoseSParam())) return p->val;
    }
    return g->poseS;
}

// The value it would hold with its group at S = s, on the way from the pose
// before to the pose after; or following a joint angle that is.
double ConstraintBase::ValueAtPose(double s) const {
    if(ConstraintBase *leader = JointLeader()) {
        return jointRatio * leader->ValueAtPose(s) + jointOffset;
    }
    if(IsPosed()) {
        Group *g = SK.GetGroup(group);
        int k = g->PoseSegment(s);
        if(smoothThroughPoses) {
            double h00, h10, h01, h11;
            HermiteWeights(s - k, &h00, &h10, &h01, &h11);
            int n = g->PoseCount();
            return h00 * poseValue[k] + h10 * PoseTangent(this, k, n) +
                   h01 * poseValue[k + 1] + h11 * PoseTangent(this, k + 1, n);
        }
        return poseValue[k] + (s - k) * (poseValue[k + 1] - poseValue[k]);
    }
    return IsJointAngle() ? JointAngleValue() : valA;
}

// The equation that makes a joint angle's parameter, theta, the angle phi from
// the vector of entityA to that of entityB about the joint axis. It doesn't
// constrain the geometry, only theta, so it is written for any joint angle,
// reference or not. a x b = |a||b| sin phi and a . b = |a||b| cos phi give
// |a||b| sin(phi - theta) and |a||b| cos(phi - theta), and we solve for
// tan((phi - theta)/2) = 0: unlike sin(phi - theta) = 0 it has only the one
// root, not the flipped phi = theta + 180 too, and it is well conditioned
// everywhere, including through 0 and 180.
void ConstraintBase::GenerateJointAngleEquation(IdList<Equation,hEquation> *l) const {
    if(!JointAngleHasParam()) return;

    ExprVector ae = SK.GetEntity(entityA)->VectorGetExprs(),
               be = SK.GetEntity(entityB)->VectorGetExprs();
    if(other) ae = ae.ScaledBy(Expr::From(-1));

    Expr *cross, *dot, *mags;
    if(workplane == EntityBase::FREE_IN_3D) {
        // About the axis, n: what's left of each off it, a - n(a.n), gives
        // n.(a x b) for the cross, a.b - (a.n)(b.n) for the dot, and the
        // square roots of |a|^2 - (a.n)^2 for the magnitudes.
        ExprVector n = SK.GetEntity(entityC)->VectorGetExprs().WithMagnitude(Expr::From(1.0));
        Expr *an = ae.Dot(n), *bn = be.Dot(n);
        cross = n.Dot(ae.Cross(be));
        dot   = (ae.Dot(be))->Minus(an->Times(bn));
        mags  = ((ae.Dot(ae))->Minus(an->Square()))->Sqrt()->Times(
                ((be.Dot(be))->Minus(bn->Square()))->Sqrt());
    } else {
        EntityBase *w = SK.GetEntity(workplane);
        ExprVector u = w->Normal()->NormalExprsU();
        ExprVector v = w->Normal()->NormalExprsV();
        Expr *ua = u.Dot(ae), *va = v.Dot(ae),
             *ub = u.Dot(be), *vb = v.Dot(be);
        cross = (ua->Times(vb))->Minus(va->Times(ub));
        dot   = (ua->Times(ub))->Plus(va->Times(vb));
        mags  = (ua->Square()->Plus(va->Square()))->Sqrt()->Times(
                (ub->Square()->Plus(vb->Square()))->Sqrt());
    }
    if(jointAngle < 0) cross = cross->Negate();
    Expr *theta = Expr::From(valP)->Times(Expr::From(PI/180));
    Expr *ct = theta->Cos(), *st = theta->Sin();
    Expr *sinDiff = (cross->Times(ct))->Minus(dot->Times(st)),
         *cosDiff = (dot->Times(ct))->Plus(cross->Times(st));
    AddEq(l, sinDiff->Div(mags->Plus(cosDiff)), 1);
}

void ConstraintBase::ModifyToSatisfy() {
    if(type == Type::ANGLE && jointAngle != 0) {
        // Keep counting turns, like an encoder: of all the values that give
        // the measured angle, take the nearest to the parameter, which the
        // solver has already found that way, or failing that to the value.
        double from = valA;
        if(JointAngleHasParam()) {
            if(Param *p = SK.param.FindByIdNoOops(valP)) from = p->val;
        }
        double delta = JointAngleMeasured() - from;
        valA = from + delta - 360*round(delta/360);
    } else if(type == Type::ANGLE && KeepsSense()) {
        // As it's turned, the way it's kept, and of the values that turn it
        // so, the nearest to what it was, as it goes round past a half turn.
        double v = sense * TurnedNow() * 180 / PI;
        valA = v + 360 * round((valA - v) / 360);
    } else if(type == Type::ANGLE) {
        Vector a = SK.GetEntity(entityA)->VectorGetNum();
        Vector b = SK.GetEntity(entityB)->VectorGetNum();
        if(other) a = a.ScaledBy(-1);
        if(workplane != EntityBase::FREE_IN_3D) {
            a = a.ProjectVectorInto(workplane);
            b = b.ProjectVectorInto(workplane);
        }
        // Between lines parallel, as rounded, a little past either end; and
        // none at all along a line of no length, which leaves it as it was.
        double ab = a.Magnitude() * b.Magnitude();
        if(ab > 0) {
            double c = (a.Dot(b))/ab;
            valA = acos(std::max(-1.0, std::min(1.0, c)))*180/PI;
        }
    } else if(type == Type::CLEARANCE) {
        valA = ClearanceBetween(entityA, entityB);
    } else if(IsOverlapRule()) {
        // Its value is its margin, as given; what it measures is whether it's
        // broken.
    } else if(FollowsCurve()) {
        valA = ParamValueNow(ParamAt(0), valA);
    } else if(type == Type::PT_ON_LINE) {
        EntityBase *eln = SK.GetEntity(entityA);
        EntityBase *ea = SK.GetEntity(eln->point[0]);
        EntityBase *eb = SK.GetEntity(eln->point[1]);
        EntityBase *ep = SK.GetEntity(ptA);
        ExprVector exp = ep->PointGetExprsInWorkplane(workplane);
        ExprVector exa = ea->PointGetExprsInWorkplane(workplane);
        ExprVector exb = eb->PointGetExprsInWorkplane(workplane);
        ExprVector exba = exb.Minus(exa);
        SK.GetParam(valP)->val = exba.Dot(exp.Minus(exa))->Eval() / exba.Dot(exba)->Eval();
    } else {
        // We'll fix these ones up by looking at their symbolic equation;
        // that means no extra work.
        IdList<Equation,hEquation> l = {};
        // Generate the equations even if this is a reference dimension
        GenerateEquations(&l, /*forReference=*/true);
        ssassert(l.n == 1, "Expected constraint to generate a single equation");

        // These equations are written in the form f(...) - d = 0, where
        // d is the value of the valA.
        valA += (l[0].e)->Eval();

        l.Clear();
    }
}

// A place on a point or a curve, as an overlap rule holds it: the point; on a
// line, as far along it as t; on a circle or an arc, its radius from its
// centre the way given; and on a cubic, where t is along it.
ExprVector ConstraintBase::OverlapWitnessExprs(const OverlapWitness &w) {
    EntityBase *e = SK.GetEntity(w.entity);
    if(e->IsPoint()) return e->PointGetExprs();
    switch(e->type) {
        case EntityBase::Type::LINE_SEGMENT: {
            ExprVector a = SK.GetEntity(e->point[0])->PointGetExprs(),
                       b = SK.GetEntity(e->point[1])->PointGetExprs();
            return a.Plus(b.Minus(a).ScaledBy(Expr::From(w.t)));
        }
        case EntityBase::Type::CIRCLE:
        case EntityBase::Type::ARC_OF_CIRCLE:
            return SK.GetEntity(e->point[0])->PointGetExprs().Plus(
                ExprVector::From(w.dir).ScaledBy(e->CircleGetRadiusExpr()));
        case EntityBase::Type::CUBIC:
        case EntityBase::Type::CUBIC_PERIODIC:
            return e->CubicAtExprs(Expr::From(w.t), e->CubicSegmentAt(w.t), 0,
                                   EntityBase::FREE_IN_3D);
        default:
            ssassert(false, "Not a point or a curve");
    }
}

Vector ConstraintBase::OverlapWitnessNum(const OverlapWitness &w) {
    EntityBase *e = SK.GetEntity(w.entity);
    if(e->IsPoint()) return e->PointGetNum();
    switch(e->type) {
        case EntityBase::Type::LINE_SEGMENT: {
            Vector a = SK.GetEntity(e->point[0])->PointGetNum(),
                   b = SK.GetEntity(e->point[1])->PointGetNum();
            return a.Plus(b.Minus(a).ScaledBy(w.t));
        }
        case EntityBase::Type::CIRCLE:
        case EntityBase::Type::ARC_OF_CIRCLE:
            return SK.GetEntity(e->point[0])->PointGetNum().Plus(
                w.dir.ScaledBy(e->CircleGetRadiusNum()));
        case EntityBase::Type::CUBIC:
        case EntityBase::Type::CUBIC_PERIODIC:
            return e->CubicAtNum(w.t, 0);
        default:
            ssassert(false, "Not a point or a curve");
    }
}

void ConstraintBase::AddEq(IdList<Equation,hEquation> *l, Expr *expr, int index) const
{
    Equation eq;
    eq.e = expr;
    eq.h = h.equation(index);
    l->Add(&eq);
}

void ConstraintBase::AddEq(IdList<Equation,hEquation> *l, const ExprVector &v,
                           int baseIndex) const {
    AddEq(l, v.x, baseIndex);
    AddEq(l, v.y, baseIndex + 1);
    if(workplane == EntityBase::FREE_IN_3D) {
        AddEq(l, v.z, baseIndex + 2);
    }
}

// How many parameters of its own one on a cubic spline anywhere along it has:
// where along the spline, first, and any others that it solves for.
int ConstraintBase::ParamCount() const {
    switch(type) {
        // Where along the spline.
        case Type::PT_ON_CUBIC:
            return 1;

        // Where along the spline; and in 3d, where along the line the
        // spline's point there is, and its tangent there as so much of the
        // line.
        case Type::CUBIC_LINE_TANGENT_AT:
            return (workplane == EntityBase::FREE_IN_3D) ? 3 : 1;

        // Where along the spline; and in 3d, where along the line the spline
        // is there, which in a workplane needn't be solved for.
        case Type::CUBIC_LINE_NORMAL:
            return (workplane == EntityBase::FREE_IN_3D) ? 2 : 1;

        // Where along the spline.
        case Type::CUBIC_CIRCLE_TANGENT:
            return 1;

        // Where along each of the two; and in 3d, how many times as long the
        // first one's tangent is as the second one's, for them to be along
        // each other.
        case Type::CUBIC_CUBIC_TANGENT:
            return (workplane == EntityBase::FREE_IN_3D) ? 3 : 2;

        default:
            return 0;
    }
}

// Its parameters are one after the other from the first, valP; which libslvs,
// numbering them as it adds them, keeps so.
hParam ConstraintBase::ParamAt(int i) const {
    ssassert(i >= 0 && i < 8, "Unexpected constraint parameter");
    return hParam { valP.v + (uint32_t)i };
}

// For one on a cubic spline anywhere along it, where along it, as the first
// parameter says; for one on two, the second, where along the second.
std::vector<ConstraintBase::CurveParam> ConstraintBase::CurveParams() const {
    switch(type) {
        case Type::PT_ON_CUBIC:
        case Type::CUBIC_LINE_TANGENT_AT:
        case Type::CUBIC_LINE_NORMAL:
        case Type::CUBIC_CIRCLE_TANGENT:
            return { { ParamAt(0), entityA } };
        case Type::CUBIC_CUBIC_TANGENT:
            return { { ParamAt(0), entityA }, { ParamAt(1), entityB } };
        default:
            return {};
    }
}

// A parameter's value as last solved, or before there's been one, otherwise.
double ConstraintBase::ParamValueNow(hParam hp, double otherwise) const {
    if(Param *p = SK.param.FindByIdNoOops(hp)) return p->val;
    return otherwise;
}

// So near an end of its segment that the next would put it in the same place,
// as near as can be told, a place on a spline is in it: else one just where
// two meet could go from one to the other and back.
const double ConstraintBase::NEAR_SEGMENT_END = 1e-6;

// The range of each is that of its segment; except that a spline that isn't
// closed goes on past its ends, as the first and last segments carried on, as
// a line goes on past its points.
std::vector<ConstraintBase::OnCurve> ConstraintBase::PlacesOnCurves(hGroup hg) {
    std::vector<OnCurve> along;
    for(const ConstraintBase &c : SK.constraint) {
        if(c.group != hg) continue;
        for(const CurveParam &cp : c.CurveParams()) {
            Param *p = SK.param.FindByIdNoOops(cp.param);
            EntityBase *e = SK.entity.FindByIdNoOops(cp.curve);
            if(!p || !e) continue;
            int k = e->CubicSegmentAt(p->val);
            OnCurve a = { c.h, cp.param, cp.curve, k, (double)k, (double)(k + 1) };
            if(e->type != EntityBase::Type::CUBIC_PERIODIC) {
                if(k == 0) a.from = VERY_NEGATIVE;
                if(k == e->CubicSegments() - 1) a.to = VERY_POSITIVE;
            }
            along.push_back(a);
        }
    }
    return along;
}

// A solve stops as soon as a step takes a place on a spline out of the
// segment that its equations are written for, since out there they say
// nothing about the spline, only where that segment would go if it carried
// on; so it's solved again from there, as the segment that it's in now, and
// goes along the spline as it would on any other curve. And round a closed
// spline, it's counted from the start again.
bool ConstraintBase::PlacesWentOff(const std::vector<OnCurve> &along) {
    bool off = false;
    for(const OnCurve &a : along) {
        Param *p = SK.param.FindByIdNoOops(a.param);
        EntityBase *e = SK.entity.FindByIdNoOops(a.curve);
        if(!p || !e) continue;
        double t = p->val;
        if(e->type == EntityBase::Type::CUBIC_PERIODIC) {
            int n = e->CubicSegments();
            p->val -= n * floor(p->val / n);
        }
        if(t < a.from - NEAR_SEGMENT_END || t > a.to + NEAR_SEGMENT_END) off = true;
    }
    return off;
}

// For a circle tangent to a cubic spline, where along the spline they touch,
// or would: of many places along each segment, where the spline is nearest
// the circle, in a workplane by how far it is from the cylinder through the
// circle, as for a point on a circle, and in 3d from the circle itself; then
// on to where the spline goes square to the radius, as it does where they
// touch. For a spline that passes near the circle, that's nearly the same
// place; for one that crosses it, it's on from there to where it's farthest
// from the circle before it crosses back, which the solver then moves to
// touch it.
static double CubicCircleTangentT(const EntityBase *cubic, const EntityBase *circle,
                                  bool in3d) {
    Vector c = SK.GetEntity(circle->point[0])->PointGetNum();
    const EntityBase *normal = SK.GetEntity(circle->normal);
    Vector u = normal->NormalU(), v = normal->NormalV(), n = normal->NormalN();
    double r = circle->CircleGetRadiusNum();
    int segments = cubic->CubicSegments();
    bool periodic = (cubic->type == EntityBase::Type::CUBIC_PERIODIC);

    // To the end of a spline that isn't closed; round one that is, only to
    // just before its start again.
    const int SAMPLES = 32;
    double best = 0, bestDistance = VERY_POSITIVE;
    for(int i = 0; i <= segments*SAMPLES - (periodic ? 1 : 0); i++) {
        double t = (double)i / SAMPLES;
        Vector d = cubic->CubicAtNum(t).Minus(c).DotInToCsys(u, v, n);
        double out = sqrt(d.x*d.x + d.y*d.y) - r, off = in3d ? d.z : 0,
               distance = sqrt(out*out + off*off);
        if(distance < bestDistance) {
            bestDistance = distance;
            best = t;
        }
    }

    // In the plane, the spline goes square to the radius where its distance
    // from the center stops changing, so where the rate of change of half its
    // square is zero; found by Newton's method. Not more than a segment from
    // where it started, or it's gone off to some other place; and not past an
    // end of a spline that isn't closed, where it stops.
    double t = best;
    for(int i = 0; i < 20; i++) {
        Vector d  = cubic->CubicAtNum(t).Minus(c).DotInToCsys(u, v, n),
               d1 = cubic->CubicAtNum(t, 1).DotInToCsys(u, v, n),
               d2 = cubic->CubicAtNum(t, 2).DotInToCsys(u, v, n);
        double f  = d1.x*d.x + d1.y*d.y,
               df = d1.x*d1.x + d1.y*d1.y + d2.x*d.x + d2.y*d.y;
        if(EXACT(df == 0)) break;
        double next = t - max(-0.5, min(0.5, f / df));
        if(!periodic) next = max(0.0, min((double)segments, next));
        if(fabs(next - best) > 1) break;
        bool done = fabs(next - t) < 1e-12;
        t = next;
        if(done) return periodic ? t - segments*floor(t / segments) : t;
    }
    return best;
}

// For two splines tangent to each other anywhere along both: a spline as
// numbers, the four control points of each of its segments, in the
// coordinates that the equations are written in, a workplane's or 3d; found
// once, to look all along it.
struct TouchingSpline {
    std::vector<Vector> q;
    int                 n;
    bool                periodic;
};

static TouchingSpline TouchingSplineOf(const EntityBase *cubic, hEntity wrkpl) {
    TouchingSpline s = {};
    s.n = cubic->CubicSegments();
    s.periodic = (cubic->type == EntityBase::Type::CUBIC_PERIODIC);
    bool inPlane = (wrkpl != EntityBase::FREE_IN_3D);
    Vector o = {}, u = {}, v = {};
    if(inPlane) {
        EntityBase *w = SK.GetEntity(wrkpl);
        o = w->WorkplaneGetOffset();
        u = w->Normal()->NormalU();
        v = w->Normal()->NormalV();
    }
    for(int k = 0; k < s.n; k++) {
        Vector q[4];
        cubic->CubicSegmentNum(k, q);
        for(Vector p : q) {
            if(inPlane) p = Vector::From(p.Minus(o).Dot(u), p.Minus(o).Dot(v), 0);
            s.q.push_back(p);
        }
    }
    return s;
}

// Where it is at t, or how fast that changes along it, or how fast that does:
// as the segment that t is in, which goes on past an end of one that isn't
// closed, as the equations have it.
static Vector TouchingSplineAt(const TouchingSpline &s, double t, int derivative) {
    int k;
    if(s.periodic) {
        t -= s.n * floor(t / s.n);
        k = min(s.n - 1, (int)floor(t));
    } else {
        k = max(0, min(s.n - 1, (int)floor(t)));
    }
    const Vector *q = &s.q[4*k];
    double u = t - k, v = 1 - u;
    if(derivative == 0) {
        return q[0].ScaledBy(v*v*v).Plus(q[1].ScaledBy(3*v*v*u))
            .Plus(q[2].ScaledBy(3*v*u*u)).Plus(q[3].ScaledBy(u*u*u));
    } else if(derivative == 1) {
        return q[1].Minus(q[0]).ScaledBy(3*v*v).Plus(q[2].Minus(q[1]).ScaledBy(6*v*u))
            .Plus(q[3].Minus(q[2]).ScaledBy(3*u*u));
    }
    return q[2].Minus(q[1].ScaledBy(2)).Plus(q[0]).ScaledBy(6*v)
        .Plus(q[3].Minus(q[2].ScaledBy(2)).Plus(q[1]).ScaledBy(6*u));
}

// Which way it goes at t, as a unit vector, and how fast that turns along it.
static void TouchingSplineDirection(const TouchingSpline &s, double t, Vector *dir,
                                    Vector *turn) {
    Vector d = TouchingSplineAt(s, t, 1), dd = TouchingSplineAt(s, t, 2);
    double m = d.Magnitude();
    if(m < LENGTH_EPS) {
        *dir = *turn = Vector::From(0, 0, 0);
        return;
    }
    *dir = d.ScaledBy(1/m);
    *turn = dd.Minus(dir->ScaledBy(dir->Dot(dd))).ScaledBy(1/m);
}

// How far from touching the splines are, at ta along the first and tb along
// the second: the vector between their places, and the sine of the angle
// between their directions, as the cross product of those, times a length;
// and how each of those changes with ta, and with tb. The sum of their
// squares, which is what's made least, is returned.
static double TouchingMiss(const TouchingSpline &a, const TouchingSpline &b, double len,
                           double ta, double tb, Vector miss[2], Vector change[2][2]) {
    Vector ua, dua, ub, dub;
    TouchingSplineDirection(a, ta, &ua, &dua);
    TouchingSplineDirection(b, tb, &ub, &dub);
    miss[0] = TouchingSplineAt(a, ta, 0).Minus(TouchingSplineAt(b, tb, 0));
    miss[1] = ua.Cross(ub).ScaledBy(len);
    change[0][0] = TouchingSplineAt(a, ta, 1);
    change[0][1] = TouchingSplineAt(b, tb, 1).ScaledBy(-1);
    change[1][0] = dua.Cross(ub).ScaledBy(len);
    change[1][1] = ua.Cross(dub).ScaledBy(len);
    return miss[0].MagSquared() + miss[1].MagSquared();
}

// The places along two splines where they come nearest to touching, which
// is where a tangent constraint between them can have them touch with the
// least change: near each other, and going nearly the same way, or opposite
// ways. The angle between them counts as a length, its sine times a quarter
// of how fast the two go along, which is about as far as a spline's points
// must move to turn it by that much. So two that cross at a small angle, or
// cross twice, a little one inside the other, are nearest touching at the
// crossing, or between the two, where they're going the same way; but not
// where they cross at a large angle. First of many places along each, then
// nearer, from the best few of those.
static void NearestTouch(const TouchingSpline &a, const TouchingSpline &b,
                         double *ta, double *tb) {
    const int SAMPLES = 16, BEST = 8;
    struct Along {
        std::vector<double> t;
        std::vector<Vector> p, dir;
        double              speed;
    };
    auto sample = [&](const TouchingSpline &s) {
        Along al = {};
        int count = s.n * SAMPLES + (s.periodic ? 0 : 1);
        for(int i = 0; i < count; i++) {
            double t = (double)i / SAMPLES;
            Vector d = TouchingSplineAt(s, t, 1);
            al.t.push_back(t);
            al.p.push_back(TouchingSplineAt(s, t, 0));
            al.dir.push_back(d.Magnitude() < LENGTH_EPS ? Vector::From(0, 0, 0)
                                                        : d.WithMagnitude(1));
            al.speed += d.Magnitude() / count;
        }
        return al;
    };
    Along sa = sample(a), sb = sample(b);
    double len = (sa.speed + sb.speed) / 8;
    int na = (int)sa.t.size(), nb = (int)sb.t.size();

    std::vector<double> f(na * nb);
    for(int i = 0; i < na; i++) {
        for(int j = 0; j < nb; j++) {
            f[i*nb + j] = sa.p[i].Minus(sb.p[j]).MagSquared() +
                          sa.dir[i].Cross(sb.dir[j]).ScaledBy(len).MagSquared();
        }
    }
    // Where it's least of all the places around it, going round a closed one.
    struct Start {
        double f;
        int    i, j;
    };
    std::vector<Start> starts;
    for(int i = 0; i < na; i++) {
        for(int j = 0; j < nb; j++) {
            bool least = true;
            for(int di = -1; di <= 1 && least; di++) {
                for(int dj = -1; dj <= 1 && least; dj++) {
                    int ii = i + di, jj = j + dj;
                    if(a.periodic) ii = WRAP(ii, na);
                    if(b.periodic) jj = WRAP(jj, nb);
                    if(ii < 0 || ii >= na || jj < 0 || jj >= nb) continue;
                    if(f[ii*nb + jj] < f[i*nb + j]) least = false;
                }
            }
            if(least) starts.push_back({ f[i*nb + j], i, j });
        }
    }
    std::sort(starts.begin(), starts.end(),
              [](const Start &x, const Start &y) { return x.f < y.f; });
    if(starts.size() > (size_t)BEST) starts.resize(BEST);

    // Then from each, nearer, by Gauss-Newton steps, made shorter while
    // they'd leave them farther from touching; and on a spline that isn't
    // closed, not past its ends.
    auto within = [](const TouchingSpline &s, double t) {
        return s.periodic ? t : max(0.0, min((double)s.n, t));
    };
    double best = VERY_POSITIVE;
    *ta = sa.t[0];
    *tb = sb.t[0];
    for(const Start &st : starts) {
        double x0 = sa.t[st.i], x1 = sb.t[st.j], damp = 1e-3;
        Vector m[2], c[2][2];
        double fx = TouchingMiss(a, b, len, x0, x1, m, c);
        for(int it = 0; it < 50 && fx > 0; it++) {
            double h00 = c[0][0].MagSquared() + c[1][0].MagSquared(),
                   h01 = c[0][0].Dot(c[0][1]) + c[1][0].Dot(c[1][1]),
                   h11 = c[0][1].MagSquared() + c[1][1].MagSquared(),
                   g0  = c[0][0].Dot(m[0]) + c[1][0].Dot(m[1]),
                   g1  = c[0][1].Dot(m[0]) + c[1][1].Dot(m[1]);
            double a00 = h00 * (1 + damp) + 1e-30, a11 = h11 * (1 + damp) + 1e-30,
                   det = a00*a11 - h01*h01;
            double s0 = -(a11*g0 - h01*g1) / det, s1 = -(a00*g1 - h01*g0) / det;
            double y0 = within(a, x0 + s0), y1 = within(b, x1 + s1);
            Vector mn[2], cn[2][2];
            double fy = TouchingMiss(a, b, len, y0, y1, mn, cn);
            if(fy < fx) {
                bool done = fabs(y0 - x0) + fabs(y1 - x1) < 1e-12;
                x0 = y0;
                x1 = y1;
                fx = fy;
                for(int r = 0; r < 2; r++) {
                    m[r] = mn[r];
                    c[r][0] = cn[r][0];
                    c[r][1] = cn[r][1];
                }
                damp = max(damp / 4, 1e-9);
                if(done) break;
            } else {
                damp *= 8;
                if(damp > 1e8) break;
            }
        }
        if(fx < best) {
            best = fx;
            *ta = x0;
            *tb = x1;
        }
    }
    if(a.periodic) *ta -= a.n * floor(*ta / a.n);
    if(b.periodic) *tb -= b.n * floor(*tb / b.n);
}

// For a line tangent to a cubic spline anywhere along it, the place along the
// spline where the line through a and b most nearly touches it, as both are
// seen in the workplane, if there is one. Of many places along each segment,
// those that run more nearly along the line than those either side, each
// then nearer still, by Newton's method on the spline's tangent across the
// line; and of those, the one that the line would have to move least to
// touch, and turn least to run along. So a line drawn across the spline near
// where it's to touch it touches it there, between where it crosses it.
static double CubicLineTangentT(const EntityBase *cubic, Vector a, Vector b,
                                hEntity wrkpl) {
    const int SAMPLES = 32;
    bool inPlane = (wrkpl != EntityBase::FREE_IN_3D);
    auto at = [&](double t, int derivative) {
        Vector v = cubic->CubicAtNum(t, derivative);
        if(!inPlane) return v;
        return (derivative == 0) ? v.ProjectInto(wrkpl) : v.ProjectVectorInto(wrkpl);
    };
    if(inPlane) {
        a = a.ProjectInto(wrkpl);
        b = b.ProjectInto(wrkpl);
    }
    double length = b.Minus(a).Magnitude();
    if(length < LENGTH_EPS) return cubic->CubicNearestT(a);
    Vector dn = b.Minus(a).ScaledBy(1 / length);

    // How far across the line the spline runs at t, as the sine of the angle
    // between them.
    auto across = [&](double t) {
        Vector dp = at(t, 1);
        double m = dp.Magnitude();
        return (m < LENGTH_EPS) ? 1.0 : dp.Cross(dn).Magnitude() / m;
    };
    // How far the line would have to move to touch the spline at t, from the
    // nearest place on it between its ends; and then to turn to run along the
    // spline there, at its far end.
    auto score = [&](double t) {
        Vector p = at(t, 0);
        double along = max(0.0, min(length, p.Minus(a).Dot(dn)));
        return p.Minus(a.Plus(dn.ScaledBy(along))).Magnitude() + length * across(t);
    };

    bool periodic = (cubic->type == EntityBase::Type::CUBIC_PERIODIC);
    int n = cubic->CubicSegments(), count = n * SAMPLES;
    std::vector<double> sample(count + 1);
    for(int i = 0; i <= count; i++) sample[i] = across((double)i / SAMPLES);

    double best = 0, bestScore = VERY_POSITIVE;
    // Round a closed spline, the last is the first again.
    for(int i = 0; i < (periodic ? count : count + 1); i++) {
        int prev = periodic ? WRAP(i - 1, count) : i - 1,
            next = periodic ? WRAP(i + 1, count) : i + 1;
        if(prev >= 0 && sample[prev] < sample[i]) continue;
        if(next <= count && sample[next] < sample[i]) continue;
        double t = (double)i / SAMPLES, s = sample[i],
               lo = (double)(i - 1) / SAMPLES, hi = (double)(i + 1) / SAMPLES;
        if(!periodic) {
            lo = max(lo, 0.0);
            hi = min(hi, (double)n);
        }
        // Nearer still, but not past those either side, and only while it
        // runs more nearly along the line.
        for(int it = 0; it < 20; it++) {
            Vector f = at(t, 1).Cross(dn), df = at(t, 2).Cross(dn);
            double dd = df.Dot(df);
            if(dd < LENGTH_EPS*LENGTH_EPS) break;
            double tn = max(lo, min(hi, t - f.Dot(df) / dd)), sn = across(tn);
            if(sn >= s) break;
            t = tn;
            s = sn;
        }
        double sc = score(t);
        if(sc < bestScore) {
            bestScore = sc;
            best = t;
        }
    }
    if(periodic) best -= n * floor(best / n);
    return best;
}


// For a line square to a spline where it meets it, where along the spline to
// start from: where the spline crosses the line, taken as going on past its
// points, or comes nearest it; each found as the nearest of many places along
// the spline, then nearer still. Of those, the one nearest the line as it's
// drawn, between its points, and where the line is most nearly square to the
// spline already: by how far that is from the line as drawn, and half how far
// the line's points would have to move along the spline to be on its normal
// there. In a workplane, all as projected into it.
static double CubicLineNormalStart(const EntityBase *cubic, Vector a, Vector b,
                                   hEntity wrkpl) {
    bool inPlane = (wrkpl != EntityBase::FREE_IN_3D);
    if(inPlane) {
        a = a.ProjectInto(wrkpl);
        b = b.ProjectInto(wrkpl);
    }
    double len = b.Minus(a).Magnitude();
    if(len < LENGTH_EPS) return cubic->CubicNearestT(a);
    Vector dir = b.Minus(a).ScaledBy(1/len);

    // The spline at t, or how fast that changes along it, or how fast that
    // does; and what's left of a vector square to the line.
    auto at = [&](double t, int derivative) {
        Vector v = cubic->CubicAtNum(t, derivative);
        if(!inPlane) return v;
        return (derivative == 0) ? v.ProjectInto(wrkpl) : v.ProjectVectorInto(wrkpl);
    };
    auto across = [&](Vector v) {
        return v.Minus(dir.ScaledBy(v.Dot(dir)));
    };

    // How far from the line the spline is at each of many places along it;
    // the last the same as the first, round a closed one.
    const int SAMPLES = 32;
    bool periodic = (cubic->type == EntityBase::Type::CUBIC_PERIODIC);
    int n = cubic->CubicSegments(), last = n * SAMPLES;
    std::vector<double> off;
    for(int i = 0; i <= last; i++) {
        off.push_back(across(at((double)i / SAMPLES, 0).Minus(a)).Magnitude());
    }

    double best = 0, bestScore = VERY_POSITIVE;
    for(int i = 0; i < (periodic ? last : last + 1); i++) {
        // Only where it's nearer than at the places either side.
        int prev = (i > 0) ? i - 1 : (periodic ? last - 1 : -1),
            next = (i < last) ? i + 1 : -1;
        if((prev >= 0 && off[prev] < off[i]) || (next >= 0 && off[next] < off[i])) continue;

        // Nearer still, between them: where it crosses the line, or comes
        // nearest it.
        double t = (double)i / SAMPLES,
               lo = (double)(i - 1) / SAMPLES, hi = (double)(i + 1) / SAMPLES;
        if(!periodic) {
            lo = max(0.0, lo);
            hi = min((double)n, hi);
        }
        for(int it = 0; it < 20; it++) {
            Vector w = across(at(t, 0).Minus(a)), d1 = across(at(t, 1)), d2 = at(t, 2);
            double f = w.Dot(d1), df = d1.Dot(d1) + w.Dot(d2);
            // Only toward where it's nearest, not farthest.
            if(df < LENGTH_EPS) break;
            double step = f / df;
            t = max(lo, min(hi, t - step));
            if(fabs(step) < 1e-12) break;
        }

        Vector p = at(t, 0), tangent = at(t, 1);
        double along = max(0.0, min(len, p.Minus(a).Dot(dir)));
        double score = p.Minus(a.Plus(dir.ScaledBy(along))).Magnitude();
        if(tangent.Magnitude() > LENGTH_EPS) {
            Vector u = tangent.WithMagnitude(1);
            double ma = a.Minus(p).Dot(u), mb = b.Minus(p).Dot(u);
            score += sqrt(ma*ma + mb*mb) / 2;
        }
        if(score < bestScore) {
            bestScore = score;
            best = t;
        }
    }
    if(periodic) best -= n * floor(best / n);
    return best;
}

// The first values of its own parameters, when they're new, from where
// everything else is: for a place on a spline, where the spline is nearest
// whatever's to be on it there, which the solver goes on from, and so can't
// be far from.
void ConstraintBase::SeedParams() {
    for(int i = 0; i < ParamCount(); i++) {
        if(!SK.param.FindByIdNoOops(ParamAt(i))) return;
    }
    switch(type) {
        case Type::PT_ON_CUBIC: {
            EntityBase *cubic = SK.GetEntity(entityA);
            Vector p = SK.GetEntity(ptA)->PointGetNum();
            SK.GetParam(ParamAt(0))->val = cubic->CubicNearestT(p);
            return;
        }

        case Type::CUBIC_LINE_TANGENT_AT: {
            EntityBase *cubic = SK.GetEntity(entityA);
            EntityBase *line  = SK.GetEntity(entityB);
            Vector a = SK.GetEntity(line->point[0])->PointGetNum(),
                   b = SK.GetEntity(line->point[1])->PointGetNum();
            double t = CubicLineTangentT(cubic, a, b, workplane);
            SK.GetParam(ParamAt(0))->val = t;
            if(workplane == EntityBase::FREE_IN_3D) {
                // And where along the line, from its start, the spline's
                // point there is, and how much of the line its tangent there
                // is, as near as can be; if the line has any length.
                Vector d = b.Minus(a);
                double dd = d.Dot(d), s = 0, r = 0;
                if(dd > LENGTH_EPS*LENGTH_EPS) {
                    s = cubic->CubicAtNum(t).Minus(a).Dot(d) / dd;
                    r = cubic->CubicAtNum(t, 1).Dot(d) / dd;
                }
                SK.GetParam(ParamAt(1))->val = s;
                SK.GetParam(ParamAt(2))->val = r;
            }
            return;
        }

        case Type::CUBIC_LINE_NORMAL: {
            EntityBase *cubic = SK.GetEntity(entityA);
            EntityBase *line  = SK.GetEntity(entityB);
            Vector a = SK.GetEntity(line->point[0])->PointGetNum(),
                   b = SK.GetEntity(line->point[1])->PointGetNum();
            double t = CubicLineNormalStart(cubic, a, b, workplane);
            SK.GetParam(ParamAt(0))->val = t;
            if(workplane == EntityBase::FREE_IN_3D) {
                // And where along the line the spline is there, as near as
                // can be, from its first point to its second.
                Vector d = b.Minus(a);
                double dd = d.MagSquared();
                SK.GetParam(ParamAt(1))->val =
                    (dd > LENGTH_EPS*LENGTH_EPS) ? cubic->CubicAtNum(t).Minus(a).Dot(d) / dd : 0;
            }
            return;
        }

        case Type::CUBIC_CIRCLE_TANGENT: {
            EntityBase *cubic = SK.GetEntity(entityA), *circle = SK.GetEntity(entityB);
            SK.GetParam(ParamAt(0))->val = CubicCircleTangentT(cubic, circle,
                                               workplane == EntityBase::FREE_IN_3D);
            return;
        }

        case Type::CUBIC_CUBIC_TANGENT: {
            // Where the two come nearest to touching; and in 3d, how many
            // times as long the first one's tangent is as the second one's,
            // as near as can be along it.
            TouchingSpline a = TouchingSplineOf(SK.GetEntity(entityA), workplane),
                           b = TouchingSplineOf(SK.GetEntity(entityB), workplane);
            double ta, tb;
            NearestTouch(a, b, &ta, &tb);
            SK.GetParam(ParamAt(0))->val = ta;
            SK.GetParam(ParamAt(1))->val = tb;
            if(workplane == EntityBase::FREE_IN_3D) {
                Vector da = TouchingSplineAt(a, ta, 1), db = TouchingSplineAt(b, tb, 1);
                double dd = db.Dot(db);
                SK.GetParam(ParamAt(2))->val = (dd > LENGTH_EPS) ? da.Dot(db) / dd : 1;
            }
            return;
        }

        default:
            return;
    }
}

void ConstraintBase::Generate(ParamList *l) {
    // One on a cubic spline anywhere along it has its own, numbered apart
    // from those of the others; the first values of which, when they're new,
    // are found once everything else has been, by SeedParams().
    if(int n = ParamCount()) {
        valP = h.param(1);
        for(int i = 0; i < n; i++) {
            Param p = {};
            p.h = ParamAt(i);
            l->Add(&p);
        }
        return;
    }
    switch(type) {
        case Type::PARALLEL:
        case Type::CUBIC_LINE_TANGENT:
            // Add new parameter only when we operate in 3d space
            if(workplane != EntityBase::FREE_IN_3D) break;
            // fallthrough
        case Type::SAME_ORIENTATION:
        case Type::PT_ON_LINE: {
            Param p = {};
            valP = h.param(0);
            p.h = valP;
            l->Add(&p);
            break;
        }

        case Type::ANGLE:
            if(JointAngleHasParam()) {
                // Start from the value; after that, from the last solution.
                Param p = {};
                valP = h.param(0);
                p.h = valP;
                p.val = valA;
                l->Add(&p);
            }
            break;

        default:
            break;
    }
}

void ConstraintBase::GenerateEquations(IdList<Equation,hEquation> *l,
                                       bool forReference) const {
    // Held by a rigid body, which keeps all that it would; but for any
    // parameters of its own, as where along a line a point is, which nothing
    // else would then say, and which keep what they are, as the body does.
    if(heldByRigid && !forReference) {
        std::vector<hParam> own;
        for(int i = 0; i < ParamCount(); i++) own.push_back(ParamAt(i));
        if(own.empty() && valP.v && !JointAngleHasParam()) own.push_back(valP);
        for(size_t i = 0; i < own.size(); i++) {
            Param *p = SK.param.FindByIdNoOops(own[i]);
            if(!p) continue;
            AddEq(l, Expr::From(own[i])->Minus(Expr::From(p->val)), (int)i);
        }
        return;
    }
    // PROTOTYPE (A1): a place on a spline stays on it, whether its parameter
    // drives the move or not.
    if(ActsAsReference() && !forReference && !FollowsCurve()) return;

    // A clearance only measures, by curves, not by any equation.
    if(type == Type::CLEARANCE) return;
    Expr *exA = ValueExpr();
    switch(type) {
        case Type::PT_PT_DISTANCE:
            AddEq(l, Distance(workplane, ptA, ptB)->Minus(exA), 0);
            return;

        case Type::CLEARANCE:
            return;

        // Nothing, but where the solve holds it, at each place where the two
        // touch: how far apart along the way across, as it's to be there.
        case Type::OVERLAP_INSIDE:
        case Type::OVERLAP_OVERLAPS:
        case Type::OVERLAP_APART:
        case Type::OVERLAP_NOT_INSIDE: {
            int i = 0;
            for(const OverlapContact &oc : overlapContacts) {
                ExprVector b = oc.bFixed ? ExprVector::From(OverlapWitnessNum(oc.b))
                                         : OverlapWitnessExprs(oc.b);
                ExprVector d = OverlapWitnessExprs(oc.a).Minus(b);
                AddEq(l, d.Dot(ExprVector::From(oc.n))->Minus(Expr::From(oc.offset)), i++);
            }
            return;
        }

        case Type::PROJ_PT_DISTANCE: {
            ExprVector pA = SK.GetEntity(ptA)->PointGetExprs(),
                       pB = SK.GetEntity(ptB)->PointGetExprs(),
                       dp = pB.Minus(pA);

            ExprVector pp = SK.GetEntity(entityA)->VectorGetExprs();
            pp = pp.WithMagnitude(Expr::From(1.0));

            AddEq(l, (dp.Dot(pp))->Minus(exA), 0);
            return;
        }

        case Type::PT_LINE_DISTANCE:
            AddEq(l,
                PointLineDistance(workplane, ptA, entityA)->Minus(exA), 0);
            return;

        case Type::PT_PLANE_DISTANCE: {
            ExprVector pt = SK.GetEntity(ptA)->PointGetExprs();
            AddEq(l, (PointPlaneDistance(pt, entityA))->Minus(exA), 0);
            return;
        }

        case Type::PT_FACE_DISTANCE: {
            ExprVector pt = SK.GetEntity(ptA)->PointGetExprs();
            EntityBase *f = SK.GetEntity(entityA);
            ExprVector p0 = f->FaceGetPointExprs();
            ExprVector n = f->FaceGetNormalExprs();
            AddEq(l, (pt.Minus(p0)).Dot(n)->Minus(exA), 0);
            return;
        }

        case Type::EQUAL_LENGTH_LINES: {
            EntityBase *a = SK.GetEntity(entityA);
            EntityBase *b = SK.GetEntity(entityB);
            AddEq(l, Distance(workplane, a->point[0], a->point[1])->Minus(
                     Distance(workplane, b->point[0], b->point[1])), 0);
            return;
        }

        // These work on distance squared, since the pt-line distances are
        // signed, and we want the absolute value.
        case Type::EQ_LEN_PT_LINE_D: {
            EntityBase *forLen = SK.GetEntity(entityA);
            Expr *d1 = Distance(workplane, forLen->point[0], forLen->point[1]);
            Expr *d2 = PointLineDistance(workplane, ptA, entityB);
            AddEq(l, (d1->Square())->Minus(d2->Square()), 0);
            return;
        }
        case Type::EQ_PT_LN_DISTANCES: {
            Expr *d1 = PointLineDistance(workplane, ptA, entityA);
            Expr *d2 = PointLineDistance(workplane, ptB, entityB);
            AddEq(l, (d1->Square())->Minus(d2->Square()), 0);
            return;
        }

        case Type::LENGTH_RATIO: {
            EntityBase *a = SK.GetEntity(entityA);
            EntityBase *b = SK.GetEntity(entityB);
            Expr *la = Distance(workplane, a->point[0], a->point[1]);
            Expr *lb = Distance(workplane, b->point[0], b->point[1]);
            AddEq(l, (la->Div(lb))->Minus(exA), 0);
            return;
        }
        
        case Type::ARC_ARC_LEN_RATIO: {
            EntityBase *arc1  = SK.GetEntity(entityA),
                       *arc2  = SK.GetEntity(entityB);

            // And get the arc1 radius, and the cosine of its angle
            EntityBase *ao1 = SK.GetEntity(arc1->point[0]),
                       *as1 = SK.GetEntity(arc1->point[1]),
                       *af1 = SK.GetEntity(arc1->point[2]);

            ExprVector aos1 = (as1->PointGetExprs()).Minus(ao1->PointGetExprs()),
                       aof1 = (af1->PointGetExprs()).Minus(ao1->PointGetExprs());
            Expr *r1 = aof1.Magnitude();

            ExprVector n1 = arc1->Normal()->NormalExprsN();
            ExprVector u1 = aos1.WithMagnitude(Expr::From(1.0));
            ExprVector v1 = n1.Cross(u1);
            // so in our new csys, we start at (1, 0, 0)
            Expr *costheta1 = aof1.Dot(u1)->Div(r1);
            Expr *sintheta1 = aof1.Dot(v1)->Div(r1);

            double thetas1, thetaf1, dtheta1;
            arc1->ArcGetAngles(&thetas1, &thetaf1, &dtheta1);
            Expr *theta1;
            if(dtheta1 < 3*PI/4) {
                theta1 = costheta1->ACos();
            } else if(dtheta1 < 5*PI/4) {
                // As the angle crosses pi, cos theta1 is not invertible;
                // so use the sine to stop blowing up
                theta1 = Expr::From(PI)->Minus(sintheta1->ASin());
            } else {
                theta1 = (Expr::From(2*PI))->Minus(costheta1->ACos());
            }
            
            // And get the arc2 radius, and the cosine of its angle
            EntityBase *ao2 = SK.GetEntity(arc2->point[0]),
                       *as2 = SK.GetEntity(arc2->point[1]),
                       *af2 = SK.GetEntity(arc2->point[2]);

            ExprVector aos2 = (as2->PointGetExprs()).Minus(ao2->PointGetExprs()),
                       aof2 = (af2->PointGetExprs()).Minus(ao2->PointGetExprs());
            Expr *r2 = aof2.Magnitude();

            ExprVector n2 = arc2->Normal()->NormalExprsN();
            ExprVector u2 = aos2.WithMagnitude(Expr::From(1.0));
            ExprVector v2 = n2.Cross(u2);
            // so in our new csys, we start at (1, 0, 0)
            Expr *costheta2 = aof2.Dot(u2)->Div(r2);
            Expr *sintheta2 = aof2.Dot(v2)->Div(r2);

            double thetas2, thetaf2, dtheta2;
            arc2->ArcGetAngles(&thetas2, &thetaf2, &dtheta2);
            Expr *theta2;
            if(dtheta2 < 3*PI/4) {
                theta2 = costheta2->ACos();
            } else if(dtheta2 < 5*PI/4) {
                // As the angle crosses pi, cos theta2 is not invertible;
                // so use the sine to stop blowing up
                theta2 = Expr::From(PI)->Minus(sintheta2->ASin());
            } else {
                theta2 = (Expr::From(2*PI))->Minus(costheta2->ACos());
            }
            // And write the equation; (r1*theta1) / ( r2*theta2) = some ratio
            AddEq(l, (r1->Times(theta1))->Div(r2->Times(theta2))->Minus(exA), 0);
            return;
        }
        
        case Type::ARC_LINE_LEN_RATIO: {
            EntityBase *line   = SK.GetEntity(entityA),
                       *arc1   = SK.GetEntity(entityB);
             
            Expr *ll = Distance(workplane, line->point[0], line->point[1]);
               
            // And get the arc1 radius, and the cosine of its angle
            EntityBase *ao1 = SK.GetEntity(arc1->point[0]),
                       *as1 = SK.GetEntity(arc1->point[1]),
                       *af1 = SK.GetEntity(arc1->point[2]);

            ExprVector aos1 = (as1->PointGetExprs()).Minus(ao1->PointGetExprs()),
                       aof1 = (af1->PointGetExprs()).Minus(ao1->PointGetExprs());
            Expr *r1 = aof1.Magnitude();
            ExprVector n1 = arc1->Normal()->NormalExprsN();
            ExprVector u1 = aos1.WithMagnitude(Expr::From(1.0));
            ExprVector v1 = n1.Cross(u1);
            // so in our new csys, we start at (1, 0, 0)
            Expr *costheta1 = aof1.Dot(u1)->Div(r1);
            Expr *sintheta1 = aof1.Dot(v1)->Div(r1);

            double thetas1, thetaf1, dtheta1;
            arc1->ArcGetAngles(&thetas1, &thetaf1, &dtheta1);
            Expr *theta1;
            if(dtheta1 < 3*PI/4) {
                theta1 = costheta1->ACos();
            } else if(dtheta1 < 5*PI/4) {
                // As the angle crosses pi, cos theta1 is not invertible;
                // so use the sine to stop blowing up
                theta1 = Expr::From(PI)->Minus(sintheta1->ASin());
            } else {
                theta1 = (Expr::From(2*PI))->Minus(costheta1->ACos());
            }
            // And write the equation; (r1*theta1) / ( length) = some ratio
            AddEq(l, (r1->Times(theta1))->Div(ll)->Minus(exA), 0);
            return;
        }

        case Type::LENGTH_DIFFERENCE: {
            EntityBase *a = SK.GetEntity(entityA);
            EntityBase *b = SK.GetEntity(entityB);
            Expr *la = Distance(workplane, a->point[0], a->point[1]);
            Expr *lb = Distance(workplane, b->point[0], b->point[1]);
            AddEq(l, (la->Minus(lb))->Minus(exA), 0);
            return;
        }
        
        case Type::ARC_ARC_DIFFERENCE: {
            EntityBase *arc1  = SK.GetEntity(entityA),
                       *arc2  = SK.GetEntity(entityB);

            // And get the arc1 radius, and the cosine of its angle
            EntityBase *ao1 = SK.GetEntity(arc1->point[0]),
                       *as1 = SK.GetEntity(arc1->point[1]),
                       *af1 = SK.GetEntity(arc1->point[2]);

            ExprVector aos1 = (as1->PointGetExprs()).Minus(ao1->PointGetExprs()),
                       aof1 = (af1->PointGetExprs()).Minus(ao1->PointGetExprs());
            Expr *r1 = aof1.Magnitude();

            ExprVector n1 = arc1->Normal()->NormalExprsN();
            ExprVector u1 = aos1.WithMagnitude(Expr::From(1.0));
            ExprVector v1 = n1.Cross(u1);
            // so in our new csys, we start at (1, 0, 0)
            Expr *costheta1 = aof1.Dot(u1)->Div(r1);
            Expr *sintheta1 = aof1.Dot(v1)->Div(r1);

            double thetas1, thetaf1, dtheta1;
            arc1->ArcGetAngles(&thetas1, &thetaf1, &dtheta1);
            Expr *theta1;
            if(dtheta1 < 3*PI/4) {
                theta1 = costheta1->ACos();
            } else if(dtheta1 < 5*PI/4) {
                // As the angle crosses pi, cos theta1 is not invertible;
                // so use the sine to stop blowing up
                theta1 = Expr::From(PI)->Minus(sintheta1->ASin());
            } else {
                theta1 = (Expr::From(2*PI))->Minus(costheta1->ACos());
            }
            
            // And get the arc2 radius, and the cosine of its angle
            EntityBase *ao2 = SK.GetEntity(arc2->point[0]),
                       *as2 = SK.GetEntity(arc2->point[1]),
                       *af2 = SK.GetEntity(arc2->point[2]);

            ExprVector aos2 = (as2->PointGetExprs()).Minus(ao2->PointGetExprs()),
                       aof2 = (af2->PointGetExprs()).Minus(ao2->PointGetExprs());
            Expr *r2 = aof2.Magnitude();

            ExprVector n2 = arc2->Normal()->NormalExprsN();
            ExprVector u2 = aos2.WithMagnitude(Expr::From(1.0));
            ExprVector v2 = n2.Cross(u2);
            // so in our new csys, we start at (1, 0, 0)
            Expr *costheta2 = aof2.Dot(u2)->Div(r2);
            Expr *sintheta2 = aof2.Dot(v2)->Div(r2);

            double thetas2, thetaf2, dtheta2;
            arc2->ArcGetAngles(&thetas2, &thetaf2, &dtheta2);
            Expr *theta2;
            if(dtheta2 < 3*PI/4) {
                theta2 = costheta2->ACos();
            } else if(dtheta2 < 5*PI/4) {
                // As the angle crosses pi, cos theta2 is not invertible;
                // so use the sine to stop blowing up
                theta2 = Expr::From(PI)->Minus(sintheta2->ASin());
            } else {
                theta2 = (Expr::From(2*PI))->Minus(costheta2->ACos());
            }
            // And write the equation; (r1*theta1) - ( r2*theta2) = some difference
            AddEq(l, (r1->Times(theta1))->Minus(r2->Times(theta2))->Minus(exA), 0);
            return;
        }
        
        case Type::ARC_LINE_DIFFERENCE: {
            EntityBase *line   = SK.GetEntity(entityA),
                       *arc1   = SK.GetEntity(entityB);
             
            Expr *ll = Distance(workplane, line->point[0], line->point[1]);
               
            // And get the arc1 radius, and the cosine of its angle
            EntityBase *ao1 = SK.GetEntity(arc1->point[0]),
                       *as1 = SK.GetEntity(arc1->point[1]),
                       *af1 = SK.GetEntity(arc1->point[2]);

            ExprVector aos1 = (as1->PointGetExprs()).Minus(ao1->PointGetExprs()),
                       aof1 = (af1->PointGetExprs()).Minus(ao1->PointGetExprs());
            Expr *r1 = aof1.Magnitude();
            ExprVector n1 = arc1->Normal()->NormalExprsN();
            ExprVector u1 = aos1.WithMagnitude(Expr::From(1.0));
            ExprVector v1 = n1.Cross(u1);
            // so in our new csys, we start at (1, 0, 0)
            Expr *costheta1 = aof1.Dot(u1)->Div(r1);
            Expr *sintheta1 = aof1.Dot(v1)->Div(r1);

            double thetas1, thetaf1, dtheta1;
            arc1->ArcGetAngles(&thetas1, &thetaf1, &dtheta1);
            Expr *theta1;
            if(dtheta1 < 3*PI/4) {
                theta1 = costheta1->ACos();
            } else if(dtheta1 < 5*PI/4) {
                // As the angle crosses pi, cos theta1 is not invertible;
                // so use the sine to stop blowing up
                theta1 = Expr::From(PI)->Minus(sintheta1->ASin());
            } else {
                theta1 = (Expr::From(2*PI))->Minus(costheta1->ACos());
            }
            // And write the equation; (r1*theta1) - ( length) = some difference
            AddEq(l, (r1->Times(theta1))->Minus(ll)->Minus(exA), 0);
            return;
        }
        
        case Type::DIAMETER: {
            EntityBase *circle = SK.GetEntity(entityA);
            Expr *r = circle->CircleGetRadiusExpr();
            AddEq(l, (r->Times(Expr::From(2)))->Minus(exA), 0);
            return;
        }

        case Type::EQUAL_RADIUS: {
            EntityBase *c1 = SK.GetEntity(entityA);
            EntityBase *c2 = SK.GetEntity(entityB);
            AddEq(l, (c1->CircleGetRadiusExpr())->Minus(
                      c2->CircleGetRadiusExpr()), 0);
            return;
        }

        case Type::EQUAL_LINE_ARC_LEN: {
            EntityBase *line = SK.GetEntity(entityA),
                       *arc  = SK.GetEntity(entityB);

            // Get the line length
            ExprVector l0 = SK.GetEntity(line->point[0])->PointGetExprs(),
                       l1 = SK.GetEntity(line->point[1])->PointGetExprs();
            Expr *ll = (l1.Minus(l0)).Magnitude();

            // And get the arc radius, and the cosine of its angle
            EntityBase *ao = SK.GetEntity(arc->point[0]),
                       *as = SK.GetEntity(arc->point[1]),
                       *af = SK.GetEntity(arc->point[2]);

            ExprVector aos = (as->PointGetExprs()).Minus(ao->PointGetExprs()),
                       aof = (af->PointGetExprs()).Minus(ao->PointGetExprs());
            Expr *r = aof.Magnitude();

            ExprVector n = arc->Normal()->NormalExprsN();
            ExprVector u = aos.WithMagnitude(Expr::From(1.0));
            ExprVector v = n.Cross(u);
            // so in our new csys, we start at (1, 0, 0)
            Expr *costheta = aof.Dot(u)->Div(r);
            Expr *sintheta = aof.Dot(v)->Div(r);

            double thetas, thetaf, dtheta;
            arc->ArcGetAngles(&thetas, &thetaf, &dtheta);
            Expr *theta;
            if(dtheta < 3*PI/4) {
                theta = costheta->ACos();
            } else if(dtheta < 5*PI/4) {
                // As the angle crosses pi, cos theta is not invertible;
                // so use the sine to stop blowing up
                theta = Expr::From(PI)->Minus(sintheta->ASin());
            } else {
                theta = (Expr::From(2*PI))->Minus(costheta->ACos());
            }

            // And write the equation; r*theta = L
            AddEq(l, (r->Times(theta))->Minus(ll), 0);
            return;
        }

        case Type::POINTS_COINCIDENT: {
            EntityBase *a = SK.GetEntity(ptA);
            EntityBase *b = SK.GetEntity(ptB);
            if(workplane == EntityBase::FREE_IN_3D) {
                ExprVector pa = a->PointGetExprs();
                ExprVector pb = b->PointGetExprs();
                AddEq(l, pa.x->Minus(pb.x), 0);
                AddEq(l, pa.y->Minus(pb.y), 1);
                AddEq(l, pa.z->Minus(pb.z), 2);
            } else {
                Expr *au, *av;
                Expr *bu, *bv;
                a->PointGetExprsInWorkplane(workplane, &au, &av);
                b->PointGetExprsInWorkplane(workplane, &bu, &bv);
                AddEq(l, au->Minus(bu), 0);
                AddEq(l, av->Minus(bv), 1);
            }
            return;
        }

        case Type::PT_IN_PLANE:
            // This one works the same, whether projected or not.
            AddEq(l, PointPlaneDistance(
                        SK.GetEntity(ptA)->PointGetExprs(), entityA), 0);
            return;

        case Type::PT_ON_FACE: {
            // a plane, n dot (p - p0) = 0
            ExprVector p = SK.GetEntity(ptA)->PointGetExprs();
            EntityBase *f = SK.GetEntity(entityA);
            ExprVector p0 = f->FaceGetPointExprs();
            ExprVector n = f->FaceGetNormalExprs();
            AddEq(l, (p.Minus(p0)).Dot(n), 0);
            return;
        }

        case Type::PT_ON_LINE: {
            EntityBase *ln = SK.GetEntity(entityA);
            EntityBase *a = SK.GetEntity(ln->point[0]);
            EntityBase *b = SK.GetEntity(ln->point[1]);
            EntityBase *p = SK.GetEntity(ptA);

            ExprVector ep = p->PointGetExprsInWorkplane(workplane);
            ExprVector ea = a->PointGetExprsInWorkplane(workplane);
            ExprVector eb = b->PointGetExprsInWorkplane(workplane);

            ExprVector ptOnLine = ea.Plus(eb.Minus(ea).ScaledBy(Expr::From(valP)));
            ExprVector eq = ptOnLine.Minus(ep);

            AddEq(l, eq);
            return;
        }

        case Type::PT_ON_CIRCLE: {
            // This actually constrains the point to lie on the cylinder.
            EntityBase *circle = SK.GetEntity(entityA);
            ExprVector center = SK.GetEntity(circle->point[0])->PointGetExprs();
            ExprVector pt     = SK.GetEntity(ptA)->PointGetExprs();
            EntityBase *normal = SK.GetEntity(circle->normal);
            ExprVector u = normal->NormalExprsU(),
                       v = normal->NormalExprsV();

            Expr *du = (center.Minus(pt)).Dot(u),
                 *dv = (center.Minus(pt)).Dot(v);

            Expr *r = circle->CircleGetRadiusExpr();

            AddEq(l, du->Square()->Plus(dv->Square())->Sqrt()->Minus(r), 0);
            return;
        }

        case Type::AT_MIDPOINT:
            if(workplane == EntityBase::FREE_IN_3D) {
                EntityBase *ln = SK.GetEntity(entityA);
                ExprVector a = SK.GetEntity(ln->point[0])->PointGetExprs();
                ExprVector b = SK.GetEntity(ln->point[1])->PointGetExprs();
                ExprVector m = (a.Plus(b)).ScaledBy(Expr::From(0.5));

                if(ptA.v) {
                    ExprVector p = SK.GetEntity(ptA)->PointGetExprs();
                    AddEq(l, (m.x)->Minus(p.x), 0);
                    AddEq(l, (m.y)->Minus(p.y), 1);
                    AddEq(l, (m.z)->Minus(p.z), 2);
                } else {
                    AddEq(l, PointPlaneDistance(m, entityB), 0);
                }
            } else {
                EntityBase *ln = SK.GetEntity(entityA);
                EntityBase *a = SK.GetEntity(ln->point[0]);
                EntityBase *b = SK.GetEntity(ln->point[1]);

                Expr *au, *av, *bu, *bv;
                a->PointGetExprsInWorkplane(workplane, &au, &av);
                b->PointGetExprsInWorkplane(workplane, &bu, &bv);
                Expr *mu = Expr::From(0.5)->Times(au->Plus(bu));
                Expr *mv = Expr::From(0.5)->Times(av->Plus(bv));

                if(ptA.v) {
                    EntityBase *p = SK.GetEntity(ptA);
                    Expr *pu, *pv;
                    p->PointGetExprsInWorkplane(workplane, &pu, &pv);
                    AddEq(l, pu->Minus(mu), 0);
                    AddEq(l, pv->Minus(mv), 1);
                } else {
                    ExprVector m = PointInThreeSpace(workplane, mu, mv);
                    AddEq(l, PointPlaneDistance(m, entityB), 0);
                }
            }
            return;
        
        case Type::SYMMETRIC:
            if(workplane == EntityBase::FREE_IN_3D) {
                EntityBase *plane = SK.GetEntity(entityA);
                EntityBase *ea = SK.GetEntity(ptA);
                EntityBase *eb = SK.GetEntity(ptB);
                ExprVector a = ea->PointGetExprs();
                ExprVector b = eb->PointGetExprs();

                // The midpoint of the line connecting the symmetric points
                // lies on the plane of the symmetry.
                ExprVector m = (a.Plus(b)).ScaledBy(Expr::From(0.5));
                AddEq(l, PointPlaneDistance(m, plane->h), 0);

                // And projected into the plane of symmetry, the points are
                // coincident.
                Expr *au, *av, *bu, *bv;
                ea->PointGetExprsInWorkplane(plane->h, &au, &av);
                eb->PointGetExprsInWorkplane(plane->h, &bu, &bv);
                AddEq(l, au->Minus(bu), 1);
                AddEq(l, av->Minus(bv), 2);
            } else {
                EntityBase *plane = SK.GetEntity(entityA);
                EntityBase *a = SK.GetEntity(ptA);
                EntityBase *b = SK.GetEntity(ptB);

                Expr *au, *av, *bu, *bv;
                a->PointGetExprsInWorkplane(workplane, &au, &av);
                b->PointGetExprsInWorkplane(workplane, &bu, &bv);
                Expr *mu = Expr::From(0.5)->Times(au->Plus(bu));
                Expr *mv = Expr::From(0.5)->Times(av->Plus(bv));

                ExprVector m = PointInThreeSpace(workplane, mu, mv);
                AddEq(l, PointPlaneDistance(m, plane->h), 0);

                // Construct a vector within the workplane that is normal
                // to the symmetry pane's normal (i.e., that lies in the
                // plane of symmetry). The line connecting the points is
                // perpendicular to that constructed vector.
                EntityBase *w = SK.GetEntity(workplane);
                ExprVector u = w->Normal()->NormalExprsU();
                ExprVector v = w->Normal()->NormalExprsV();

                ExprVector pa = a->PointGetExprs();
                ExprVector pb = b->PointGetExprs();
                ExprVector n;
                Expr *d;
                plane->WorkplaneGetPlaneExprs(&n, &d);
                AddEq(l, (n.Cross(u.Cross(v))).Dot(pa.Minus(pb)), 1);
            }
            return;

        case Type::SYMMETRIC_HORIZ:
        case Type::SYMMETRIC_VERT: {
            ssassert(workplane != Entity::FREE_IN_3D,
                     "Unexpected horizontal/vertical symmetric constraint in 3d");

            EntityBase *a = SK.GetEntity(ptA);
            EntityBase *b = SK.GetEntity(ptB);

            Expr *au, *av, *bu, *bv;
            a->PointGetExprsInWorkplane(workplane, &au, &av);
            b->PointGetExprsInWorkplane(workplane, &bu, &bv);

            if(type == Type::SYMMETRIC_HORIZ) {
                AddEq(l, av->Minus(bv), 0);
                AddEq(l, au->Plus(bu), 1);
            } else {
                AddEq(l, au->Minus(bu), 0);
                AddEq(l, av->Plus(bv), 1);
            }
            return;
        }

        case Type::SYMMETRIC_LINE: {
            EntityBase *pa = SK.GetEntity(ptA);
            EntityBase *pb = SK.GetEntity(ptB);

            Expr *pau, *pav, *pbu, *pbv;
            pa->PointGetExprsInWorkplane(workplane, &pau, &pav);
            pb->PointGetExprsInWorkplane(workplane, &pbu, &pbv);

            EntityBase *ln = SK.GetEntity(entityA);
            EntityBase *la = SK.GetEntity(ln->point[0]);
            EntityBase *lb = SK.GetEntity(ln->point[1]);
            Expr *lau, *lav, *lbu, *lbv;
            la->PointGetExprsInWorkplane(workplane, &lau, &lav);
            lb->PointGetExprsInWorkplane(workplane, &lbu, &lbv);

            Expr *dpu = pbu->Minus(pau), *dpv = pbv->Minus(pav);
            Expr *dlu = lbu->Minus(lau), *dlv = lbv->Minus(lav);

            // The line through the points is perpendicular to the line
            // of symmetry.
            AddEq(l, (dlu->Times(dpu))->Plus(dlv->Times(dpv)), 0);

            // And the signed distances of the points to the line are
            // equal in magnitude and opposite in sign, so sum to zero
            Expr *dista = (dlv->Times(lau->Minus(pau)))->Minus(
                          (dlu->Times(lav->Minus(pav))));
            Expr *distb = (dlv->Times(lau->Minus(pbu)))->Minus(
                          (dlu->Times(lav->Minus(pbv))));
            AddEq(l, dista->Plus(distb), 1);

            return;
        }

        case Type::HORIZONTAL:
        case Type::VERTICAL: {
            ssassert(workplane != Entity::FREE_IN_3D,
                     "Unexpected horizontal/vertical constraint in 3d");

            hEntity ha, hb;
            if(entityA.v) {
                EntityBase *e = SK.GetEntity(entityA);
                ha = e->point[0];
                hb = e->point[1];
            } else {
                ha = ptA;
                hb = ptB;
            }
            EntityBase *a = SK.GetEntity(ha);
            EntityBase *b = SK.GetEntity(hb);

            Expr *au, *av, *bu, *bv;
            a->PointGetExprsInWorkplane(workplane, &au, &av);
            b->PointGetExprsInWorkplane(workplane, &bu, &bv);

            // Or kept pointing the way it does, as a parallel to the axis.
            if(KeepsSense()) {
                AddEq(l, TurnedPast(Expr::From((double)sense), Expr::From(0.0)), 0);
                return;
            }
            AddEq(l, (type == Type::HORIZONTAL) ? av->Minus(bv) : au->Minus(bu), 0);
            return;
        }

        case Type::SAME_ORIENTATION: {
            EntityBase *a = SK.GetEntity(entityA);
            EntityBase *b = SK.GetEntity(entityB);

            ExprVector au = a->NormalExprsU(),
                       an = a->NormalExprsN();
            ExprVector bu = b->NormalExprsU(),
                       bv = b->NormalExprsV(),
                       bn = b->NormalExprsN();

            ExprVector eq = VectorsParallel3d(an, bn, valP);
            AddEq(l, eq.x, 0);
            AddEq(l, eq.y, 1);
            AddEq(l, eq.z, 2);
            Expr *d1 = au.Dot(bv);
            Expr *d2 = au.Dot(bu);
            // Allow either orientation for the coordinate system, depending
            // on how it was drawn.
            if(fabs(d1->Eval()) < fabs(d2->Eval())) {
                AddEq(l, d1, 3);
            } else {
                AddEq(l, d2, 3);
            }
            return;
        }

        case Type::PERPENDICULAR:
        case Type::ANGLE: {
            EntityBase *a = SK.GetEntity(entityA);
            EntityBase *b = SK.GetEntity(entityB);
            ExprVector ae = a->VectorGetExprs();
            ExprVector be = b->VectorGetExprs();
            if(other) ae = ae.ScaledBy(Expr::From(-1));

            if(IsJointAngle()) {
                if(!JointAngleHasParam()) return;
                // The parameter follows the geometry by the equation from
                // GenerateJointAngleEquation(), which is written even for a
                // reference dimension; a driving one also fixes the parameter.
                AddEq(l, Expr::From(valP)->Minus(exA), 0);
                return;
            }

            // Turned the way it's kept, by the angle, or a quarter turn.
            if(KeepsSense()) {
                if(type == Type::ANGLE) {
                    Expr *turn = exA->Times(Expr::From(sense * PI / 180));
                    AddEq(l, TurnedPast(turn->Cos(), turn->Sin()), 0);
                } else {
                    AddEq(l, TurnedPast(Expr::From(0.0), Expr::From((double)sense)), 0);
                }
                return;
            }

            Expr *c = DirectionCosine(workplane, ae, be);

            if(type == Type::ANGLE) {
                // The direction cosine is equal to the cosine of the
                // specified angle
                Expr *rads = exA->Times(Expr::From(PI/180)),
                     *rc   = rads->Cos();
                double arc = fabs(rc->Eval());
                // avoid false detection of inconsistent systems by gaining
                // up as the difference in dot products gets small at small
                // angles; doubles still have plenty of precision, only
                // problem is that rank test
                Expr *mult = Expr::From(arc > 0.99 ? 0.01/(1.00001 - arc) : 1);
                AddEq(l, (c->Minus(rc))->Times(mult), 0);
            } else {
                // The dot product (and therefore the direction cosine)
                // is equal to zero, perpendicular.
                AddEq(l, c, 0);
            }
            return;
        }

        case Type::EQUAL_ANGLE: {
            EntityBase *a = SK.GetEntity(entityA);
            EntityBase *b = SK.GetEntity(entityB);
            EntityBase *c = SK.GetEntity(entityC);
            EntityBase *d = SK.GetEntity(entityD);
            ExprVector ae = a->VectorGetExprs();
            ExprVector be = b->VectorGetExprs();
            ExprVector ce = c->VectorGetExprs();
            ExprVector de = d->VectorGetExprs();

            if(other) ae = ae.ScaledBy(Expr::From(-1));

            Expr *cab = DirectionCosine(workplane, ae, be);
            Expr *ccd = DirectionCosine(workplane, ce, de);

            AddEq(l, cab->Minus(ccd), 0);
            return;
        }

        case Type::ARC_LINE_TANGENT: {
            EntityBase *arc  = SK.GetEntity(entityA);
            EntityBase *line = SK.GetEntity(entityB);

            ExprVector ac = SK.GetEntity(arc->point[0])->PointGetExprs();
            ExprVector ap =
                SK.GetEntity(arc->point[other ? 2 : 1])->PointGetExprs();

            ExprVector ld = line->VectorGetExprs();

            // The line is perpendicular to the radius
            AddEq(l, ld.Dot(ac.Minus(ap)), 0);
            return;
        }

        case Type::CUBIC_LINE_TANGENT: {
            EntityBase *cubic = SK.GetEntity(entityA);
            EntityBase *line  = SK.GetEntity(entityB);

            ExprVector a;
            if(other) {
                a = cubic->CubicGetFinishTangentExprs();
            } else {
                a = cubic->CubicGetStartTangentExprs();
            }

            ExprVector b = line->VectorGetExprs();

            if(workplane == EntityBase::FREE_IN_3D) {
                ExprVector eq = VectorsParallel3d(a, b, valP);
                AddEq(l, eq);
            } else {
                EntityBase *w = SK.GetEntity(workplane);
                ExprVector wn = w->Normal()->NormalExprsN();
                AddEq(l, (a.Cross(b)).Dot(wn), 0);
            }
            return;
        }

        case Type::CURVE_CURVE_TANGENT: {
            bool parallel = true;
            int i;
            ExprVector dir[2];
            for(i = 0; i < 2; i++) {
                EntityBase *e = SK.GetEntity((i == 0) ? entityA : entityB);
                bool oth = (i == 0) ? other : other2;

                if(e->type == Entity::Type::ARC_OF_CIRCLE) {
                    ExprVector center, endpoint;
                    center = SK.GetEntity(e->point[0])->PointGetExprs();
                    endpoint =
                        SK.GetEntity(e->point[oth ? 2 : 1])->PointGetExprs();
                    dir[i] = endpoint.Minus(center);
                    // We're using the vector from the center of the arc to
                    // an endpoint; so that's normal to the tangent, not
                    // parallel.
                    parallel = !parallel;
                } else if(e->type == Entity::Type::CUBIC) { // BRANCH_ALWAYS_TAKEN
                    if(oth) {
                        dir[i] = e->CubicGetFinishTangentExprs();
                    } else {
                        dir[i] = e->CubicGetStartTangentExprs();
                    }
                } else {
                    ssassert(false, "Unexpected entity types for CURVE_CURVE_TANGENT");
                }
            }
            if(parallel) {
                EntityBase *w = SK.GetEntity(workplane);
                ExprVector wn = w->Normal()->NormalExprsN();
                AddEq(l, ((dir[0]).Cross(dir[1])).Dot(wn), 0);
            } else {
                AddEq(l, (dir[0]).Dot(dir[1]), 0);
            }
            return;
        }

        case Type::PARALLEL: {
            EntityBase *ea = SK.GetEntity(entityA), *eb = SK.GetEntity(entityB);
            ExprVector a = ea->VectorGetExprsInWorkplane(workplane);
            ExprVector b = eb->VectorGetExprsInWorkplane(workplane);

            if(workplane == EntityBase::FREE_IN_3D) {
                ExprVector eq = VectorsParallel3d(a, b, valP);
                AddEq(l, eq);
            } else if(KeepsSense()) {
                // The same way, or turned half round, as it's kept.
                AddEq(l, TurnedPast(Expr::From((double)sense), Expr::From(0.0)), 0);
            } else {
                // We use expressions written in workplane csys, so we can assume the workplane
                // normal is (0, 0, 1). We can write the equation as:
                //   Expr *eq = a.Cross(b).Dot(ExprVector::From(0.0, 0.0, 1.0));
                // but this will just result in elimination of x and y terms after dot product.
                // We can only use the z expression:
                //   Expr *eq = a.Cross(b).z;
                // but it's more efficient to write it in the terms of pseudo-scalar product:
                Expr *eq = (a.x->Times(b.y))->Minus(a.y->Times(b.x));
                AddEq(l, eq, 0);
            }

            return;
        }

        case Type::WHERE_DRAGGED: {
            EntityBase *ep = SK.GetEntity(ptA);
            if(workplane == EntityBase::FREE_IN_3D) {
                ExprVector ev = ep->PointGetExprs();
                Vector v = ep->PointGetNum();

                AddEq(l, ev.x->Minus(Expr::From(v.x)), 0);
                AddEq(l, ev.y->Minus(Expr::From(v.y)), 1);
                AddEq(l, ev.z->Minus(Expr::From(v.z)), 2);
            } else {
                Expr *u, *v;
                ep->PointGetExprsInWorkplane(workplane, &u, &v);
                AddEq(l, u->Minus(Expr::From(u->Eval())), 0);
                AddEq(l, v->Minus(Expr::From(v->Eval())), 1);
            }
            return;
        }

        case Type::PT_ON_CUBIC: {
            // The point is where the spline is at t, which the solver finds;
            // as the segment that t was in before it solves, which is solved
            // for again if t is then in another.
            EntityBase *cubic = SK.GetEntity(entityA);
            hParam t = ParamAt(0);
            int k = cubic->CubicSegmentAt(ParamValueNow(t, 0));
            ExprVector on = cubic->CubicAtExprs(Expr::From(t), k, 0, workplane);
            ExprVector pt = SK.GetEntity(ptA)->PointGetExprsInWorkplane(workplane);
            AddEq(l, on.Minus(pt));
            // PROTOTYPE (A1): and where along it, driven by S.
            if(FollowsCurve() && !forReference && IsPoseDriver()) {
                AddEq(l, Expr::From(t)->Minus(exA), 3);
            }
            return;
        }

        case Type::CUBIC_LINE_TANGENT_AT: {
            // The line touches the spline at t, which the solver finds: the
            // spline's point there is on the line, which goes on past its
            // ends, and its tangent there runs along it. As the segment that
            // t was in before it solves, as for a point on the spline.
            EntityBase *cubic = SK.GetEntity(entityA);
            EntityBase *line  = SK.GetEntity(entityB);
            hParam t = ParamAt(0);
            int k = cubic->CubicSegmentAt(ParamValueNow(t, 0));
            ExprVector on      = cubic->CubicAtExprs(Expr::From(t), k, 0, workplane),
                       tangent = cubic->CubicAtExprs(Expr::From(t), k, 1, workplane);
            ExprVector a = SK.GetEntity(line->point[0])->PointGetExprsInWorkplane(workplane),
                       b = SK.GetEntity(line->point[1])->PointGetExprsInWorkplane(workplane),
                       d = b.Minus(a);

            if(workplane == EntityBase::FREE_IN_3D) {
                // On the line where its own parameter says, as a point on a
                // line is; and parallel to it, as two lines are.
                ExprVector onLine = a.Plus(d.ScaledBy(Expr::From(ParamAt(1))));
                AddEq(l, on.Minus(onLine), 0);
                AddEq(l, VectorsParallel3d(tangent, d, ParamAt(2)), 3);
            } else {
                // In the workplane's coordinates, both by the pseudo-scalar
                // product, as for parallel lines: from the line's start to
                // the spline's point, and the spline's tangent, each with the
                // line.
                ExprVector off = on.Minus(a);
                AddEq(l, (off.x->Times(d.y))->Minus(off.y->Times(d.x)), 0);
                AddEq(l, (tangent.x->Times(d.y))->Minus(tangent.y->Times(d.x)), 1);
            }
            return;
        }

        case Type::CUBIC_LINE_NORMAL: {
            // The line goes through where the spline is at t, which the
            // solver finds, and is square to the spline there; written as
            // the segment that t was in before it solves, as for a point on
            // the spline.
            EntityBase *cubic = SK.GetEntity(entityA);
            EntityBase *line  = SK.GetEntity(entityB);
            hParam t = ParamAt(0);
            int k = cubic->CubicSegmentAt(ParamValueNow(t, 0));
            ExprVector on    = cubic->CubicAtExprs(Expr::From(t), k, 0, workplane),
                       along = cubic->CubicAtExprs(Expr::From(t), k, 1, workplane);
            ExprVector a = SK.GetEntity(line->point[0])->PointGetExprsInWorkplane(workplane),
                       b = SK.GetEntity(line->point[1])->PointGetExprsInWorkplane(workplane),
                       d = b.Minus(a);
            if(workplane == EntityBase::FREE_IN_3D) {
                // At s along the line, from its first point to its second.
                ExprVector pt = a.Plus(d.ScaledBy(Expr::From(ParamAt(1))));
                AddEq(l, on.Minus(pt), 0);
                AddEq(l, along.Dot(d), 3);
            } else {
                // On the line: how far the spline is from it, signed, as the
                // 2d pseudo-scalar product, as for parallel lines, over the
                // line's length. The product alone holds for a line shrunk to
                // nothing too, as the dot product does, and the solver would
                // shrink the line to get there.
                ExprVector ap = on.Minus(a);
                AddEq(l, ((ap.x->Times(d.y))->Minus(ap.y->Times(d.x)))->Div(d.Magnitude()), 0);
                AddEq(l, along.Dot(d), 1);
            }
            return;
        }

        case Type::CUBIC_CIRCLE_TANGENT: {
            // The circle touches the spline at t, as written for the segment
            // that t was in before it solves: in the circle's plane, the
            // spline is as far from the center as the radius there, which in
            // a workplane holds it to the cylinder through the circle, as for
            // a point on a circle; and it goes square to the radius. In 3d,
            // it's also in that plane there, and goes along it.
            EntityBase *cubic  = SK.GetEntity(entityA),
                       *circle = SK.GetEntity(entityB);
            hParam t = ParamAt(0);
            int k = cubic->CubicSegmentAt(ParamValueNow(t, 0));
            ExprVector on    = cubic->CubicAtExprs(Expr::From(t), k, 0),
                       along = cubic->CubicAtExprs(Expr::From(t), k, 1);
            ExprVector out = on.Minus(SK.GetEntity(circle->point[0])->PointGetExprs());
            EntityBase *normal = SK.GetEntity(circle->normal);
            ExprVector u = normal->NormalExprsU(),
                       v = normal->NormalExprsV();

            Expr *du = out.Dot(u), *dv = out.Dot(v);
            Expr *r = circle->CircleGetRadiusExpr();
            AddEq(l, du->Square()->Plus(dv->Square())->Sqrt()->Minus(r), 0);
            AddEq(l, (along.Dot(u))->Times(du)->Plus((along.Dot(v))->Times(dv)), 1);
            if(workplane == EntityBase::FREE_IN_3D) {
                ExprVector n = normal->NormalExprsN();
                AddEq(l, out.Dot(n), 2);
                AddEq(l, along.Dot(n), 3);
            }
            return;
        }

        case Type::CUBIC_CUBIC_TANGENT: {
            // The two splines are at the same place, at tA along the first and
            // tB along the second, with their tangents there along each other;
            // each as the segment that its place was in before the solve.
            EntityBase *ca = SK.GetEntity(entityA), *cb = SK.GetEntity(entityB);
            hParam ta = ParamAt(0), tb = ParamAt(1);
            int ka = ca->CubicSegmentAt(ParamValueNow(ta, 0)),
                kb = cb->CubicSegmentAt(ParamValueNow(tb, 0));
            ExprVector pa = ca->CubicAtExprs(Expr::From(ta), ka, 0, workplane),
                       pb = cb->CubicAtExprs(Expr::From(tb), kb, 0, workplane),
                       da = ca->CubicAtExprs(Expr::From(ta), ka, 1, workplane),
                       db = cb->CubicAtExprs(Expr::From(tb), kb, 1, workplane);
            AddEq(l, pa.Minus(pb), 0);
            if(workplane == EntityBase::FREE_IN_3D) {
                AddEq(l, VectorsParallel3d(da, db, ParamAt(2)), 3);
            } else {
                // In the workplane's coordinates, as for two parallel lines.
                AddEq(l, (da.x->Times(db.y))->Minus(da.y->Times(db.x)), 2);
            }
            return;
        }

        case Type::RIGID: {
            // A circle's radius, as it was.
            if(!ptA.v) {
                AddEq(l, SK.GetEntity(entityC)->CircleGetRadiusExpr()->Minus(exA), 0);
                return;
            }
            // The body's frame: from its first point toward its second, as far
            // apart as they were, so that dividing by that is as good as making
            // it of unit length, and leaves the equations simple.
            ExprVector a = SK.GetEntity(ptB)->PointGetExprsInWorkplane(workplane),
                       b = SK.GetEntity(entityA)->PointGetExprsInWorkplane(workplane),
                       p = SK.GetEntity(ptA)->PointGetExprsInWorkplane(workplane),
                       e = b.Minus(a), q = p.Minus(a);
            Expr *span = Expr::From(rigid[RIGID_SPAN]);
            if(ptA == entityA) {
                AddEq(l, e.Magnitude()->Minus(exA), 0);
                return;
            }
            Expr *along = q.Dot(e)->Div(span),
                 *across0 = Expr::From(rigid[RIGID_ACROSS]);
            // The end of an arc too, all of where it is, for which the arc
            // writes nothing of its own: held only the way the arc goes there,
            // with the arc keeping it as far from the centre as its start, it
            // could as well be across the centre, the arc turned inside out.
            if(workplane != EntityBase::FREE_IN_3D) {
                Expr *across = (e.x->Times(q.y))->Minus(e.y->Times(q.x))->Div(span);
                AddEq(l, along->Minus(exA), 0);
                AddEq(l, across->Minus(across0), 1);
                return;
            }
            // In 3d, across toward the third point too, which is as far across
            // as it was, and so out of the plane of the three, the same.
            ExprVector c = SK.GetEntity(entityB)->PointGetExprs(),
                       out = e.Cross(c.Minus(a));
            if(ptA == entityB) {
                AddEq(l, along->Minus(exA), 0);
                AddEq(l, out.Magnitude()->Div(span)->Minus(across0), 1);
                return;
            }
            ExprVector n = out.ScaledBy(Expr::From(
                               1 / (rigid[RIGID_SPAN] * rigid[RIGID_LIFT]))),
                       side = n.Cross(e).ScaledBy(Expr::From(1 / rigid[RIGID_SPAN]));
            AddEq(l, along->Minus(exA), 0);
            AddEq(l, q.Dot(side)->Minus(across0), 1);
            AddEq(l, q.Dot(n)->Minus(Expr::From(rigid[RIGID_OUT])), 2);
            return;
        }

        case Type::COMMENT:
            return;
    }
    ssassert(false, "Unexpected constraint ID");
}

} // namespace SolveSpace
