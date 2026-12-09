//-----------------------------------------------------------------------------
// Uncertainty: how far what's tracked in the active group, and what its
// dimensions measure, may be from where the sketch has them, at the pose the
// group's at, as the ± given to the dimensions it's held by would make it.
//
// It's found as the robot would make the pose: the mechanism held by the axes
// it drives, at what they are now, and by its own geometry, as the pose's own
// solve holds it; and what only aims the pose, as where the tip's to be, or a
// line kept vertical, then only measuring, since the robot meets that by
// driving its axes. Each input is nudged either way and solved for, to find
// how far each output goes for it; and those, by the inputs' spreads, give
// each output's: a point's as an ellipse, a rigid body's as the ways it most
// likely goes, a dimension's as a ±. That's to first order, which for errors
// of a tenth of a degree is as near as thousands of sampled solves come.
// Then everything's put back just as it was, nothing regenerated.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"
#include <Eigen/Dense>

namespace SolveSpace {

// A dimension the mechanism can be held by, or that only measures: not one
// that follows a joint angle, which goes as that does, nor what a rigid body
// holds, which keeps its shape whatever, nor a clearance, which has nothing
// to hold.
bool ConstraintBase::CanHaveUncertainty() const {
    return CanBeLimited() && type != Type::CLEARANCE && !JointLeader() && !heldByRigid;
}

// An axis the robot drives: as chosen; or by default, a joint angle that's
// neither a reference, as a passive joint's is, nor follows another.
bool ConstraintBase::IsActuated() const {
    if(uncActuated == UNC_ACTUATED_YES) return true;
    if(uncActuated == UNC_ACTUATED_NO) return false;
    return IsJointAngle() && !reference && !JointLeader();
}

// One standard deviation of it, of both its parts together: each ± as three,
// or, spread evenly, as the root of three.
double ConstraintBase::UncertaintySigma() const {
    double k = uncUniform ? sqrt(3.0) : 3.0;
    return sqrt(uncRepeat * uncRepeat + uncFixed * uncFixed) / k;
}

std::string SolveSpaceUI::UncertaintyValueString(const Constraint &c, double v) {
    if(c.ValueIsDistance()) return ssprintf("%.4g %s", v / MmPerUnit(), UnitName());
    if(c.type == Constraint::Type::ANGLE) return ssprintf("%.4g°", v);
    return ssprintf("%.4g", v);
}

// Of a normal spread of one, two or three dimensions, how far out holds 50,
// 90 or 99% of it, in standard deviations: along a line, the two-sided
// normal's; in a plane or in space, chi's.
double SolveSpaceUI::UncertaintyRadius(int axes, int level) {
    static const double RADIUS[3][3] = { { 0.674, 1.645, 2.576 },
                                         { 1.177, 2.146, 3.035 },
                                         { 1.538, 2.500, 3.368 } };
    return RADIUS[std::max(1, std::min(3, axes)) - 1][std::max(0, std::min(2, level))];
}

namespace {

uint64_t Mix(uint64_t h, uint64_t v) {
    return h ^ (v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2));
}
uint64_t MixValue(uint64_t h, double d) {
    uint64_t v;
    memcpy(&v, &d, sizeof(v));
    return Mix(h, v);
}

// Of the poses it's taught at, the same at each; what's at those it isn't
// taught at is only what was there.
bool SameAtEveryPose(const Constraint &c, const Group *g) {
    int first = -1;
    for(int i = 0; i < g->PoseCount(); i++) {
        if(!(c.poseTaught & (1 << i))) continue;
        if(first < 0) {
            first = i;
        } else if(fabs(c.poseValue[i] - c.poseValue[first]) > 1e-9 * (1 + fabs(c.poseValue[first]))) {
            return false;
        }
    }
    return true;
}

// What it measures: of a joint angle, as it's solved for, or else from the
// geometry, counting its turns from the value it has.
double Measured(const Constraint &c) {
    if(c.IsJointAngle()) {
        if(c.JointAngleHasParam() && c.valP.v) {
            if(Param *p = SK.param.FindByIdNoOops(c.valP)) return p->val;
        }
        double m = c.JointAngleMeasured();
        return m + 360 * round((c.valA - m) / 360);
    }
    return c.MeasuredValue();
}

// The group as the robot holds it at the pose, and all it was before, to be
// put back.
struct Held {
    hGroup                      hg;
    std::vector<double>         params;
    std::vector<Constraint>     constraints;
    int                         poseMode;
    SolveResult                 how;
    int                         dof;
    bool                        timeout, dofCheckOk;
    int                         findToFixTimeout;
    std::vector<hConstraint>    remove;
    std::vector<hConstraint>    held, measuring;
    std::vector<hParam>         added;
};

void Restore(const Held &h) {
    for(hParam hp : h.added) SK.param.RemoveById(hp);
    size_t i = 0;
    for(Param &p : SK.param) {
        if(i < h.params.size()) p.val = h.params[i];
        i++;
    }
    for(const Constraint &c : h.constraints) {
        if(Constraint *now = SK.constraint.FindByIdNoOops(c.h)) *now = c;
    }
    Group *g = SK.GetGroup(h.hg);
    g->poseMode = h.poseMode;
    g->solved.how = h.how;
    g->solved.dof = h.dof;
    g->solved.timeout = h.timeout;
    g->solved.findToFixTimeout = h.findToFixTimeout;
    g->dofCheckOk = h.dofCheckOk;
    g->solved.remove.Clear();
    for(hConstraint hc : h.remove) g->solved.remove.Add(&hc);
    // What the last solve wrote, to solve again from, is of the group as held.
    SS.sys.canSolveAgain = false;
}

// Held, or why it can't be: what's left free, or what's held twice over, by
// name.
bool Hold(hGroup hg, Held *h, std::string *why) {
    auto &u = SS.uncertainty;
    Group *g = SK.GetGroup(hg);
    h->hg = hg;
    for(const Param &p : SK.param) h->params.push_back(p.val);
    h->how = g->solved.how;
    h->dof = g->solved.dof;
    h->timeout = g->solved.timeout;
    h->findToFixTimeout = g->solved.findToFixTimeout;
    h->dofCheckOk = g->dofCheckOk;
    for(hConstraint hc : g->solved.remove) h->remove.push_back(hc);
    h->poseMode = g->poseMode;

    struct Was {
        hConstraint h;
        double      value;
        bool        hold;
    };
    std::vector<Was> was;
    // What drives the move, the same at every pose, that may only aim it:
    // first what's a reference in the sketch, as a tip's position is; then
    // what isn't, as a link's length chosen to drive might be.
    std::set<uint32_t> drivers, aims;
    uint64_t states = hg.v;
    for(Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        h->constraints.push_back(c);
        // Not at a limit, as the solve held what's there, but as it is.
        c.limitHeld = 0;
        if(!c.HasLabel() || c.type == Constraint::Type::COMMENT) continue;
        // What the pose's own solve holds it by, that's the same at every
        // pose, as a link's length is; and the axes, whatever does. And what
        // drives the move, which may aim it, the same at every pose though
        // it is, as a tip's height along a level line.
        // Out of pose mode, all that holds it, as it's just a sketch.
        bool acting = !c.ActsAsReference();
        bool same = !g->PoseModeActive() || SameAtEveryPose(c, g);
        bool hold = c.IsActuated() || (acting && same);
        if(hold && !c.IsActuated() && c.IsPoseDriver()) (c.reference ? aims : drivers).insert(c.h.v);
        states = Mix(Mix(states, c.h.v), (uint64_t)hold * 2 + (uint64_t)acting);
        was.push_back({ c.h, Measured(c), hold });
    }
    g->poseMode = 0;
    for(const Was &w : was) {
        Constraint *c = SK.GetConstraint(w.h);
        c->reference = !w.hold;
        if(w.hold) {
            c->valA = w.value;
            h->held.push_back(w.h);
            // A joint angle that only measured, as a passive joint's does,
            // has no angle of its own to be solved for; held, it's given
            // one, at what it is, till it's put back.
            if(c->IsJointAngle() && !SK.param.FindByIdNoOops(c->h.param(0))) {
                Param p = {};
                p.h = c->h.param(0);
                p.val = w.value;
                SK.param.Add(&p);
                c = SK.GetConstraint(w.h);
                c->valP = p.h;
                h->added.push_back(p.h);
            }
        } else {
            h->measuring.push_back(w.h);
        }
    }
    auto release = [&](hConstraint hc) {
        Constraint *c = SK.constraint.FindByIdNoOops(hc);
        if(!c || c->group != hg || c->reference) return false;
        c->reference = true;
        return true;
    };
    // Solved as allowed to be held twice over: so quickly, where to say by
    // what, the solver tries it without each of its constraints in turn.
    // And its degrees of freedom counted, as what's held is to leave none.
    bool allowWas = g->allowRedundant, suppressWas = g->suppressDofCalculation;
    g->allowRedundant = true;
    g->suppressDofCalculation = false;
    auto solve = [&]() {
        SS.SolveGroupFreely(hg, /*andFindFree=*/false);
        g = SK.GetGroup(hg);
    };
    auto twiceOver = [&]() {
        return g->solved.how == SolveResult::REDUNDANT_OKAY ||
               g->solved.how == SolveResult::REDUNDANT_DIDNT_CONVERGE;
    };
    std::vector<double> start;
    for(const Param &p : SK.param) start.push_back(p.val);
    auto putBack = [&](const std::vector<double> &at) {
        size_t i = 0;
        for(Param &p : SK.param) p.val = at[i++];
    };
    // What only aims the pose without being a dimension, as a line kept
    // vertical, which the axes held then hold too: released, as the robot
    // meets it by driving them. Kept for each way the dimensions hold, as at
    // each pose; and if that doesn't hold it, as when what it was found for
    // was another sketch, found again.
    static std::map<uint64_t, std::vector<hConstraint>> releasedFor;
    std::vector<hConstraint> released;
    auto kept = releasedFor.find(states);
    if(kept != releasedFor.end()) {
        for(hConstraint hc : kept->second) {
            if(release(hc)) released.push_back(hc);
        }
    }
    solve();
    if(!released.empty() && !(g->solved.how == SolveResult::OKAY && g->solved.dof == 0)) {
        for(hConstraint hc : released) SK.GetConstraint(hc)->reference = false;
        released.clear();
        putBack(start);
        solve();
    }
    // Of what's held twice over, which is what aims: each tried in turn, a
    // line's way, as vertical or parallel, before anything else, and never
    // what joins one part to another, kept released only if it then leaves
    // nothing free, as only what's held twice over can.
    auto aimsAWay = [](const Constraint &c) {
        switch(c.type) {
            case Constraint::Type::HORIZONTAL:
            case Constraint::Type::VERTICAL:
            case Constraint::Type::PARALLEL:
            case Constraint::Type::PERPENDICULAR:
            case Constraint::Type::SAME_ORIENTATION:
            case Constraint::Type::EQUAL_ANGLE:
                return true;
            default:
                return false;
        }
    };
    auto joins = [](const Constraint &c) {
        return c.type == Constraint::Type::POINTS_COINCIDENT ||
               c.type == Constraint::Type::WHERE_DRAGGED || c.type == Constraint::Type::RIGID;
    };
    // A line's way first; then what else isn't a dimension; then what drives
    // the move without being an axis; never what joins.
    auto rank = [&](const Constraint &c) {
        if(c.reference) return -1;
        if(!c.HasLabel()) return joins(c) ? -1 : (aimsAWay(c) ? 0 : 1);
        return aims.count(c.h.v) ? 2 : drivers.count(c.h.v) ? 3 : -1;
    };
    // Each try one solve, after which, if it's not kept, everything's put
    // back as it was; but only so many.
    int triesLeft = 64;
    for(int round = 0; round < 8 && twiceOver() && triesLeft > 0; round++) {
        std::vector<hConstraint> tries;
        for(int r = 0; r <= 3; r++) {
            for(const Constraint &c : SK.constraint) {
                if(c.group == hg && rank(c) == r) tries.push_back(c.h);
            }
        }
        std::vector<double> at;
        for(const Param &p : SK.param) at.push_back(p.val);
        SolveResult how = g->solved.how;
        int dof = g->solved.dof;
        bool better = false;
        for(hConstraint hc : tries) {
            if(triesLeft-- <= 0) break;
            if(!release(hc)) continue;
            solve();
            if(g->solved.dof == 0 && (g->solved.how == SolveResult::OKAY || twiceOver())) {
                released.push_back(hc);
                better = true;
                break;
            }
            SK.GetConstraint(hc)->reference = false;
            putBack(at);
            g->solved.how = how;
            g->solved.dof = dof;
        }
        if(!better) break;
    }
    g->allowRedundant = allowWas;
    // Still held twice over: solved to say by what.
    if(twiceOver()) {
        g->allowRedundant = false;
        solve();
        g->allowRedundant = allowWas;
    }
    g->suppressDofCalculation = suppressWas;
    if(releasedFor.size() >= 64) releasedFor.clear();
    releasedFor[states] = released;
    u.released = released;
    // And so what's held, and what measures, as it's come out.
    h->held.clear();
    h->measuring.clear();
    for(const Was &w : was) {
        (SK.GetConstraint(w.h)->reference ? h->measuring : h->held).push_back(w.h);
    }

    g = SK.GetGroup(hg);
    if(g->solved.how == SolveResult::OKAY && g->solved.dof == 0) return true;
    if(g->solved.how == SolveResult::OKAY) {
        *why = ssprintf(_("Held by the axes it drives and by its own geometry, the mechanism "
                          "still has %d degree%s of freedom: is one of the axes it drives, as "
                          "a track, not marked as one, on its dimension's page?"),
                        g->solved.dof, g->solved.dof == 1 ? "" : "s");
    } else if(g->solved.how == SolveResult::REDUNDANT_OKAY ||
              g->solved.how == SolveResult::REDUNDANT_DIDNT_CONVERGE) {
        std::string names;
        for(hConstraint hc : g->solved.remove) {
            Constraint *c = SK.constraint.FindByIdNoOops(hc);
            if(!c) continue;
            if(!names.empty()) names += ", ";
            names += c->DescriptionString();
            if(!c->alias.empty()) names += " " + c->alias;
        }
        *why = ssprintf(_("Held by the axes it drives and by its own geometry, the mechanism "
                          "is held twice over, by %s: is one of them an axis it doesn't "
                          "drive, marked as one?"),
                        names.c_str());
    } else {
        *why = _("Held by the axes it drives, at what they are now, and by its own geometry, "
                 "the mechanism can't be solved.");
    }
    return false;
}

// Of each column, its share of all the rows' spread together.
std::vector<SolveSpaceUI::UncertaintyShare> Shares(const Eigen::MatrixXd &A,
                                                  const std::vector<hConstraint> &inputs) {
    std::vector<SolveSpaceUI::UncertaintyShare> shares;
    double total = A.squaredNorm();
    if(total <= 0) return shares;
    for(int k = 0; k < (int)A.cols(); k++) {
        double s = A.col(k).squaredNorm() / total;
        if(s > 1e-4) shares.push_back({ inputs[k], s });
    }
    std::sort(shares.begin(), shares.end(),
              [](const SolveSpaceUI::UncertaintyShare &a, const SolveSpaceUI::UncertaintyShare &b) {
                  return a.share > b.share;
              });
    return shares;
}

}

// All that it's found from: where everything is, by every parameter, of
// this group or any other, which is far fewer than the entities they place;
// what it's at; each of its dimensions' values, states and ±; and what's
// tracked.
uint64_t SolveSpaceUI::UncertaintyKey(hGroup hg) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return 0;
    uint64_t h = Mix(hg.v, (uint64_t)g->poseMode);
    h = MixValue(h, g->poseS);
    h = Mix(h, (uint64_t)g->activeMotionSet);
    for(hEntity he : g->uncTracked) h = Mix(h, he.v);
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        h = Mix(h, c.h.v);
        h = MixValue(h, round(c.valA * 1e7));
        h = Mix(h, (uint64_t)c.reference + 2 * (uint64_t)c.heldByRigid + 4 * (uint64_t)c.limits +
                       16 * (uint64_t)c.jointPaused);
        h = MixValue(MixValue(h, c.limitMin), c.limitMax);
        h = Mix(h, c.jointLeader.v);
        h = MixValue(h, c.uncRepeat);
        h = MixValue(h, c.uncFixed);
        h = Mix(h, (uint64_t)(c.uncUniform * 4 + c.uncActuated));
        h = Mix(h, (uint64_t)c.poseFree * 65536 + (uint64_t)c.poseHeld);
        h = Mix(h, (uint64_t)c.poseTaught);
    }
    // To a ten millionth, so that a pose come back to is the same, though
    // solved from elsewhere it's only as near as the solver gets it.
    for(const Param &p : SK.param) h = MixValue(Mix(h, p.h.v), round(p.val * 1e7));
    return h;
}

bool SolveSpaceUI::FindUncertainty(hGroup hg) {
    auto &u = uncertainty;
    int64_t started = GetMilliseconds();
    u.group = hg;
    u.valid = false;
    u.why.clear();
    u.points.clear();
    u.bodies.clear();
    u.dims.clear();
    u.inputs.clear();
    u.aiming.clear();
    u.key = UncertaintyKey(hg);
    u.keyNow = u.key;
    u.keyGroup = hg;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    if(!g->IsSolvedOkay()) {
        u.why = _("The group isn't solved as it is, so its uncertainty can't be found.");
        return false;
    }
    // Finding it, till it's found, whichever way this returns.
    struct Finding {
        bool was;
        Finding() : was(SS.uncertainty.finding) { SS.uncertainty.finding = true; }
        ~Finding() { SS.uncertainty.finding = was; }
    } finding;

    // What's tracked: a rigid body, by any of its points, lines or curves;
    // or else the points.
    std::vector<RigidBody> bodies = RigidBodiesOf(hg);
    auto bodyOf = [&](hEntity hp) {
        for(size_t b = 0; b < bodies.size(); b++) {
            const auto &pts = bodies[b].points;
            if(std::find(pts.begin(), pts.end(), hp) != pts.end()) return (int)b;
        }
        return -1;
    };
    std::vector<hEntity> points;
    std::vector<std::pair<int, hEntity>> tracked;
    for(hEntity he : g->uncTracked) {
        Entity *e = SK.entity.FindByIdNoOops(he);
        if(!e || e->group != hg) continue;
        std::vector<hEntity> of;
        if(e->IsPoint()) {
            of.push_back(he);
        } else {
            for(int k = 0; k < ConstraintBase::CurvePoints(e); k++) of.push_back(e->point[k]);
        }
        int b = -1;
        for(hEntity hp : of) {
            if((b = bodyOf(hp)) >= 0) break;
        }
        if(b >= 0) {
            bool already = false;
            for(const auto &t : tracked) already = already || t.first == b;
            if(!already) tracked.push_back({ b, he });
            continue;
        }
        for(hEntity hp : of) {
            if(std::find(points.begin(), points.end(), hp) == points.end()) points.push_back(hp);
        }
    }

    Held held;
    if(!Hold(hg, &held, &u.why)) {
        Restore(held);
        return false;
    }
    // The inputs: what holds it that has a ±. And those with one that only
    // aim the pose, as where the tip's to be, which the robot meets, and so
    // aren't.
    std::vector<double> sigma;
    for(hConstraint hc : held.held) {
        Constraint *c = SK.GetConstraint(hc);
        if(!c->HasUncertainty() || !c->CanHaveUncertainty()) continue;
        u.inputs.push_back(hc);
        sigma.push_back(c->UncertaintySigma());
    }
    std::vector<hConstraint> measured;
    for(hConstraint hc : held.measuring) {
        Constraint *c = SK.GetConstraint(hc);
        // Not what a rigid body holds, which it keeps as it is.
        if(!c->HasLabel() || c->heldByRigid) continue;
        if(c->HasUncertainty()) u.aiming.push_back(hc);
        measured.push_back(hc);
    }
    if(u.inputs.empty()) {
        Restore(held);
        u.why = _("None of the dimensions that hold the mechanism has a ± yet: give them one "
                  "on their pages, or in the list of inputs here.");
        return false;
    }

    // Each output, in order: each point's three coordinates, each body's
    // points' in turn, and each dimension that only measures.
    std::vector<std::vector<hEntity>> bodyPoints;
    for(const auto &t : tracked) bodyPoints.push_back(bodies[t.first].points);
    auto outputs = [&]() {
        std::vector<double> o;
        for(hEntity hp : points) {
            Vector p = SK.GetEntity(hp)->PointGetNum();
            o.insert(o.end(), { p.x, p.y, p.z });
        }
        for(const auto &bp : bodyPoints) {
            for(hEntity hp : bp) {
                Vector p = SK.GetEntity(hp)->PointGetNum();
                o.insert(o.end(), { p.x, p.y, p.z });
            }
        }
        for(hConstraint hc : measured) o.push_back(Measured(*SK.GetConstraint(hc)));
        return o;
    };
    std::vector<double> nominal = outputs();
    const int rows = (int)nominal.size(), cols = (int)u.inputs.size();
    Eigen::MatrixXd A(rows, cols);
    for(int k = 0; k < cols; k++) {
        hConstraint hc = u.inputs[k];
        double v = SK.GetConstraint(hc)->valA, step = 1e-4;
        std::vector<double> at[2];
        for(int side = 0; side < 2; side++) {
            Constraint *c = SK.GetConstraint(hc);
            c->valA = v + (side ? -step : step);
            // And a joint angle's own angle with it, which holds the joint
            // whether it's solved for or, given it as it's held, not.
            if(c->IsJointAngle() && c->valP.v) {
                if(Param *p = SK.param.FindByIdNoOops(c->valP)) p->val = c->valA;
            }
            SolveGroupFreely(hg, false);
            if(!SK.GetGroup(hg)->IsSolvedOkay()) {
                Constraint *c = SK.GetConstraint(hc);
                u.why = ssprintf(_("Nudged, %s can't be solved for: the mechanism may be "
                                   "at a singular position there."),
                                 c->DescriptionString().c_str());
                Restore(held);
                return false;
            }
            at[side] = outputs();
        }
        Constraint *c = SK.GetConstraint(hc);
        c->valA = v;
        if(c->IsJointAngle() && c->valP.v) {
            if(Param *p = SK.param.FindByIdNoOops(c->valP)) p->val = v;
        }
        // Each column scaled by its input's standard deviation, so that
        // the outputs' spreads are of its rows together.
        for(int r = 0; r < rows; r++) A(r, k) = (at[0][r] - at[1][r]) / (2 * step) * sigma[k];
    }
    Restore(held);

    int row = 0;
    for(hEntity hp : points) {
        Eigen::MatrixXd Ar = A.middleRows(row, 3);
        row += 3;
        UncertaintyPoint p = {};
        p.point = hp;
        p.at = SK.GetEntity(hp)->PointGetNum();
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(Ar * Ar.transpose());
        double biggest = std::max(0.0, es.eigenvalues()(2));
        for(int i = 2; i >= 0; i--) {
            double l = es.eigenvalues()(i);
            if(l <= 1e-12 * biggest || l <= 0) continue;
            Eigen::Vector3d v = es.eigenvectors().col(i) * sqrt(l);
            p.axis[p.axes++] = Vector::From(v(0), v(1), v(2));
        }
        p.shares = Shares(Ar, u.inputs);
        u.points.push_back(p);
    }
    for(size_t t = 0; t < tracked.size(); t++) {
        const RigidBody &rb = bodies[tracked[t].first];
        const auto &bp = bodyPoints[t];
        int m = (int)bp.size();
        Eigen::MatrixXd Ab = A.middleRows(row, 3 * m);
        row += 3 * m;
        UncertaintyBody b = {};
        b.tracked = tracked[t].second;
        b.rigid = rb.constraints.empty() ? hConstraint{} : rb.constraints[0];
        std::vector<Vector> at;
        Vector about = Vector::From(0, 0, 0);
        for(hEntity hp : bp) {
            at.push_back(SK.GetEntity(hp)->PointGetNum());
            about = about.Plus(at.back());
        }
        if(m > 0) about = about.ScaledBy(1.0 / m);
        b.about = about;
        // The ways it most likely goes, each one rigid, as the body is: each
        // fitted as a shift and a turn about the middle of its points.
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(Ab, Eigen::ComputeThinU);
        const auto &s = svd.singularValues();
        for(int i = 0; i < (int)s.size() && i < 6; i++) {
            if(s(i) <= 1e-6 * s(0) || s(i) <= 0) break;
            Eigen::VectorXd d = svd.matrixU().col(i) * s(i);
            Eigen::MatrixXd M(3 * m, 6);
            for(int j = 0; j < m; j++) {
                Vector r = at[j].Minus(about);
                M.block<3, 6>(3 * j, 0) << 1, 0, 0, 0, r.z, -r.y,
                                           0, 1, 0, -r.z, 0, r.x,
                                           0, 0, 1, r.y, -r.x, 0;
            }
            Eigen::VectorXd tw = M.colPivHouseholderQr().solve(d);
            b.modes.push_back({ Vector::From(tw(0), tw(1), tw(2)),
                                Vector::From(tw(3), tw(4), tw(5)) });
        }
        // How far out its furthest going point goes, at 99%.
        b.reach99 = 0;
        for(int j = 0; j < m; j++) {
            Eigen::MatrixXd Aj = Ab.middleRows(3 * j, 3);
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(Aj * Aj.transpose());
            double biggest = std::max(0.0, es.eigenvalues()(2));
            int axes = 0;
            for(int i = 0; i < 3; i++) axes += (es.eigenvalues()(i) > 1e-12 * biggest);
            if(axes > 0) b.reach99 = std::max(b.reach99, UncertaintyRadius(axes, 2) * sqrt(biggest));
        }
        // Its outline, as it is.
        for(hEntity he : RigidBodyEntities(b.rigid)) {
            Entity *e = SK.entity.FindByIdNoOops(he);
            if(!e || e->IsPoint()) continue;
            SBezierList sbl = {};
            e->GenerateBezierCurves(&sbl);
            for(int i = 0; i < sbl.l.n; i++) {
                List<Vector> lv = {};
                sbl.l[i].MakePwlInto(&lv);
                for(int j = 1; j < lv.n; j++) b.edges.push_back({ lv[j - 1], lv[j] });
                lv.Clear();
            }
            sbl.Clear();
        }
        b.shares = Shares(Ab, u.inputs);
        u.bodies.push_back(b);
    }
    // What's left of a spread a millionth of the largest, or less, is only
    // how nearly the nudged solves were found.
    double largest = 0;
    for(int r = 0; r < rows; r++) largest = std::max(largest, A.row(r).norm());
    for(size_t i = 0; i < measured.size(); i++) {
        Eigen::MatrixXd Ar = A.middleRows(row++, 1);
        UncertaintyDim d = {};
        d.dim = measured[i];
        d.value = nominal[row - 1];
        d.sigma = Ar.norm();
        if(d.sigma <= 1e-6 * largest) d.sigma = 0;
        d.shares = Shares(Ar, u.inputs);
        u.dims.push_back(d);
    }
    u.valid = true;
    u.ms = (double)(GetMilliseconds() - started);
    return true;
}

// Found for the active group whenever anything's tracked in it, and shown;
// or its uncertainty is shown in the motion window.
bool SolveSpaceUI::UncertaintyWanted(hGroup hg) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    return (!g->uncTracked.empty() && !uncertainty.hidden) ||
           (GW.showMotionWindow && MW.tab == MotionWindow::TAB_UNCERTAINTY);
}

// Whether what was found is of the group as it is now, to be shown.
// By what it was found from, against what that is now, as last found: after
// each change, so that each time the sketch is drawn doesn't find it again.
bool SolveSpaceUI::UncertaintyShown() {
    const auto &u = uncertainty;
    return u.valid && !u.hidden && !u.finding && u.group == GW.activeGroup &&
           u.keyGroup == u.group && u.key == u.keyNow;
}

namespace {

// What's been found, kept by all it was found from, to be shown again at once
// on coming back to it, as to a pose stepped away from and back to.
struct Kept {
    hGroup                                      group;
    uint64_t                                    key;
    bool                                        valid;
    std::string                                 why;
    double                                      ms;
    std::vector<SolveSpaceUI::UncertaintyPoint> points;
    std::vector<SolveSpaceUI::UncertaintyBody>  bodies;
    std::vector<SolveSpaceUI::UncertaintyDim>   dims;
    std::vector<hConstraint>                    inputs, aiming, released;
};
std::vector<Kept> kept;

// Shown as kept, if it's been found as it is now.
bool ShowKept(hGroup hg, uint64_t key) {
    auto it = std::find_if(kept.begin(), kept.end(),
                           [&](const Kept &k) { return k.group == hg && k.key == key; });
    if(it == kept.end()) return false;
    auto &u = SS.uncertainty;
    u.group = hg;
    u.key = u.keyNow = key;
    u.keyGroup = hg;
    u.valid = it->valid;
    u.why = it->why;
    u.ms = it->ms;
    u.points = it->points;
    u.bodies = it->bodies;
    u.dims = it->dims;
    u.inputs = it->inputs;
    u.aiming = it->aiming;
    u.released = it->released;
    SS.GW.Invalidate();
    SS.ScheduleShowMW();
    return true;
}

}

// Found again soon, once nothing's moving: after a little, so that a step,
// or a value typed, isn't held up by it. Or if it's been found as it is now,
// shown so at once.
void SolveSpaceUI::ScheduleUncertainty() {
    auto &u = uncertainty;
    if(u.finding) return;
    hGroup hg = GW.activeGroup;
    bool wanted = UncertaintyWanted(hg);
    if(wanted || u.valid) {
        u.keyNow = UncertaintyKey(hg);
        u.keyGroup = hg;
    }
    if(!wanted) return;
    if(u.group == hg && u.key == u.keyNow && (u.valid || !u.why.empty())) return;
    bool moving = Dragging() || posePlay.playing || poseWalk.inProgress;
    if(!moving && ShowKept(hg, u.keyNow)) return;
    if(!u.timer) {
        u.timer = Platform::CreateTimer();
        u.timer->onTimeout = [this] { UpdateUncertainty(); };
    }
    u.timer->RunAfter(250);
}

void SolveSpaceUI::UpdateUncertainty() {
    auto &u = uncertainty;
    if(u.finding) return;
    hGroup hg = GW.activeGroup;
    if(!UncertaintyWanted(hg)) return;
    if(Dragging() || posePlay.playing || poseWalk.inProgress) {
        if(u.timer) u.timer->RunAfter(250);
        return;
    }
    uint64_t key = UncertaintyKey(hg);
    if(u.group == hg && u.key == key && (u.valid || !u.why.empty())) return;
    if(ShowKept(hg, key)) return;
    FindUncertainty(hg);
    if(kept.size() >= 16) kept.erase(kept.begin());
    kept.push_back({ hg, u.key, u.valid, u.why, u.ms, u.points, u.bodies, u.dims,
                     u.inputs, u.aiming, u.released });
    GW.Invalidate();
    ScheduleShowMW();
}

bool SolveSpaceUI::SetConstraintUncertainty(hConstraint hc, bool fixed, const std::string &typed) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanHaveUncertainty()) return false;
    double value = 0;
    if(typed.find_first_not_of(" \t") != std::string::npos) {
        std::string s = typed;
        size_t pm = s.find("±");
        if(pm != std::string::npos) s.erase(pm, strlen("±"));
        Expr *e = Expr::From(s, /*popUpError=*/true);
        if(!e) return false;
        value = c->ValueIsDistance() ? ExprToMm(e) : e->Eval();
        if(!std::isfinite(value) || value < 0) {
            Error(_("How far %s may be from its value is a ±, so it can't be negative."),
                  c->DescriptionString().c_str());
            return false;
        }
    }
    double was = fixed ? c->uncFixed : c->uncRepeat;
    if(EXACT(was == value)) return true;
    UndoRemember();
    c = SK.GetConstraint(hc);
    (fixed ? c->uncFixed : c->uncRepeat) = value;
    ScheduleUncertainty();
    ScheduleShowTW();
    ScheduleShowMW();
    GW.Invalidate();
    return true;
}

void SolveSpaceUI::ToggleConstraintUncUniform(hConstraint hc) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return;
    UndoRemember();
    c = SK.GetConstraint(hc);
    c->uncUniform = !c->uncUniform;
    ScheduleUncertainty();
    ScheduleShowTW();
    ScheduleShowMW();
    GW.Invalidate();
}

// The other way from what it is: chosen so, unless that's what it would be
// anyway, by default.
void SolveSpaceUI::ToggleConstraintActuated(hConstraint hc) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return;
    UndoRemember();
    c = SK.GetConstraint(hc);
    bool now = c->IsActuated();
    c->uncActuated = Constraint::UNC_ACTUATED_DEFAULT;
    if(c->IsActuated() == now) {
        c->uncActuated = now ? Constraint::UNC_ACTUATED_NO : Constraint::UNC_ACTUATED_YES;
    }
    ScheduleUncertainty();
    ScheduleShowTW();
    ScheduleShowMW();
    GW.Invalidate();
}

// What's selected of the active group, tracked: each point, line or curve,
// or a rigid body by any of those; or, if all of it is already, untracked.
bool SolveSpaceUI::TrackSelectedUncertainty() {
    GW.GroupSelection();
    std::vector<hEntity> selected = GW.gs.point;
    selected.insert(selected.end(), GW.gs.entity.begin(), GW.gs.entity.end());
    if(!Act::TrackUncertainty(GW.activeGroup, selected)) return false;
    GW.ClearSelection();
    return true;
}

// Those of the group given tracked, as above; or if all of them are, those
// untracked.
bool Act::TrackUncertainty(hGroup hg, const std::vector<hEntity> &entities) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    std::vector<hEntity> picked;
    for(hEntity he : entities) {
        Entity *e = SK.entity.FindByIdNoOops(he);
        if(!e || e->group != g->h) continue;
        if(!e->IsPoint() && ConstraintBase::CurvePoints(e) < 1) continue;
        // Each once, however often it's given.
        if(std::find(picked.begin(), picked.end(), he) != picked.end()) continue;
        picked.push_back(he);
    }
    if(picked.empty()) {
        Error(_("Select points, lines or curves of the active group to track for their "
                "uncertainty: a point's shown as an ellipse, a rigid body's as where it "
                "may be."));
        return false;
    }
    bool all = true;
    for(hEntity he : picked) {
        all = all && std::find(g->uncTracked.begin(), g->uncTracked.end(), he) !=
                         g->uncTracked.end();
    }
    SS.UndoRemember();
    g = SK.GetGroup(hg);
    for(hEntity he : picked) {
        auto it = std::find(g->uncTracked.begin(), g->uncTracked.end(), he);
        if(all) {
            if(it != g->uncTracked.end()) g->uncTracked.erase(it);
        } else if(it == g->uncTracked.end()) {
            g->uncTracked.push_back(he);
        }
    }
    SS.ScheduleUncertainty();
    SS.ScheduleShowMW();
    SS.GW.Invalidate();
    return true;
}

void SolveSpaceUI::UntrackUncertainty(hGroup hg, size_t index) {
    Act::UntrackUncertainty(hg, index);
}

// What's tracked, by its place in the list, from 0, untracked.
bool Act::UntrackUncertainty(hGroup hg, size_t index) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || index >= g->uncTracked.size()) return false;
    SS.UndoRemember();
    g = SK.GetGroup(hg);
    g->uncTracked.erase(g->uncTracked.begin() + index);
    SS.ScheduleUncertainty();
    SS.ScheduleShowMW();
    SS.GW.Invalidate();
    return true;
}

// Whether a dimension's ± is spread evenly, or as a normal distribution,
// three standard deviations wide.
bool Act::SetUncertaintySpread(hConstraint hc, bool evenly) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanHaveUncertainty()) return false;
    if((c->uncUniform != 0) != evenly) SS.ToggleConstraintUncUniform(hc);
    return true;
}

} // namespace SolveSpace
