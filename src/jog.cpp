//-----------------------------------------------------------------------------
// A dimension that only measures at a pose, or is held there, given a value by
// typing it or stepping it: what drives the pose is changed, as little as it
// can be, so that the dimension measures that; or if it can't, as nearly as it
// can. Each change is counted in steps of the spinners, so that degrees and
// millimetres count alike, and what's locked against a drag stays as it is,
// whether it drives or only measures. It's found a little at a time, each
// solve starting from the last, so that no elbow flips to its other branch on
// the way.
//-----------------------------------------------------------------------------
#include <Eigen/Dense>
#include "solvespace.h"

namespace SolveSpace {

namespace {

// How far one step of its spinners takes it.
double StepOf(const Constraint &c) {
    switch(c.type) {
        case Constraint::Type::ANGLE:
            return SS.nudgeAngle;
        case Constraint::Type::LENGTH_RATIO:
        case Constraint::Type::ARC_ARC_LEN_RATIO:
        case Constraint::Type::ARC_LINE_LEN_RATIO:
            return 0.01;
        default:
            return SS.nudgeLength;
    }
}

// Whether it drives the pose, and may be changed for another.
bool Yields(const Constraint &c, hGroup hg, hConstraint other) {
    return c.group == hg && c.h.v != other.v && c.HasLabel() &&
           c.type != Constraint::Type::COMMENT && !c.poseLocked && !c.designVar &&
           c.IsPoseEditable() && !c.ActsAsReference() && !c.JointLeader() &&
           !c.FollowsCurve() && !c.heldByRigid;
}

// The most each step changes any driver by, in steps of its spinners: as far
// as a joint angle turns in one step of a move, at most.
const double MOST_STEP = 10;

// What's to be met: what measure says, at want, counted in steps of unit,
// and weighed as weight says against the rest.
struct Aim {
    std::function<double()> measure;
    double                  want, unit, weight;
};

// What may change, but other, at its value, and counted by its steps.
void DriversOf(hGroup hg, hConstraint other, std::vector<hConstraint> *drivers,
               std::vector<double> *x, std::vector<double> *unit) {
    for(const Constraint &d : SK.constraint) {
        if(!Yields(d, hg, other)) continue;
        drivers->push_back(d.h);
        x->push_back(d.valA);
        unit->push_back(StepOf(d));
    }
}

std::function<double()> ValueOf(hConstraint h) {
    return [h]() { return SK.GetConstraint(h)->MeasuredValue(); };
}

// What measures but is locked, but other.
std::vector<hConstraint> LockedOf(hGroup hg, hConstraint other) {
    std::vector<hConstraint> locked;
    for(const Constraint &d : SK.constraint) {
        if(d.group != hg || d.h.v == other.v || !d.poseLocked || !d.HasLabel() ||
           d.type == Constraint::Type::COMMENT || !d.ActsAsReference()) continue;
        locked.push_back(d.h);
    }
    return locked;
}

// What measures but is locked, as it is, but other.
void AddLockedAims(hGroup hg, hConstraint other, std::vector<Aim> *aims) {
    for(hConstraint h : LockedOf(hg, other)) {
        const Constraint &d = *SK.GetConstraint(h);
        aims->push_back({ ValueOf(h), d.MeasuredValue(), StepOf(d), 1000 });
    }
}

// Of those, what isn't as it was, by name and as it is now: to be said, off
// by as much as a pin is said to be, not by what can't be seen, which a
// locked value weighed against what can't be met moves by; or, for whether
// a jog is needed, at all.
std::string LockedOff(const std::vector<hConstraint> &locked, const std::vector<double> &was,
                      bool said = true) {
    std::string off;
    for(size_t i = 0; i < locked.size(); i++) {
        const Constraint *d = SK.GetConstraint(locked[i]);
        double now = d->MeasuredValue();
        double within = said ? 1e-3 : 1e-7 * std::max(1.0, fabs(was[i]));
        if(fabs(now - was[i]) <= within) continue;
        std::string is;
        if(d->type == Constraint::Type::ANGLE) {
            is = SS.DegreeToString(now) + "°";
        } else if(d->ValueIsDistance()) {
            is = SS.MmToString(now, true);
        } else {
            is = ssprintf("%.6g", now);
        }
        off += (off.empty() ? "" : ", ") + d->DescriptionString() + " at " + is;
    }
    return off;
}

// A point at, by each way it's measured in; and a line, from a to b, by how
// far it points across dir, in steps of the spinners for angles.
void AddPointAims(const Group *g, hEntity a, Vector at, double weight,
                  std::vector<Aim> *aims) {
    Vector origin, u, v, n;
    std::vector<Vector> ways = { Vector::From(1, 0, 0), Vector::From(0, 1, 0),
                                 Vector::From(0, 0, 1) };
    if(g->PosePinPlane(&origin, &u, &v, &n)) ways = { u, v };
    for(Vector way : ways) {
        aims->push_back({ [a, way]() { return SK.GetEntity(a)->PointGetNum().Dot(way); },
                          at.Dot(way), SS.nudgeLength, weight });
    }
}
void AddWayAims(const Group *g, hEntity a, hEntity b, Vector dir, double weight,
                std::vector<Aim> *aims) {
    for(Vector way : SS.PinAcross(g, dir)) {
        aims->push_back({ [a, b, way]() {
                              Vector d = SK.GetEntity(b)->PointGetNum().Minus(
                                  SK.GetEntity(a)->PointGetNum());
                              return (d.Magnitude() > LENGTH_EPS) ? d.WithMagnitude(1).Dot(way)
                                                                  : 0.0;
                          },
                          0, SS.nudgeAngle * PI / 180, weight });
    }
}

// The pins at the pose at atPose, as they're pinned: a point, or a line's
// first, by each way it's measured in, or on a line by those across it; and
// a line's way. Those kept, in pins.
void AddPinAims(const Group *g, int atPose, std::vector<Aim> *aims,
                std::vector<Group::PosePin> *pins) {
    for(const Group::PosePin &pin : g->posePins) {
        int pose = g->PoseIndexOfId(pin.poseId);
        Entity *e = SK.entity.FindByIdNoOops(pin.entity);
        if(atPose < 0 || pose < 0 || g->PoseRoot(pose) != g->PoseRoot(atPose) || !e) continue;
        if(!e->IsPoint() && e->type != Entity::Type::LINE_SEGMENT) continue;
        pins->push_back(pin);
        hEntity a = e->IsPoint() ? e->h : e->point[0];
        if(e->IsPoint() && pin.onLine) {
            for(Vector way : SS.PinAcross(g, pin.dir)) {
                aims->push_back({ [a, way]() { return SK.GetEntity(a)->PointGetNum().Dot(way); },
                                  pin.at.Dot(way), SS.nudgeLength, 1000 });
            }
            continue;
        }
        AddPointAims(g, a, pin.at, 1000, aims);
        if(!e->IsPoint()) AddWayAims(g, a, e->point[1], pin.dir, 1000, aims);
    }
}

// How far the aims are off, each, as weighed and counted.
void Measure(const std::vector<Aim> &aims, std::vector<double> *into) {
    into->clear();
    for(const Aim &a : aims) into->push_back(a.weight * (a.measure() - a.want) / a.unit);
}
// Whether one is met, as off is; and all of them.
bool AimMet(const Aim &a, double off) {
    return fabs(off) / a.weight * a.unit <= 1e-7 * std::max(1.0, fabs(a.want));
}
bool AllMet(const std::vector<Aim> &aims, const std::vector<double> &r) {
    for(size_t j = 0; j < aims.size(); j++) {
        if(!AimMet(aims[j], r[j])) return false;
    }
    return true;
}

// The drivers put at x, and the group solved there from where from has it;
// and how far off the aims are there, into r. False if it can't be solved.
bool TryAt(hGroup hg, const std::vector<hConstraint> &drivers, const std::vector<double> &x,
           const std::vector<Aim> &aims, const Group::Config &from, std::vector<double> *r) {
    for(size_t i = 0; i < drivers.size(); i++) SK.GetConstraint(drivers[i])->valA = x[i];
    Group::PutConfig(from);
    SS.SolveGroup(hg, /*andFindFree=*/false);
    if(!SK.GetGroup(hg)->IsSolvedOkay()) return false;
    Measure(aims, r);
    return true;
}

// From x, solved as here, each step the least change to the drivers, by
// Levenberg and Marquardt, that meets the aims as they go near here; taken
// only if they're nearer met for it, and otherwise tried shorter; till
// they're all met, or as near as they get. Left in x, here and r.
void Descend(hGroup hg, const std::vector<hConstraint> &drivers, const std::vector<double> &unit,
             const std::vector<Aim> &aims, std::vector<double> *xp, Group::Config *here,
             std::vector<double> *rp) {
    std::vector<double> &x = *xp, &r = *rp;
    auto squared = [](const std::vector<double> &v) {
        double s = 0;
        for(double e : v) s += e * e;
        return s;
    };
    const size_t m = aims.size(), k = drivers.size();
    double lambda = 1e-6, radius = MOST_STEP;
    for(int iteration = 0; iteration < 200 && !AllMet(aims, r); iteration++) {
        Eigen::MatrixXd J(m, k);
        for(size_t i = 0; i < k; i++) {
            const double h = 1e-3;
            std::vector<double> xi = x, ri;
            xi[i] = x[i] + h * unit[i];
            double by = h;
            if(!TryAt(hg, drivers, xi, aims, *here, &ri)) {
                xi[i] = x[i] - h * unit[i];
                by = -h;
                if(!TryAt(hg, drivers, xi, aims, *here, &ri)) {
                    for(size_t j = 0; j < m; j++) J(j, i) = 0;
                    continue;
                }
            }
            for(size_t j = 0; j < m; j++) J(j, i) = (ri[j] - r[j]) / by;
        }
        Eigen::VectorXd rv(m);
        for(size_t j = 0; j < m; j++) rv(j) = r[j];
        // Nowhere nearer, to first order: as near as it gets.
        if((J.transpose() * rv).norm() < 1e-12 * std::max(1.0, rv.norm())) break;

        bool stepped = false;
        for(int tries = 0; tries < 16 && !stepped; tries++) {
            Eigen::MatrixXd A = J * J.transpose();
            double scale = std::max(1e-12, A.diagonal().maxCoeff());
            A += lambda * scale * Eigen::MatrixXd::Identity(m, m);
            Eigen::VectorXd y = -J.transpose() * A.ldlt().solve(rv);
            double most = y.cwiseAbs().maxCoeff();
            if(!(most < 1e300)) break;
            if(most > radius) y *= radius / most;
            std::vector<double> xn = x, rn;
            for(size_t i = 0; i < k; i++) xn[i] = x[i] + y(i) * unit[i];
            if(TryAt(hg, drivers, xn, aims, *here, &rn) && squared(rn) < squared(r)) {
                x = xn;
                r = rn;
                SK.GetGroup(hg)->KeepConfig(here);
                lambda = std::max(1e-9, lambda / 3);
                radius = std::min(MOST_STEP, radius * 2);
                stepped = true;
            } else {
                lambda *= 4;
                radius /= 2;
            }
        }
        if(!stepped) break;
    }
}

// Those of the pins that aren't held, by name and how far off.
std::string PinsOff(hGroup hg, const std::vector<Group::PosePin> &pins) {
    std::string off;
    for(const Group::PosePin &pin : pins) {
        std::string how;
        if(!SS.PinHeldNow(SK.GetGroup(hg), pin, &how)) {
            off += (off.empty() ? "" : ", ") + SS.PosePinName(pin) + " " + how;
        }
    }
    return off;
}

}

// Poses ticked, to change a dimension at each.
bool Group::PoseTicked(int index) const {
    if(index < 0 || index >= PoseCount()) return false;
    for(int id : poseTicked) {
        int i = PoseIndexOfId(id);
        if(i >= 0 && PoseRoot(i) == PoseRoot(index)) return true;
    }
    return false;
}

void Group::TickPose(int index, bool ticked) {
    if(index < 0 || index >= PoseCount()) return;
    EnsurePoseIds();
    std::vector<int> kept;
    for(int id : poseTicked) {
        int i = PoseIndexOfId(id);
        if(i >= 0 && PoseRoot(i) != PoseRoot(index)) kept.push_back(id);
    }
    if(ticked) kept.push_back(poseId[index]);
    poseTicked = kept;
}

std::vector<int> Group::TickedPoses() const {
    std::vector<int> roots;
    for(int i = 0; i < PoseCount(); i++) {
        if(PoseRoot(i) == i && PoseTicked(i)) roots.push_back(i);
    }
    return roots;
}

// Whether a value given to it is met by changing what drives the pose: it
// measures, or is held, at a pose of the active group, and something that
// drives there may be changed for it. Or it drives the pose, and what
// measures there but is locked is kept, as a drag keeps it, and the pose's
// pins, by changing the rest of what drives the pose; or if nothing else
// can change, that's said.
bool Constraint::JogsDrivers() const {
    if(!HasLabel() || type == Type::COMMENT || JointLeader() || FollowsCurve() ||
       heldByRigid || designVar) return false;
    if(group != SS.GW.activeGroup) return false;
    Group *g = SK.group.FindByIdNoOops(group);
    if(!g || !g->poseMode) return false;
    bool drives = IsPoseEditable() && !ActsAsReference();
    if(drives && LockedOf(group, h).empty() && g->posePins.empty()) return false;
    if(g->PosesMove() && fabs(g->poseS - floor(g->poseS + 0.5)) > 1e-6) return false;
    if(drives) return true;
    for(const Constraint &c : SK.constraint) {
        if(Yields(c, group, h)) return true;
    }
    return false;
}

SolveSpaceUI::Jog SolveSpaceUI::JogDimension(hConstraint hc, double want, bool remembered) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->JogsDrivers()) return Jog::PLAIN;
    const hGroup hg = c->group;
    const bool held = !c->ActsAsReference();
    // One that drives the pose itself, which is only ever held at its value,
    // as typed; the rest of what drives the pose is changed only for what's
    // locked or pinned.
    const bool drives = held && c->IsPoseEditable();
    const double valAWas = c->valA;
    jogStalled = false;
    // What measures but is locked, as it is now, to say which couldn't be
    // kept.
    const std::vector<hConstraint> locked = LockedOf(hg, hc);
    std::vector<double> lockedWas;
    for(hConstraint h : locked) lockedWas.push_back(SK.GetConstraint(h)->MeasuredValue());

    auto solve = [&](const Group::Config &from) {
        Group::PutConfig(from);
        SolveGroup(hg, /*andFindFree=*/false);
        return SK.GetGroup(hg)->IsSolvedOkay();
    };
    // One that's held, that the rest can follow, just holds its new value, as
    // it always has; what drives the pose then needn't change at all. Unless
    // that moves what's pinned there, or what measures there but is locked:
    // then it's held at its new value, and what drives the pose is changed to
    // keep those, as a drag keeps them.
    bool holdAtWant = false;
    if(held) {
        Group::Config base;
        SK.GetGroup(hg)->KeepConfig(&base);
        double was = c->valA;
        c->valA = want;
        // Unless that would move what's pinned at this pose, and held there.
        auto pinsHeld = [&]() {
            std::vector<char> kept;
            const Group *gt = SK.GetGroup(hg);
            int at = gt->PoseHere();
            for(const Group::PosePin &pin : gt->posePins) {
                int pose = gt->PoseIndexOfId(pin.poseId);
                kept.push_back(at < 0 || pose < 0 || gt->PoseRoot(pose) != gt->PoseRoot(at) ||
                               PinHeldNow(gt, pin));
            }
            return kept;
        };
        std::vector<char> heldBefore = pinsHeld();
        bool solves = solve(base), movesPins = false;
        std::vector<char> heldAfter = pinsHeld();
        for(size_t i = 0; i < heldBefore.size(); i++) {
            if(heldBefore[i] && !heldAfter[i]) movesPins = true;
        }
        if(solves && !LockedOff(locked, lockedWas, /*said=*/false).empty()) movesPins = true;
        SK.GetConstraint(hc)->valA = was;
        Group::PutConfig(base);
        if(solves && !movesPins) return Jog::PLAIN;
        // What drives the pose and can't be solved at its new value is put
        // there as it always was, to say why.
        if(drives && !solves) return Jog::PLAIN;
        holdAtWant = solves;
    }

    // At a pose between two moves, that pose is edited, as for a driver; as
    // one step for undo with the change, or with the steps it goes on from.
    Group *g = SK.GetGroup(hg);
    if(g->PosesMove()) {
        StopPosePlay();
        EditPose(hg, (int)floor(g->poseS + 0.5), !remembered && !nudgeContinues);
        remembered = true;
        g = SK.GetGroup(hg);
        if(g->PosesMove()) return Jog::REFUSED;
    }
    if(!g->PoseShaping()) return Jog::PLAIN;
    if(!remembered && !nudgeContinues) UndoRemember();

    // What may change, and what must be met: the value given, unless it's
    // held there itself as what drives the pose, and as they are, what
    // measures but is locked, and the pose's pins.
    std::vector<hConstraint> drivers;
    std::vector<double> x, unit, x0;
    DriversOf(hg, hc, &drivers, &x, &unit);
    x0 = x;
    c = SK.GetConstraint(hc);
    std::vector<Aim> aims;
    if(!drives) aims.push_back({ ValueOf(hc), want, StepOf(*c), 1 });
    AddLockedAims(hg, hc, &aims);
    std::vector<Group::PosePin> pins;
    AddPinAims(SK.GetGroup(hg), SK.GetGroup(hg)->PoseHere(), &aims, &pins);

    // Measured while what's held is let go, as what measures is.
    c = SK.GetConstraint(hc);
    const int heldWas = c->poseHeld;
    const bool referenceWas = c->reference;
    if(holdAtWant) {
        c->valA = want;
    } else if(held) {
        if(c->CanChoosePoseDriver()) {
            c->poseHeld &= ~(1 << c->PoseDriversTo());
        } else {
            c->reference = true;
        }
    }
    auto letBe = [&]() {
        Constraint *t = SK.GetConstraint(hc);
        t->poseHeld = heldWas;
        t->reference = referenceWas;
    };
    auto put = [&](const std::vector<double> &at) {
        for(size_t i = 0; i < drivers.size(); i++) SK.GetConstraint(drivers[i])->valA = at[i];
    };
    std::vector<double> r;
    auto tryAt = [&](const std::vector<double> &at, const Group::Config &from,
                     std::vector<double> *into) {
        return TryAt(hg, drivers, at, aims, from, into);
    };
    auto met = [&](const std::vector<double> &v) { return drives || AimMet(aims[0], v[0]); };

    Group::Config here;
    SK.GetGroup(hg)->KeepConfig(&here);
    const Group::Config start = here;
    auto giveUp = [&]() {
        put(x0);
        letBe();
        SK.GetConstraint(hc)->valA = valAWas;
        Group::PutConfig(start);
        MarkGroupDirty(hg);
        GenerateAll();
        return Jog::REFUSED;
    };
    if(!tryAt(x, here, &r)) {
        Error(_("This pose can't be solved as it is, so nothing drives it that could be "
                "changed to give %s a value."),
              SK.GetConstraint(hc)->DescriptionString().c_str());
        return giveUp();
    }
    SK.GetGroup(hg)->KeepConfig(&here);
    Descend(hg, drivers, unit, aims, &x, &here, &r);

    // There, or as near as it gets: solved there again, and kept so.
    if(!tryAt(x, here, &r)) return giveUp();
    double reached = SK.GetConstraint(hc)->MeasuredValue();
    letBe();
    if(held) {
        Constraint *t = SK.GetConstraint(hc);
        t->valA = met(r) ? want : reached;
    }
    put(x);
    Group::PutConfig(here);
    MarkGroupDirty(hg);
    GenerateAll();

    // What's locked or pinned that couldn't all be kept, with the value as
    // near as it gets.
    std::string notKept = LockedOff(locked, lockedWas), pinsOff = PinsOff(hg, pins);
    if(!pinsOff.empty()) notKept += (notKept.empty() ? "" : ", ") + pinsOff;
    if(!met(r) || !notKept.empty()) {
        jogStalled = true;
        const Constraint *t = SK.GetConstraint(hc);
        auto show = [&](double v) {
            if(t->type == Constraint::Type::ANGLE) return DegreeToString(v) + "°";
            if(t->ValueIsDistance()) return MmToString(v, true);
            return ssprintf("%.6g", v);
        };
        std::string said;
        if(!met(r)) {
            said = ssprintf(_("%s can't be %s at this pose, by what drives it: the nearest it "
                              "comes, keeping what's locked and pinned, is %s, which it has "
                              "been put at."),
                            t->DescriptionString().c_str(), show(want).c_str(),
                            show(reached).c_str());
            if(!notKept.empty()) said += " Not kept: " + notKept + ".";
        } else {
            said = ssprintf(_("%s is %s, but what's locked and pinned at this pose couldn't "
                              "all be kept, by the rest of what drives it: %s."),
                            t->DescriptionString().c_str(), show(want).c_str(),
                            notKept.c_str());
        }
        // Said once, not at each step of the spinners past it; or for poses
        // ticked, with the rest.
        if(jogSaid) {
            jogSaid->push_back(said);
        } else if(!(nudgeContinues && lastJog.h.v == hc.v && lastJog.stalled)) {
            Message("%s", said.c_str());
        }
    }
    lastJog.h = hc;
    lastJog.stalled = jogStalled;
    return Jog::DONE;
}

// Whether a value typed into it, or a step of its spinners, is changed at
// the poses ticked, each, rather than where the group is: one of the active
// group's, in pose mode, with a value at every pose, or that measures.
bool SolveSpaceUI::AppliesAtTickedPoses(const Constraint *c) {
    if(atTickedPoses || !c || c->group != GW.activeGroup) return false;
    if(!c->HasLabel() || c->type == Constraint::Type::COMMENT || c->designVar) return false;
    const Group *g = SK.group.FindByIdNoOops(c->group);
    if(!g || !g->PoseModeActive() || g->TickedPoses().empty()) return false;
    return c->HasAllPoses() || c->type == Constraint::Type::CLEARANCE;
}

namespace {

// At each of the poses, in turn, the group there, as edited, and changed by
// change, which says why not, if it can't be, and whether it's said so
// itself; then solved, and kept so, and solved, if given, told so while it's
// still there. Then back where it was, editing or not, and true; or if any
// can't be, everything as it was remembered for undo, and false, with why in
// failed.
bool AtEachPose(hGroup hg, const std::vector<int> &poses,
                const std::function<bool(int, std::string *, bool *)> &change,
                std::string *failed, bool *saidWhy,
                const std::function<void(int)> &solved = nullptr) {
    Group *g = SK.GetGroup(hg);
    const int editingWas = g->poseEditing;
    const double sWas = g->poseS;
    // Each where it was, and edited, but not finished as a drag would be.
    auto goTo = [&](int i) {
        SK.GetGroup(hg)->poseEditing = 0;
        SS.EditPose(hg, i, /*rememberForUndo=*/false);
        return SK.GetGroup(hg)->PoseEditing() == i;
    };
    *saidWhy = false;
    failed->clear();
    for(int i : poses) {
        std::string title = SK.GetGroup(hg)->PoseTitle(i);
        if(!goTo(i)) {
            *failed = ssprintf(_("Pose %s can't be gone to, to change it."), title.c_str());
            break;
        }
        if(!change(i, failed, saidWhy)) break;
        SS.MarkGroupDirty(hg);
        SS.GenerateAll();
        if(!SK.GetGroup(hg)->IsSolvedOkay()) {
            *failed = ssprintf(_("Changed so, pose %s can't be solved."), title.c_str());
            break;
        }
        if(solved) solved(i);
    }
    if(!failed->empty()) {
        SS.PopOntoCurrentFrom(&SS.undo);
        SS.UndoEnableMenus();
        SS.GenerateAll();
        return false;
    }
    // Back where it was.
    g = SK.GetGroup(hg);
    g->poseEditing = 0;
    if(editingWas > 0 && editingWas <= g->PoseCount()) {
        goTo(editingWas - 1);
    } else {
        int near = std::max(0, std::min(g->PoseCount() - 1, (int)floor(sWas + 0.5)));
        goTo(near);
        SK.GetGroup(hg)->poseEditing = 0;
        SS.MarkGroupDirty(hg);
        SS.GenerateAll();
        if(fabs(sWas - near) > 1e-12) SS.MovePoseTo(hg, sWas);
    }
    SS.ForgetPoseWalkCache();
    SS.poseWalk.dirty = true;
    SS.poseWalk.posesChanged = true;
    SS.MarkGroupDirty(hg);
    SS.GenerateAll();
    SS.ScheduleShowTW();
    SS.GW.Invalidate();
    return true;
}

// Whether the poses ticked can be changed now, to do what to them; and if
// so, play and blends stopped first.
bool TickedCanChange(hGroup hg, const char *what) {
    Group *g = SK.GetGroup(hg);
    if(g->TickedPoses().empty()) return false;
    if(g->PoseNext()) {
        Error(_("The next pose is being shaped: teach it, or be done with it, to %s the poses "
                "ticked."), what);
        return false;
    }
    SS.StopPosePlay();
    SS.StopPoseBlend(hg);
    return true;
}

}

bool SolveSpaceUI::ChangeAtTickedPoses(hConstraint hc,
                                       const std::function<std::string(Constraint *)> &textAt) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return false;
    const hGroup hg = c->group;
    if(!TickedCanChange(hg, "change")) return false;
    std::vector<int> poses = SK.GetGroup(hg)->TickedPoses();
    // Remembered, to be undone, or put back if any pose can't be changed; but
    // one step of the spinners, on from the last, undone with it.
    const bool continues = nudgeContinues;
    UndoRemember();
    std::vector<std::string> said;
    atTickedPoses = true;
    nudgeContinues = true;
    jogSaid = &said;
    std::vector<int> stalled;
    std::string failed;
    bool saidWhy;
    bool done = AtEachPose(hg, poses, [&](int i, std::string *why, bool *saidIt) {
        Constraint *ci = SK.GetConstraint(hc);
        std::string text = textAt(ci);
        jogStalled = false;
        // Refused by it, which says why itself; or stepped to where it can't be.
        if(text.empty() || !ci->ApplyEditedValue(text)) {
            *saidIt = !text.empty();
            *why = ssprintf(_("%s can't be changed so at pose %s."),
                            SK.GetConstraint(hc)->DescriptionString().c_str(),
                            SK.GetGroup(hg)->PoseTitle(i).c_str());
            return false;
        }
        if(jogStalled) stalled.push_back(i);
        return true;
    }, &failed, &saidWhy);
    atTickedPoses = false;
    nudgeContinues = continues;
    jogSaid = NULL;
    if(!done) {
        if(!saidWhy) Error("%s Nothing was changed.", failed.c_str());
        return false;
    }
    if(continues) UndoForget();
    // As near as it could be, at some: said once, for all of them, and not
    // again at each step of the spinners on past it.
    jogStalled = !stalled.empty();
    if(jogStalled && !(continues && lastJog.h.v == hc.v && lastJog.stalled)) {
        std::string at;
        for(int i : stalled) at += (at.empty() ? "" : ", ") + SK.GetGroup(hg)->PoseTitle(i);
        std::string all;
        for(const std::string &s : said) all += " " + s;
        Message(_("At pose%s %s, as near as it could be:%s"), stalled.size() == 1 ? "" : "s",
                at.c_str(), all.c_str());
    }
    lastJog.h = hc;
    lastJog.stalled = jogStalled;
    return true;
}

// Every value, as at the pose copied: each that the pose has its own of, and
// where everything was there, to solve from, so that it's on the same
// branch too; which overwrites what's locked and pinned at each, as asked,
// and that's said. Or else where the point is, and the way the line points,
// there; and so at each, what drives it changed as little as it can be for
// that, as a jog does, keeping what's locked and pinned there, or saying
// what of it couldn't be.
bool SolveSpaceUI::CopyPoseToTicked(hGroup hg, bool all, hEntity point, hEntity line) {
    poseCopySaid.clear();
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || !g->PoseModeActive()) return false;
    const int from = g->PoseHere();
    if(from < 0) {
        Error(_("Go to the pose to copy from, or edit it, to copy it to the poses ticked."));
        return false;
    }
    if(g->TickedPoses().empty()) {
        Error(_("Tick the poses to copy pose %s to."), g->PoseTitle(from).c_str());
        return false;
    }
    const int root = g->PoseRoot(from);
    std::vector<int> poses;
    for(int i : g->TickedPoses()) {
        if(g->PoseRoot(i) != root) poses.push_back(i);
    }
    if(poses.empty()) {
        Error(_("Pose %s is the only one ticked: tick the poses to copy it to."),
              g->PoseTitle(from).c_str());
        return false;
    }

    // What's copied, as it is at the pose copied.
    std::vector<std::pair<hConstraint, double>> values;
    Group::Config config;
    hEntity a = {};
    Vector at = {}, dir = {};
    if(all) {
        g->KeepConfig(&config);
        for(const Constraint &c : SK.constraint) {
            if(c.group != hg || !c.HasLabel() || c.type == Constraint::Type::COMMENT ||
               c.designVar || !c.HasAllPoses()) continue;
            values.push_back({ c.h, c.valA });
        }
    } else {
        Entity *p = point.v ? SK.entity.FindByIdNoOops(point) : NULL,
               *l = line.v ? SK.entity.FindByIdNoOops(line) : NULL;
        if((point.v && (!p || !p->IsPoint())) ||
           (line.v && (!l || l->type != Entity::Type::LINE_SEGMENT)) || (!p && !l)) {
            Error(_("Select the point to copy where it is, as a tool's tip; and a line too, for "
                    "the way that points; or a line alone, for where it starts and the way it "
                    "points."));
            return false;
        }
        a = p ? p->h : l->point[0];
        if(SK.GetEntity(a)->group != hg) {
            Error(_("That point doesn't move with the poses: select one of the active "
                    "group's."));
            return false;
        }
        at = SK.GetEntity(a)->PointGetNum();
        if(l) {
            Vector la = SK.GetEntity(l->point[0])->PointGetNum(),
                   lb = SK.GetEntity(l->point[1])->PointGetNum();
            if(lb.Minus(la).Magnitude() < LENGTH_EPS) {
                Error(_("That line has no length, and so no way it points, to copy."));
                return false;
            }
            dir = lb.Minus(la).WithMagnitude(1);
        }
    }
    if(!TickedCanChange(hg, "copy to")) return false;

    UndoRemember();
    std::vector<std::string> near, overwrote;
    // Copying every value, what's locked against drags at each pose, and its
    // pins that are held, as they are there before, to say what's overwritten.
    std::vector<hConstraint> locked;
    std::vector<double> lockedWas;
    std::vector<Group::PosePin> pinsHeld;
    std::string failed;
    bool saidWhy;
    bool done = AtEachPose(hg, poses, [&](int i, std::string *why, bool *saidIt) {
        const std::string title = SK.GetGroup(hg)->PoseTitle(i);
        if(all) {
            locked.clear();
            lockedWas.clear();
            for(const Constraint &c : SK.constraint) {
                if(c.group != hg || !c.LockedAgainstProds()) continue;
                locked.push_back(c.h);
                lockedWas.push_back(c.MeasuredValue());
            }
            std::vector<Aim> pinAims;
            std::vector<Group::PosePin> pins;
            AddPinAims(SK.GetGroup(hg), i, &pinAims, &pins);
            pinsHeld.clear();
            for(const Group::PosePin &pin : pins) {
                if(PinHeldNow(SK.GetGroup(hg), pin, NULL)) pinsHeld.push_back(pin);
            }
            for(const auto &v : values) {
                if(Constraint *c = SK.constraint.FindByIdNoOops(v.first)) c->valA = v.second;
            }
            Group::PutConfig(config);
            return true;
        }
        std::vector<hConstraint> drivers;
        std::vector<double> x, unit;
        DriversOf(hg, {}, &drivers, &x, &unit);
        const Group *gi = SK.GetGroup(hg);
        std::vector<Aim> aims;
        AddPointAims(gi, a, at, 1, &aims);
        if(line.v) {
            Entity *l = SK.GetEntity(line);
            AddWayAims(gi, l->point[0], l->point[1], dir, 1, &aims);
        }
        const size_t copied = aims.size();
        AddLockedAims(hg, {}, &aims);
        const std::vector<hConstraint> lockedHere = LockedOf(hg, {});
        std::vector<double> lockedHereWas;
        for(hConstraint h : lockedHere) {
            lockedHereWas.push_back(SK.GetConstraint(h)->MeasuredValue());
        }
        std::vector<Group::PosePin> pins;
        AddPinAims(gi, i, &aims, &pins);
        Group::Config here;
        SK.GetGroup(hg)->KeepConfig(&here);
        std::vector<double> r;
        if(drivers.empty()) {
            *why = ssprintf(_("Nothing drives pose %s that could be changed to copy to it."),
                            title.c_str());
            return false;
        }
        if(!TryAt(hg, drivers, x, aims, here, &r)) {
            *why = ssprintf(_("Pose %s can't be solved as it is."), title.c_str());
            return false;
        }
        SK.GetGroup(hg)->KeepConfig(&here);
        Descend(hg, drivers, unit, aims, &x, &here, &r);
        if(!TryAt(hg, drivers, x, aims, here, &r)) {
            *why = ssprintf(_("Pose %s couldn't be solved on the way."), title.c_str());
            return false;
        }
        // As near as it comes: how far off, and what's locked and the pins
        // it couldn't keep.
        bool met = true;
        for(size_t j = 0; j < copied; j++) met = met && AimMet(aims[j], r[j]);
        std::string off = LockedOff(lockedHere, lockedHereWas), pinsOff = PinsOff(hg, pins);
        if(!pinsOff.empty()) off += (off.empty() ? "" : ", ") + pinsOff;
        if(met && off.empty()) return true;
        std::string how = title;
        if(!met) {
            Vector d = SK.GetEntity(a)->PointGetNum().Minus(at);
            Vector origin, u, v, n;
            if(SK.GetGroup(hg)->PosePinPlane(&origin, &u, &v, &n)) {
                d = d.Minus(n.ScaledBy(d.Dot(n)));
            }
            how += " " + MmToString(d.Magnitude(), true) + " off";
            if(line.v) {
                Entity *l = SK.GetEntity(line);
                Vector w = SK.GetEntity(l->point[1])->PointGetNum().Minus(
                    SK.GetEntity(l->point[0])->PointGetNum());
                double cs = std::max(-1.0, std::min(1.0, w.WithMagnitude(1).Dot(dir)));
                how += ", turned " + DegreeToString(acos(cs) * 180 / PI) + "°";
            }
        }
        if(!off.empty()) how += " (not kept: " + off + ")";
        near.push_back(how);
        return true;
    }, &failed, &saidWhy, [&](int i) {
        // Of what was locked and pinned there, what's changed.
        if(!all) return;
        std::string off = LockedOff(locked, lockedWas), pinsOff = PinsOff(hg, pinsHeld);
        if(!pinsOff.empty()) off += (off.empty() ? "" : ", ") + pinsOff;
        if(!off.empty()) overwrote.push_back("at " + SK.GetGroup(hg)->PoseTitle(i) + ", " + off);
    });
    if(!done) {
        if(!saidWhy) Error("%s Nothing was changed.", failed.c_str());
        return false;
    }
    if(!overwrote.empty()) {
        std::string at;
        for(const std::string &s : overwrote) at += (at.empty() ? "" : "; ") + s;
        poseCopySaid = ssprintf(_("Copied every value of pose %s, overwriting what was locked "
                                  "or pinned at the poses ticked: %s."),
                                SK.GetGroup(hg)->PoseTitle(from).c_str(), at.c_str());
    }
    if(!near.empty()) {
        std::string at;
        for(const std::string &s : near) at += (at.empty() ? "" : "; ") + s;
        poseCopySaid = ssprintf(_("Copied, as near as it could be, keeping what's locked and "
                                  "pinned: %s."), at.c_str());
    }
    if(!poseCopySaid.empty()) Message("%s", poseCopySaid.c_str());
    return true;
}

}
