#include "solvespace.h"

#include "harness.h"

// Drive sets: an arm driven by its joint angles, or by where its tip is, one
// set at a time, the other's dimensions only measuring; or by neither, as the
// free set, to drag it. A switch moves nothing. In pose mode, one drives each
// move, which says the path it takes between its poses.

// The headless build has no menus, but the menu commands record undo state,
// which updates the Undo and Redo menu items.
class NullMenuItem : public Platform::MenuItem {
public:
    void SetAccelerator(Platform::KeyboardEvent accel) override {}
    void SetIndicator(Indicator type) override {}
    void SetEnabled(bool enabled) override {}
    void SetActive(bool active) override {}
};

static void StubUndoMenus() {
    if(!SS.GW.undoMenuItem) SS.GW.undoMenuItem = std::make_shared<NullMenuItem>();
    if(!SS.GW.redoMenuItem) SS.GW.redoMenuItem = std::make_shared<NullMenuItem>();
}

static Vector PointAt(hEntity he) {
    return SK.GetEntity(he)->PointGetNum();
}

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

static hConstraint AddConstraint(Constraint::Type type, hEntity ptA, hEntity ptB,
                                 hEntity entityA, hEntity entityB, double value) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = type;
    c.ptA = ptA;
    c.ptB = ptB;
    c.entityA = entityA;
    c.entityB = entityB;
    c.valA = value;
    return Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
}

static void RunCommand(std::vector<hConstraint> constraints, Command cmd) {
    StubUndoMenus();
    SS.GW.ClearSelection();
    for(hConstraint hc : constraints) SS.GW.MakeSelected(hc);
    Constraint::MenuConstrain(cmd);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static Constraint *Get(hConstraint hc) {
    return SK.GetConstraint(hc);
}

static void SetValue(hConstraint hc, double value) {
    Get(hc)->ApplyEditedValue(ssprintf("%.17g", value));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static Group *G() {
    return SK.GetGroup(SS.GW.activeGroup);
}

static bool Solved() {
    return G()->IsSolvedOkay();
}

static bool Close(double a, double b) {
    return fabs(a - b) < 1e-6;
}

static bool CloseTo(Vector a, Vector b) {
    return a.Minus(b).Magnitude() < 1e-6;
}

namespace {
// A planar arm, fully constrained: a fixed base line along x to the shoulder
// at the origin, then two links, each with a length, and at each joint a
// joint angle, measured from straight on; and where its tip is, in x and y,
// as reference dimensions, which only measure: the signed distances from it
// to a fixed line through the shoulder across the base, and to the base.
struct Arm {
    hEntity shoulder, elbow, tip, baseLine;
    hConstraint shoulderAngle, elbowAngle, upperLength, lowerLength;
    hConstraint tipX, tipY;
};
}

static Arm MakeArm(double shoulderDegrees, double elbowDegrees, double upper, double lower) {
    StubUndoMenus();
    // Without the fixture's two lines, which are free, so that the arm is
    // all there is and has no degrees of freedom.
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    Arm arm = {};
    hRequest base  = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0));
    double a1 = shoulderDegrees * PI / 180, a2 = (shoulderDegrees + elbowDegrees) * PI / 180;
    Vector elbow = Vector::From(upper * cos(a1), upper * sin(a1), 0);
    Vector tip = elbow.Plus(Vector::From(lower * cos(a2), lower * sin(a2), 0));
    hRequest link1 = AddLine(Vector::From(0, 0, 0), elbow);
    hRequest link2 = AddLine(elbow, tip);
    arm.shoulder = link1.entity(1);
    arm.elbow = link1.entity(2);
    arm.tip = link2.entity(2);
    arm.baseLine = base.entity(0);

    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(base.entity(2), link1.entity(1));
    Constraint::ConstrainCoincident(link1.entity(2), link2.entity(1));

    arm.upperLength = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                    link1.entity(1), link1.entity(2), {}, {}, upper);
    arm.lowerLength = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                    link2.entity(1), link2.entity(2), {}, {}, lower);
    arm.shoulderAngle = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                      base.entity(0), link1.entity(0), 0);
    arm.elbowAngle = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                   link1.entity(0), link2.entity(0), 0);
    Get(arm.shoulderAngle)->ModifyToSatisfy();
    Get(arm.elbowAngle)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ arm.shoulderAngle }, Command::JOINT_ANGLE);
    RunCommand({ arm.elbowAngle }, Command::JOINT_ANGLE);

    hRequest across = AddLine(Vector::From(0, -5, 0), Vector::From(0, 5, 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, across.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    arm.tipY = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, arm.tip, {},
                             arm.baseLine, {}, 0);
    arm.tipX = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, arm.tip, {},
                             across.entity(0), {}, 0);
    for(hConstraint hc : { arm.tipX, arm.tipY }) {
        Get(hc)->reference = true;
        Get(hc)->ModifyToSatisfy();
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return arm;
}

// Where its dimensions say the tip is, and the tip moved by them, above the
// base and to the right of the line across it: its x, and its y, which is the
// distance from the base line, signed the other way, as the line from the
// base's far end to the shoulder has it; and typed as how far, which keeps
// the sign it has.
static Vector TipMeasured(const Arm &arm) {
    return Vector::From(Get(arm.tipX)->valA, -Get(arm.tipY)->valA, 0);
}

static void SetValue(hConstraint hc, double value);
static void SetTipTo(const Arm &arm, Vector p) {
    SetValue(arm.tipX, p.x);
    SetValue(arm.tipY, p.y);
}

// Where the tip of the arm is for these joint angles and lengths.
static Vector Reach(double shoulderDegrees, double elbowDegrees, double upper, double lower) {
    double a1 = shoulderDegrees * PI / 180, a2 = (shoulderDegrees + elbowDegrees) * PI / 180;
    return Vector::From(upper * cos(a1) + lower * cos(a2), upper * sin(a1) + lower * sin(a2), 0);
}

// The arm, with a set of its joints and a set of where its tip is, the
// joints driving.
static Arm ArmWithSets(double shoulderDegrees = 30, double elbowDegrees = 45) {
    Arm arm = MakeArm(shoulderDegrees, elbowDegrees, 10, 8);
    SS.NewDriveSet(SS.GW.activeGroup, { arm.shoulderAngle, arm.elbowAngle });
    SS.NewDriveSet(SS.GW.activeGroup, { arm.tipX, arm.tipY });
    return arm;
}

// Every point of the group, where it is.
static std::map<uint32_t, Vector> Points() {
    std::map<uint32_t, Vector> at;
    for(const Entity &e : SK.entity) {
        if(e.group == SS.GW.activeGroup && e.IsPoint()) at[e.h.v] = e.PointGetNum();
    }
    return at;
}

static bool Unmoved(const std::map<uint32_t, Vector> &was, double within = 1e-9) {
    std::map<uint32_t, Vector> now = Points();
    if(now.size() != was.size()) return false;
    for(const auto &p : was) {
        auto it = now.find(p.first);
        if(it == now.end() || it->second.Minus(p.second).Magnitude() > within) return false;
    }
    return true;
}

static bool Drives(hConstraint hc) {
    return !Get(hc)->reference;
}

// Drag a point to another, a little at a time, as by the mouse, until it's
// there; then let go.
static void DragPointTo(hEntity he, Vector target) {
    SS.GW.pending.point = he;
    Vector from = PointAt(he);
    for(int i = 1; i <= 40; i++) {
        double t = min(1.0, i / 20.0);
        SK.GetEntity(he)->PointForceTo(from.Plus(target.Minus(from).ScaledBy(t)));
        SS.MarkGroupDirty(SS.GW.activeGroup);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    SS.GW.pending.point = {};
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

// Made from the joints, as they drive, and then from where the tip is, as it
// only measures: the joints' set drives, as they did, and the other's
// dimensions measure, as they did; nothing moves, and nothing's added.
TEST_CASE(drive_sets_made) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(Solved() && G()->solved.dof == 0);
    int constraints = SK.constraint.n;
    auto was = Points();

    CHECK_TRUE(SS.NewDriveSet(hg, { arm.shoulderAngle, arm.elbowAngle }));
    CHECK_TRUE(G()->driveSets.size() == 1);
    // Numbered, as each is.
    CHECK_TRUE(G()->DriveSetName(0) == "set 1");
    CHECK_TRUE(G()->activeDriveSet == 1 && G()->DriveSetDriving() == 1);
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.tipX, arm.tipY }));
    CHECK_TRUE(G()->driveSets.size() == 2 && G()->DriveSetName(1) == "set 2");
    CHECK_TRUE(G()->activeDriveSet == 1);
    CHECK_TRUE(Drives(arm.shoulderAngle) && Drives(arm.elbowAngle));
    CHECK_FALSE(Drives(arm.tipX) || Drives(arm.tipY));
    CHECK_TRUE(Unmoved(was) && Solved() && G()->solved.dof == 0);
    CHECK_TRUE(SK.constraint.n == constraints);
    // The lengths, in no set, are as they were.
    CHECK_TRUE(Drives(arm.upperLength) && Drives(arm.lowerLength));
    CHECK_FALSE(Get(arm.upperLength)->InDriveSet());
    CHECK_TRUE(Get(arm.tipX)->InDriveSet());

    // Both complete, as checked.
    const auto &checks = SS.DriveSetChecks(hg);
    CHECK_TRUE(checks.size() == 2);
    CHECK_TRUE(checks[0].fit == SolveSpaceUI::DriveSetFit::COMPLETE);
    CHECK_TRUE(checks[1].fit == SolveSpaceUI::DriveSetFit::COMPLETE);
    // And the check put everything back as it was.
    CHECK_TRUE(Drives(arm.shoulderAngle) && !Drives(arm.tipX));

    // The same again is refused, as are the free set's name and another's.
    CHECK_FALSE(SS.NewDriveSet(hg, { arm.elbowAngle, arm.shoulderAngle }));
    CHECK_TRUE(G()->driveSets.size() == 2);
    CHECK_FALSE(SS.RenameDriveSet(hg, 1, "free"));
    CHECK_FALSE(SS.RenameDriveSet(hg, 1, "set 1"));
    CHECK_TRUE(SS.RenameDriveSet(hg, 1, "  tip "));
    CHECK_TRUE(G()->DriveSetName(1) == "tip");
}

// A switch moves nothing: the set switched to starts from what its
// dimensions measured, and the other's then measure; and typed then, its own
// move the arm. A joint angle that measures counts its turns all the while.
TEST_CASE(drive_set_switch_moves_nothing) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmWithSets();
    hGroup hg = SS.GW.activeGroup;
    // A turn and more, which the geometry doesn't show.
    SetValue(arm.shoulderAngle, 390);
    CHECK_TRUE(Solved());
    Vector tip = Reach(30, 45, 10, 8);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), tip));

    auto was = Points();
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    CHECK_TRUE(Unmoved(was) && Solved() && G()->solved.dof == 0);
    CHECK_TRUE(G()->activeDriveSet == 2 && G()->lastDriveSet == 2);
    CHECK_TRUE(Drives(arm.tipX) && Drives(arm.tipY));
    CHECK_FALSE(Drives(arm.shoulderAngle) || Drives(arm.elbowAngle));
    CHECK_TRUE(CloseTo(TipMeasured(arm), tip));

    // The tip moved along x, by its own dimension: the joints follow, and
    // measure it, the shoulder still a turn round.
    SetValue(arm.tipX, tip.x - 3);
    CHECK_TRUE(Solved());
    CHECK_TRUE(CloseTo(PointAt(arm.tip), Vector::From(tip.x - 3, tip.y, 0)));
    double shoulder = Get(arm.shoulderAngle)->valA, elbow = Get(arm.elbowAngle)->valA;
    CHECK_TRUE(shoulder > 360 && shoulder < 450 && !Close(shoulder, 390));
    CHECK_TRUE(CloseTo(PointAt(arm.tip), Reach(shoulder, elbow, 10, 8)));

    // Back to the joints: nothing moves, and they drive from where they are.
    was = Points();
    CHECK_TRUE(SS.SwitchDriveSet(hg, 1));
    CHECK_TRUE(Unmoved(was) && Solved());
    CHECK_TRUE(Drives(arm.shoulderAngle) && !Drives(arm.tipX));
    CHECK_TRUE(Close(Get(arm.shoulderAngle)->valA, shoulder));
    CHECK_TRUE(Close(Get(arm.elbowAngle)->valA, elbow));
    SetValue(arm.elbowAngle, elbow + 10);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), Reach(shoulder, elbow + 10, 10, 8)));
    // Switching to the one that drives already does nothing.
    int undos = SS.undo.cnt;
    CHECK_TRUE(SS.SwitchDriveSet(hg, 1));
    CHECK_TRUE(SS.undo.cnt == undos);
}

// The free set: every dimension of the sets only measures, so the arm is
// dragged freely, its lengths kept, as they're in no set; and switched out
// of, from wherever it was dragged to, nothing moves.
TEST_CASE(drive_set_free_set_drags) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmWithSets();
    hGroup hg = SS.GW.activeGroup;
    auto was = Points();
    CHECK_TRUE(SS.SwitchDriveSet(hg, 0));
    CHECK_TRUE(Unmoved(was) && Solved());
    CHECK_TRUE(G()->activeDriveSet == 0 && G()->DriveSetDriving() == 0);
    CHECK_TRUE(G()->solved.dof == 2);
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle, arm.tipX, arm.tipY }) {
        CHECK_FALSE(Drives(hc));
    }
    CHECK_TRUE(Drives(arm.upperLength) && Drives(arm.lowerLength));
    // The joints drove last, and so drive what's taught now.
    CHECK_TRUE(G()->DriveSetForMoves() == 1);

    // A drag gets as near as it can, which is very near.
    Vector target = Reach(60, 20, 10, 8);
    DragPointTo(arm.tip, target);
    CHECK_TRUE(Solved());
    Vector dragged = PointAt(arm.tip);
    CHECK_TRUE(dragged.Minus(target).Magnitude() < 1e-3);
    CHECK_TRUE(Close(PointAt(arm.elbow).Magnitude(), 10));
    CHECK_TRUE(CloseTo(TipMeasured(arm), dragged));

    was = Points();
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    CHECK_TRUE(Unmoved(was) && Solved() && G()->solved.dof == 0);
    CHECK_TRUE(CloseTo(TipMeasured(arm), dragged));
    // And through the free set again, to the joints, where it was dragged.
    CHECK_TRUE(SS.SwitchDriveSet(hg, 0));
    CHECK_TRUE(G()->DriveSetForMoves() == 2);
    CHECK_TRUE(SS.SwitchDriveSet(hg, 1));
    CHECK_TRUE(Unmoved(was));
    CHECK_TRUE(fabs(Get(arm.shoulderAngle)->valA - 60) < 0.01);
    CHECK_TRUE(fabs(Get(arm.elbowAngle)->valA - 20) < 0.01);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), Reach(Get(arm.shoulderAngle)->valA,
                                               Get(arm.elbowAngle)->valA, 10, 8)));
}

// A set has to drive the group completely: one that would leave it a
// freedom, or that would have more driving it than it has freedoms, isn't
// made. Nor one of what made a set first, of what doesn't drive now, while
// what does still would.
TEST_CASE(drive_set_must_be_complete) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    int undos = SS.undo.cnt;
    auto was = Points();

    // A joint alone, while the other, in no set, still drives: complete.
    SolveSpaceUI::DriveSetCheck check = SS.CheckDriveSet(hg, { arm.shoulderAngle.v }, -1);
    CHECK_TRUE(check.fit == SolveSpaceUI::DriveSetFit::COMPLETE);
    // The tip, while the joints, in no set, still drive: too many.
    check = SS.CheckDriveSet(hg, { arm.tipX.v, arm.tipY.v }, -1);
    CHECK_TRUE(check.fit == SolveSpaceUI::DriveSetFit::TOO_MANY);
    CHECK_FALSE(SS.NewDriveSet(hg, { arm.tipX, arm.tipY }));
    CHECK_TRUE(G()->driveSets.empty() && SS.undo.cnt == undos);
    CHECK_TRUE(Unmoved(was) && !Drives(arm.tipX));

    // With the joints a set, the tip is complete; but the tip and a joint,
    // too many; and a joint alone, or the tip's x alone, a freedom short.
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.shoulderAngle, arm.elbowAngle }));
    check = SS.CheckDriveSet(hg, { arm.tipX.v, arm.tipY.v }, -1);
    CHECK_TRUE(check.fit == SolveSpaceUI::DriveSetFit::COMPLETE);
    check = SS.CheckDriveSet(hg, { arm.tipX.v, arm.tipY.v, arm.shoulderAngle.v }, -1);
    CHECK_TRUE(check.fit == SolveSpaceUI::DriveSetFit::TOO_MANY);
    check = SS.CheckDriveSet(hg, { arm.shoulderAngle.v }, -1);
    CHECK_TRUE(check.fit == SolveSpaceUI::DriveSetFit::FREEDOM_LEFT && check.dof == 1);
    CHECK_FALSE(SS.NewDriveSet(hg, { arm.shoulderAngle }));
    CHECK_FALSE(SS.NewDriveSet(hg, { arm.tipX }));
    CHECK_TRUE(G()->driveSets.size() == 1);
    // A joint, and the lower link's length, which drives only as the set
    // does: the elbow's freedom left.
    check = SS.CheckDriveSet(hg, { arm.shoulderAngle.v, arm.lowerLength.v }, -1);
    CHECK_TRUE(check.fit == SolveSpaceUI::DriveSetFit::FREEDOM_LEFT && check.dof == 1);

    // A plain angle can't be in one, nor a design variable, nor what follows
    // a joint; and nothing selected makes nothing.
    CHECK_FALSE(SS.NewDriveSet(hg, {}));
    Get(arm.lowerLength)->designVar = 1;
    check = SS.CheckDriveSet(hg, { arm.lowerLength.v }, -1);
    CHECK_TRUE(check.fit == SolveSpaceUI::DriveSetFit::CANT_DRIVE && check.cant == arm.lowerLength);
    CHECK_FALSE(SS.NewDriveSet(hg, { arm.lowerLength }));
    Get(arm.lowerLength)->designVar = 0;
    CHECK_TRUE(G()->driveSets.size() == 1);
}

// Singular where the arm is, straight out, where the tip's x and y don't each
// take a freedom: made, to drive elsewhere, but not switched to there; and
// once the arm is bent, it is.
TEST_CASE(drive_set_singular_here) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 0, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.shoulderAngle, arm.elbowAngle }));
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.tipX, arm.tipY }));
    CHECK_TRUE(G()->driveSets.size() == 2 && G()->activeDriveSet == 1);
    const auto &checks = SS.DriveSetChecks(hg);
    CHECK_TRUE(checks.size() == 2);
    CHECK_TRUE(checks[1].fit == SolveSpaceUI::DriveSetFit::SINGULAR_HERE);
    int undos = SS.undo.cnt;
    auto was = Points();
    CHECK_FALSE(SS.SwitchDriveSet(hg, 2));
    CHECK_TRUE(G()->activeDriveSet == 1 && SS.undo.cnt == undos && Unmoved(was));
    CHECK_TRUE(Drives(arm.elbowAngle) && !Drives(arm.tipX));
    // Nor is it the next, which is the free set, then.
    CHECK_TRUE(SS.NextDriveSet(hg));
    CHECK_TRUE(G()->activeDriveSet == 0);
    CHECK_TRUE(SS.SwitchDriveSet(hg, 1));

    // Bent, it drives.
    SetValue(arm.elbowAngle, 40);
    CHECK_TRUE(SS.DriveSetChecks(hg)[1].fit == SolveSpaceUI::DriveSetFit::COMPLETE);
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    CHECK_TRUE(G()->activeDriveSet == 2 && Solved());
}

// Next: the one after, of those that can drive here, then the free set, and
// round again.
TEST_CASE(drive_set_next) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmWithSets();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(G()->activeDriveSet == 1);
    CHECK_TRUE(SS.NextDriveSet(hg));
    CHECK_TRUE(G()->activeDriveSet == 2);
    CHECK_TRUE(SS.NextDriveSet(hg));
    CHECK_TRUE(G()->activeDriveSet == 0);
    CHECK_TRUE(SS.NextDriveSet(hg));
    CHECK_TRUE(G()->activeDriveSet == 1);
    CHECK_TRUE(Drives(arm.shoulderAngle));
    // From the menu, too.
    MotionWindow::MenuMotion(Command::MOTION_DRIVE_SET_NEXT);
    CHECK_TRUE(G()->activeDriveSet == 2);
}

// Undone, a switch is as it was, which set drives and its dimensions too;
// and done again. And saved, and loaded, the sets are as they were.
TEST_CASE(drive_sets_undone_and_saved) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmWithSets();
    hGroup hg = SS.GW.activeGroup;
    int undos = SS.undo.cnt;
    CHECK_TRUE(SS.RenameDriveSet(hg, 1, "tip"));
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    CHECK_TRUE(SS.undo.cnt == undos + 2);

    SS.UndoUndo();
    CHECK_TRUE(G()->activeDriveSet == 1);
    CHECK_TRUE(Drives(arm.shoulderAngle) && !Drives(arm.tipY));
    CHECK_TRUE(CloseTo(PointAt(arm.tip), Reach(30, 45, 10, 8)));
    SS.UndoRedo();
    CHECK_TRUE(G()->activeDriveSet == 2 && Drives(arm.tipY));
    // Undoing what was made undoes the set.
    SS.UndoUndo();
    SS.UndoUndo();
    CHECK_TRUE(G()->DriveSetName(1) == "set 2" && G()->activeDriveSet == 1);
    SS.UndoUndo();
    CHECK_TRUE(G()->driveSets.size() == 1 && G()->activeDriveSet == 1);
    SS.UndoRedo();
    SS.UndoRedo();
    SS.UndoRedo();
    CHECK_TRUE(G()->driveSets.size() == 2 && G()->DriveSetName(1) == "tip");
    CHECK_TRUE(G()->activeDriveSet == 2);
    // Driven by where the tip is, then.
    Vector moved = Reach(30, 45, 10, 8).Plus(Vector::From(-2, 1, 0));
    SetTipTo(arm, moved);
    CHECK_TRUE(Solved() && CloseTo(PointAt(arm.tip), moved));

    // Saved, with the joints the last to drive before the free set.
    CHECK_TRUE(SS.SwitchDriveSet(hg, 1));
    CHECK_TRUE(SS.SwitchDriveSet(hg, 0));
    Platform::Path saved = helper->GetAssetPath(__FILE__, "sets.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(saved));
    CHECK_TRUE(SS.LoadFromFile(saved));
    SS.AfterNewFile();
    StubUndoMenus();
    Group *g = SK.GetGroup(hg);
    CHECK_TRUE(g->driveSets.size() == 2);
    CHECK_TRUE(g->DriveSetName(0) == "set 1" && g->DriveSetName(1) == "tip");
    CHECK_TRUE(g->DriveSetHas(0, arm.shoulderAngle.v) && g->DriveSetHas(0, arm.elbowAngle.v));
    CHECK_TRUE(g->DriveSetHas(1, arm.tipX.v) && g->DriveSetHas(1, arm.tipY.v));
    CHECK_TRUE(g->activeDriveSet == 0 && g->lastDriveSet == 1);
    CHECK_TRUE(g->DriveSetDriving() == 0 && g->solved.dof == 2);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), moved));

    // What a newer version might write of a set is passed by, with the rest.
    std::string data;
    CHECK_TRUE(ReadFile(saved, &data));
    size_t at = data.find("AddDriveSet");
    CHECK_TRUE(at != std::string::npos);
    data.insert(at, "DriveSet.somethingNewer=1\n");
    CHECK_TRUE(WriteFile(saved, data));
    CHECK_TRUE(SS.LoadFromFile(saved));
    SS.AfterNewFile();
    CHECK_TRUE(SS.fileLoadUnknown == 1 && !SS.fileLoadError);
    CHECK_TRUE(SK.GetGroup(hg)->driveSets.size() == 2);
    RemoveFile(saved);
}

// A set's dimensions, made those selected; and a set deleted, its dimensions
// that are in no other set driving or measuring as they did. A dimension
// deleted is taken out of its sets, and a set left with none, deleted.
TEST_CASE(drive_set_changed_and_deleted) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmWithSets();
    hGroup hg = SS.GW.activeGroup;
    // The tip's set of the tip's y and the elbow: complete too.
    CHECK_TRUE(SS.SetDriveSetDimensions(hg, 1, { arm.tipY, arm.shoulderAngle }));
    CHECK_TRUE(G()->DriveSetHas(1, arm.tipY.v) && !G()->DriveSetHas(1, arm.tipX.v));
    // The tip's x is in no set, and measures, as it did.
    CHECK_FALSE(Get(arm.tipX)->InDriveSet() || Drives(arm.tipX));
    CHECK_TRUE(G()->activeDriveSet == 1);
    auto was = Points();
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    CHECK_TRUE(Unmoved(was) && G()->solved.dof == 0);
    CHECK_TRUE(Drives(arm.shoulderAngle) && Drives(arm.tipY) && !Drives(arm.elbowAngle));
    // Not to what isn't complete.
    CHECK_FALSE(SS.SetDriveSetDimensions(hg, 1, { arm.tipY }));

    // The one that drives, deleted: what was only in it drives as it did,
    // and the rest of the sets only measure, as the free set has them.
    CHECK_TRUE(SS.DeleteDriveSet(hg, 1));
    CHECK_TRUE(G()->driveSets.size() == 1 && G()->activeDriveSet == 0);
    CHECK_TRUE(Drives(arm.tipY) && !Get(arm.tipY)->InDriveSet());
    CHECK_FALSE(Drives(arm.shoulderAngle) || Drives(arm.elbowAngle));
    CHECK_TRUE(Unmoved(was) && Solved());
    // The joints can't drive now, with the tip's y driving still.
    CHECK_FALSE(SS.SwitchDriveSet(hg, 1));

    // A dimension of a set deleted is taken out of it; the last of it, the
    // set too, and with it, the free set.
    SK.constraint.RemoveById(arm.elbowAngle);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->driveSets.size() == 1 && G()->driveSets[0].dims.size() == 1);
    SK.constraint.RemoveById(arm.shoulderAngle);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->driveSets.empty() && G()->activeDriveSet == 0 && G()->lastDriveSet == 0);
}

// What would make one of a set's dimensions drive, or only measure, by
// itself, is refused: which set drives says that. Nor can it be made a design
// variable, nor follow a joint.
TEST_CASE(drive_set_decides_whether_it_drives) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmWithSets();
    int undos = SS.undo.cnt;
    RunCommand({ arm.tipX }, Command::REFERENCE);
    CHECK_FALSE(Drives(arm.tipX));
    RunCommand({ arm.shoulderAngle }, Command::REFERENCE);
    CHECK_TRUE(Drives(arm.shoulderAngle));
    TextWindow::ScreenToggleConstraintReference(0, arm.elbowAngle.v);
    TextWindow::ScreenConstraintToggleReference(0, arm.elbowAngle.v);
    CHECK_TRUE(Drives(arm.elbowAngle));
    CHECK_TRUE(SS.undo.cnt == undos);
    CHECK_FALSE(Get(arm.shoulderAngle)->CanBeDesignVariable());
    // Following the shoulder, the elbow is refused.
    RunCommand({ arm.shoulderAngle, arm.elbowAngle }, Command::RATIO);
    CHECK_TRUE(Get(arm.elbowAngle)->jointLeader.v == 0);
    // But one in no set, as a link's length, is as it was.
    CHECK_TRUE(Get(arm.upperLength)->CanBeDesignVariable());
    RunCommand({ arm.lowerLength }, Command::REFERENCE);
    CHECK_FALSE(Drives(arm.lowerLength));
}

// Poses taught out of pose mode: the move to each is driven by the set that
// drives, its own dimensions driving and the rest of the sets' free; so by
// the joints, each turning evenly, or by the tip, going straight. While the
// free set drives, by the set that drove last; and nothing's added to drive
// them, as the free set's freedoms would otherwise have.
TEST_CASE(drive_set_drives_the_moves_taught) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmWithSets();
    hGroup hg = SS.GW.activeGroup;
    int constraints = SK.constraint.n;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 50);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    // Then by the tip.
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    Vector b = PointAt(arm.tip);
    SetTipTo(arm, b.Plus(Vector::From(6, -4, 0)));
    Vector c = PointAt(arm.tip);
    CHECK_TRUE(CloseTo(c, b.Plus(Vector::From(6, -4, 0))));
    SS.TeachPose(hg, 2);
    // Then dragged in the free set, which the tip drove last before.
    CHECK_TRUE(SS.SwitchDriveSet(hg, 0));
    DragPointTo(arm.tip, Reach(10, 30, 10, 8));
    Vector d = PointAt(arm.tip);
    CHECK_TRUE(d.Minus(Reach(10, 30, 10, 8)).Magnitude() < 1e-3);
    SS.TeachPose(hg, 3);
    CHECK_TRUE(G()->PoseCount() == 4);
    CHECK_TRUE(SK.constraint.n == constraints);

    for(int to : { 1 }) {
        CHECK_TRUE(Get(arm.shoulderAngle)->PoseStateIn(to) == Constraint::POSE_DRIVES);
        CHECK_TRUE(Get(arm.elbowAngle)->PoseStateIn(to) == Constraint::POSE_DRIVES);
        CHECK_TRUE(Get(arm.tipX)->PoseStateIn(to) == Constraint::POSE_FREE);
        CHECK_TRUE(Get(arm.tipY)->PoseStateIn(to) == Constraint::POSE_FREE);
    }
    for(int to : { 2, 3 }) {
        CHECK_TRUE(Get(arm.shoulderAngle)->PoseStateIn(to) == Constraint::POSE_FREE);
        CHECK_TRUE(Get(arm.elbowAngle)->PoseStateIn(to) == Constraint::POSE_FREE);
        CHECK_TRUE(Get(arm.tipX)->PoseStateIn(to) == Constraint::POSE_DRIVES);
        CHECK_TRUE(Get(arm.tipY)->PoseStateIn(to) == Constraint::POSE_DRIVES);
    }
    // The lengths, in no set, held as they're taught.
    CHECK_TRUE(Get(arm.upperLength)->PoseStateIn(2) == Constraint::POSE_HELD);

    // In pose mode: by the joints, halfway, each joint halfway; by the tip,
    // halfway, the tip halfway along the straight line.
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
    CHECK_TRUE(Solved());
    CHECK_TRUE(Close(Get(arm.shoulderAngle)->valA, 40));
    CHECK_TRUE(Close(Get(arm.elbowAngle)->valA, 52.5));
    CHECK_TRUE(SS.MovePoseTo(hg, 1.5));
    CHECK_TRUE(Solved());
    CHECK_TRUE(CloseTo(PointAt(arm.tip), b.Plus(c).ScaledBy(0.5)));
    CHECK_TRUE(SS.MovePoseTo(hg, 2.25));
    CHECK_TRUE(CloseTo(PointAt(arm.tip), c.Plus(d.Minus(c).ScaledBy(0.25))));
    // Each move by the set that drives it, as it says.
    CHECK_TRUE(G()->MoveDriveSet(1) == 1);
    CHECK_TRUE(G()->MoveDriveSet(2) == 2 && G()->MoveDriveSet(3) == 2);
    CHECK_TRUE(G()->activeDriveSet == 0);
}

// Two poses taught by the joints, the move between them by the joints too;
// in pose mode, at S.
static Arm ArmPosed(double s) {
    Arm arm = ArmWithSets();
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 50);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, s);
    return arm;
}

// The tip, at each step of the move, as far from the straight line between
// where it is at each end as it's most.
static double FarthestOffStraight(const Arm &arm) {
    hGroup hg = SS.GW.activeGroup;
    SS.MovePoseTo(hg, 0);
    Vector a = PointAt(arm.tip);
    SS.MovePoseTo(hg, 1);
    Vector b = PointAt(arm.tip);
    double most = 0;
    for(int i = 1; i < 10; i++) {
        SS.MovePoseTo(hg, i / 10.0);
        most = max(most, PointAt(arm.tip).DistanceToLine(a, b.Minus(a)));
    }
    return most;
}

// In pose mode, a set switched to drives the move whose drivers are chosen,
// which then takes its path: by the tip, straight; by the joints, each
// turning evenly. At either end of it, where it goes from and to, nothing
// moves; part way along, the group goes to where the new path has it. Which
// drives out of pose mode is as it was. Undoable, as any change of a move's
// drivers is.
TEST_CASE(drive_set_switches_a_move_in_pose_mode) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmPosed(1);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(G()->PoseModeActive() && Solved());
    CHECK_TRUE(G()->PoseDriversTo(G()->poseS) == 1);
    CHECK_TRUE(G()->MoveDriveSet(1) == 1);
    // By the joints, the tip's way is curved.
    double curved = FarthestOffStraight(arm);
    CHECK_TRUE(curved > 0.1);

    SS.MovePoseTo(hg, 1);
    auto was = Points();
    int undos = SS.undo.cnt;
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    CHECK_TRUE(SS.undo.cnt == undos + 1);
    // As near as the solver gets, since the tip's values at B are as it was
    // taught there, where it was solved by the joints.
    CHECK_TRUE(Unmoved(was, LENGTH_EPS) && Solved());
    CHECK_TRUE(G()->MoveDriveSet(1) == 2);
    CHECK_TRUE(Get(arm.tipX)->PoseStateIn(1) == Constraint::POSE_DRIVES);
    CHECK_TRUE(Get(arm.tipY)->PoseStateIn(1) == Constraint::POSE_DRIVES);
    CHECK_TRUE(Get(arm.shoulderAngle)->PoseStateIn(1) == Constraint::POSE_FREE);
    CHECK_TRUE(Get(arm.elbowAngle)->PoseStateIn(1) == Constraint::POSE_FREE);
    // The lengths, in no set, as they were.
    CHECK_TRUE(Get(arm.upperLength)->PoseStateIn(1) == Constraint::POSE_HELD);
    // And out of pose mode, the joints drive still.
    CHECK_TRUE(G()->activeDriveSet == 1 && Drives(arm.shoulderAngle) && !Drives(arm.tipX));

    // Straight now, between the same ends.
    CHECK_TRUE(FarthestOffStraight(arm) < 1e-6);
    SS.MovePoseTo(hg, 0);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), Reach(30, 45, 10, 8)));
    CHECK_TRUE(Close(Get(arm.shoulderAngle)->valA, 30) && Close(Get(arm.elbowAngle)->valA, 45));
    SS.MovePoseTo(hg, 1);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), Reach(50, 60, 10, 8)));
    CHECK_TRUE(Close(Get(arm.shoulderAngle)->valA, 50) && Close(Get(arm.elbowAngle)->valA, 60));
    // Half way, the tip half way along the line, and the joints not half way.
    SS.MovePoseTo(hg, 0.5);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), Reach(30, 45, 10, 8).Plus(Reach(50, 60, 10, 8))
                                             .ScaledBy(0.5)));
    CHECK_FALSE(Close(Get(arm.shoulderAngle)->valA, 40));

    // Back to the joints, there: the group goes to where they have it.
    CHECK_TRUE(SS.SwitchDriveSet(hg, 1));
    CHECK_TRUE(Solved() && G()->MoveDriveSet(1) == 1);
    CHECK_TRUE(Close(Get(arm.shoulderAngle)->valA, 40));
    CHECK_TRUE(Close(Get(arm.elbowAngle)->valA, 52.5));
    CHECK_TRUE(CloseTo(PointAt(arm.tip), Reach(40, 52.5, 10, 8)));
    // Undone, by the tip again; and done again.
    SS.UndoUndo();
    CHECK_TRUE(G()->MoveDriveSet(1) == 2);
    SS.UndoRedo();
    CHECK_TRUE(G()->MoveDriveSet(1) == 1);
    // Switching to the one that drives it does nothing.
    undos = SS.undo.cnt;
    CHECK_TRUE(SS.SwitchDriveSet(hg, 1));
    CHECK_TRUE(SS.undo.cnt == undos);

    // Not the free set, which drives no move.
    CHECK_FALSE(SS.SwitchDriveSet(hg, 0));
    CHECK_TRUE(SS.undo.cnt == undos && G()->MoveDriveSet(1) == 1);
    // Next: the tip, and the joints again, with no free set between.
    CHECK_TRUE(SS.NextDriveSet(hg));
    CHECK_TRUE(G()->MoveDriveSet(1) == 2);
    MotionWindow::MenuMotion(Command::MOTION_DRIVE_SET_NEXT);
    CHECK_TRUE(G()->MoveDriveSet(1) == 1);

    // Driven by one of the sets' dimensions, and one of another's, chosen
    // so: then it's driven as none of the sets has it; or held through it.
    SS.SetPoseState(arm.elbowAngle, Constraint::POSE_FREE);
    SS.SetPoseState(arm.tipY, Constraint::POSE_DRIVES);
    CHECK_TRUE(Solved() && G()->MoveDriveSet(1) == -1);
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    CHECK_TRUE(G()->MoveDriveSet(1) == 2);
    SS.SetPoseState(arm.shoulderAngle, Constraint::POSE_HELD);
    CHECK_TRUE(G()->MoveDriveSet(1) == -1);
}

// Taught in pose mode, each pose a snapshot and then the next shaped: the
// move to the one just taught switched to the tip, while the next is shaped,
// which the tip's own dimensions then move; and that next, taught, is moved
// to as the move before it is, by the tip. And turned out of pose mode, part
// way along a move driven by the tip, nothing moves, and the joints drive as
// they did.
TEST_CASE(drive_set_of_a_move_taught_on) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = ArmWithSets();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 50);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    CHECK_TRUE(G()->PoseModeActive() && G()->PoseNext());
    CHECK_TRUE(G()->PoseDriversTo(G()->poseS) == 1 && G()->MoveDriveSet(1) == 1);
    auto was = Points();
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    CHECK_TRUE(G()->MoveDriveSet(1) == 2 && Unmoved(was) && G()->PoseNext());
    Vector b = PointAt(arm.tip), c = b.Plus(Vector::From(3, -2, 0));
    SetTipTo(arm, c);
    CHECK_TRUE(Solved() && CloseTo(PointAt(arm.tip), c));
    SS.TeachPose(hg, 2);
    CHECK_TRUE(G()->PoseCount() == 3 && G()->MoveDriveSet(2) == 2);
    // Nothing more shaped, done.
    SS.StopPoseEdit(hg);
    CHECK_TRUE(G()->PoseCount() == 3 && G()->PosesMove());
    SS.MovePoseTo(hg, 1.5);
    CHECK_TRUE(CloseTo(PointAt(arm.tip), b.Plus(c).ScaledBy(0.5)));

    was = Points();
    SS.SetPoseMode(hg, false);
    CHECK_TRUE(Unmoved(was) && Solved() && G()->solved.dof == 0);
    CHECK_TRUE(G()->activeDriveSet == 1 && Drives(arm.shoulderAngle) && !Drives(arm.tipX));
}

// In pose mode, a set made, or changed, is checked as it would drive the
// move whose drivers are chosen. Made, it drives that move only if no set
// did; changed, the moves it drove, it drives as it is now. Out of pose mode
// again, which drives is settled, as it would be had it been done there.
TEST_CASE(drive_sets_made_in_pose_mode) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 50);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0.5);
    CHECK_TRUE(G()->PoseModeActive());
    // The tip first is too many, with the joints, in no set, driving the
    // move; the joints first, then the tip.
    CHECK_FALSE(SS.NewDriveSet(hg, { arm.tipX, arm.tipY }));
    CHECK_TRUE(G()->driveSets.empty());
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.shoulderAngle, arm.elbowAngle }));
    CHECK_TRUE(G()->MoveDriveSet(1) == 1);
    auto was = Points();
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.tipX, arm.tipY }));
    CHECK_TRUE(G()->MoveDriveSet(1) == 1 && Unmoved(was));
    const auto &checks = SS.DriveSetChecks(hg);
    CHECK_TRUE(checks.size() == 2);
    CHECK_TRUE(checks[0].fit == SolveSpaceUI::DriveSetFit::COMPLETE);
    CHECK_TRUE(checks[1].fit == SolveSpaceUI::DriveSetFit::COMPLETE);
    // Nor is a set that would leave the move a freedom; nor one that leaves
    // out one of its dimensions that drives the move, which, in no set then,
    // would drive it still, as it did, and so be too many.
    CHECK_FALSE(SS.SetDriveSetDimensions(hg, 1, { arm.tipX }));
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    CHECK_FALSE(SS.SetDriveSetDimensions(hg, 1, { arm.tipX, arm.elbowAngle }));

    // But with the tip's y in another set too, of it and the elbow, the
    // tip's set made of its x and the elbow drives the move it drove, as it's
    // made now.
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.tipY, arm.elbowAngle }));
    CHECK_TRUE(G()->MoveDriveSet(1) == 2);
    CHECK_TRUE(SS.SetDriveSetDimensions(hg, 1, { arm.tipX, arm.elbowAngle }));
    CHECK_TRUE(G()->MoveDriveSet(1) == 2);
    CHECK_TRUE(Get(arm.tipX)->PoseStateIn(1) == Constraint::POSE_DRIVES);
    CHECK_TRUE(Get(arm.elbowAngle)->PoseStateIn(1) == Constraint::POSE_DRIVES);
    CHECK_TRUE(Get(arm.tipY)->PoseStateIn(1) == Constraint::POSE_FREE);
    CHECK_TRUE(Get(arm.shoulderAngle)->PoseStateIn(1) == Constraint::POSE_FREE);
    CHECK_TRUE(Solved());

    // The joints' set, while the joints drive the move, made of the
    // shoulder and the tip's y: it drives the move as that. Out of pose mode,
    // the joints drive, of which there's no set now; so out of pose mode
    // again, that set drives, from where everything is.
    CHECK_TRUE(SS.SwitchDriveSet(hg, 1));
    CHECK_TRUE(SS.SetDriveSetDimensions(hg, 0, { arm.shoulderAngle, arm.tipY }));
    CHECK_TRUE(G()->MoveDriveSet(1) == 1);
    CHECK_TRUE(Get(arm.tipY)->PoseStateIn(1) == Constraint::POSE_DRIVES);
    CHECK_TRUE(Get(arm.elbowAngle)->PoseStateIn(1) == Constraint::POSE_FREE);
    CHECK_TRUE(G()->DriveSetDriving() == -1);
    SS.MovePoseTo(hg, 1);
    was = Points();
    SS.SetPoseMode(hg, false);
    CHECK_TRUE(Unmoved(was, LENGTH_EPS) && Solved() && G()->solved.dof == 0);
    CHECK_TRUE(G()->DriveSetDriving() == 1 && G()->activeDriveSet == 1);
    CHECK_TRUE(Drives(arm.shoulderAngle) && Drives(arm.tipY));
    CHECK_FALSE(Drives(arm.elbowAngle) || Drives(arm.tipX));
}

// In pose mode, where the group is singular, the tip's set can't drive the
// move, as out of pose mode it couldn't drive the group: straight out at A,
// the move from it isn't driven by the tip there; part way, it is.
TEST_CASE(drive_set_singular_in_a_move) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 0, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.shoulderAngle, arm.elbowAngle }));
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.tipX, arm.tipY }));
    SS.TeachPose(hg, 0);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    CHECK_TRUE(G()->PoseDriversTo(G()->poseS) == 1);
    CHECK_TRUE(SS.DriveSetChecks(hg)[1].fit == SolveSpaceUI::DriveSetFit::SINGULAR_HERE);
    int undos = SS.undo.cnt;
    CHECK_FALSE(SS.SwitchDriveSet(hg, 2));
    CHECK_FALSE(SS.NextDriveSet(hg));
    CHECK_TRUE(SS.undo.cnt == undos && G()->MoveDriveSet(1) == 1);
    SS.MovePoseTo(hg, 0.5);
    CHECK_TRUE(SS.DriveSetChecks(hg)[1].fit == SolveSpaceUI::DriveSetFit::COMPLETE);
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    CHECK_TRUE(G()->MoveDriveSet(1) == 2 && Solved());
}

// For the menu of dimensions selected, right-clicked: whether a set can be
// made of them, and if not why, in a few words; and the sets they're in, to
// switch to, each that can't drive here saying why. In pose mode, of the
// move whose drivers are chosen, without the free set.
TEST_CASE(drive_sets_from_the_menu) {
    CHECK_LOAD("workplane.slvs");
    Arm arm = MakeArm(30, 0, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.NewDriveSetWhyNot(hg, { arm.shoulderAngle, arm.elbowAngle }).empty());
    CHECK_TRUE(SS.NewDriveSetWhyNot(hg, { arm.tipX, arm.tipY }) == "too many would drive");
    // In no set yet, so nothing to switch to.
    CHECK_TRUE(SS.DriveSetChoices(hg, { arm.shoulderAngle }).empty());
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.shoulderAngle, arm.elbowAngle }));
    CHECK_TRUE(SS.NewDriveSetWhyNot(hg, { arm.elbowAngle, arm.shoulderAngle }) ==
               "\xe2\x80\x9cset 1\xe2\x80\x9d already");
    CHECK_TRUE(SS.NewDriveSetWhyNot(hg, { arm.shoulderAngle }) == "1 freedom left");
    Get(arm.lowerLength)->designVar = 1;
    std::string name = Get(arm.lowerLength)->Name();
    CHECK_TRUE(SS.NewDriveSetWhyNot(hg, { arm.lowerLength }) ==
               "\xe2\x80\x9c" + name + "\xe2\x80\x9d can't drive");
    Get(arm.lowerLength)->designVar = 0;
    // Singular here, straight out, but made, to drive elsewhere.
    CHECK_TRUE(SS.NewDriveSetWhyNot(hg, { arm.tipX, arm.tipY }).empty());
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.tipX, arm.tipY }));
    CHECK_TRUE(G()->DriveSetName(1) == "set 2");

    // The tip's x is in the second; with a joint, both; and the free set.
    auto choices = SS.DriveSetChoices(hg, { arm.tipX });
    CHECK_TRUE(choices.size() == 2);
    CHECK_TRUE(choices[0].set == 2 && !choices[0].driving && choices[0].whyNot == "singular here");
    CHECK_TRUE(choices[1].set == 0 && !choices[1].driving && choices[1].whyNot.empty());
    choices = SS.DriveSetChoices(hg, { arm.tipX, arm.elbowAngle });
    CHECK_TRUE(choices.size() == 3);
    CHECK_TRUE(choices[0].set == 1 && choices[0].driving && choices[0].whyNot.empty());
    CHECK_TRUE(choices[1].set == 2 && choices[2].set == 0);
    // Bent, the tip can drive.
    SetValue(arm.elbowAngle, 40);
    choices = SS.DriveSetChoices(hg, { arm.tipX });
    CHECK_TRUE(choices[0].set == 2 && choices[0].whyNot.empty());
    CHECK_TRUE(SS.SwitchDriveSet(hg, choices[0].set));
    choices = SS.DriveSetChoices(hg, { arm.tipY });
    CHECK_TRUE(choices[0].driving && !choices[1].driving);

    // In pose mode, of the move A to B, and no free set; at A, straight out,
    // the tip can't drive it, but part way along it can.
    CHECK_TRUE(SS.SwitchDriveSet(hg, 1));
    SetValue(arm.elbowAngle, 0);
    SS.TeachPose(hg, 0);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    choices = SS.DriveSetChoices(hg, { arm.tipX, arm.shoulderAngle });
    CHECK_TRUE(choices.size() == 2);
    CHECK_TRUE(choices[0].set == 1 && choices[0].driving);
    CHECK_TRUE(choices[1].set == 2 && choices[1].whyNot == "singular here");
    SS.MovePoseTo(hg, 0.5);
    choices = SS.DriveSetChoices(hg, { arm.tipX });
    CHECK_TRUE(choices.size() == 1 && choices[0].whyNot.empty());
    CHECK_TRUE(SS.SwitchDriveSet(hg, choices[0].set));
    CHECK_TRUE(G()->MoveDriveSet(1) == 2);
}

namespace {
// The property browser and the motion window lay out their rows only with a
// canvas, which the headless build doesn't make; given one, they can be read,
// and clicked. Afterwards, what showing and clicking them changed is put back.
class WindowsShown {
public:
    WindowsShown() {
        SS.TW.canvas = std::make_shared<CairoPixmapRenderer>();
        SS.MW.canvas = std::make_shared<CairoPixmapRenderer>();
    }
    ~WindowsShown() {
        SS.TW.canvas = nullptr;
        SS.MW.canvas = nullptr;
        SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
        SS.TW.edit.meaning = TextWindow::Edit::NOTHING;
        SS.MW.edit.meaning = TextWindow::Edit::NOTHING;
        SS.TW.scrollPos = 0;
        SS.MW.scrollPos = 0;
    }
};
}

// A row of one, with anything but ASCII as '?'.
static std::string RowText(TextGridWindow *w, int r) {
    std::string s;
    for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
        uint32_t ch = w->text[r][c];
        s += (ch < 0x80) ? (char)ch : '?';
    }
    return s;
}

static int FindRow(TextGridWindow *w, const std::string &what, int from = 0) {
    for(int r = std::max(0, from); r < w->rows; r++) {
        if(RowText(w, r).find(what) != std::string::npos) return r;
    }
    return -1;
}

// Click there, as with the mouse, and show it again; or false, if it's not a
// link.
static bool ClickAt(TextGridWindow *w, int r, int c) {
    if(r < 0 || r >= w->rows || c < 0 || c >= TextGridWindow::MAX_COLS) return false;
    auto item = w->meta[r][c];
    if(item.link == TextGridWindow::NOT_A_LINK || !item.f) return false;
    w->hoveredRow = r;
    w->hoveredCol = c;
    item.f(item.link, item.data);
    SS.TW.Show();
    return true;
}

static bool Click(TextGridWindow *w, int r, const std::string &what) {
    if(r < 0) return false;
    size_t c = RowText(w, r).find(what);
    return c != std::string::npos && ClickAt(w, r, (int)c);
}

// In the property browser, above the dimensions: with none, a line to make
// one from what's selected; with some, the free set and each, which drives
// marked, each complete or not, and its dimensions, and to switch, change,
// rename and delete each.
TEST_CASE(drive_sets_listed) {
    CHECK_LOAD("workplane.slvs");
    WindowsShown shownWindows;
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    TextWindow *tw = &SS.TW;
    tw->GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    tw->Show();
    // On the home screen, only once there's one; on the group's page, always.
    CHECK_TRUE(FindRow(tw, " drive sets ") < 0);
    tw->shown.group = hg;
    tw->GoToScreen(TextWindow::Screen::GROUP_INFO);
    tw->Show();
    int r = FindRow(tw, " drive sets ");
    CHECK_TRUE(r >= 0 && RowText(tw, r).find("[new from selected]") != std::string::npos);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.shoulderAngle);
    SS.GW.MakeSelected(arm.elbowAngle);
    CHECK_TRUE(Click(tw, r, "[new from selected]"));
    CHECK_TRUE(G()->driveSets.size() == 1 && SS.GW.selection.IsEmpty());
    SS.GW.MakeSelected(arm.tipX);
    SS.GW.MakeSelected(arm.tipY);
    r = FindRow(tw, " drive sets ");
    CHECK_TRUE(Click(tw, r, "[new from selected]"));
    CHECK_TRUE(G()->driveSets.size() == 2);

    r = FindRow(tw, " drive sets ");
    CHECK_TRUE(RowText(tw, r + 1).find(" free ") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 1).find("driven by set 1") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 2).find(">set 1") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 2).find("complete") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 3).find(Get(arm.shoulderAngle)->Name()) != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 4).find("set 2") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 4).find("complete") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 5).find(Get(arm.tipX)->Name()) != std::string::npos);

    // Switched to by its name, and to the free set by its.
    CHECK_TRUE(Click(tw, r + 4, "set 2"));
    CHECK_TRUE(G()->activeDriveSet == 2);
    r = FindRow(tw, " drive sets ");
    CHECK_TRUE(RowText(tw, r + 4).find(">set 2") != std::string::npos);
    CHECK_TRUE(Click(tw, r + 1, "free"));
    CHECK_TRUE(G()->activeDriveSet == 0);
    r = FindRow(tw, " drive sets ");
    CHECK_TRUE(RowText(tw, r + 1).find(">free") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 1).find("driven by set 2") != std::string::npos);

    // Renamed, as typed.
    CHECK_TRUE(Click(tw, r + 4, "[rename]"));
    CHECK_TRUE(tw->edit.meaning == TextWindow::Edit::DRIVE_SET_NAME);
    tw->EditControlDone("tip");
    CHECK_TRUE(G()->DriveSetName(1) == "tip");
    // Its dimensions, those selected.
    tw->Show();
    r = FindRow(tw, " drive sets ");
    SS.GW.MakeSelected(arm.tipY);
    SS.GW.MakeSelected(arm.shoulderAngle);
    CHECK_TRUE(Click(tw, r + 4, "[set to selected]"));
    CHECK_TRUE(G()->DriveSetHas(1, arm.shoulderAngle.v) && !G()->DriveSetHas(1, arm.tipX.v));

    // On the home screen too, now.
    tw->GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    tw->Show();
    CHECK_TRUE(FindRow(tw, " drive sets ") >= 0);
    // And the dimension's own page says which sets it's in.
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.shoulderAngle);
    tw->Show();
    CHECK_TRUE(FindRow(tw, "in the drive sets set 1, tip") >= 0);
    SS.GW.ClearSelection();

    // Deleted.
    tw->shown.group = hg;
    tw->GoToScreen(TextWindow::Screen::GROUP_INFO);
    tw->Show();
    r = FindRow(tw, " drive sets ");
    CHECK_TRUE(Click(tw, r + 4, "[delete]"));
    CHECK_TRUE(G()->driveSets.size() == 1);
}

// In pose mode, the sets are listed as they'd drive the move whose drivers
// are chosen, which drives it marked; another clicked drives it instead, but
// not the free set, which drives no move. And each pose's move says which
// drives it.
TEST_CASE(drive_sets_listed_in_pose_mode) {
    CHECK_LOAD("workplane.slvs");
    WindowsShown shownWindows;
    Arm arm = ArmPosed(1);
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.RenameDriveSet(hg, 0, "joints"));
    CHECK_TRUE(SS.RenameDriveSet(hg, 1, "tip"));
    TextWindow *tw = &SS.TW;
    tw->shown.group = hg;
    tw->GoToScreen(TextWindow::Screen::GROUP_INFO);
    tw->Show();
    // The move whose drivers are chosen, on the heading's line, so that the
    // sets stay where they are as it changes.
    int r = FindRow(tw, " drive sets ");
    CHECK_TRUE(r >= 0);
    CHECK_TRUE(RowText(tw, r).find("the move A to B") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 1).find("drives no move") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 2).find(">joints") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 2).find("complete") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 4).find("tip") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 4).find("complete") != std::string::npos);
    CHECK_TRUE(FindRow(tw, "2 driving (joints)") > 0);

    // The tip clicked, it drives the move.
    CHECK_TRUE(Click(tw, r + 4, "tip"));
    CHECK_TRUE(G()->MoveDriveSet(1) == 2 && G()->activeDriveSet == 1);
    r = FindRow(tw, " drive sets ");
    CHECK_TRUE(RowText(tw, r + 4).find(">tip") != std::string::npos);
    CHECK_TRUE(FindRow(tw, "2 driving (tip)") > 0);
    // The free set isn't a link.
    CHECK_FALSE(Click(tw, r + 1, "free"));
    CHECK_TRUE(G()->MoveDriveSet(1) == 2);
    // Nor is the one that drives it.
    CHECK_FALSE(Click(tw, r + 4, "tip"));

    // Driven as none of them has it, it says so, on the same line.
    int rows = tw->rows;
    SS.SetPoseState(arm.tipX, Constraint::POSE_FREE);
    SS.SetPoseState(arm.elbowAngle, Constraint::POSE_DRIVES);
    CHECK_TRUE(Solved() && G()->MoveDriveSet(1) == -1);
    tw->Show();
    CHECK_TRUE(FindRow(tw, " drive sets ") == r);
    CHECK_TRUE(RowText(tw, r).find("driven as none of the sets has it") != std::string::npos);
    CHECK_TRUE(RowText(tw, r + 1).find("drives no move") != std::string::npos);
    CHECK_TRUE(FindRow(tw, "2 driving,") > 0);
    CHECK_TRUE(tw->rows == rows);
}

// The group's freedoms, shaken one at a time: a line drawn by itself, held
// upright, with its foot on the line the base is on, free to slide along it
// and to change its length, beside an arm that's fully driven. Each freedom
// wiggles the line alone, as far on the screen as any other, the arm still;
// between them, and once they've all been shown, everything is as it was.
// Anything else done, as a solve, or remembering for undo, puts it all back
// first. As a drive set would leave the group, the same; the sets as they were.
TEST_CASE(freedoms_shaken_one_at_a_time) {
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    Arm arm = ArmWithSets();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(Solved() && G()->solved.dof == 0);
    // Fully driven, there's nothing to shake.
    CHECK_FALSE(SS.ShakeFreedoms(hg));
    CHECK_FALSE(SS.freedomShake.shaking);

    hRequest line = AddLine(Vector::From(30, 0, 0), Vector::From(30, 10, 0));
    AddConstraint(Constraint::Type::PT_ON_LINE, line.entity(1), {}, arm.baseLine, {}, 0);
    AddConstraint(Constraint::Type::VERTICAL, {}, {}, line.entity(0), {}, 0);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Solved() && G()->solved.dof == 2);
    SS.GW.scale = 2;
    auto was = Points();
    auto onlyTheLineMoved = [&](double *most) {
        *most = 0;
        for(const auto &p : Points()) {
            double d = p.second.Minus(was[p.first]).Magnitude();
            bool ofLine = hEntity{ p.first }.isFromRequest() &&
                          hEntity{ p.first }.request() == line;
            if(!ofLine && d > 1e-9) return false;
            *most = max(*most, d);
        }
        return true;
    };

    CHECK_TRUE(SS.ShakeFreedoms(hg));
    CHECK_TRUE(SS.freedomShake.shaking && SS.freedomShake.freedoms.size() == 2);
    const double each = SolveSpaceUI::SHAKE_FOR + SolveSpaceUI::SHAKE_GAP;
    std::string name = SK.GetRequest(line)->DescriptionString();
    for(int k = 0; k < 2; k++) {
        // At the most it goes one way.
        CHECK_TRUE(SS.ShakeFreedomsAt(k * each + SolveSpaceUI::SHAKE_PERIOD / 4));
        CHECK_TRUE(SS.freedomShake.shown == k);
        double most;
        CHECK_TRUE(onlyTheLineMoved(&most));
        CHECK_TRUE(fabs(most - SolveSpaceUI::SHAKE_PIXELS / SS.GW.scale) < 1e-3);
        CHECK_TRUE(SS.freedomShake.freedoms[k].moves == name);
        // Still between one and the next.
        CHECK_TRUE(SS.ShakeFreedomsAt(k * each + SolveSpaceUI::SHAKE_FOR + 0.1));
        CHECK_TRUE(SS.freedomShake.shown == -1 && Unmoved(was, 1e-12));
    }
    // And once they've all been shown, as it was, exactly.
    CHECK_FALSE(SS.ShakeFreedomsAt(2 * each + 0.1));
    CHECK_FALSE(SS.freedomShake.shaking);
    CHECK_TRUE(Unmoved(was, 0));

    // A solve, mid-wiggle, from where everything was.
    CHECK_TRUE(SS.ShakeFreedoms(hg));
    CHECK_TRUE(SS.ShakeFreedomsAt(SolveSpaceUI::SHAKE_PERIOD / 4));
    CHECK_FALSE(Unmoved(was, 1e-6));
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_FALSE(SS.freedomShake.shaking);
    CHECK_TRUE(Solved() && Unmoved(was, 1e-9));
    was = Points();
    // Or an undo remembered.
    CHECK_TRUE(SS.ShakeFreedoms(hg));
    CHECK_TRUE(SS.ShakeFreedomsAt(each + SolveSpaceUI::SHAKE_PERIOD / 4));
    SS.UndoRemember();
    CHECK_FALSE(SS.freedomShake.shaking);
    CHECK_TRUE(Unmoved(was, 0));

    // As the tip's set would leave it: the line's again, and the sets as they
    // were after.
    CHECK_TRUE(SS.ShakeFreedoms(hg, 1));
    CHECK_TRUE(SS.freedomShake.freedoms.size() == 2 && SS.freedomShake.driveSet == 1);
    CHECK_TRUE(Drives(arm.shoulderAngle) && !Drives(arm.tipX));
    CHECK_TRUE(SS.ShakeFreedomsAt(SolveSpaceUI::SHAKE_PERIOD / 4));
    double most;
    CHECK_TRUE(onlyTheLineMoved(&most));
    SS.StopShakingFreedoms();
    CHECK_TRUE(Unmoved(was, 0));
}

// Undone, a line that was deleted with what held it to the arm comes back,
// and undone again, it's gone; each time with the property browser, which
// shows the sets, shown again before the sketch is made from what's undone,
// its lines and curves still as they were. The sets checked as they then
// are, once it's made, not before, from lines and curves that aren't there.
// Out of pose mode, and in it.
TEST_CASE(drive_sets_undone_with_lines_back_or_gone) {
    for(bool posing : { false, true }) {
        CHECK_LOAD("workplane.slvs");
        Arm arm = ArmWithSets();
        hGroup hg = SS.GW.activeGroup;
        if(posing) {
            SS.TeachPose(hg, 0);
            SetValue(arm.shoulderAngle, 60);
            SS.TeachPose(hg, 1);
            SS.SetPoseMode(hg, true);
            CHECK_TRUE(G()->PoseModeActive());
        }
        SS.TW.Show();
        std::vector<SolveSpaceUI::DriveSetCheck> was = SS.DriveSetChecks(hg);
        CHECK_TRUE(was.size() == 2);
        SS.UndoRemember();
        hRequest across = AddLine(PointAt(arm.elbow), PointAt(arm.tip));
        Constraint::ConstrainCoincident(across.entity(1), arm.elbow);
        Constraint::ConstrainCoincident(across.entity(2), arm.tip);
        SS.MarkGroupDirty(hg);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        SS.TW.Show();
        CHECK_TRUE(SS.DriveSetChecks(hg).size() == 2);
        SS.UndoRemember();
        SK.request.RemoveById(across);
        SS.MarkGroupDirty(hg);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        CHECK_TRUE(SK.entity.FindByIdNoOops(across.entity(0)) == NULL);
        SS.TW.Show();

        // Back, the line and what holds it.
        SS.UndoUndo();
        CHECK_TRUE(SK.entity.FindByIdNoOops(across.entity(0)) != NULL);
        SS.TW.Show();
        std::vector<SolveSpaceUI::DriveSetCheck> back = SS.DriveSetChecks(hg);
        CHECK_TRUE(back.size() == 2);
        for(size_t i = 0; i < back.size() && i < was.size(); i++) {
            CHECK_TRUE(back[i].fit == was[i].fit && back[i].dof == was[i].dof);
        }
        // And gone, as before it was drawn.
        SS.UndoUndo();
        CHECK_TRUE(SK.entity.FindByIdNoOops(across.entity(0)) == NULL);
        SS.TW.Show();
        CHECK_TRUE(SS.DriveSetChecks(hg).size() == 2);
        SS.UndoRedo();
        SS.UndoRedo();
        CHECK_TRUE(SK.entity.FindByIdNoOops(across.entity(0)) == NULL);
        SS.TW.Show();
        CHECK_TRUE(SS.DriveSetChecks(hg).size() == 2);
    }
}
