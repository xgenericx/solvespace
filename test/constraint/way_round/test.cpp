#include "solvespace.h"

#include "harness.h"

// A parallel, a perpendicular, and an angle that isn't a joint angle, each in
// a workplane, kept the way round it was when first solved: so that solved
// from far off, as when a motion set is chosen, or a drag jumps, it comes back
// round rather than going on to the mirror image, which its equation alone
// would be as happy with; and flipped the other way round only when asked.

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

static hConstraint AddConstraint(Constraint::Type type, hEntity entityA, hEntity entityB,
                                 double value = 0) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = type;
    c.entityA = entityA;
    c.entityB = entityB;
    c.valA = value;
    return Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
}

static Constraint *Get(hConstraint hc) {
    return SK.GetConstraint(hc);
}

static bool Solved() {
    return SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay();
}

static void Regenerate() {
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static void RunCommand(hConstraint hc, Command cmd) {
    StubUndoMenus();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(hc);
    Constraint::MenuConstrain(cmd);
    SS.GW.ClearSelection();
    Regenerate();
}

// A ground line along x, both ends where they are; and an arm from the
// ground's start, as long as it is, its other end free, so that only which
// way it points is left to be held, turned to start by degrees.
struct Pair {
    hRequest    ground, arm;
};
static Pair MakePair(double degrees) {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    Regenerate();
    Pair p;
    p.ground = AddLine(Vector::From(0, 0, 0), Vector::From(10, 0, 0));
    double a = degrees * PI / 180;
    p.arm = AddLine(Vector::From(0, 0, 0), Vector::From(10 * cos(a), 10 * sin(a), 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, p.ground.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(p.ground.entity(1), p.arm.entity(1));
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = Constraint::Type::PT_PT_DISTANCE;
    c.ptA = p.arm.entity(1);
    c.ptB = p.arm.entity(2);
    c.valA = 10;
    Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    Regenerate();
    return p;
}

// Which way the arm points, in degrees from the ground, within (-180, 180].
static double ArmAngle(const Pair &p) {
    Vector d = PointAt(p.arm.entity(2)).Minus(PointAt(p.arm.entity(1)));
    return atan2(d.y, d.x) * 180 / PI;
}

// The arm put to point another way, as a motion set or a drag might put it,
// and solved from there.
static void PutArm(const Pair &p, double degrees) {
    double a = degrees * PI / 180;
    SK.GetEntity(p.arm.entity(2))->PointForceTo(Vector::From(10 * cos(a), 10 * sin(a), 0));
    Regenerate();
}

static bool Near(double a, double b) {
    double d = fmod(fabs(a - b), 360);
    return std::min(d, 360 - d) < 1e-6;
}

// A parallel, solved from anywhere but exactly back round, comes back to the
// way it was, even from past a quarter turn, nearer the other way; and from
// half a turn round, exactly the other way, where the equation of old was
// already solved.
TEST_CASE(parallel_comes_back_round) {
    CHECK_LOAD("workplane.slvs");
    Pair p = MakePair(5);
    hConstraint par = AddConstraint(Constraint::Type::PARALLEL, p.ground.entity(0), p.arm.entity(0));
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(Get(par)->sense == 1);
    CHECK_TRUE(Near(ArmAngle(p), 0));
    for(double from : { 100.0, 150.0, -170.0, 180.0, -60.0 }) {
        PutArm(p, from);
        CHECK_TRUE(Solved());
        CHECK_TRUE(Near(ArmAngle(p), 0));
    }
    // And drawn the opposite way, kept so.
    CHECK_LOAD("workplane.slvs");
    p = MakePair(175);
    par = AddConstraint(Constraint::Type::PARALLEL, p.ground.entity(0), p.arm.entity(0));
    Regenerate();
    CHECK_TRUE(Get(par)->sense == -1);
    CHECK_TRUE(Near(ArmAngle(p), 180));
    for(double from : { 80.0, 30.0, 0.0, -10.0 }) {
        PutArm(p, from);
        CHECK_TRUE(Solved());
        CHECK_TRUE(Near(ArmAngle(p), 180));
    }
}

// A perpendicular, the same: a quarter turn on, not back.
TEST_CASE(perpendicular_comes_back_round) {
    CHECK_LOAD("workplane.slvs");
    Pair p = MakePair(80);
    hConstraint perp = AddConstraint(Constraint::Type::PERPENDICULAR, p.ground.entity(0),
                                     p.arm.entity(0));
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(Get(perp)->sense == 1);
    CHECK_TRUE(Near(ArmAngle(p), 90));
    for(double from : { -80.0, -90.0, -150.0, 170.0, 10.0 }) {
        PutArm(p, from);
        CHECK_TRUE(Solved());
        CHECK_TRUE(Near(ArmAngle(p), 90));
    }
}

// An angle, the same, not its mirror image; and changed, through a half turn
// and on, rather than back the way it came, the value as it's turned.
TEST_CASE(angle_comes_back_round) {
    CHECK_LOAD("workplane.slvs");
    Pair p = MakePair(-35);
    hConstraint ang = AddConstraint(Constraint::Type::ANGLE, p.ground.entity(0), p.arm.entity(0), 40);
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(Get(ang)->sense == -1);
    CHECK_TRUE(Near(ArmAngle(p), -40));
    for(double from : { 40.0, 35.0, 120.0, 180.0, -100.0 }) {
        PutArm(p, from);
        CHECK_TRUE(Solved());
        CHECK_TRUE(Near(ArmAngle(p), -40));
    }
    for(double value : { 170.0, 190.0, 260.0 }) {
        Get(ang)->valA = value;
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(Near(ArmAngle(p), -value));
        // And measured as turned, the same.
        Constraint c = *Get(ang);
        c.ModifyToSatisfy();
        CHECK_TRUE(fabs(c.valA - value) < 1e-6);
    }
}

// Flipped the other way round, and back, each solved so; undone too.
TEST_CASE(flipped_the_other_way_round) {
    CHECK_LOAD("workplane.slvs");
    Pair p = MakePair(5);
    hConstraint par = AddConstraint(Constraint::Type::PARALLEL, p.ground.entity(0), p.arm.entity(0));
    Regenerate();
    RunCommand(par, Command::FLIP_WAY_ROUND);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Get(par)->sense == -1);
    CHECK_TRUE(Near(ArmAngle(p), 180));
    RunCommand(par, Command::FLIP_WAY_ROUND);
    CHECK_TRUE(Near(ArmAngle(p), 0));

    CHECK_LOAD("workplane.slvs");
    p = MakePair(30);
    hConstraint ang = AddConstraint(Constraint::Type::ANGLE, p.ground.entity(0), p.arm.entity(0), 30);
    Regenerate();
    RunCommand(ang, Command::FLIP_WAY_ROUND);
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(ArmAngle(p), -30));
    SS.UndoUndo();
    Regenerate();
    CHECK_TRUE(Get(ang)->sense == 1);
    CHECK_TRUE(Near(ArmAngle(p), 30));
}

// The other supplementary angle leaves the sketch where it is, as ever: kept
// the other way round, from back along the ground.
TEST_CASE(other_supplementary_leaves_it) {
    CHECK_LOAD("workplane.slvs");
    Pair p = MakePair(-50);
    hConstraint ang = AddConstraint(Constraint::Type::ANGLE, p.ground.entity(0), p.arm.entity(0), 50);
    Regenerate();
    CHECK_TRUE(Get(ang)->sense == -1);
    RunCommand(ang, Command::OTHER_ANGLE);
    CHECK_TRUE(Solved());
    CHECK_TRUE(fabs(Get(ang)->valA - 130) < 1e-6);
    CHECK_TRUE(Near(ArmAngle(p), -50));
    PutArm(p, 50);
    CHECK_TRUE(Near(ArmAngle(p), -50));
}

// From a file from before, which doesn't say, kept the way it is: nothing
// moves, the opposite way included; and saved, said.
TEST_CASE(from_before_kept_as_it_is) {
    CHECK_LOAD("workplane.slvs");
    Pair p = MakePair(180);
    hConstraint par = AddConstraint(Constraint::Type::PARALLEL, p.ground.entity(0), p.arm.entity(0));
    Get(par)->sense = 0;
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(Get(par)->sense == -1);
    CHECK_TRUE(Near(ArmAngle(p), 180));
    Platform::Path path = helper->GetAssetPath(__FILE__, "kept.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    std::string data;
    CHECK_TRUE(ReadFile(path, &data));
    CHECK_TRUE(data.find("Constraint.sense=-1") != std::string::npos);
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_TRUE(Get(par)->sense == -1);
    PutArm(p, 20);
    CHECK_TRUE(Near(ArmAngle(p), 180));
}

// Each motion set its own way round, as one can be another's mirror image:
// chosen, each comes up the way it was, and as saved; and a set with none
// kept, as from a file from before, the way it left the group.
TEST_CASE(each_motion_set_its_own_way) {
    CHECK_LOAD("workplane.slvs");
    Pair p = MakePair(5);
    hConstraint par = AddConstraint(Constraint::Type::PARALLEL, p.ground.entity(0), p.arm.entity(0));
    Regenerate();
    hGroup hg = SS.GW.activeGroup;
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/true));
    RunCommand(par, Command::FLIP_WAY_ROUND);
    CHECK_TRUE(Near(ArmAngle(p), 180));
    for(int round = 0; round < 2; round++) {
        CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(Get(par)->sense == 1);
        CHECK_TRUE(Near(ArmAngle(p), 0));
        CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
        Regenerate();
        CHECK_TRUE(Solved());
        CHECK_TRUE(Get(par)->sense == -1);
        CHECK_TRUE(Near(ArmAngle(p), 180));
    }

    Platform::Path path = helper->GetAssetPath(__FILE__, "sets.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    hg = SS.GW.activeGroup;
    CHECK_TRUE(Near(ArmAngle(p), 180));
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    Regenerate();
    CHECK_TRUE(Near(ArmAngle(p), 0));

    // Kept by neither, it's the way each left it.
    for(Group::MotionSet &ms : SK.GetGroup(hg)->motionSets) ms.senses.clear();
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(ArmAngle(p), 180));
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    Regenerate();
    CHECK_TRUE(Near(ArmAngle(p), 0));
}

// A vertical line with a free end, in a group with poses, points the way it
// did, solved from pointing the other way; in one without, as before, either
// way. And a motion set that keeps no way round takes it from its first pose
// as taught, not from where another set left the line.
TEST_CASE(vertical_comes_back_round_with_poses) {
    CHECK_LOAD("workplane.slvs");
    Pair p = MakePair(80);
    hConstraint vert = AddConstraint(Constraint::Type::VERTICAL, p.arm.entity(0), Entity::NO_ENTITY);
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(ArmAngle(p), 90));
    CHECK_FALSE(Get(vert)->CanKeepSense());
    PutArm(p, -100);
    CHECK_TRUE(Near(ArmAngle(p), -90));
    PutArm(p, 100);

    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    Regenerate();
    CHECK_TRUE(Get(vert)->CanKeepSense());
    CHECK_TRUE(Get(vert)->sense == 1);
    for(double from : { -100.0, -80.0, 170.0, 10.0 }) {
        PutArm(p, from);
        CHECK_TRUE(Solved());
        CHECK_TRUE(Near(ArmAngle(p), 90));
    }

    // A second set, taught pointing down.
    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/false));
    RunCommand(vert, Command::FLIP_WAY_ROUND);
    CHECK_TRUE(Near(ArmAngle(p), -90));
    SS.TeachPose(hg, 0);
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    Regenerate();
    CHECK_TRUE(Near(ArmAngle(p), 90));
    // Neither keeping a way round, and the second with nowhere it left the
    // line: each its first pose's way.
    for(Group::MotionSet &ms : SK.GetGroup(hg)->motionSets) ms.senses.clear();
    SK.GetGroup(hg)->motionSets[1].params.clear();
    CHECK_TRUE(SS.SwitchMotionSet(hg, 1));
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(ArmAngle(p), -90));
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    Regenerate();
    CHECK_TRUE(Near(ArmAngle(p), 90));
}

// In 3d, as before: a parallel there isn't kept either way round.
TEST_CASE(not_in_3d) {
    CHECK_LOAD("workplane.slvs");
    Pair p = MakePair(5);
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = Entity::FREE_IN_3D;
    c.type = Constraint::Type::PARALLEL;
    c.entityA = p.ground.entity(0);
    c.entityB = p.arm.entity(0);
    CHECK_FALSE(c.CanKeepSense());
    c.workplane = SS.GW.ActiveWorkplane();
    CHECK_TRUE(c.CanKeepSense());
    c.type = Constraint::Type::ANGLE;
    c.jointAngle = 1;
    CHECK_FALSE(c.CanKeepSense());
}
