#include "solvespace.h"

#include "harness.h"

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

namespace {
// Two links meeting at a joint: link A runs from base to joint, link B from
// the joint to tip. Either may have been drawn the other way round.
struct Joint {
    hEntity base, joint, tip;
    hEntity linkA, linkB;
    hConstraint angle;
};
}

static Joint MakeJoint(double degrees, bool reverseA, bool reverseB,
                       Vector base = Vector::From(0, 0, 0)) {
    Vector joint = base.Plus(Vector::From(10, 0, 0));
    double rad = degrees*PI/180;
    Vector tip = joint.Plus(Vector::From(10*cos(rad), 10*sin(rad), 0));

    Joint j = {};
    hRequest ra = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    hRequest rb = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    j.linkA = ra.entity(0);
    j.linkB = rb.entity(0);
    hEntity aJoint = reverseA ? ra.entity(1) : ra.entity(2),
            bJoint = reverseB ? rb.entity(2) : rb.entity(1);
    j.base  = reverseA ? ra.entity(2) : ra.entity(1);
    j.tip   = reverseB ? rb.entity(1) : rb.entity(2);
    j.joint = aJoint;
    SK.GetEntity(j.base)->PointForceTo(base);
    SK.GetEntity(aJoint)->PointForceTo(joint);
    SK.GetEntity(bJoint)->PointForceTo(joint);
    SK.GetEntity(j.tip)->PointForceTo(tip);
    Constraint::ConstrainCoincident(aJoint, bJoint);

    Constraint c = {};
    c.type = Constraint::Type::ANGLE;
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.entityA = j.linkA;
    c.entityB = j.linkB;
    c.ModifyToSatisfy();
    j.angle = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return j;
}

// The joint angle as the geometry has it: the signed angle, by the right-hand
// rule about the workplane normal, from straight on past the joint to link B.
static double GeometryAngle(const Joint &j) {
    Vector n = SK.GetEntity(SS.GW.ActiveWorkplane())->Normal()->NormalN();
    Vector a = PointAt(j.joint).Minus(PointAt(j.base)),
           b = PointAt(j.tip).Minus(PointAt(j.joint));
    return atan2(n.Dot(a.Cross(b)), a.Dot(b))*180/PI;
}

// Two angles in degrees are the same direction.
static bool SameDirection(double a, double b) {
    double d = fmod(fabs(a - b), 360);
    return std::min(d, 360 - d) < 1e-6;
}

static Constraint *AngleOf(const Joint &j) {
    return SK.GetConstraint(j.angle);
}

static void RunCommand(hConstraint hc, Command cmd) {
    StubUndoMenus();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(hc);
    Constraint::MenuConstrain(cmd);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

// As if typed in, which is how a joint angle is turned there.
static void SetValue(const Joint &j, double degrees) {
    AngleOf(j)->ApplyEditedValue(ssprintf("%.17g", degrees));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static bool Solved() {
    return SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay();
}

// Converting an angle to a joint angle leaves the sketch where it is, and
// keeps the reading it had, now signed by the right-hand rule: an interior
// acute angle stays acute. However either line was drawn, and whichever way
// the plain angle read, the reading straight on from the first line is then
// one of the four that U steps through.
TEST_CASE(convert_keeps_reading) {
    for(double degrees : { 60.0, -60.0, 135.0, -135.0 }) {
        for(int k = 0; k < 8; k++) {
            CHECK_LOAD("workplane.slvs");
            Joint j = MakeJoint(degrees, (k & 1) != 0, (k & 2) != 0);
            if(k & 4) RunCommand(j.angle, Command::OTHER_ANGLE);
            double plain = AngleOf(j)->valA;

            RunCommand(j.angle, Command::JOINT_ANGLE);
            CHECK_TRUE(AngleOf(j)->jointAngle == 1);
            CHECK_EQ_EPS(fabs(AngleOf(j)->valA), plain);
            CHECK_TRUE(Solved());
            CHECK_EQ_EPS(GeometryAngle(j), degrees);

            bool straightOn = false;
            for(int i = 0; i < 4; i++) {
                if(fabs(AngleOf(j)->valA - degrees) < 1e-6) straightOn = true;
                RunCommand(j.angle, Command::OTHER_ANGLE);
                CHECK_EQ_EPS(GeometryAngle(j), degrees);
            }
            CHECK_TRUE(straightOn);
        }
    }
}

// Toggling back gives a plain angle that reads as it did, again without moving
// anything.
TEST_CASE(convert_back) {
    CHECK_LOAD("workplane.slvs");
    Joint j = MakeJoint(-60, /*reverseA=*/true, /*reverseB=*/false);
    double plain = AngleOf(j)->valA;
    RunCommand(j.angle, Command::JOINT_ANGLE);
    RunCommand(j.angle, Command::JOINT_ANGLE);

    CHECK_TRUE(AngleOf(j)->jointAngle == 0);
    CHECK_EQ_EPS(AngleOf(j)->valA, plain);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(j), -60);
}

// A driving joint angle is any number of turns, and signed.
TEST_CASE(drive_multiple_turns) {
    CHECK_LOAD("workplane.slvs");
    Joint j = MakeJoint(60, false, false);
    RunCommand(j.angle, Command::JOINT_ANGLE);

    for(double degrees : { 450.0, 90.0 + 720.0, -90.0, -450.0, 0.0, 180.0, -180.0 }) {
        SetValue(j, degrees);
        CHECK_TRUE(Solved());
        CHECK_TRUE(SameDirection(GeometryAngle(j), degrees));
    }
}

// A large change of value must not flip the link to the mirror image, which
// is what an equation of the form sin(phi - theta) = 0 would converge to.
TEST_CASE(large_change_does_not_flip) {
    CHECK_LOAD("workplane.slvs");
    Joint j = MakeJoint(0, false, false);
    RunCommand(j.angle, Command::JOINT_ANGLE);

    for(double degrees : { 170.0, -10.0, -170.0, 10.0 }) {
        SetValue(j, degrees);
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(GeometryAngle(j), degrees);
    }
}

// A reference joint angle counts turns, like an encoder, as the link is
// dragged round.
TEST_CASE(reference_counts_turns) {
    CHECK_LOAD("workplane.slvs");
    Joint j = MakeJoint(60, false, true);
    RunCommand(j.angle, Command::JOINT_ANGLE);
    RunCommand(j.angle, Command::REFERENCE);
    CHECK_TRUE(AngleOf(j)->reference);

    auto turnTo = [&](double degrees) {
        double rad = degrees*PI/180;
        SK.GetEntity(j.tip)->PointForceTo(
            PointAt(j.joint).Plus(Vector::From(10*cos(rad), 10*sin(rad), 0)));
        SS.MarkGroupDirty(AngleOf(j)->group);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    };

    double start = AngleOf(j)->valA;
    for(int step = 1; step <= 24; step++) turnTo(60 + 30*step);
    CHECK_EQ_EPS(AngleOf(j)->valA, start + 720);

    for(int step = 1; step <= 36; step++) turnTo(60 + 720 - 30*step);
    CHECK_EQ_EPS(AngleOf(j)->valA, start - 360);
}

// U steps through the ways of measuring a joint angle that leave the sketch
// where it is: first 180 minus it, the obtuse angle for the acute one, then
// that negated, then the acute one negated, and back.
TEST_CASE(other_way_round) {
    CHECK_LOAD("workplane.slvs");
    Joint j = MakeJoint(36.14, false, false);
    RunCommand(j.angle, Command::JOINT_ANGLE);
    CHECK_EQ_EPS(AngleOf(j)->valA, 36.14);

    for(double reading : { 143.86, -143.86, -36.14, 36.14 }) {
        RunCommand(j.angle, Command::OTHER_ANGLE);
        CHECK_EQ_EPS(AngleOf(j)->valA, reading);
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(GeometryAngle(j), 36.14);
    }
    CHECK_TRUE(AngleOf(j)->jointAngle == 1);

    // Turns are kept: 420 is 180 - 420 = -240 the other way round.
    SetValue(j, 420);
    RunCommand(j.angle, Command::OTHER_ANGLE);
    CHECK_EQ_EPS(AngleOf(j)->valA, -240);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(j), 60);

    // And it's driven the other way round too.
    SetValue(j, -90);
    CHECK_TRUE(Solved());
    CHECK_TRUE(SameDirection(GeometryAngle(j), 180 - -90));
}

// A joint angle can only be measured about a workplane normal.
TEST_CASE(needs_workplane) {
    CHECK_LOAD("workplane.slvs");
    Joint j = MakeJoint(60, false, false);
    AngleOf(j)->workplane = Entity::FREE_IN_3D;
    RunCommand(j.angle, Command::JOINT_ANGLE);
    CHECK_TRUE(AngleOf(j)->jointAngle == 0);
}

// Saved and loaded as it is. And a version of SolveSpace that does not know
// about joint angles skips the jointAngle field and gets a plain angle, which
// must still hold the sketch as it was.
TEST_CASE(save_and_older_versions) {
    CHECK_LOAD("workplane.slvs");
    Joint j = MakeJoint(60, true, true);
    RunCommand(j.angle, Command::JOINT_ANGLE);
    SetValue(j, 450);
    CHECK_TRUE(Solved());
    int dof = SK.GetGroup(SS.GW.activeGroup)->solved.dof;

    Platform::Path path = helper->GetAssetPath(__FILE__, "joint.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    CHECK_TRUE(AngleOf(j)->jointAngle == 1);
    CHECK_EQ_EPS(AngleOf(j)->valA, 450);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(j), 90);

    std::string data;
    CHECK_TRUE(ReadFile(path, &data));
    size_t at = data.find("Constraint.jointAngle=1\n");
    CHECK_TRUE(at != std::string::npos);
    data.erase(at, strlen("Constraint.jointAngle=1\n"));
    CHECK_TRUE(WriteFile(path, data));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);

    CHECK_TRUE(AngleOf(j)->jointAngle == 0);
    CHECK_EQ_EPS(AngleOf(j)->valA, 450);
    CHECK_TRUE(Solved());
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->solved.dof == dof);
    CHECK_EQ_EPS(GeometryAngle(j), 90);
}

// A file without joint angles doesn't gain a jointAngle field.
TEST_CASE(plain_angle_file_unchanged) {
    CHECK_LOAD("workplane.slvs");
    MakeJoint(60, false, false);
    Platform::Path path = helper->GetAssetPath(__FILE__, "plain.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    std::string data;
    CHECK_TRUE(ReadFile(path, &data));
    RemoveFile(path);
    CHECK_TRUE(data.find("jointAngle") == std::string::npos);
}

// The sign, the turns and the axis can all be read off the drawing.
TEST_CASE(render) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJoint(60, false, false, Vector::From(-25, 10, 0));
    RunCommand(a.angle, Command::JOINT_ANGLE);

    Joint b = MakeJoint(-135, true, false, Vector::From(-25, -10, 0));
    RunCommand(b.angle, Command::JOINT_ANGLE);

    Joint c = MakeJoint(90, false, true, Vector::From(5, -5, 0));
    RunCommand(c.angle, Command::JOINT_ANGLE);
    SetValue(c, 450);
    RunCommand(c.angle, Command::OTHER_ANGLE);

    CHECK_RENDER("render.png");
}

// Select the constraints, in order, then the entities, and run the command.
static void RunCommandOn(std::vector<hConstraint> constraints, std::vector<hEntity> entities,
                         Command cmd) {
    StubUndoMenus();
    SS.GW.ClearSelection();
    for(hConstraint hc : constraints) SS.GW.MakeSelected(hc);
    for(hEntity he : entities) SS.GW.MakeSelected(he);
    Constraint::MenuConstrain(cmd);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static Joint MakeJointAngle(double degrees, Vector base) {
    Joint j = MakeJoint(degrees, false, false, base);
    RunCommand(j.angle, Command::JOINT_ANGLE);
    return j;
}

// Joint angles in proportion, like gears: this must hold for any ratio, and
// through any number of turns, which is only possible because the leading
// angle is continuous. With a ratio of a half, the leader at 390 degrees looks
// just like it does at 30, but the follower must be at 195, not at 15.
TEST_CASE(follow_by_ratio) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    Joint b = MakeJointAngle(15, Vector::From(-25, -10, 0));
    RunCommandOn({ a.angle, b.angle }, {}, Command::RATIO);
    CHECK_TRUE(AngleOf(b)->jointLeader == a.angle);
    CHECK_EQ_EPS(AngleOf(b)->jointRatio, 0.5);
    CHECK_TRUE(Solved());

    for(double degrees : { 90.0, 390.0, 750.0, -300.0 }) {
        SetValue(a, degrees);
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(AngleOf(b)->valA, degrees / 2);
        CHECK_TRUE(SameDirection(GeometryAngle(b), degrees / 2));
    }
}

// Joint angles at a fixed offset from each other.
TEST_CASE(follow_by_offset) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    Joint b = MakeJointAngle(50, Vector::From(-25, -10, 0));
    RunCommandOn({ a.angle, b.angle }, {}, Command::DIFFERENCE);
    CHECK_EQ_EPS(AngleOf(b)->jointOffset, 20);

    SetValue(a, 400);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(AngleOf(b)->valA, 420);
    CHECK_TRUE(SameDirection(GeometryAngle(b), 420));
}

// A joint angle's direction flipped, the sketch where it is: its value
// negated, and those following it, by a ratio and by an offset, where they
// were, and following it as before, whichever way it's then turned; and a
// follower's own flipped the same. Undone as one.
TEST_CASE(direction_flipped_keeps_the_sketch) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    Joint b = MakeJointAngle(15, Vector::From(-25, -10, 0));
    Joint c = MakeJointAngle(50, Vector::From(25, -10, 0));
    RunCommandOn({ a.angle, b.angle }, {}, Command::RATIO);
    RunCommandOn({ a.angle, c.angle }, {}, Command::DIFFERENCE);
    CHECK_TRUE(Solved());
    double geometry[3] = { GeometryAngle(a), GeometryAngle(b), GeometryAngle(c) };
    auto unmoved = [&]() {
        return SameDirection(GeometryAngle(a), geometry[0]) &&
               SameDirection(GeometryAngle(b), geometry[1]) &&
               SameDirection(GeometryAngle(c), geometry[2]);
    };

    int way = AngleOf(a)->jointAngle;
    CHECK_TRUE(SS.FlipJointDirection(a.angle));
    CHECK_TRUE(Solved());
    CHECK_TRUE(AngleOf(a)->jointAngle == -way);
    CHECK_EQ_EPS(AngleOf(a)->valA, -30);
    CHECK_EQ_EPS(AngleOf(b)->valA, 15);
    CHECK_EQ_EPS(AngleOf(c)->valA, 50);
    CHECK_TRUE(unmoved());
    // Turned the other way, by its new reckoning, those following it go as
    // they would have before.
    SetValue(a, -90);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(AngleOf(b)->valA, 45);
    CHECK_EQ_EPS(AngleOf(c)->valA, 110);
    SetValue(a, -30);
    CHECK_TRUE(unmoved());

    // A follower's flipped, the same; undone as one, and done again.
    CHECK_TRUE(SS.FlipJointDirection(b.angle));
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(AngleOf(b)->valA, -15);
    CHECK_TRUE(unmoved());
    SS.UndoUndo();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_EQ_EPS(AngleOf(b)->valA, 15);
    CHECK_TRUE(AngleOf(a)->jointAngle == -way);
    CHECK_TRUE(unmoved());
    SS.UndoRedo();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_EQ_EPS(AngleOf(b)->valA, -15);
    SetValue(a, -90);
    CHECK_EQ_EPS(AngleOf(b)->valA, -45);
    SetValue(a, -30);
    CHECK_TRUE(unmoved());
}

// A reference joint angle can lead, turned by dragging its link.
TEST_CASE(reference_leader) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    Joint b = MakeJointAngle(60, Vector::From(-25, -10, 0));
    RunCommandOn({ a.angle, b.angle }, {}, Command::RATIO);
    RunCommand(a.angle, Command::REFERENCE);
    CHECK_TRUE(AngleOf(a)->reference);
    // Fix the bases and the lengths of the links, as for a robot, so that
    // only the tips can move, and only round their joints.
    for(hEntity he : { a.base, a.joint, b.base, b.joint }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, he,
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    for(const Joint *j : { &a, &b }) {
        Constraint c = {};
        c.group = SS.GW.activeGroup;
        c.workplane = SS.GW.ActiveWorkplane();
        c.type = Constraint::Type::PT_PT_DISTANCE;
        c.ptA = j->joint;
        c.ptB = j->tip;
        c.valA = 10;
        Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Solved());

    // Dragged as by the mouse, which marks the point as being dragged.
    SS.GW.pending.point = a.tip;
    for(int step = 1; step <= 14; step++) {
        double degrees = 30 + 30*step, rad = degrees*PI/180;
        SK.GetEntity(a.tip)->PointForceTo(
            PointAt(a.joint).Plus(Vector::From(10*cos(rad), 10*sin(rad), 0)));
        SS.MarkGroupDirty(AngleOf(a)->group);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        CHECK_TRUE(Solved());
    }
    SS.GW.pending.point = {};
    // The leader has counted its turns, as the geometry has them, and the
    // follower follows at exactly twice its angle. A dragged point is only
    // expensive to move, not fixed, so it lags a little behind where it was
    // put when that makes other links move, as it does here.
    CHECK_TRUE(SameDirection(GeometryAngle(a), AngleOf(a)->valA));
    CHECK_TRUE(fabs(AngleOf(a)->valA - 450) < 5);
    CHECK_EQ_EPS(AngleOf(b)->valA, 2 * AngleOf(a)->valA);
    CHECK_TRUE(SameDirection(GeometryAngle(b), AngleOf(b)->valA));
}

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return hr;
}

// How far the end of a line is from its start, along the direction it had.
static double SignedExtent(hRequest hr, Vector direction) {
    return PointAt(hr.entity(2)).Minus(PointAt(hr.entity(1))).Dot(direction.WithMagnitude(1));
}

// A line in proportion to a joint angle, like a rack and pinion: selecting the
// line segment makes it follow by how far its end is from its start, along a
// rail, so the joint can turn back through zero and the end past the start.
TEST_CASE(follow_by_line) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    hRequest hr = AddLine(Vector::From(0, -10, 0), Vector::From(12, -10, 0));
    Vector along = Vector::From(1, 0, 0);

    RunCommandOn({ a.angle }, { hr.entity(0) }, Command::RATIO);
    hConstraint hl = {};
    for(Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::PROJ_PT_DISTANCE) hl = c.h;
    }
    CHECK_TRUE(hl.v != 0);
    CHECK_TRUE(SK.GetConstraint(hl)->jointLeader == a.angle);
    CHECK_EQ_EPS(SK.GetConstraint(hl)->jointRatio, 12.0 / 30);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(SignedExtent(hr, along), 12);

    for(double degrees : { 75.0, 0.0, -45.0, -300.0, 30.0 }) {
        SetValue(a, degrees);
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(SignedExtent(hr, along), degrees * 12 / 30);
        CHECK_EQ_EPS(SK.GetConstraint(hl)->valA, degrees * 12 / 30);
    }

    // And the sign is shown, since it changes.
    SetValue(a, -45);
    CHECK_TRUE(SK.GetConstraint(hl)->Label().find("-") == 0);
}

// A follower by a ratio can be given its value at zero too, as "ratio, value".
TEST_CASE(edit_follower_ratio_and_offset) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    hRequest hr = AddLine(Vector::From(0, -10, 0), Vector::From(12, -10, 0));
    RunCommandOn({ a.angle }, { hr.entity(0) }, Command::RATIO);
    hConstraint hl = {};
    for(Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::PROJ_PT_DISTANCE) hl = c.h;
    }

    CHECK_TRUE(SK.GetConstraint(hl)->ApplyEditedValue("0.5, 20"));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_EQ_EPS(SK.GetConstraint(hl)->jointRatio, 0.5);
    CHECK_EQ_EPS(SK.GetConstraint(hl)->jointOffset, 20);
    CHECK_EQ_STR(SK.GetConstraint(hl)->EditValueString(), "0.5, 20");
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(SignedExtent(hr, Vector::From(1, 0, 0)), 0.5 * 30 + 20);
}

// A dimension that can't be negative, like a length that was selected to
// follow, isn't asked to be: the edit is refused, and nothing changes.
TEST_CASE(length_follower_refuses_negative) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    hRequest hr = AddLine(Vector::From(0, -10, 0), Vector::From(12, -10, 0));
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = Constraint::Type::PT_PT_DISTANCE;
    c.ptA = hr.entity(1);
    c.ptB = hr.entity(2);
    c.valA = 12;
    hConstraint hl = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    RunCommandOn({ a.angle, hl }, {}, Command::RATIO);
    CHECK_TRUE(SK.GetConstraint(hl)->jointLeader == a.angle);
    SetValue(a, 60);
    CHECK_EQ_EPS(SK.GetConstraint(hl)->valA, 24);

    CHECK_FALSE(AngleOf(a)->ApplyEditedValue("-10"));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_EQ_EPS(AngleOf(a)->valA, 60);
    CHECK_EQ_EPS(SK.GetConstraint(hl)->valA, 24);
    CHECK_TRUE(Solved());
}

// Coupling a line segment that already has a length makes that a reference,
// so the two don't fight.
TEST_CASE(follow_by_dimensioned_line) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    hRequest hr = AddLine(Vector::From(0, -10, 0), Vector::From(12, -10, 0));
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = Constraint::Type::PT_PT_DISTANCE;
    c.ptA = hr.entity(1);
    c.ptB = hr.entity(2);
    c.valA = 12;
    hConstraint hl = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    RunCommandOn({ a.angle }, { hr.entity(0) }, Command::RATIO);
    CHECK_TRUE(SK.GetConstraint(hl)->reference);
    SetValue(a, -15);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(SK.GetConstraint(hl)->valA, 6);
}

// Editing a follower edits how it follows: its ratio, or its offset.
TEST_CASE(edit_follower) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(40, Vector::From(-25, 10, 0));
    Joint b = MakeJointAngle(80, Vector::From(-25, -10, 0));
    RunCommandOn({ a.angle, b.angle }, {}, Command::RATIO);
    CHECK_EQ_STR(AngleOf(b)->EditValueString(), "2");

    SetValue(b, 3);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(AngleOf(b)->jointRatio, 3);
    CHECK_EQ_EPS(AngleOf(b)->valA, 120);
    CHECK_EQ_EPS(GeometryAngle(b), 120);
}

// Saved and loaded; and a version without joint angles keeps the follower at
// the value it had, with the same geometry.
TEST_CASE(follower_save_and_older_versions) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    Joint b = MakeJointAngle(60, Vector::From(-25, -10, 0));
    RunCommandOn({ a.angle, b.angle }, {}, Command::RATIO);
    SetValue(a, 100);
    CHECK_EQ_EPS(AngleOf(b)->valA, 200);

    Platform::Path path = helper->GetAssetPath(__FILE__, "follower.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    CHECK_TRUE(AngleOf(b)->jointLeader == a.angle);
    CHECK_EQ_EPS(AngleOf(b)->jointRatio, 2);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(b), 200 - 360);

    std::string data, old;
    CHECK_TRUE(ReadFile(path, &data));
    size_t start = 0;
    while(start < data.size()) {
        size_t end = data.find('\n', start);
        if(end == std::string::npos) end = data.size() - 1;
        std::string line = data.substr(start, end + 1 - start);
        if(line.compare(0, strlen("Constraint.joint"), "Constraint.joint") != 0) old += line;
        start = end + 1;
    }
    CHECK_TRUE(WriteFile(path, old));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_TRUE(AngleOf(b)->jointLeader.v == 0);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(b), 200 - 360);
}

// A follower whose leader is deleted keeps its value.
TEST_CASE(follower_of_deleted_leader) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    Joint b = MakeJointAngle(60, Vector::From(-25, -10, 0));
    RunCommandOn({ a.angle, b.angle }, {}, Command::RATIO);
    SetValue(a, 100);

    SK.constraint.RemoveById(a.angle);
    SS.MarkGroupDirty(AngleOf(b)->group);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(AngleOf(b)->jointLeader.v == 0);
    CHECK_EQ_EPS(AngleOf(b)->valA, 200);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(b), 200 - 360);
}

// A follower can stop following for now, holding its value, and start again
// at the same ratio from where both are then, so that nothing jumps.
TEST_CASE(pause_and_resume_following) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    Joint b = MakeJointAngle(60, Vector::From(-25, -10, 0));
    RunCommandOn({ a.angle, b.angle }, {}, Command::RATIO);

    // Z with only the follower selected stops it.
    RunCommandOn({ b.angle }, {}, Command::RATIO);
    CHECK_TRUE(AngleOf(b)->jointPaused != 0);
    CHECK_TRUE(AngleOf(b)->Label().find("paused") != std::string::npos);
    SetValue(a, 100);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(AngleOf(b)->valA, 60);
    CHECK_EQ_EPS(GeometryAngle(b), 60);
    // Meanwhile it's an ordinary joint angle, and its own value can be set.
    SetValue(b, 70);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(b), 70);

    // And again starts it, from where it is.
    RunCommandOn({ b.angle }, {}, Command::RATIO);
    CHECK_TRUE(AngleOf(b)->jointPaused == 0);
    CHECK_EQ_EPS(AngleOf(b)->jointRatio, 2);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(b), 70);
    SetValue(a, 110);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(AngleOf(b)->valA, 70 + 2*10);
    CHECK_EQ_EPS(GeometryAngle(b), 90);

    // The same from the list of dimensions.
    TextWindow::ScreenToggleFollowing(0, b.angle.v);
    CHECK_TRUE(AngleOf(b)->jointPaused != 0);
}

// Paused is saved; and a file with nothing paused doesn't mention it.
TEST_CASE(paused_saved) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    Joint b = MakeJointAngle(60, Vector::From(-25, -10, 0));
    RunCommandOn({ a.angle, b.angle }, {}, Command::RATIO);

    Platform::Path path = helper->GetAssetPath(__FILE__, "paused.slvs", "out");
    std::string data;
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(ReadFile(path, &data));
    CHECK_TRUE(data.find("jointPaused") == std::string::npos);

    RunCommandOn({ b.angle }, {}, Command::RATIO);
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_TRUE(AngleOf(b)->jointPaused != 0);
    CHECK_TRUE(AngleOf(b)->jointLeader == a.angle);
}

// Measuring a coupled joint angle the other way round moves nothing: not the
// leader, nor what follows it, nor, when it's a follower, the follower; and
// they stay coupled just as they were.
TEST_CASE(other_way_round_coupled) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    Joint b = MakeJointAngle(60, Vector::From(-25, -10, 0));
    RunCommandOn({ a.angle, b.angle }, {}, Command::RATIO);

    RunCommand(a.angle, Command::OTHER_ANGLE);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(AngleOf(a)->valA, 150);
    CHECK_EQ_EPS(GeometryAngle(a), 30);
    CHECK_EQ_EPS(AngleOf(b)->valA, 60);
    CHECK_EQ_EPS(GeometryAngle(b), 60);
    // Still twice the leader, as it was: the leader at 140 the other way
    // round is at 40 as it was measured before.
    SetValue(a, 140);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(a), 40);
    CHECK_EQ_EPS(GeometryAngle(b), 80);

    RunCommand(b.angle, Command::OTHER_ANGLE);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(AngleOf(b)->valA, 100);
    CHECK_EQ_EPS(GeometryAngle(b), 80);
    SetValue(a, 130);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(b), 100);

    // And the steps that just negate, for the leader and the follower.
    RunCommand(a.angle, Command::OTHER_ANGLE);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(AngleOf(a)->valA, -130);
    CHECK_EQ_EPS(GeometryAngle(a), 50);
    CHECK_EQ_EPS(GeometryAngle(b), 100);
    RunCommand(b.angle, Command::OTHER_ANGLE);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(AngleOf(b)->valA, -80);
    CHECK_EQ_EPS(GeometryAngle(b), 100);
    SetValue(a, -120);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(a), 60);
    CHECK_EQ_EPS(GeometryAngle(b), 120);
}

// Joint angles measured as interior angles, coupled by a ratio, go to zero
// together: turning the leader closed folds the follower closed too.
TEST_CASE(interior_angles_close_together) {
    CHECK_LOAD("workplane.slvs");
    // Links drawn so that the plain angle is the interior one between them.
    Joint a = MakeJoint(150, true, false, Vector::From(-25, 10, 0));
    Joint b = MakeJoint(120, true, false, Vector::From(-25, -10, 0));
    CHECK_EQ_EPS(AngleOf(a)->valA, 30);
    CHECK_EQ_EPS(AngleOf(b)->valA, 60);
    RunCommand(a.angle, Command::JOINT_ANGLE);
    RunCommand(b.angle, Command::JOINT_ANGLE);
    CHECK_EQ_EPS(fabs(AngleOf(a)->valA), 30);
    CHECK_EQ_EPS(fabs(AngleOf(b)->valA), 60);

    RunCommandOn({ a.angle, b.angle }, {}, Command::RATIO);
    CHECK_EQ_EPS(AngleOf(b)->jointRatio, 2);
    for(double degrees : { 20.0, 10.0, 0.0 }) {
        SetValue(a, copysign(degrees, AngleOf(a)->valA));
        CHECK_TRUE(Solved());
        CHECK_EQ_EPS(fabs(AngleOf(b)->valA), 2 * degrees);
        // The interior angle between the links is what they read.
        CHECK_EQ_EPS(180 - fabs(GeometryAngle(b)), 2 * degrees);
    }
}

// What can't be coupled isn't.
TEST_CASE(follow_errors) {
    CHECK_LOAD("workplane.slvs");
    Joint a = MakeJointAngle(30, Vector::From(-25, 10, 0));
    Joint b = MakeJointAngle(60, Vector::From(-25, -10, 0));
    Joint p = MakeJoint(45, false, false, Vector::From(5, 10, 0));

    // A plain angle can't lead.
    RunCommandOn({ p.angle, b.angle }, {}, Command::RATIO);
    CHECK_TRUE(AngleOf(b)->jointLeader.v == 0);
    // Joint angles can't follow each other round in a circle.
    RunCommandOn({ a.angle, b.angle }, {}, Command::RATIO);
    RunCommandOn({ b.angle, a.angle }, {}, Command::RATIO);
    CHECK_TRUE(AngleOf(a)->jointLeader.v == 0);
    // Nor can a plain angle follow at an offset.
    RunCommandOn({ a.angle, p.angle }, {}, Command::DIFFERENCE);
    CHECK_TRUE(AngleOf(p)->jointLeader.v == 0);
    // Nor can anything follow a joint at zero by a ratio.
    SetValue(a, 0);
    RunCommandOn({ a.angle, p.angle }, {}, Command::RATIO);
    CHECK_TRUE(AngleOf(p)->jointLeader.v == 0);
}
