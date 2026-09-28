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

// Two links meeting at a joint: link A runs from base to joint, link B from
// the joint to tip. Either may have been drawn the other way round.
struct Joint {
    hEntity base, joint, tip;
    hEntity linkA, linkB;
    hConstraint angle;
};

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
    AngleOf(j)->ApplyEditedValue(Expr::From(degrees));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static bool Solved() {
    return SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay();
}

// Converting an angle to a joint angle leaves the sketch where it is, and
// gives it the signed angle by the right-hand rule: positive when link B turns
// counter-clockwise from straight on. That must not depend on which way round
// either line was drawn.
TEST_CASE(convert_signed) {
    for(double degrees : { 60.0, -60.0, 135.0, -135.0 }) {
        for(int k = 0; k < 4; k++) {
            CHECK_LOAD("workplane.slvs");
            Joint j = MakeJoint(degrees, (k & 1) != 0, (k & 2) != 0);
            RunCommand(j.angle, Command::JOINT_ANGLE);

            CHECK_TRUE(AngleOf(j)->jointAngle == 1);
            CHECK_EQ_EPS(AngleOf(j)->valA, degrees);
            CHECK_TRUE(Solved());
            CHECK_EQ_EPS(GeometryAngle(j), degrees);
        }
    }
}

// Toggling back gives a plain angle, again without moving anything.
TEST_CASE(convert_back) {
    CHECK_LOAD("workplane.slvs");
    Joint j = MakeJoint(-60, /*reverseA=*/true, /*reverseB=*/false);
    RunCommand(j.angle, Command::JOINT_ANGLE);
    RunCommand(j.angle, Command::JOINT_ANGLE);

    CHECK_TRUE(AngleOf(j)->jointAngle == 0);
    CHECK_EQ_EPS(AngleOf(j)->valA, 60);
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

    for(int step = 1; step <= 24; step++) turnTo(60 + 30*step);
    CHECK_EQ_EPS(AngleOf(j)->valA, 60 + 720);

    for(int step = 1; step <= 36; step++) turnTo(60 + 720 - 30*step);
    CHECK_EQ_EPS(AngleOf(j)->valA, 60 - 360);
}

// For a joint angle there is no other supplementary angle; instead U reverses
// its axis, which leaves the sketch where it is but negates the value.
TEST_CASE(reverse_axis) {
    CHECK_LOAD("workplane.slvs");
    Joint j = MakeJoint(60, false, false);
    RunCommand(j.angle, Command::JOINT_ANGLE);
    SetValue(j, 420);

    RunCommand(j.angle, Command::OTHER_ANGLE);
    CHECK_TRUE(AngleOf(j)->jointAngle == -1);
    CHECK_EQ_EPS(AngleOf(j)->valA, -420);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(j), 60);

    // And the reversed axis is used when driving it.
    SetValue(j, -90);
    CHECK_TRUE(Solved());
    CHECK_EQ_EPS(GeometryAngle(j), 90);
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
