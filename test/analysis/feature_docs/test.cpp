//-----------------------------------------------------------------------------
// The pictures for the document of what's new: each feature set up as it's
// used, and the windows drawn as they show it, cropped to it. Written only
// when asked to, by FEATURE_DOCS naming a directory.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"

#include "harness.h"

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

static const char *Dir() {
    return getenv("FEATURE_DOCS");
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

static Constraint *Get(hConstraint hc) {
    return SK.GetConstraint(hc);
}

static Group *G() {
    return SK.GetGroup(SS.GW.activeGroup);
}

static void Select(std::vector<hConstraint> constraints, std::vector<hEntity> entities) {
    SS.GW.ClearSelection();
    for(hConstraint hc : constraints) SS.GW.MakeSelected(hc);
    for(hEntity he : entities) SS.GW.MakeSelected(he);
}

static void RunCommand(std::vector<hConstraint> constraints, std::vector<hEntity> entities,
                       Command cmd) {
    StubUndoMenus();
    Select(constraints, entities);
    Constraint::MenuConstrain(cmd);
    SS.GW.ClearSelection();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static void SetValue(hConstraint hc, double value) {
    Get(hc)->ApplyEditedValue(ssprintf("%.17g", value));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static void Regenerate() {
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

// Without the fixture's two free lines.
static void Clean() {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

namespace {
// A planar arm: a fixed base line along x to the shoulder at the origin, and
// two links, with their lengths, and a joint angle at each joint.
struct Arm {
    hEntity shoulder, elbow, tip, baseLine;
    hRequest link1, link2;
    hConstraint shoulderAngle, elbowAngle, upperLength, lowerLength;
    hConstraint tipX, tipY;
};
}

static Arm MakeArm(double shoulderDegrees, double elbowDegrees, double upper, double lower) {
    Arm arm = {};
    hRequest base  = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0));
    double a1 = shoulderDegrees * PI / 180, a2 = (shoulderDegrees + elbowDegrees) * PI / 180;
    Vector elbow = Vector::From(upper * cos(a1), upper * sin(a1), 0);
    Vector tip = elbow.Plus(Vector::From(lower * cos(a2), lower * sin(a2), 0));
    arm.link1 = AddLine(Vector::From(0, 0, 0), elbow);
    arm.link2 = AddLine(elbow, tip);
    arm.shoulder = arm.link1.entity(1);
    arm.elbow = arm.link1.entity(2);
    arm.tip = arm.link2.entity(2);
    arm.baseLine = base.entity(0);
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(base.entity(2), arm.link1.entity(1));
    Constraint::ConstrainCoincident(arm.link1.entity(2), arm.link2.entity(1));
    arm.upperLength = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                    arm.link1.entity(1), arm.link1.entity(2), {}, {}, upper);
    arm.lowerLength = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                    arm.link2.entity(1), arm.link2.entity(2), {}, {}, lower);
    arm.shoulderAngle = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                      base.entity(0), arm.link1.entity(0), 0);
    arm.elbowAngle = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                   arm.link1.entity(0), arm.link2.entity(0), 0);
    Get(arm.shoulderAngle)->ModifyToSatisfy();
    Get(arm.elbowAngle)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ arm.shoulderAngle }, {}, Command::JOINT_ANGLE);
    RunCommand({ arm.elbowAngle }, {}, Command::JOINT_ANGLE);
    return arm;
}

// The tip's x and y, as reference dimensions that only measure, until chosen
// to drive a move.
static void AddTipCoordinates(Arm *arm) {
    hRequest across = AddLine(Vector::From(0, -5, 0), Vector::From(0, 5, 0));
    SK.GetRequest(across)->construction = true;
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, across.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    arm->tipY = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, arm->tip, {},
                              arm->baseLine, {}, 0);
    arm->tipX = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, arm->tip, {},
                              across.entity(0), {}, 0);
    for(hConstraint hc : { arm->tipX, arm->tipY }) {
        Get(hc)->reference = true;
        Get(hc)->ModifyToSatisfy();
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static void SetState(hConstraint hc, int state) {
    TextWindow::ScreenPoseState(
        (state == Constraint::POSE_DRIVES) ? 'd' : (state == Constraint::POSE_HELD) ? 'h' : 'f',
        hc.v);
}

// The arm taught four poses, the moves timed and blended.
static Arm PosedArm() {
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 60);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 100);
    SetValue(arm.elbowAngle, 40);
    SS.TeachPose(hg, 2);
    SetValue(arm.shoulderAngle, 150);
    SetValue(arm.elbowAngle, 20);
    SS.TeachPose(hg, 3);
    SS.SetPoseMode(hg, true);
    G()->poseTime[1] = 2;
    G()->poseTime[2] = 3;
    G()->poseTime[3] = 2;
    SS.MovePoseTo(hg, 0);
    Regenerate();
    return arm;
}

// Looks at a part of the workplane: centered on c, so many pixels to the
// millimetre.
static void View(double cx, double cy, double scale) {
    SS.GW.offset    = Vector::From(-cx, -cy, 0);
    SS.GW.projRight = Vector::From(1, 0, 0);
    SS.GW.projUp    = Vector::From(0, 1, 0);
    SS.GW.scale     = scale;
}

static void Shoot(const std::shared_ptr<Pixmap> &pm, const char *name) {
    Test::WritePicture(pm, Dir(), name);
}

static void ShootGraphics(const char *name, int w, int h) {
    Shoot(Test::RenderGraphics(w, h), name);
}

// The rows of a text window from the one that has from, to the one before
// the one that has to, or to the end; all of its width, or so much of it.
static void ShootRows(TextGridWindow *tw, const char *name, const std::string &from,
                      const std::string &to, int width = 560, int cut = 0) {
    std::shared_ptr<Pixmap> pm = Test::RenderTextGrid(tw, width);
    auto rowWith = [&](const std::string &what, int after) {
        for(int r = std::max(0, after); r < tw->rows; r++) {
            std::string s;
            for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
                uint32_t ch = tw->text[r][c];
                s += (ch < 0x80) ? (char)ch : '?';
            }
            if(s.find(what) != std::string::npos) return r;
        }
        return -1;
    };
    int r0 = from.empty() ? 0 : rowWith(from, 0);
    if(r0 < 0) r0 = 0;
    int r1 = to.empty() ? -1 : rowWith(to, r0 + 1);
    int y0 = std::max(0, Test::RowTop(tw, r0) - 4);
    int y1 = (r1 < 0) ? (int)pm->height : Test::RowTop(tw, r1) + 2;
    Shoot(Test::Crop(pm, 0, y0, cut ? cut : width, y1 - y0), name);
}

namespace {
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
        SS.TW.scrollPos = 0;
        SS.MW.scrollPos = 0;
        SS.MW.tab = MotionWindow::TAB_TIMING;
        SS.GW.showMotionWindow = false;
    }
};
}

static void Lock(hEntity point) {
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, point,
                          Entity::NO_ENTITY, Entity::NO_ENTITY);
}

// A link turning about a pivot, from a fixed stub of a base, with a joint
// angle between the two.
static hConstraint Pivot(Vector at, double degrees, double length) {
    hRequest base = AddLine(at.Minus(Vector::From(6, 0, 0)), at);
    for(int i : { 1, 2 }) Lock(base.entity(i));
    double a = degrees * PI / 180;
    hRequest link = AddLine(at, at.Plus(Vector::From(length * cos(a), length * sin(a), 0)));
    Constraint::ConstrainCoincident(base.entity(2), link.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link.entity(1), link.entity(2), {}, {},
                  length);
    hConstraint angle = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                      base.entity(0), link.entity(0), 0);
    Get(angle)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    RunCommand({ angle }, {}, Command::JOINT_ANGLE);
    return angle;
}

static hRequest AddCircle(Vector center, double radius) {
    hRequest hr = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(center);
    SK.GetEntity(hr.entity(32))->NormalForceTo(
        Quaternion::From(SS.GW.projRight, SS.GW.projUp));
    SK.GetEntity(hr.entity(64))->DistanceForceTo(radius);
    Regenerate();
    return hr;
}

static hRequest AddArc(Vector center, Vector start, Vector finish) {
    hRequest hr = SS.GW.AddRequest(Request::Type::ARC_OF_CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(center);
    SK.GetEntity(hr.entity(2))->PointForceTo(start);
    SK.GetEntity(hr.entity(3))->PointForceTo(finish);
    Regenerate();
    return hr;
}

// A spline through these points, held where they are.
static hEntity AddCubic(std::vector<Vector> points) {
    hRequest hr = SS.GW.AddRequest(Request::Type::CUBIC, /*rememberForUndo=*/false);
    SK.GetRequest(hr)->extraPoints = (int)points.size() - 4;
    Regenerate();
    for(size_t i = 0; i < points.size(); i++) {
        SK.GetEntity(hr.entity(1 + (int)i))->PointForceTo(points[i]);
    }
    for(size_t i = 0; i < points.size(); i++) Lock(hr.entity(1 + (int)i));
    Regenerate();
    return hr.entity(0);
}

TEST_CASE(docs_joint_angles) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    WindowsShown shown;
    Arm arm = MakeArm(30, 45, 10, 8);
    View(5, 7, 22);
    ShootGraphics("joint_angles.png", 520, 420);
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    ShootRows(&SS.TW, "dimensions_list.png", "dimensions", "");

    // Past a whole turn, the elbow reads on.
    SetValue(arm.elbowAngle, 405);
    ShootGraphics("joint_turns.png", 520, 420);
}

TEST_CASE(docs_aliases) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    WindowsShown shown;
    Arm arm = MakeArm(30, 45, 10, 8);
    // And a line held horizontal, which has no value, only its sign.
    hRequest level = AddLine(Vector::From(-9, 14, 0), Vector::From(-1, 14.3, 0));
    hConstraint flat = Constraint::Constrain(Constraint::Type::HORIZONTAL, Entity::NO_ENTITY,
                                             Entity::NO_ENTITY, level.entity(0));
    Regenerate();
    SS.SetConstraintAlias(arm.shoulderAngle, "JT1");
    SS.SetConstraintAlias(arm.elbowAngle, "JT2");
    SS.SetConstraintAlias(arm.upperLength, "L1");
    SS.SetConstraintAlias(flat, "LEVEL");
    View(2, 7, 22);
    ShootGraphics("aliases.png", 560, 420);
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    ShootRows(&SS.TW, "aliases_list.png", "dimensions", "");
    Select({ arm.shoulderAngle }, {});
    ShootRows(&SS.TW, "alias_page.png", "", "", 680);
    SS.GW.ClearSelection();

    // Past its limit, where nothing can hold it: the upper link's length,
    // measured by a reference with a most of 9, set to 10 by the driving one.
    hConstraint measured = Constraint::Constrain(Constraint::Type::PT_PT_DISTANCE,
                                                 arm.link1.entity(1), arm.link1.entity(2),
                                                 Entity::NO_ENTITY);
    Get(measured)->reference = true;
    Get(measured)->disp.offset = Vector::From(-2, 3, 0);
    Regenerate();
    SS.SetConstraintLimit(measured, Constraint::LIMIT_MAX, "12");
    SetValue(arm.upperLength, 13);
    View(4, 8, 20);
    ShootGraphics("past_limit.png", 560, 420);
    SetValue(arm.upperLength, 10);

    // Limits, on the same page.
    SS.SetConstraintLimit(arm.shoulderAngle, Constraint::LIMIT_MIN, "-10");
    SS.SetConstraintLimit(arm.shoulderAngle, Constraint::LIMIT_MAX, "120");
    Select({ arm.shoulderAngle }, {});
    ShootRows(&SS.TW, "limits_page.png", "DIMENSION", "IN WORKPLANE", 680);
    SS.GW.ClearSelection();
}

TEST_CASE(docs_followers) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    WindowsShown shown;
    // Like two gears: the second turning at half the first's rate; and a
    // third at a fixed offset from the first.
    hConstraint a = Pivot(Vector::From(0, 0, 0), 80, 10);
    hConstraint b = Pivot(Vector::From(24, 0, 0), 40, 7);
    hConstraint c = Pivot(Vector::From(48, 0, 0), 110, 7);
    RunCommand({ a, b }, {}, Command::RATIO);
    RunCommand({ a, c }, {}, Command::DIFFERENCE);
    SetValue(a, 120);
    View(24, 3, 11);
    ShootGraphics("followers.png", 760, 300);
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    ShootRows(&SS.TW, "followers_list.png", "dimensions", "", 700);
}

TEST_CASE(docs_length_ratio) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    // One reference, and every other one held in proportion to it.
    hEntity ref  = AddLine(Vector::From(0, 0, 0),  Vector::From(20, 0, 0)).entity(0);
    hEntity two  = AddLine(Vector::From(0, 8, 0),  Vector::From(30, 8, 0)).entity(0);
    hEntity half = AddLine(Vector::From(0, 16, 0), Vector::From(10, 16, 0)).entity(0);
    hEntity arc  = AddArc(Vector::From(42, 4, 0), Vector::From(50, 4, 0),
                          Vector::From(42, 12, 0)).entity(0);
    Regenerate();
    RunCommand({}, { ref, two, half, arc }, Command::RATIO);
    View(25, 8, 14);
    ShootGraphics("length_ratio.png", 760, 340);
}

TEST_CASE(docs_splines) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    // A spline, and touching it anywhere along it: a circle, a line tangent
    // to it, a line normal to it, and a point on it.
    hEntity cubic = AddCubic({ Vector::From(0, 0, 0), Vector::From(10, 22, 0),
                               Vector::From(30, 22, 0), Vector::From(40, 0, 0) });
    hRequest circle = AddCircle(Vector::From(21, 22, 0), 4);
    hRequest tangent = AddLine(Vector::From(-2, 10, 0), Vector::From(12, 22, 0));
    hRequest normal = AddLine(Vector::From(33, 9, 0), Vector::From(44, 15, 0));
    hRequest point = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(point.entity(0))->PointForceTo(Vector::From(36, 4, 0));
    Regenerate();
    RunCommand({}, { circle.entity(0), cubic }, Command::PARALLEL);
    RunCommand({}, { tangent.entity(0), cubic }, Command::PARALLEL);
    RunCommand({}, { normal.entity(0), cubic }, Command::PERPENDICULAR);
    RunCommand({}, { point.entity(0), cubic }, Command::ON_ENTITY);
    View(20, 12, 14);
    ShootGraphics("splines.png", 760, 460);
}

TEST_CASE(docs_poses) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    WindowsShown shown;
    Arm arm = PosedArm();
    hGroup hg = SS.GW.activeGroup;
    SS.MovePoseTo(hg, 1.4);
    Regenerate();

    // The home screen: the poses, then the dimensions they're taught from,
    // each driving, held or free in the move that S is in.
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    ShootRows(&SS.TW, "poses_list.png", "poses", "", 780);

    // What drives the move, labelled in the sketch.
    View(-2, 8, 16);
    ShootGraphics("pose_mode.png", 640, 460);

    // The tip's path, and the whole arm faintly at each step.
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    Regenerate();
    ShootGraphics("path_preview.png", 640, 460);
    // Editing C: the moves into and out of it, which that changes, magenta.
    SS.EditPose(hg, 2);
    Regenerate();
    ShootGraphics("path_preview_editing.png", 640, 460);
    SS.MovePoseTo(hg, 1.4);
    Regenerate();
    SS.TogglePosePreview(hg);

    // Moving by the tip: free joints, the tip's x and y driving; straight
    // lines between the poses.
    for(int to = 1; to <= 3; to++) {
        SS.MovePoseTo(hg, to - 0.5);
        for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) {
            SetState(hc, Constraint::POSE_FREE);
        }
        for(hConstraint hc : { arm.tipX, arm.tipY }) SetState(hc, Constraint::POSE_DRIVES);
    }
    SS.MovePoseTo(hg, 1.4);
    Regenerate();
    ShootRows(&SS.TW, "poses_by_tip.png", "dimensions in active", "", 780);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    Regenerate();
    ShootGraphics("path_preview_lines.png", 640, 460);
    SS.TogglePosePreview(hg);
}

TEST_CASE(docs_named_poses) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    WindowsShown shown;
    Arm arm = PosedArm();
    hGroup hg = SS.GW.activeGroup;
    // Five poses: the arm goes out to PICK and back HOME, and again.
    SS.SetPoseAlias(hg, 1, "HOME");
    SS.SetPoseAlias(hg, 2, "PICK");
    SS.InsertPose(hg, 3);
    SS.StopPoseEdit(hg);
    SS.LinkPose(hg, 3, 1);
    SS.MovePoseTo(hg, 1.4);
    Regenerate();
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    ShootRows(&SS.TW, "poses_named.png", "poses", "dimensions in active", 860);
    TextWindow::ScreenPoseInfo(0, TextWindow::PoseLink(hg, 3));
    ShootRows(&SS.TW, "pose_page.png", "POSE", "", 620);
    SS.GW.showMotionWindow = true;
    ShootRows(&SS.MW, "motion_named.png", "moves", "dimensions", 1120);
    (void)arm;
}

TEST_CASE(docs_motion_window) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    WindowsShown shown;
    Arm arm = PosedArm();
    hGroup hg = SS.GW.activeGroup;
    // A limit on the shoulder, which the move timed auto keeps to.
    Get(arm.shoulderAngle)->maxSpeed = 30;
    Get(arm.shoulderAngle)->maxAccel = 60;
    G()->poseTime[3] = 0;
    SS.MovePoseTo(hg, 1.4);
    Regenerate();
    SS.GW.showMotionWindow = true;
    ShootRows(&SS.MW, "motion_tables.png", "motion of", "plots", 1120);
    ShootRows(&SS.MW, "motion_plots.png", "plots", "", 900);

    // Along S-curves: acceleration that never jumps.
    for(int to = 1; to <= 3; to++) G()->poseJerk[to] = 1;
    Regenerate();
    ShootRows(&SS.MW, "s_curve_plots.png", "plots", "", 900);
    ShootRows(&SS.MW, "s_curve_moves.png", "moves", "dimensions", 1120);
}

TEST_CASE(docs_blending) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    WindowsShown shown;
    Arm arm = PosedArm();
    hGroup hg = SS.GW.activeGroup;
    // The joints to B, the tip in a straight line from B to C, the joints
    // again to D; blended at B and at C, all along S-curves.
    SS.MovePoseTo(hg, 1.5);
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) {
        SetState(hc, Constraint::POSE_FREE);
    }
    for(hConstraint hc : { arm.tipX, arm.tipY }) SetState(hc, Constraint::POSE_DRIVES);
    for(int to = 1; to <= 3; to++) G()->poseJerk[to] = 1;
    G()->poseBlend[1] = 3;
    G()->poseBlend[2] = 3;
    SS.MovePoseTo(hg, 0);
    Regenerate();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    Regenerate();
    View(-2, 8, 16);
    ShootGraphics("blend_path.png", 640, 460);
    // Close up, at B: the corner cut by the blend, in green.
    View(1, 15, 50);
    ShootGraphics("blend_corner.png", 420, 300);
    SS.GW.showMotionWindow = true;
    ShootRows(&SS.MW, "blend_moves.png", "moves", "dimensions", 1120);
    ShootRows(&SS.MW, "blend_plots.png", "plots", "", 900);
}

// The motion tools: a clearance watched, the upper arm a design variable,
// swept, its paths drawn over the sketch; how near singular each move comes;
// and the exports.
TEST_CASE(docs_motion_tools) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    WindowsShown shown;
    // Before there are poses: how to begin, on every tab.
    SS.GW.showMotionWindow = true;
    ShootRows(&SS.MW, "guide_tabs_empty.png", "", "", 760);
    Arm arm = PosedArm();
    hGroup hg = SS.GW.activeGroup;
    // Where the motion window and the motion tools are opened from.
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    ShootRows(&SS.TW, "guide_pose_row.png", "poses", "dimensions in active", 900);
    // How near the tip comes to a post by the base.
    hRequest post = AddCircle(Vector::From(-6, 6, 0), 1.5);
    for(int i : { 1 }) Lock(post.entity(i));
    AddConstraint(Constraint::Type::DIAMETER, {}, {}, post.entity(0), {}, 3);
    Regenerate();
    Select({}, { post.entity(0), arm.link2.entity(0) });
    Constraint::MenuConstrain(Command::CLEARANCE);
    SS.GW.ClearSelection();
    hConstraint gap = {};
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::CLEARANCE) gap = c.h;
    }
    Get(gap)->watched = 1;
    Get(gap)->limits = Constraint::LIMIT_MIN;
    Get(gap)->limitMin = 2;
    Get(arm.upperLength)->designVar = 1;
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    SS.MovePoseTo(hg, 1.4);
    Regenerate();
    View(-2, 8, 16);
    ShootGraphics("clearance.png", 640, 460);

    // Swept, from 8 to 12, five values.
    SS.StartDesignSweep(arm.upperLength, 8, 12, 5);
    while(SS.StepDesignSweep()) {}
    SS.designSweep.from = 8;
    SS.designSweep.to = 12;
    Regenerate();
    View(-2, 10, 14);
    ShootGraphics("sweep_paths.png", 640, 520);
    // The motion window's tabs, each; and each part of them, for the guide.
    SS.GW.showMotionWindow = true;
    SS.MW.tab = MotionWindow::TAB_TIMING;
    ShootRows(&SS.MW, "guide_timing_moves.png", "motion of", "dimensions", 1120);
    SS.MW.tab = MotionWindow::TAB_DESIGN;
    ShootRows(&SS.MW, "tab_design.png", "motion of", "", 900);
    SS.MW.tab = MotionWindow::TAB_CHECKS;
    ShootRows(&SS.MW, "tab_checks.png", "motion of", "", 900);
    ShootRows(&SS.MW, "guide_tools_watched.png", " watched", "near singular", 900);
    ShootRows(&SS.MW, "guide_tools_checks.png", "near singular", "clearance between", 900);
    SS.MW.tab = MotionWindow::TAB_OUTPUT;
    ShootRows(&SS.MW, "tab_output.png", "motion of", "", 900);
    SS.MW.tab = MotionWindow::TAB_TIMING;
    // A dimension's page, where it's watched, or made a design variable.
    Select({ arm.upperLength }, {});
    ShootRows(&SS.TW, "guide_dimension_page.png", "", "", 680);
    SS.GW.ClearSelection();

    // The tip's path, as splines, in a sketch of their own.
    SS.ClearDesignSweep();
    CHECK_TRUE(SS.MakePathsIntoSplines(hg));
    View(-2, 10, 14);
    ShootGraphics("guide_splines.png", 640, 520);
}

// The arm's motion as posed, and a second motion set of the same arm,
// reaching down under the base instead; the other drawn over the sketch, in
// its colour; and the sets in the property browser.
TEST_CASE(docs_motion_sets) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    WindowsShown shown;
    Arm arm = PosedArm();
    hGroup hg = SS.GW.activeGroup;
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    SS.MovePoseTo(hg, 1.5);
    Regenerate();
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    ShootRows(&SS.TW, "motion_set_one.png", "motion set", "pose mode (the", 900);

    CHECK_TRUE(SS.NewMotionSet(hg, /*copy=*/false));
    CHECK_TRUE(SS.RenameMotionSet(hg, 1, "reach under"));
    SS.SetPoseMode(hg, false);
    SetValue(arm.shoulderAngle, -20);
    SetValue(arm.elbowAngle, -40);
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, -60);
    SetValue(arm.elbowAngle, -50);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0.5);
    CHECK_TRUE(SS.SwitchMotionSet(hg, 0));
    SS.MovePoseTo(hg, 1.5);
    Regenerate();
    Act::SetGroupPaths(hg, Group::PATHS_EVERY_SET);
    SS.RefreshGroupPaths(/*all=*/true);
    View(0, 0, 12);
    ShootGraphics("motion_sets.png", 640, 560);
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    ShootRows(&SS.TW, "motion_sets_list.png", "motion sets", "pose mode (the", 900);
    Act::SetGroupPaths(hg, Group::PATHS_NONE);
}

// The arm with two drive sets, its joints and where its tip is: the sets in
// the property browser; and a move taught by each, out of pose mode, the
// tip's path curved where the joints drive and straight where the tip does.
TEST_CASE(docs_drive_sets) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    WindowsShown shown;
    Arm arm = MakeArm(30, 45, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    Get(arm.shoulderAngle)->alias = "J1";
    Get(arm.elbowAngle)->alias = "J2";
    Get(arm.tipX)->alias = "tip_x";
    Get(arm.tipY)->alias = "tip_y";
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.shoulderAngle, arm.elbowAngle }));
    CHECK_TRUE(SS.NewDriveSet(hg, { arm.tipX, arm.tipY }));
    CHECK_TRUE(SS.RenameDriveSet(hg, 0, "joints"));
    CHECK_TRUE(SS.RenameDriveSet(hg, 1, "tip"));
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 90);
    SetValue(arm.elbowAngle, 40);
    SS.TeachPose(hg, 1);
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    SetValue(arm.tipX, 9);
    SetValue(arm.tipY, 4);
    SS.TeachPose(hg, 2);
    Regenerate();
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    ShootRows(&SS.TW, "drive_sets_list.png", " drive sets", "dimensions in", 900);

    SS.SetPoseMode(hg, true);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    SS.MovePoseTo(hg, 1);
    Regenerate();
    View(0, 6, 14);
    ShootGraphics("drive_sets_moves.png", 640, 560);

    // At B, the move from A to it switched to the tip: straight too, and the
    // sets as they drive it.
    CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
    Regenerate();
    ShootGraphics("drive_sets_switched.png", 640, 560);
    ShootRows(&SS.TW, "drive_sets_pose_mode.png", " drive sets", "dimensions in", 900);
}

// An arm reaching out straight, as its tip drives it: near singular there,
// orange; and the moves by cam laws.
TEST_CASE(docs_near_singular_and_laws) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    WindowsShown shown;
    Arm arm = MakeArm(30, 90, 10, 8);
    AddTipCoordinates(&arm);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.elbowAngle, 2);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0.5);
    for(hConstraint hc : { arm.shoulderAngle, arm.elbowAngle }) {
        SetState(hc, Constraint::POSE_FREE);
    }
    for(hConstraint hc : { arm.tipX, arm.tipY }) SetState(hc, Constraint::POSE_DRIVES);
    SS.MovePoseTo(hg, 0);
    Regenerate();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.GW.MakeSelected(arm.elbow);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    Regenerate();
    View(6, 8, 22);
    ShootGraphics("near_singular.png", 560, 420);
    SS.GW.showMotionWindow = true;
    ShootRows(&SS.MW, "near_singular_moves.png", "moves", "dimensions", 1120);

    // By the cycloidal law, the tip's x and y in the plots.
    G()->poseLaw[1] = Group::LAW_CYCLOIDAL;
    G()->poseTime[1] = 2;
    Regenerate();
    ShootRows(&SS.MW, "cam_law_moves.png", "moves", "dimensions", 1120);
    ShootRows(&SS.MW, "cam_law_plots.png", "plots", "", 900);
}

// A group's own points, normals, construction and workplanes: shown its own
// way, over the toolbar. The sketch's points never, its workplane always,
// while a sketch in 3d after it is active, with its points as the toolbar.
TEST_CASE(docs_group_display) {
    if(!Dir()) return;
    CHECK_LOAD("workplane.slvs");
    Clean();
    WindowsShown shown;
    hGroup a = SS.GW.activeGroup;
    AddLine(Vector::From(0, 0, 0), Vector::From(20, 0, 0));
    hRequest c = AddLine(Vector::From(0, 0, 0), Vector::From(12, 12, 0));
    SK.GetRequest(c)->construction = true;
    Group g = {};
    g.type = Group::Type::DRAWING_3D;
    g.name = "sketch-in-3d";
    g.visible = true;
    g.color = RGBi(100, 100, 100);
    g.scale = 1;
    g.order = G()->order + 1;
    SK.group.AddAndAssignId(&g);
    SS.GW.activeGroup = g.h;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    G()->Activate();
    AddLine(Vector::From(4, 8, 0), Vector::From(22, 14, 0));
    SK.GetGroup(a)->showPoints = Group::SHOW_NEVER;
    SK.GetGroup(a)->showWorkplanes = Group::SHOW_ALWAYS;
    Regenerate();
    View(10, 6, 14);
    ShootGraphics("group_display.png", 460, 320);
    SS.TW.GoToScreen(TextWindow::Screen::GROUP_INFO);
    SS.TW.shown.group = a;
    SS.TW.Show();
    ShootRows(&SS.TW, "group_display_page.png", "show entities from this group",
              "force NURBS", 620);
}
