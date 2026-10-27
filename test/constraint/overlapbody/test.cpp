#include "solvespace.h"

#include "harness.h"

// Overlap rules whose sides count as the whole body their curves move with,
// along the moves between poses: found from a walk of the moves, kept, and
// counted so, shown, saved and undone; and as what they're part of out of
// pose mode.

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

static void Regenerate() {
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static Vector At(hEntity he) {
    return SK.GetEntity(he)->PointGetNum();
}

static void Fix(hEntity point) {
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, point, Entity::NO_ENTITY,
                          Entity::NO_ENTITY);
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

static hEntity AddPoint(Vector p) {
    hRequest hr = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(0))->PointForceTo(p);
    return hr.entity(0);
}

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

static void SetValue(hConstraint hc, double value) {
    SK.GetConstraint(hc)->ApplyEditedValue(ssprintf("%.17g", value));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static Constraint *Get(hConstraint hc) {
    return SK.GetConstraint(hc);
}

static bool Broken(hConstraint hc) {
    return Get(hc)->overlapBroken;
}

// A two-link arm on a fixed base, its upper link drawn as two lines, not made
// rigid: the link, and a brace from the elbow back to a point over the link's
// middle, held to the link by its distances from both ends of it. And a post,
// a fixed point over the link's middle at the first pose, 2 from the brace's
// end and 4 from the link. Taught at two poses, by its joints, in pose mode,
// at the first; or at only one, if asked.
struct Arm {
    hGroup      group;
    hRequest    base, upper, brace, lower;
    hEntity     post;
    hConstraint shoulder, elbow;
};

static Arm MakeArm(int poses = 2) {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Arm arm = {};
    arm.base = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0));
    arm.upper = AddLine(Vector::From(0, 0, 0), Vector::From(10, 0, 0));
    arm.brace = AddLine(Vector::From(10, 0, 0), Vector::From(5, 2, 0));
    arm.lower = AddLine(Vector::From(10, 0, 0), Vector::From(18, 0, 0));
    for(int i : { 1, 2 }) Fix(arm.base.entity(i));
    Constraint::ConstrainCoincident(arm.base.entity(2), arm.upper.entity(1));
    Constraint::ConstrainCoincident(arm.upper.entity(2), arm.brace.entity(1));
    Constraint::ConstrainCoincident(arm.upper.entity(2), arm.lower.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, arm.upper.entity(1), arm.upper.entity(2),
                  {}, {}, 10);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, arm.lower.entity(1), arm.lower.entity(2),
                  {}, {}, 8);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, arm.upper.entity(1), arm.brace.entity(2),
                  {}, {}, sqrt(29.0));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, arm.brace.entity(1), arm.brace.entity(2),
                  {}, {}, sqrt(29.0));
    arm.shoulder = AddConstraint(Constraint::Type::ANGLE, {}, {}, arm.base.entity(0),
                                 arm.upper.entity(0), 0);
    arm.elbow = AddConstraint(Constraint::Type::ANGLE, {}, {}, arm.upper.entity(0),
                              arm.lower.entity(0), 0);
    Get(arm.shoulder)->ModifyToSatisfy();
    Get(arm.elbow)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    for(hConstraint hc : { arm.shoulder, arm.elbow }) {
        SS.GW.ClearSelection();
        SS.GW.MakeSelected(hc);
        Constraint::MenuConstrain(Command::JOINT_ANGLE);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    arm.group = SS.GW.activeGroup;
    SetValue(arm.shoulder, 10);
    SetValue(arm.elbow, 20);
    SS.TeachPose(arm.group, 0);
    if(poses > 1) {
        SetValue(arm.shoulder, 120);
        SetValue(arm.elbow, 60);
        SS.TeachPose(arm.group, 1);
    }
    SS.SetPoseMode(arm.group, true);
    if(poses > 1) SS.MovePoseTo(arm.group, 0);
    Vector shoulder = At(arm.upper.entity(1)), elbow = At(arm.upper.entity(2)),
           middle = shoulder.Plus(elbow).ScaledBy(0.5),
           over = At(arm.brace.entity(2)).Minus(middle).WithMagnitude(1);
    arm.post = AddPoint(middle.Plus(over.ScaledBy(4)));
    Fix(arm.post);
    Regenerate();
    return arm;
}

static hConstraint Rule(hEntity a, hEntity b, double margin, bool bodyA, bool bodyB) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = Constraint::Type::OVERLAP_APART;
    c.entityA = a;
    c.entityB = b;
    c.valA = margin;
    c.wholeBody = bodyA ? 1 : 0;
    c.wholeBody2 = bodyB ? 1 : 0;
    hConstraint hc = Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    Regenerate();
    return hc;
}

static std::vector<hEntity> Curves(hConstraint hc, bool second) {
    return SS.OverlapSideCurves(*Get(hc), second);
}

static std::string RowText(TextGridWindow *w, int r) {
    std::string s;
    for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
        uint32_t ch = w->text[r][c];
        s += (ch < 0x80 && ch != 0) ? (char)ch : ' ';
    }
    return s;
}
static int FindRow(TextGridWindow *w, const std::string &what) {
    for(int r = 0; r < w->rows; r++) {
        if(RowText(w, r).find(what) != std::string::npos) return r;
    }
    return -1;
}

// The upper link and its brace are one body, as they move, though nothing
// makes them so; and a rule kept apart from the post by the whole body it
// moves with counts both, and is broken by the brace, which the link alone
// isn't. Found with the preview not shown, by a walk of its own, and kept
// while the moves are the same. And toggled, with just this curve, the one
// or the other, and undone.
TEST_CASE(whole_body_counted) {
    CHECK_LOAD("../overlap/workplane.slvs");
    Arm arm = MakeArm();
    CHECK_TRUE(SK.GetGroup(arm.group)->PoseModeActive());
    CHECK_FALSE(SS.posePreview.group == arm.group);
    hEntity upper = arm.upper.entity(0), brace = arm.brace.entity(0),
            lower = arm.lower.entity(0);
    const std::vector<hEntity> both = { upper, brace };
    int walks = SS.poseBodiesWalks;
    hConstraint hc = Rule(upper, arm.post, 3, /*bodyA=*/true, /*bodyB=*/false);
    CHECK_TRUE(SS.poseBodiesWalks == walks + 1);
    CHECK_TRUE(Curves(hc, false) == both);
    std::string name = SS.OverlapSideName(*Get(hc), false);
    CHECK_TRUE(name.find("the body") != std::string::npos);
    CHECK_TRUE(name.find("2 curves") != std::string::npos);
    CHECK_TRUE(SS.OverlapBodyFallback(*Get(hc), false).empty());
    CHECK_TRUE(Broken(hc));
    CHECK_EQ_EPS(SS.OverlapMargin(*Get(hc)), -1);
    Regenerate();
    Regenerate();
    CHECK_TRUE(SS.poseBodiesWalks == walks + 1);
    CHECK_TRUE(Curves(hc, false) == both);
    // Nor as S moves along them; to the last pose, where the post is clear of
    // it all.
    CHECK_TRUE(SS.MovePoseTo(arm.group, 0.5));
    Regenerate();
    CHECK_TRUE(SS.poseBodiesWalks == walks + 1);
    CHECK_TRUE(SS.MovePoseTo(arm.group, 1));
    Regenerate();
    CHECK_TRUE(SS.poseBodiesWalks == walks + 1);
    CHECK_TRUE(Curves(hc, false) == both);
    CHECK_FALSE(Broken(hc));
    CHECK_TRUE(SS.MovePoseTo(arm.group, 0));
    CHECK_TRUE(Broken(hc));

    // The lower link is a body of its own, of one curve; on the second side.
    hConstraint second = Rule(arm.post, lower, 0, /*bodyA=*/false, /*bodyB=*/true);
    CHECK_TRUE(Curves(second, true) == std::vector<hEntity>({ lower }));
    CHECK_TRUE(SS.OverlapSideName(*Get(second), true).find("1 curve") != std::string::npos);
    CHECK_TRUE(SS.poseBodiesWalks == walks + 1);

    // As what it's part of, by its checkbox: the link alone, which holds. And
    // the walk of the moves, which checks the rule at every step, walked again
    // for it, where with nothing changed it's found as it was.
    Regenerate();
    CHECK_TRUE(SS.poseWalk.group == arm.group && SS.poseWalk.samplesSolved == 0);
    TextWindow::ScreenOverlapSide('c', hc.v);
    Regenerate();
    CHECK_TRUE(SS.poseWalk.samplesSolved > 0);
    CHECK_FALSE(Get(hc)->wholeBody);
    CHECK_TRUE(Curves(hc, false) == std::vector<hEntity>({ upper }));
    CHECK_FALSE(Broken(hc));
    CHECK_EQ_EPS(SS.OverlapMargin(*Get(hc)), 1);
    // Undone, the whole body again.
    SS.UndoUndo();
    CHECK_TRUE(Get(hc)->wholeBody);
    CHECK_TRUE(Curves(hc, false) == both);
    CHECK_TRUE(Broken(hc));
    // And redone.
    SS.UndoRedo();
    CHECK_FALSE(Get(hc)->wholeBody);
    CHECK_FALSE(Broken(hc));
    SS.UndoUndo();
    CHECK_TRUE(Get(hc)->wholeBody);

    // Just this curve, or the whole body: either turns the other off.
    TextWindow::ScreenOverlapSide('a', hc.v);
    CHECK_TRUE(Get(hc)->other && !Get(hc)->wholeBody);
    Regenerate();
    CHECK_TRUE(Curves(hc, false) == std::vector<hEntity>({ upper }));
    TextWindow::ScreenOverlapSide('c', hc.v);
    CHECK_TRUE(!Get(hc)->other && Get(hc)->wholeBody);
    Regenerate();
    CHECK_TRUE(Curves(hc, false) == both);
    TextWindow::ScreenOverlapSide('b', second.v);
    CHECK_TRUE(Get(second)->other2 && !Get(second)->wholeBody2);
    TextWindow::ScreenOverlapSide('d', second.v);
    CHECK_TRUE(!Get(second)->other2 && Get(second)->wholeBody2);

    // Found again when the moves change: the elbow not turning, the lower
    // link moves with the upper, and is of its body.
    SS.EditPose(arm.group, 1);
    SetValue(arm.elbow, 20);
    SS.StopPoseEdit(arm.group);
    Regenerate();
    CHECK_TRUE(SS.poseBodiesWalks > walks + 1);
    CHECK_TRUE(Curves(hc, false) == std::vector<hEntity>({ upper, brace, lower }));
}

// The same body with the preview shown, per body, as without it; and each
// body of the envelope is what a rule's side counts as, for any of its
// curves.
TEST_CASE(whole_body_as_the_envelope_has_it) {
    CHECK_LOAD("../overlap/workplane.slvs");
    SS.poseEnvelope.shown = SS.poseEnvelope.perBody = false;
    Arm arm = MakeArm();
    hEntity upper = arm.upper.entity(0), brace = arm.brace.entity(0),
            lower = arm.lower.entity(0);
    hConstraint hc = Rule(upper, arm.post, 3, /*bodyA=*/true, /*bodyB=*/false);
    std::vector<hEntity> hidden = Curves(hc, false);
    CHECK_TRUE(hidden == std::vector<hEntity>({ upper, brace }));

    TextWindow::ScreenPoseEnvelope('b', arm.group.v);
    CHECK_TRUE(SS.posePreview.group == arm.group);
    SS.UpdatePoseEnvelope();
    const auto &env = SS.poseEnvelope;
    CHECK_TRUE(env.bodies == 2);
    CHECK_TRUE(env.bodyCurves.size() == 2);
    int b = SS.PoseEnvelopeBodyOf(upper);
    CHECK_TRUE(b >= 0 && SS.PoseEnvelopeBodyOf(brace) == b);
    CHECK_TRUE(SS.PoseEnvelopeBodyOf(lower) >= 0 && SS.PoseEnvelopeBodyOf(lower) != b);
    // The base doesn't move, so has no outline.
    CHECK_TRUE(SS.PoseEnvelopeBodyOf(arm.base.entity(0)) < 0);
    CHECK_TRUE(env.bodyCurves[b] == hidden);
    Regenerate();
    CHECK_TRUE(Curves(hc, false) == hidden);
    for(int i = 0; i < env.bodies; i++) {
        hEntity standIn = SS.PoseEnvelopeStandIn(i);
        std::vector<hEntity> curves;
        CHECK_TRUE(SS.PoseBodyOf(standIn, &curves));
        CHECK_TRUE(curves == env.bodyCurves[i]);
    }
    CHECK_TRUE(SS.PoseEnvelopeStandIn(b) == upper);
    SS.poseEnvelope.shown = SS.poseEnvelope.perBody = false;
}

// Saved and loaded, each side as it was; and out of pose mode, or with too few
// poses, as what it's part of, which the rule's page says, and as the body
// again back in pose mode.
TEST_CASE(whole_body_saved_and_out_of_pose_mode) {
    CHECK_LOAD("../overlap/workplane.slvs");
    Arm arm = MakeArm();
    hEntity upper = arm.upper.entity(0), brace = arm.brace.entity(0),
            lower = arm.lower.entity(0);
    hConstraint hc = Rule(upper, arm.post, 3, /*bodyA=*/true, /*bodyB=*/false);
    hConstraint second = Rule(arm.post, lower, 0, /*bodyA=*/false, /*bodyB=*/true);
    Platform::Path path = helper->GetAssetPath(__FILE__, "body.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    StubUndoMenus();
    CHECK_TRUE(Get(hc)->wholeBody && !Get(hc)->wholeBody2 && !Get(hc)->other);
    CHECK_TRUE(!Get(second)->wholeBody && Get(second)->wholeBody2);
    CHECK_TRUE(SK.GetGroup(arm.group)->PoseModeActive());
    Regenerate();
    CHECK_TRUE(Curves(hc, false) == std::vector<hEntity>({ upper, brace }));
    CHECK_TRUE(Curves(second, true) == std::vector<hEntity>({ lower }));
    CHECK_TRUE(Broken(hc));

    // Out of pose mode, the link alone, as what it's part of; and so it says.
    SS.SetPoseMode(arm.group, false);
    Regenerate();
    CHECK_FALSE(SK.GetGroup(arm.group)->PoseModeActive());
    CHECK_TRUE(Curves(hc, false) == std::vector<hEntity>({ upper }));
    CHECK_FALSE(Broken(hc));
    std::string why = SS.OverlapBodyFallback(*Get(hc), false);
    CHECK_TRUE(why.find("out of pose mode") != std::string::npos);
    CHECK_TRUE(SS.OverlapBodyFallback(*Get(second), false).empty());
    SS.TW.canvas = std::make_shared<CairoPixmapRenderer>();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(hc);
    SS.TW.Show();
    CHECK_TRUE(FindRow(&SS.TW, "the whole body it moves with") >= 0);
    CHECK_TRUE(FindRow(&SS.TW, "(out of pose mode, so counted as what it's part of)") >= 0);
    // Back in pose mode, the whole body again, and not said otherwise.
    SS.SetPoseMode(arm.group, true);
    Regenerate();
    CHECK_TRUE(Curves(hc, false) == std::vector<hEntity>({ upper, brace }));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(hc);
    SS.TW.Show();
    CHECK_TRUE(FindRow(&SS.TW, "out of pose mode") < 0);
    SS.GW.ClearSelection();
    SS.TW.canvas = nullptr;
}

// With only one pose taught there are no moves, so no body: as what it's part
// of, the link alone; and it says why.
TEST_CASE(whole_body_with_one_pose) {
    CHECK_LOAD("../overlap/workplane.slvs");
    Arm arm = MakeArm(/*poses=*/1);
    CHECK_TRUE(SK.GetGroup(arm.group)->poseMode);
    CHECK_FALSE(SK.GetGroup(arm.group)->PoseModeActive());
    hConstraint hc = Rule(arm.upper.entity(0), arm.post, 3, /*bodyA=*/true, /*bodyB=*/false);
    CHECK_TRUE(Curves(hc, false) == std::vector<hEntity>({ arm.upper.entity(0) }));
    std::string why = SS.OverlapBodyFallback(*Get(hc), false);
    CHECK_TRUE(why.find("fewer than two poses") != std::string::npos);
}
