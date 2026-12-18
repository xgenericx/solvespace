#include <chrono>
#include "solvespace.h"

#include "harness.h"

// Obstacles: lines and curves of what's round the mechanism, which everything
// that moves keeps out of, and work areas, which it keeps inside; each kept by
// a rule of its own, made from it, in each group in pose mode; and which,
// dragged, push the poses, as the push brush does, an obstacle held at the
// mouse.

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

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

static void Fix(hEntity point) {
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, point,
                          Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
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

static Vector At(hEntity he) {
    return SK.GetEntity(he)->PointGetNum();
}

namespace {
// A planar arm: a fixed base line along x to the shoulder at the origin, then
// two links, each with a length, and at each joint a joint angle; and where
// its tip is, in x and y, as reference dimensions, which only measure.
struct Arm {
    hEntity shoulder, elbow, tip, baseLine, upperLink, lowerLink, acrossLine;
    hConstraint shoulderAngle, elbowAngle, upperLength, lowerLength;
    hConstraint tipX, tipY;
};
}

static Arm MakeArm(double shoulderDegrees, double elbowDegrees, double upper, double lower) {
    StubUndoMenus();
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
    arm.upperLink = link1.entity(0);
    arm.lowerLink = link2.entity(0);
    for(int i : { 1, 2 }) Fix(base.entity(i));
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
    arm.acrossLine = across.entity(0);
    for(int i : { 1, 2 }) Fix(across.entity(i));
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

// The arm taught at three poses, A, B and C, by its joints, in pose mode.
static Arm ThreePoses() {
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 30);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 90);
    SetValue(arm.elbowAngle, 10);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    return arm;
}

// Where the tip is, so far from A to B, u: the shoulder going from 30 to 60
// and the elbow from 45 to 30.
static Vector TipAt(double u) {
    double a1 = (30 + 30 * u) * PI / 180, a2 = a1 + (45 - 15 * u) * PI / 180;
    return Vector::From(10 * cos(a1) + 8 * cos(a2), 10 * sin(a1) + 8 * sin(a2), 0);
}

// A circle of radius r, its radius held, and its centre fixed.
static hRequest Post(Vector at, double r) {
    hRequest post = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(post.entity(1))->PointForceTo(at);
    SK.GetEntity(post.entity(32))->NormalForceTo(Quaternion::From(Vector::From(1, 0, 0),
                                                                   Vector::From(0, 1, 0)));
    SK.GetEntity(post.entity(64))->DistanceForceTo(r);
    AddConstraint(Constraint::Type::DIAMETER, {}, {}, post.entity(0), {}, 2 * r);
    Fix(post.entity(1));
    return post;
}

// Lines and curves made obstacles, or work areas, as the menu does.
static void MakeObstacle(std::vector<hEntity> of, int kind = Request::OBSTACLE) {
    StubUndoMenus();
    SS.ToggleObstacles(of, kind);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

// A post, made an obstacle, clear by so much.
static hRequest ObstaclePost(Vector at, double r, double clearance = 0) {
    hRequest post = Post(at, r);
    SS.obstacleClearance = clearance;
    MakeObstacle({ post.entity(0) });
    SS.obstacleClearance = 0;
    return post;
}

// A loop of lines, each fixed where it is, round the corners given; its first.
static hEntity FixedLoop(const std::vector<Vector> &corners) {
    hEntity first;
    for(size_t i = 0; i < corners.size(); i++) {
        hRequest hr = AddLine(corners[i], corners[(i + 1) % corners.size()]);
        for(int e : { 1, 2 }) Fix(hr.entity(e));
        if(i == 0) first = hr.entity(0);
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return first;
}

// The lines of a loop from its first, as FixedLoop makes them, in order.
static std::vector<hEntity> LoopFrom(hEntity first, int n) {
    std::vector<hEntity> lines;
    for(int i = 0; i < n; i++) lines.push_back(hRequest{ first.request().v + (uint32_t)i }.entity(0));
    return lines;
}

// What an obstacle keeps in the active group, by the first of its lines and
// curves; or none.
static hConstraint RuleOf(hEntity obstacle) {
    for(hConstraint hc : SS.ObstacleRulesOf(obstacle)) {
        if(Get(hc)->group == SS.GW.activeGroup) return hc;
    }
    return {};
}

static int ObstacleRulesIn(hGroup hg) {
    int n = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.IsObstacleRule() && c.group == hg) n++;
    }
    return n;
}

// How much a rule keeps to, more than it must, at each step of the moves, of
// an obstacle's, everything that moves, the worst of it; walked with those
// values; NaN where a step can't be solved.
static std::vector<double> MarginsAlong(hConstraint rule,
                                        const std::vector<SolveSpaceUI::PoseOverride> &with = {}) {
    auto &collect = SS.prodCollect;
    int last = (G()->PoseCount() - 1) * G()->PoseSteps();
    collect = {};
    collect.on = true;
    collect.rules = { rule };
    collect.parts = { -1 };
    collect.margin.assign(1, std::vector<double>(last + 1, NAN));
    SolveSpaceUI::PoseWalkResult r;
    SS.WalkPoseWith(SS.GW.activeGroup, with, &r);
    std::vector<double> m = collect.margin[0];
    collect = {};
    return m;
}

// The least of them; or minus a lot, if any step can't be solved.
static double Least(const std::vector<double> &m) {
    double least = VERY_POSITIVE;
    for(double v : m) least = std::isfinite(v) ? min(least, v) : -VERY_POSITIVE;
    return least;
}

static std::vector<double> PoseValues(hConstraint hc) {
    std::vector<double> v;
    for(int i = 0; i < G()->PoseCount(); i++) v.push_back(Get(hc)->poseValue[i]);
    return v;
}

static bool Has(const std::vector<hConstraint> &list, hConstraint hc) {
    return std::find(list.begin(), list.end(), hc) != list.end();
}

static bool Has(const std::vector<hEntity> &list, hEntity he) {
    return std::find(list.begin(), list.end(), he) != list.end();
}

// The moves walked as shown, the tip's path previewed, without the group's
// paths made drawn, which is kept with it, and undone; and whether the moves
// break a rule, in any of them.
static bool BrokenAlong(const Arm &arm, hConstraint rule) {
    hGroup hg = SS.GW.activeGroup;
    if(SS.posePreview.group != hg) SS.StartPosePreview(hg, { arm.tip });
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    for(const std::vector<hConstraint> &past : SS.poseWalk.pastLimits) {
        if(Has(past, rule)) return true;
    }
    return false;
}

// Made an obstacle, or a work area, and not; one or the other, never for
// construction too; and only of lines and curves. Undone, as it was.
TEST_CASE(obstacle_marked_and_unmarked) {
    CHECK_LOAD("../poses/workplane.slvs");
    StubUndoMenus();
    hRequest post = Post(Vector::From(0, 0, 0), 2);
    hRequest line = AddLine(Vector::From(5, 0, 0), Vector::From(9, 0, 0));
    SK.GetRequest(line)->construction = true;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    MakeObstacle({ post.entity(0), line.entity(0) });
    CHECK_TRUE(SK.GetRequest(post)->obstacle == Request::OBSTACLE);
    CHECK_TRUE(SK.GetRequest(line)->obstacle == Request::OBSTACLE);
    CHECK_FALSE(SK.GetRequest(line)->construction);
    // Of every entity of it, its points too.
    CHECK_TRUE(SK.GetEntity(post.entity(0))->obstacle == Request::OBSTACLE);
    CHECK_TRUE(SK.GetEntity(post.entity(1))->obstacle == Request::OBSTACLE);
    CHECK_TRUE(Style::ForEntity(post.entity(0)).v == Style::OBSTACLE);

    // All of them already so, made not.
    MakeObstacle({ post.entity(0), line.entity(0) });
    CHECK_TRUE(SK.GetRequest(post)->obstacle == 0);
    CHECK_TRUE(SK.GetRequest(line)->obstacle == 0);
    // Some so and some not, all made so.
    MakeObstacle({ post.entity(0) });
    MakeObstacle({ post.entity(0), line.entity(0) });
    CHECK_TRUE(SK.GetRequest(post)->obstacle == Request::OBSTACLE &&
               SK.GetRequest(line)->obstacle == Request::OBSTACLE);
    // A work area instead.
    MakeObstacle({ post.entity(0) }, Request::WORK_AREA);
    CHECK_TRUE(SK.GetRequest(post)->obstacle == Request::WORK_AREA);
    CHECK_TRUE(Style::ForEntity(post.entity(0)).v == Style::WORK_AREA);
    // Made construction, it's no longer an obstacle... by the menu, which
    // does only that; and an obstacle made again isn't construction.
    // Nothing that isn't a line or a curve.
    hRequest point = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    CHECK_FALSE(SS.ToggleObstacles({ point.entity(0) }, Request::OBSTACLE));
    CHECK_FALSE(SS.ToggleObstacles({}, Request::OBSTACLE));
    CHECK_TRUE(SK.GetRequest(point)->obstacle == 0);

    // Undone, as each was: before it was a work area, both obstacles; and
    // before that, just the post.
    SS.UndoUndo();
    CHECK_TRUE(SK.GetRequest(post)->obstacle == Request::OBSTACLE &&
               SK.GetRequest(line)->obstacle == Request::OBSTACLE);
    SS.UndoUndo();
    CHECK_TRUE(SK.GetRequest(post)->obstacle == Request::OBSTACLE &&
               SK.GetRequest(line)->obstacle == 0);
}

// Its clearance, as configured when it's made one, kept with it: a change of
// what's configured after doesn't change it. Given its own, all of its loop.
TEST_CASE(obstacle_clearance_kept_with_it) {
    CHECK_LOAD("../poses/workplane.slvs");
    StubUndoMenus();
    hRequest post = Post(Vector::From(0, 0, 0), 2);
    SS.obstacleClearance = 1.5;
    MakeObstacle({ post.entity(0) });
    SS.obstacleClearance = 3;
    CHECK_EQ_EPS(SK.GetRequest(post)->obstacleClearance, 1.5);
    // Made not, and an obstacle again, as configured then.
    MakeObstacle({ post.entity(0) });
    MakeObstacle({ post.entity(0) });
    CHECK_EQ_EPS(SK.GetRequest(post)->obstacleClearance, 3);
    SS.obstacleClearance = 0;

    hEntity first = FixedLoop({ Vector::From(10, 0, 0), Vector::From(14, 0, 0),
                                Vector::From(14, 4, 0), Vector::From(10, 4, 0) });
    std::vector<hEntity> square = LoopFrom(first, 4);
    MakeObstacle(square);
    CHECK_TRUE(SS.SetObstacleClearance(square[2], 0.75));
    for(hEntity he : square) CHECK_EQ_EPS(SK.GetRequest(he.request())->obstacleClearance, 0.75);
    CHECK_FALSE(SS.SetObstacleClearance(square[2], -1));
    // Nor of what isn't an obstacle.
    hRequest line = AddLine(Vector::From(20, 0, 0), Vector::From(24, 0, 0));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_FALSE(SS.SetObstacleClearance(line.entity(0), 1));
    SS.UndoUndo();
    for(hEntity he : square) CHECK_EQ_EPS(SK.GetRequest(he.request())->obstacleClearance, 0);
}

// Saved with the file, and loaded, as made; and what it keeps by itself, not
// saved, but made again from it; and its goal. Copied and pasted, an obstacle
// still, its goal too, with nothing it keeps by itself copied.
TEST_CASE(obstacle_saved_and_copied) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    (void)arm;
    hRequest post = ObstaclePost(Vector::From(-20, 20, 0), 1, 0.5);
    CHECK_TRUE(SS.SetObstacleGoal(post.entity(0), 1.5));
    CHECK_TRUE(ObstacleRulesIn(SS.GW.activeGroup) == 1);
    int constraints = 0;
    for(const Constraint &c : SK.constraint) {
        if(!c.IsObstacleRule()) constraints++;
    }

    Platform::Path path = helper->GetAssetPath(__FILE__, "obstacles.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    std::string text;
    CHECK_TRUE(ReadFile(path, &text));
    CHECK_TRUE(text.find("Request.obstacle=1\n") != std::string::npos);
    CHECK_TRUE(text.find("Request.obstacleClearance=0.5") != std::string::npos);
    CHECK_TRUE(text.find("Request.obstacleGoal=1.5") != std::string::npos);
    int saved = 0;
    for(size_t at = text.find("AddConstraint"); at != std::string::npos;
        at = text.find("AddConstraint", at + 1)) {
        saved++;
    }
    CHECK_TRUE(saved == constraints);
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    RemoveFile(path);
    CHECK_TRUE(SK.GetRequest(post)->obstacle == Request::OBSTACLE);
    CHECK_EQ_EPS(SK.GetRequest(post)->obstacleClearance, 0.5);
    CHECK_EQ_EPS(SK.GetRequest(post)->obstacleGoal, 1.5);
    CHECK_TRUE(ObstacleRulesIn(SS.GW.activeGroup) == 1);
    CHECK_EQ_EPS(Get(RuleOf(post.entity(0)))->valA, 0.5);

    // Copied, and pasted.
    StubUndoMenus();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(post.entity(0));
    SS.GW.CopySelection();
    int requests = SK.request.n;
    SS.GW.PasteClipboard(Vector::From(3, 0, 0), 0, 1);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.request.n == requests + 1);
    int obstacles = 0;
    for(const Request &r : SK.request) {
        if(r.obstacle != Request::OBSTACLE) continue;
        obstacles++;
        CHECK_EQ_EPS(r.obstacleGoal, 1.5);
    }
    CHECK_TRUE(obstacles == 2);
    CHECK_TRUE(ObstacleRulesIn(SS.GW.activeGroup) == 2);
}

// Kept by a rule of its own in each group in pose mode it's drawn in or
// comes before; none in a group not in pose mode. The rule keeps everything
// that moves out of it, or for a work area, in it, by its clearance, and
// pushes the poses; and goes with it.
TEST_CASE(obstacle_keeps_a_rule_in_each_pose_group) {
    CHECK_LOAD("../poses/workplane.slvs");
    StubUndoMenus();
    MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    hRequest post = Post(Vector::From(-20, 20, 0), 1);
    MakeObstacle({ post.entity(0) });
    CHECK_TRUE(ObstacleRulesIn(hg) == 0);
    SS.SetPoseMode(hg, true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(ObstacleRulesIn(hg) == 1);
    hConstraint rule = RuleOf(post.entity(0));
    CHECK_TRUE(rule.v != 0);
    Constraint *c = Get(rule);
    CHECK_TRUE(c->type == Constraint::Type::OVERLAP_APART);
    CHECK_TRUE(c->entityB == post.entity(0) && c->entityA.v == 0);
    CHECK_TRUE(c->reshapesPoses && c->IsObstacleRule());
    CHECK_TRUE(c->workplane == SK.GetRequest(post)->workplane);

    // A work area keeps inside.
    MakeObstacle({ post.entity(0) }, Request::WORK_AREA);
    CHECK_TRUE(Get(RuleOf(post.entity(0)))->type == Constraint::Type::OVERLAP_INSIDE);
    MakeObstacle({ post.entity(0) }, Request::OBSTACLE);
    // Its clearance, as it's changed.
    CHECK_TRUE(SS.SetObstacleClearance(post.entity(0), 2.5));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_EQ_EPS(Get(RuleOf(post.entity(0)))->valA, 2.5);

    // A group after it, in pose mode, keeps it too; and an obstacle drawn in
    // that group isn't kept by the one before.
    hGroup later = SS.AddSketchGroupAfter(hg, "later", SS.GW.ActiveWorkplane());
    CHECK_TRUE(later.v != 0);
    SS.GW.activeGroup = later;
    Group *gl = SK.GetGroup(later);
    gl->poseMode = 1;
    hRequest second = Post(Vector::From(-30, 20, 0), 1);
    MakeObstacle({ second.entity(0) });
    CHECK_TRUE(ObstacleRulesIn(later) == 2);
    CHECK_TRUE(ObstacleRulesIn(hg) == 1);

    // Out of pose mode, none; and none once it's not an obstacle, or gone.
    SK.GetGroup(later)->poseMode = 0;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(ObstacleRulesIn(later) == 0);
    SS.GW.activeGroup = hg;
    MakeObstacle({ post.entity(0) });
    CHECK_TRUE(ObstacleRulesIn(hg) == 0);
    MakeObstacle({ post.entity(0) });
    CHECK_TRUE(ObstacleRulesIn(hg) == 1);
    // Deleted, its rule goes with it, untold: of those deleted with it, just
    // its own size and where it's fixed.
    int own = 0;
    for(const Constraint &c : SK.constraint) {
        if(!c.IsObstacleRule() && (c.entityA == post.entity(0) || c.ptA == post.entity(1))) own++;
    }
    CHECK_TRUE(own == 2);
    SK.request.RemoveById(post);
    SS.deleted = {};
    SS.PruneRequestsAndConstraints(hg);
    CHECK_TRUE(SS.deleted.constraints == own && SS.deleted.nonTrivialConstraints == own);
    SS.deleted = {};
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(ObstacleRulesIn(hg) == 0);
}

// What it keeps by itself isn't shown, nor listed with the dimensions, nor
// with the group's constraints; nor counted as one of them.
TEST_CASE(obstacle_rule_not_shown) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    (void)arm;
    hRequest post = ObstaclePost(Vector::From(-20, 20, 0), 1);
    hConstraint rule = RuleOf(post.entity(0));
    CHECK_FALSE(Get(rule)->IsVisible());
    size_t count = G()->GetNumConstraints(), all = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.group == SS.GW.activeGroup) all++;
    }
    CHECK_TRUE(all == count + 1);
    CHECK_TRUE(Get(rule)->Name().find("obstacle") == 0);
}

// A loop of lines, an obstacle, keeps a rule for each, of which only its
// first counts, filled: so a link moving all inside it, touching none of its
// lines, breaks it.
TEST_CASE(obstacle_loop_counts_once_filled) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    // A square round where the tip is at B, far bigger than the lower link,
    // well clear of the upper.
    Vector tipB = At(arm.tip);
    SS.MovePoseTo(SS.GW.activeGroup, 1);
    tipB = At(arm.tip);
    SS.MovePoseTo(SS.GW.activeGroup, 0);
    hEntity first = FixedLoop({ tipB.Plus(Vector::From(-1, -1, 0)), tipB.Plus(Vector::From(1, -1, 0)),
                                tipB.Plus(Vector::From(1, 1, 0)), tipB.Plus(Vector::From(-1, 1, 0)) });
    std::vector<hEntity> square = LoopFrom(first, 4);
    MakeObstacle(square);
    int counts = 0;
    hConstraint counted = {};
    for(hEntity he : square) {
        for(const Constraint &c : SK.constraint) {
            if(!c.IsObstacleRule() || c.entityB != he) continue;
            if(SS.ObstacleRuleCounts(c)) {
                counts++;
                counted = c.h;
            }
        }
    }
    CHECK_TRUE(counts == 1);
    CHECK_TRUE(Get(counted)->entityB == square[0]);
    CHECK_TRUE(RuleOf(square[3]) == counted);
    // At B the tip is in the square, but the lower link crosses its edge; a
    // point well inside, the tip's own end, in it, as filled.
    CHECK_TRUE(BrokenAlong(arm, counted));
    CHECK_TRUE(SS.OverlapSideIsRegion(*Get(counted), true));
}

// Everything that moves: each body that moves along the moves, on its own,
// all its lines and curves but construction and obstacles; not what doesn't
// move, as the base. An obstacle on the base isn't broken; one where the
// lower link goes is, in that move, by that body.
TEST_CASE(obstacle_kept_out_by_everything_that_moves) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hRequest far = ObstaclePost(Vector::From(-20, 20, 0), 1);
    hConstraint rule = RuleOf(far.entity(0));
    CHECK_TRUE(SS.ObstacleRuleCounts(*Get(rule)));
    CHECK_TRUE(SS.OverlapParts(*Get(rule)) == 2);
    std::vector<hEntity> moving = SS.OverlapSideCurves(*Get(rule), /*second=*/false);
    CHECK_TRUE(Has(moving, arm.upperLink) && Has(moving, arm.lowerLink));
    CHECK_FALSE(Has(moving, arm.baseLine));
    CHECK_FALSE(Has(moving, arm.acrossLine));
    CHECK_FALSE(Has(moving, far.entity(0)));
    CHECK_FALSE(BrokenAlong(arm, rule));

    // On the base, which doesn't move.
    hRequest onBase = ObstaclePost(Vector::From(-5, 0.2, 0), 0.5);
    hConstraint baseRule = RuleOf(onBase.entity(0));
    CHECK_TRUE(SS.ObstacleRuleCounts(*Get(baseRule)));
    CHECK_FALSE(BrokenAlong(arm, baseRule));
    CHECK_FALSE(Get(baseRule)->overlapBroken);

    // Where the tip goes half way from A to B.
    hRequest onPath = ObstaclePost(TipAt(0.5).Plus(Vector::From(0.3, 0, 0)), 0.6);
    hConstraint pathRule = RuleOf(onPath.entity(0));
    CHECK_TRUE(BrokenAlong(arm, pathRule));
    CHECK_TRUE(Has(SS.poseWalk.pastLimits[0], pathRule));
    CHECK_FALSE(Has(SS.poseWalk.pastLimits[1], pathRule));
    // By the lower link's body.
    bool byLower = false, byUpper = false;
    for(const auto &rp : SS.poseWalk.brokenParts[0]) {
        if(rp.first != pathRule) continue;
        hEntity standIn = SS.ObstaclePartStandIn(*Get(pathRule), rp.second);
        byLower = byLower || standIn == arm.lowerLink;
        byUpper = byUpper || standIn == arm.upperLink;
    }
    CHECK_TRUE(byLower && !byUpper);
    CHECK_TRUE(Least(MarginsAlong(pathRule)) < -0.2);
    CHECK_TRUE(Least(MarginsAlong(rule)) > 1);
}

// A construction line of the arm isn't of what moves; nor is another
// obstacle; and an obstacle that moves with the mechanism isn't kept, as
// nothing could keep out of it.
TEST_CASE(obstacle_not_of_what_moves) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    hRequest guide = AddLine(At(arm.elbow), At(arm.elbow).Plus(Vector::From(1, 1, 0)));
    SK.GetRequest(guide)->construction = true;
    Constraint::ConstrainCoincident(guide.entity(1), arm.elbow);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hRequest post = ObstaclePost(Vector::From(-20, 20, 0), 1);
    hConstraint rule = RuleOf(post.entity(0));
    std::vector<hEntity> moving = SS.OverlapSideCurves(*Get(rule), false);
    CHECK_FALSE(Has(moving, guide.entity(0)));
    CHECK_TRUE(Has(moving, arm.lowerLink));

    // A ring round the tip, its centre on it: it moves as the tip does.
    hRequest ring = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    SK.GetEntity(ring.entity(1))->PointForceTo(At(arm.tip));
    SK.GetEntity(ring.entity(64))->DistanceForceTo(0.5);
    AddConstraint(Constraint::Type::DIAMETER, {}, {}, ring.entity(0), {}, 1);
    Constraint::ConstrainCoincident(ring.entity(1), arm.tip);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    MakeObstacle({ ring.entity(0) });
    // Found again, as the moves are walked, with it.
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hConstraint ringRule = RuleOf(ring.entity(0));
    std::string why;
    CHECK_FALSE(SS.ObstacleRuleCounts(*Get(ringRule), &why));
    CHECK_TRUE(why.find("moves with the mechanism") != std::string::npos);
    CHECK_FALSE(BrokenAlong(arm, ringRule));
    // And the other obstacle's rule doesn't count the ring as what moves.
    moving = SS.OverlapSideCurves(*Get(rule), false);
    CHECK_FALSE(Has(moving, ring.entity(0)));
    (void)hg;
}

// Kept apart all the way, between the steps too: a post that the lower link
// goes through between two steps of a move, at neither.
TEST_CASE(obstacle_broken_between_steps) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    int steps = G()->PoseSteps(), k = steps / 2;
    Vector p = TipAt((double)k / steps), q = TipAt((double)(k + 1) / steps);
    double apart = q.Minus(p).Magnitude(), r = apart / 6;
    Vector mid = p.Plus(q).ScaledBy(0.5), along = q.Minus(p).WithMagnitude(1);
    Vector across = Vector::From(along.y, -along.x, 0);
    if(across.Dot(mid) < 0) across = across.ScaledBy(-1);
    hRequest post = ObstaclePost(mid.Plus(across.ScaledBy(0.3 * r)), r);
    hConstraint rule = RuleOf(post.entity(0));
    for(int s : { k, k + 1 }) {
        CHECK_TRUE(SS.MovePoseTo(hg, (double)s / steps));
        CHECK_TRUE(SS.OverlapMargin(*Get(rule)) > apart / 4);
    }
    CHECK_TRUE(SS.MovePoseTo(hg, 0));
    std::vector<double> m = MarginsAlong(rule);
    CHECK_TRUE(m[k] > apart / 4 && m[k + 1] < -0.5 * r);
    CHECK_TRUE(BrokenAlong(arm, rule));
}

// Dragging the arm into an obstacle, out of the moves, as when shaping a
// pose, stops it there; and the obstacle, though nothing holds it, isn't
// pushed aside.
TEST_CASE(obstacle_stops_a_drag) {
    CHECK_LOAD("../poses/workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->PoseShaping());
    // A post, not fixed, its size held, just beyond the tip.
    Vector tip = At(arm.tip), out = tip.WithMagnitude(1);
    hRequest post = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    Vector centre = tip.Plus(out.ScaledBy(3));
    SK.GetEntity(post.entity(1))->PointForceTo(centre);
    SK.GetEntity(post.entity(64))->DistanceForceTo(1);
    AddConstraint(Constraint::Type::DIAMETER, {}, {}, post.entity(0), {}, 2);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    MakeObstacle({ post.entity(0) });
    hConstraint rule = RuleOf(post.entity(0));
    CHECK_TRUE(rule.v != 0);
    // The tip dragged through it.
    SS.GW.pending.point = arm.tip;
    Vector to = centre.Plus(out.ScaledBy(1.5));
    for(int i = 1; i <= 20; i++) {
        SK.GetEntity(arm.tip)->PointForceTo(tip.Plus(to.Minus(tip).ScaledBy(i / 20.0)));
        SS.MarkGroupDirty(hg);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    SS.GW.pending.point = {};
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->IsSolvedOkay());
    CHECK_TRUE(At(post.entity(1)).Equals(centre, 1e-6));
    CHECK_TRUE(At(arm.tip).Minus(centre).Magnitude() >= 1 - 1e-3);
    CHECK_FALSE(Get(rule)->overlapBroken);
}

// A post, an obstacle, beside the way the tip goes half way from A to B,
// clear of all that moves; and where it would be on the tip's way.
struct DraggedObstacle {
    Arm     arm;
    hRequest post;
    hEntity centre;
    hConstraint rule;
    Vector  clear, on;
};

static DraggedObstacle ObstacleToDrag(double r = 0.5) {
    DraggedObstacle d;
    d.arm = ThreePoses();
    d.on = TipAt(0.5).Plus(Vector::From(0.3, 0, 0));
    d.clear = d.on.Plus(Vector::From(6, 0, 0));
    d.post = ObstaclePost(d.clear, r);
    d.centre = d.post.entity(1);
    d.rule = RuleOf(d.post.entity(0));
    return d;
}

// Dragged, as the mouse would, a step at a time, each step solved, then the
// poses pushed, as each frame of a drag is.
static void DragTo(hEntity centre, Vector to, int steps) {
    Vector from = At(centre);
    for(int i = 1; i <= steps; i++) {
        SK.GetEntity(centre)->PointForceTo(from.Plus(to.Minus(from).ScaledBy((double)i / steps)));
        SS.MarkGroupDirty(SS.GW.activeGroup);
        // Walked at every step, not put off for as long as the last walk
        // took, which on a busy machine left what's checked a walk behind.
        SS.poseWalk.nextWalk = 0;
        SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
        SS.StepProdDrag();
    }
}

static void StartDrag(hEntity centre) {
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    hEntity he = centre;
    SS.GW.pending.points.Add(&he);
    SS.UndoRemember();
    SS.StartProdDrag({ centre });
    // As long as each step takes, so that it's the same however fast, or
    // however busy the machine; a step out of time is tested by itself.
    SS.prodDrag.budget = 0;
}

// Dragged onto the way the tip goes, the obstacle pushes the soft values at
// B, all that moves kept clear of it at every step; A and C as they were;
// let go, B taught as it's left, and one undo takes back both.
TEST_CASE(obstacle_dragged_pushes_the_poses) {
    CHECK_LOAD("../poses/workplane.slvs");
    DraggedObstacle d = ObstacleToDrag();
    const Arm &arm = d.arm;
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(Least(MarginsAlong(d.rule)) > 0);
    CHECK_TRUE(SS.DraggedIsProd(SS.GW.activeGroup, { d.centre }));
    // Not by dragging what moves, which the poses move.
    CHECK_FALSE(SS.DraggedIsProd(SS.GW.activeGroup, { arm.tip }));

    StartDrag(d.centre);
    CHECK_TRUE(SS.prodDrag.active);
    for(int i = 1; i <= 12; i++) {
        DragTo(d.centre, d.clear.Plus(d.on.Minus(d.clear).ScaledBy(i / 12.0)), 1);
        CHECK_TRUE(Least(MarginsAlong(d.rule)) >= 0);
    }
    CHECK_TRUE(At(d.centre).Equals(d.on, 1e-6));
    std::vector<double> pushed = PoseValues(arm.shoulderAngle);
    CHECK_TRUE(fabs(pushed[1] - shoulder[1]) + fabs(PoseValues(arm.elbowAngle)[1] - elbow[1]) > 0.1);
    CHECK_TRUE(EXACT(pushed[0] == shoulder[0] && pushed[2] == shoulder[2]));
    CHECK_TRUE(PoseValues(arm.upperLength) == PoseValues(arm.upperLength));

    SS.GW.ClearPending();
    CHECK_FALSE(SS.prodDrag.active);
    CHECK_FALSE(SS.prodPushed.empty());
    CHECK_TRUE(Least(MarginsAlong(d.rule)) >= 0);
    CHECK_FALSE(BrokenAlong(arm, d.rule));
    SS.UndoUndo();
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);
    CHECK_TRUE(At(d.centre).Equals(d.clear, 1e-6));
}

// With nothing soft, B locked as A and C are, it stops where it would break
// the moves, and nothing's changed.
TEST_CASE(obstacle_dragged_stops_where_it_cant_push) {
    CHECK_LOAD("../poses/workplane.slvs");
    DraggedObstacle d = ObstacleToDrag();
    SS.SetPoseLocked(SS.GW.activeGroup, 1, true);
    std::vector<double> shoulder = PoseValues(d.arm.shoulderAngle);
    StartDrag(d.centre);
    CHECK_TRUE(SS.prodDrag.active);
    for(int i = 1; i <= 12; i++) {
        DragTo(d.centre, d.clear.Plus(d.on.Minus(d.clear).ScaledBy(i / 12.0)), 1);
        CHECK_TRUE(Least(MarginsAlong(d.rule)) >= 0);
    }
    CHECK_FALSE(At(d.centre).Equals(d.on, 0.5));
    SS.GW.ClearPending();
    CHECK_TRUE(PoseValues(d.arm.shoulderAngle) == shoulder);
}

// Let go with the push part way, as when the last step of the drag ran out
// of time: pushed all the way where it's left. And where it can't be, B
// locked, everything back where the moves last kept clear of it.
TEST_CASE(obstacle_let_go_part_way_is_pushed_all_the_way) {
    for(bool locked : { false, true }) {
        CHECK_LOAD("../poses/workplane.slvs");
        DraggedObstacle d = ObstacleToDrag();
        if(locked) SS.SetPoseLocked(SS.GW.activeGroup, 1, true);
        std::vector<double> shoulder = PoseValues(d.arm.shoulderAngle),
                            elbow = PoseValues(d.arm.elbowAngle);
        StartDrag(d.centre);
        CHECK_TRUE(SS.prodDrag.active);
        // Onto the way, solved there, but not yet pushed, as a step out of
        // time leaves it.
        SK.GetEntity(d.centre)->PointForceTo(d.on);
        SS.MarkGroupDirty(SS.GW.activeGroup);
        SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
        SS.prodDrag.cleared = false;
        CHECK_TRUE(Least(MarginsAlong(d.rule)) < 0);
        SS.GW.ClearPending();
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        CHECK_FALSE(SS.prodDrag.active);
        CHECK_TRUE(Least(MarginsAlong(d.rule)) >= 0);
        std::vector<double> now = PoseValues(d.arm.shoulderAngle),
                            elbowNow = PoseValues(d.arm.elbowAngle);
        if(!locked) {
            CHECK_TRUE(At(d.centre).Equals(d.on, 1e-6));
            CHECK_TRUE(now[1] != shoulder[1] || elbowNow[1] != elbow[1]);
        } else {
            CHECK_TRUE(At(d.centre).Equals(d.clear, 1e-6));
            CHECK_TRUE(now == shoulder && elbowNow == elbow);
            CHECK_FALSE(SS.prodBlocked.said.empty());
        }
        CHECK_TRUE(EXACT(now[0] == shoulder[0] && now[2] == shoulder[2]));
    }
}

// Another obstacle that the moves already break, where nothing soft can
// mend it, doesn't stop the one dragged pushing; it's kept no worse.
TEST_CASE(obstacle_dragged_keeps_others_no_worse) {
    CHECK_LOAD("../poses/workplane.slvs");
    DraggedObstacle d = ObstacleToDrag();
    const Arm &arm = d.arm;
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    // On the upper link where it is at A, which is hard, so that it's
    // broken there however B changes.
    double a = 30 * PI / 180;
    hRequest other = ObstaclePost(Vector::From(5 * cos(a), 5 * sin(a), 0), 0.4);
    hConstraint otherRule = RuleOf(other.entity(0));
    double worst = Least(MarginsAlong(otherRule));
    CHECK_TRUE(worst < 0);
    StartDrag(d.centre);
    CHECK_TRUE(SS.prodDrag.active);
    DragTo(d.centre, d.on, 12);
    CHECK_TRUE(At(d.centre).Equals(d.on, 1e-6));
    CHECK_TRUE(Least(MarginsAlong(d.rule)) >= 0);
    CHECK_TRUE(Least(MarginsAlong(otherRule)) >= worst - 1e-3);
    SS.GW.ClearPending();
}

// Its place typed, as a distance from a line, so that the moves break it:
// the poses pushed, once, as a drag would.
TEST_CASE(obstacle_moved_by_a_value_typed_pushes) {
    CHECK_LOAD("../poses/workplane.slvs");
    DraggedObstacle d = ObstacleToDrag();
    hGroup hg = SS.GW.activeGroup;
    const Arm &arm = d.arm;
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    // The post's centre held by its distances from the lines through the
    // shoulder, not where dragged.
    for(Constraint &c : SK.constraint) {
        c.tag = (c.type == Constraint::Type::WHERE_DRAGGED && c.ptA == d.centre) ? 1 : 0;
    }
    SK.constraint.RemoveTagged();
    hConstraint x = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, d.centre, {},
                                  arm.acrossLine, {}, d.clear.x);
    hConstraint y = AddConstraint(Constraint::Type::PT_LINE_DISTANCE, d.centre, {},
                                  arm.baseLine, {}, d.clear.y);
    Get(x)->ModifyToSatisfy();
    Get(y)->ModifyToSatisfy();
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->IsSolvedOkay());
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle);
    CHECK_TRUE(Least(MarginsAlong(d.rule)) > 0);
    StubUndoMenus();
    double was = Get(x)->valA;
    CHECK_TRUE(Get(x)->ApplyEditedValue(ssprintf("%.6f", (was < 0 ? -1 : 1) * d.on.x)));
    SS.GenerateAll();
    SS.PushProdsAfterEdit(x);
    CHECK_TRUE(PoseValues(arm.shoulderAngle) != shoulder);
    CHECK_TRUE(Least(MarginsAlong(d.rule)) >= 0);
}

// Pushed clear when asked, every obstacle, as every prod: a post the upper
// link goes over, near the elbow's way.
TEST_CASE(obstacle_pushed_clear_of_either_link) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    // On the upper link half way from A to B, near its middle.
    double a1 = 45 * PI / 180;
    hRequest post = ObstaclePost(Vector::From(6 * cos(a1), 6 * sin(a1), 0), 0.4);
    hConstraint rule = RuleOf(post.entity(0));
    CHECK_TRUE(Least(MarginsAlong(rule)) < 0);
    // The upper link can't keep off it with the shoulder at A and C as they
    // are: it sweeps right across. So it can't be pushed clear.
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle);
    CHECK_FALSE(SS.PushProdsClear(hg));
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);

    // Near the tip's way instead, which the elbow can push either way.
    SK.request.RemoveById(post);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hRequest near = ObstaclePost(TipAt(0.5).Plus(Vector::From(0.3, 0, 0)), 0.5);
    hConstraint nearRule = RuleOf(near.entity(0));
    CHECK_TRUE(Least(MarginsAlong(nearRule)) < 0);
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(Least(MarginsAlong(nearRule)) >= 0);
    CHECK_FALSE(BrokenAlong(arm, nearRule));
}

// A work area the moves go out of, near C, pulled in by C's joints, ticked
// soft there, though C's locked by default; and B's, soft by default. A, as
// it's locked, as it was.
TEST_CASE(work_area_pulls_the_moves_in) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseSoft(arm.shoulderAngle, 2, true);
    SS.SetPoseSoft(arm.elbowAngle, 2, true);
    // A square round the shoulder, all the arm reaches, but a little short
    // of where C's tip is, up.
    SS.MovePoseTo(hg, 2);
    double topC = At(arm.tip).y;
    SS.MovePoseTo(hg, 0);
    hEntity first = FixedLoop({ Vector::From(-30, -30, 0), Vector::From(30, -30, 0),
                                Vector::From(30, topC - 0.5, 0), Vector::From(-30, topC - 0.5, 0) });
    std::vector<hEntity> area = LoopFrom(first, 4);
    MakeObstacle(area, Request::WORK_AREA);
    hConstraint rule = RuleOf(area[0]);
    CHECK_TRUE(rule.v && Get(rule)->type == Constraint::Type::OVERLAP_INSIDE);
    CHECK_TRUE(SS.ObstacleRuleCounts(*Get(rule)));
    CHECK_TRUE(Least(MarginsAlong(rule)) < 0);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(SS.PushProdsClear(hg));
    CHECK_TRUE(Least(MarginsAlong(rule)) >= 0);
    std::vector<double> now = PoseValues(arm.shoulderAngle), elbowNow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(EXACT(now[0] == shoulder[0] && elbowNow[0] == elbow[0]));
    // C, where the tip was out, changed, as only it can there.
    CHECK_TRUE(now[2] != shoulder[2] || elbowNow[2] != elbow[2]);
}

// In 3d, nothing's filled, so a work area has no inside, and isn't kept; an
// obstacle is, by its curves.
TEST_CASE(work_area_needs_a_workplane) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    (void)arm;
    hRequest post = ObstaclePost(Vector::From(-20, 20, 0), 1);
    SK.GetRequest(post)->workplane = Entity::FREE_IN_3D;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    MakeObstacle({ post.entity(0) }, Request::WORK_AREA);
    std::string why;
    CHECK_FALSE(SS.ObstacleRuleCounts(*Get(RuleOf(post.entity(0))), &why));
    CHECK_TRUE(why.find("in 3d") != std::string::npos);
    MakeObstacle({ post.entity(0) }, Request::OBSTACLE);
    CHECK_TRUE(SS.ObstacleRuleCounts(*Get(RuleOf(post.entity(0)))));
}

// The push brush: pressed near the tip's way, an obstacle held there, which
// pushes the soft values at B as it's dragged on; let go, it's gone, B taught
// as it's left, and one undo takes back both.
TEST_CASE(push_brush_pushes_and_is_gone) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    int requests = SK.request.n, constraints = SK.constraint.n;
    SS.GW.pushBrush.radius = 0.5;
    Vector on = TipAt(0.5).Plus(Vector::From(0.3, 0, 0)), clear = on.Plus(Vector::From(6, 0, 0));
    CHECK_TRUE(SS.GW.BeginBrushPush(clear));
    CHECK_TRUE(SS.prodDrag.active);
    SS.prodDrag.budget = 0;
    hRequest brush = SS.GW.pushBrush.circle;
    CHECK_TRUE(brush.v != 0 && SK.GetRequest(brush)->obstacle == Request::OBSTACLE);
    CHECK_EQ_EPS(SK.GetEntity(brush.entity(0))->CircleGetRadiusNum(), 0.5);
    hConstraint rule = RuleOf(brush.entity(0));
    CHECK_TRUE(rule.v != 0);
    DragTo(brush.entity(1), on, 12);
    CHECK_TRUE(At(brush.entity(1)).Equals(on, 1e-6));
    CHECK_TRUE(Least(MarginsAlong(rule)) >= 0);
    CHECK_TRUE(PoseValues(arm.shoulderAngle) != shoulder || PoseValues(arm.elbowAngle) != elbow);

    // Let go, as the mouse does.
    SS.GW.ClearPending();
    CHECK_FALSE(SS.prodDrag.active);
    CHECK_FALSE(SK.request.FindByIdNoOops(brush));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.request.n == requests && SK.constraint.n == constraints);
    // Waiting to push again.
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::COMMAND &&
               SS.GW.pending.command == Command::PUSH_BRUSH);
    std::vector<double> pushed = PoseValues(arm.shoulderAngle);
    CHECK_TRUE(EXACT(pushed[0] == shoulder[0] && pushed[2] == shoulder[2]));
    SS.UndoUndo();
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(PoseValues(arm.elbowAngle) == elbow);
    CHECK_TRUE(SK.request.n == requests);
    SS.GW.ClearPending();
}

// Let go with Shift, it's left there, a post, fixed, of its size; still an
// obstacle, which the moves keep clear of.
TEST_CASE(push_brush_left_as_a_post) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    SS.SetPoseSoft(arm.shoulderAngle, 1, true);
    SS.SetPoseSoft(arm.elbowAngle, 1, true);
    SS.GW.pushBrush.radius = 0.5;
    Vector on = TipAt(0.5).Plus(Vector::From(0.3, 0, 0)), clear = on.Plus(Vector::From(6, 0, 0));
    CHECK_TRUE(SS.GW.BeginBrushPush(clear));
    hRequest brush = SS.GW.pushBrush.circle;
    DragTo(brush.entity(1), on, 12);
    SS.GW.pushBrush.leave = true;
    SS.GW.ClearPending();
    CHECK_TRUE(SK.request.FindByIdNoOops(brush) != NULL);
    CHECK_TRUE(SK.GetRequest(brush)->obstacle == Request::OBSTACLE);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    bool fixed = false, sized = false;
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::WHERE_DRAGGED && c.ptA == brush.entity(1)) fixed = true;
        if(c.type == Constraint::Type::DIAMETER && c.entityA == brush.entity(0)) {
            sized = fabs(c.valA - 1) < 1e-9;
        }
    }
    CHECK_TRUE(fixed && sized);
    CHECK_TRUE(At(brush.entity(1)).Equals(on, 1e-6));
    CHECK_TRUE(Least(MarginsAlong(RuleOf(brush.entity(0)))) >= 0);
    SS.GW.ClearPending();
}

// Out of the moves, as out of pose mode, the brush has nothing to push: it
// can't be begun, and leaves nothing to undo.
TEST_CASE(push_brush_only_where_the_poses_move) {
    CHECK_LOAD("../poses/workplane.slvs");
    StubUndoMenus();
    MakeArm(30, 45, 10, 8);
    int requests = SK.request.n, undos = SS.undo.cnt;
    SS.GW.pushBrush.radius = 1;
    CHECK_FALSE(SS.GW.BeginBrushPush(Vector::From(5, 5, 0)));
    CHECK_TRUE(SK.request.n == requests && SS.undo.cnt == undos);
    SS.GW.StartPushBrush();
    CHECK_FALSE(SS.GW.pending.operation == GraphicsWindow::Pending::COMMAND &&
                SS.GW.pending.command == Command::PUSH_BRUSH);
}

// Sized by the wheel: a step, a fifth bigger; and while pushing, the
// obstacle too.
TEST_CASE(push_brush_sized) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    (void)arm;
    SS.GW.pushBrush.radius = 1;
    SS.GW.SizePushBrush(1);
    CHECK_EQ_EPS(SS.GW.pushBrush.radius, 1.2);
    SS.GW.SizePushBrush(-1);
    CHECK_EQ_EPS(SS.GW.pushBrush.radius, 1);
    CHECK_TRUE(SS.GW.BeginBrushPush(Vector::From(-25, 25, 0)));
    SS.GW.SizePushBrush(2);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    CHECK_EQ_EPS(SK.GetEntity(SS.GW.pushBrush.circle.entity(0))->CircleGetRadiusNum(), 1.44);
    SS.GW.ClearPending();
    SS.GW.ClearPending();
}

namespace {
// A graphics window that shows nothing, 800 by 600, so that the mouse can be
// moved over it, pressed, scrolled and let go, as it is over the real one.
class NullWindow : public Platform::Window {
public:
    double GetPixelDensity() override { return 96; }
    double GetDevicePixelRatio() override { return 1; }
    bool IsVisible() override { return true; }
    void SetVisible(bool visible) override {}
    void Focus() override {}
    bool IsFullScreen() override { return false; }
    void SetFullScreen(bool fullScreen) override {}
    void SetTitle(const std::string &title) override {}
    void SetMenuBar(Platform::MenuBarRef menuBar) override {}
    void GetContentSize(double *width, double *height) override {
        *width = 800;
        *height = 600;
    }
    void SetMinContentSize(double width, double height) override {}
    void FreezePosition(Platform::SettingsRef settings, const std::string &key) override {}
    void ThawPosition(Platform::SettingsRef settings, const std::string &key) override {}
    void SetCursor(Cursor cursor) override {}
    void SetTooltip(const std::string &text, double x, double y, double width,
                    double height) override {}
    bool IsEditorVisible() override { return false; }
    void ShowEditor(double x, double y, double fontHeight, double minWidth, bool isMonospace,
                    const std::string &text) override {}
    void HideEditor() override {}
    void SetScrollbarVisible(bool visible) override {}
    void ConfigureScrollbar(double min, double max, double pageSize) override {}
    double GetScrollbarPosition() override { return 0; }
    void SetScrollbarPosition(double pos) override {}
    void Invalidate() override {}
};

// The mouse over it, for as long as this lasts: moved, each time as if the
// window had been painted since, and then what that schedules done, as the
// window's refresh would; and its wheel turned, there. With the window, the
// menus' items that it shows ticked, those there aren't stood in for.
class MouseOver {
public:
    MouseOver() {
        SS.GW.window = std::make_shared<NullWindow>();
        GraphicsWindow &gw = SS.GW;
        for(Platform::MenuItemRef *item :
            { &gw.showGridMenuItem, &gw.dimSolidModelMenuItem, &gw.perspectiveProjMenuItem,
              &gw.explodeMenuItem, &gw.showToolbarMenuItem, &gw.showTextWndMenuItem,
              &gw.showMotionWndMenuItem, &gw.fullScreenMenuItem, &gw.unitsMmMenuItem,
              &gw.unitsMetersMenuItem, &gw.unitsInchesMenuItem, &gw.unitsFeetInchesMenuItem,
              &gw.inWorkplaneMenuItem, &gw.in3dMenuItem, &gw.undoMenuItem, &gw.redoMenuItem }) {
            if(*item) continue;
            *item = std::make_shared<NullMenuItem>();
            stoodIn.push_back(item);
        }
    }
    ~MouseOver() {
        SS.GW.ClearPending();
        SS.GW.window = nullptr;
        for(Platform::MenuItemRef *item : stoodIn) *item = nullptr;
    }
    std::vector<Platform::MenuItemRef *> stoodIn;
    void Move(Point2d p, bool leftDown) {
        SS.GW.havePainted = true;
        SS.GW.MouseMoved(p.x, p.y, leftDown, false, false, false, false);
        SS.Refresh();
    }
    void Scroll(Point2d p, double by, bool controlDown) {
        Platform::MouseEvent event = {};
        event.type = Platform::MouseEvent::Type::SCROLL_VERT;
        // As the window has it, from its top left, down.
        event.x = p.x + 400;
        event.y = 300 - p.y;
        event.scrollDelta = by;
        event.controlDown = controlDown;
        SS.GW.MouseEvent(event);
        SS.Refresh();
    }
};
}

// The push brush, with the mouse, as over the window: chosen, its size turned
// up a step by the wheel; pressed beside the tip's way, dragged onto it and,
// on the way, turned up another step, pushing B; let go with Shift, a post
// left there of the size it was turned to. Then, waiting to push again, the
// wheel with Ctrl zooms, and leaves its size; and Esc puts it away.
TEST_CASE(push_brush_with_the_mouse) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    SS.GW.scale = 20;
    StubUndoMenus();
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    Vector on = TipAt(0.5).Plus(Vector::From(0.3, 0, 0)), clear = on.Plus(Vector::From(6, 0, 0));
    MouseOver mouse;
    SS.GW.pushBrush.radius = 0.5;
    SS.GW.StartPushBrush();
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::COMMAND &&
               SS.GW.pending.command == Command::PUSH_BRUSH);
    Point2d at = SS.GW.ProjectPoint(clear), to = SS.GW.ProjectPoint(on);
    mouse.Scroll(at, 1, false);
    CHECK_EQ_EPS(SS.GW.pushBrush.radius, 0.6);
    mouse.Move(at, false);
    SS.GW.MouseLeftDown(at.x, at.y, false, false);
    CHECK_TRUE(SS.prodDrag.active);
    // As long as each step takes, so that it's the same however fast.
    SS.prodDrag.budget = 0;
    hRequest brush = SS.GW.pushBrush.circle;
    CHECK_TRUE(brush.v != 0);
    CHECK_TRUE(At(brush.entity(1)).Equals(clear, 1e-9));
    CHECK_EQ_EPS(SK.GetEntity(brush.entity(0))->CircleGetRadiusNum(), 0.6);
    for(int i = 1; i <= 12; i++) {
        mouse.Move(at.Plus(to.Minus(at).ScaledBy(i / 12.0)), true);
        if(i == 4) mouse.Scroll(at.Plus(to.Minus(at).ScaledBy(i / 12.0)), 1, false);
    }
    CHECK_TRUE(At(brush.entity(1)).Equals(on, 1e-6));
    CHECK_EQ_EPS(SK.GetEntity(brush.entity(0))->CircleGetRadiusNum(), 0.72);
    hConstraint rule = RuleOf(brush.entity(0));
    CHECK_TRUE(Least(MarginsAlong(rule)) >= 0);
    // Let go with Shift.
    SS.GW.MouseLeftUp(to.x, to.y, /*shiftDown=*/true, false);
    SS.Refresh();
    CHECK_FALSE(SS.prodDrag.active);
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::COMMAND &&
               SS.GW.pending.command == Command::PUSH_BRUSH);
    CHECK_TRUE(SK.request.FindByIdNoOops(brush) != NULL);
    bool fixed = false, sized = false;
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::WHERE_DRAGGED && c.ptA == brush.entity(1)) fixed = true;
        if(c.type == Constraint::Type::DIAMETER && c.entityA == brush.entity(0)) {
            sized = fabs(c.valA - 1.44) < 1e-9;
        }
    }
    CHECK_TRUE(fixed && sized);
    CHECK_TRUE(Least(MarginsAlong(RuleOf(brush.entity(0)))) >= 0);
    std::vector<double> now = PoseValues(arm.shoulderAngle), elbowNow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(now[1] != shoulder[1] || elbowNow[1] != elbow[1]);
    CHECK_TRUE(EXACT(now[0] == shoulder[0] && now[2] == shoulder[2] &&
                     elbowNow[0] == elbow[0] && elbowNow[2] == elbow[2]));
    // With Ctrl, the wheel zooms, and doesn't size it.
    double scale = SS.GW.scale;
    mouse.Scroll(to, 1, /*controlDown=*/true);
    CHECK_TRUE(SS.GW.scale != scale);
    CHECK_EQ_EPS(SS.GW.pushBrush.radius, 0.72);
    // Esc.
    SS.GW.MenuEdit(Command::UNSELECT_ALL);
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
}

namespace {
// The text window lays out its rows only with a canvas, which the headless
// build doesn't make; given one, they can be read, and clicked.
class TextWindowShown {
public:
    TextWindowShown()  { SS.TW.canvas = std::make_shared<CairoPixmapRenderer>(); }
    ~TextWindowShown() {
        SS.TW.canvas = nullptr;
        SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
        SS.TW.edit.meaning = TextWindow::Edit::NOTHING;
        SS.GW.ClearSelection();
    }
};
}

static std::string RowText(int r) {
    std::string s;
    for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
        uint32_t ch = SS.TW.text[r][c];
        s += (ch < 0x80) ? (char)ch : '?';
    }
    return s;
}

static int FindRow(const std::string &what) {
    for(int r = 0; r < SS.TW.rows; r++) {
        if(RowText(r).find(what) != std::string::npos) return r;
    }
    return -1;
}

static bool Click(const std::string &what) {
    int r = FindRow(what);
    if(r < 0) return false;
    int c = (int)RowText(r).find(what);
    auto item = SS.TW.meta[r][c];
    if(item.link == TextGridWindow::NOT_A_LINK || !item.f) return false;
    item.f(item.link, item.data);
    SS.TW.Show();
    return true;
}

// Selected, its page says what it is, its clearance, and whether the moves
// keep it, or where they break it; and what it isn't listed with.
TEST_CASE(obstacle_page) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    TextWindowShown shown;
    hRequest far = ObstaclePost(Vector::From(-20, 20, 0), 1, 0.25);
    hRequest on = ObstaclePost(TipAt(0.5).Plus(Vector::From(0.3, 0, 0)), 0.6);
    BrokenAlong(arm, RuleOf(on.entity(0)));
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(far.entity(0));
    SS.TW.Show();
    // What it keeps out is the heading's tip, "everything that moves kept out of
    // it": to be read from it, with the tips, once they're in the bridge's rows.
    CHECK_TRUE(FindRow("OBSTACLE") >= 0);
    CHECK_TRUE(SK.GetRequest(far)->obstacle == Request::OBSTACLE);
    CHECK_TRUE(FindRow("clearance 0.25") >= 0);
    CHECK_TRUE(FindRow("kept, all along the moves") >= 0);
    // What it keeps by itself isn't listed as one of its constraints.
    CHECK_TRUE(FindRow("obstacle c") < 0);

    SS.GW.ClearSelection();
    SS.GW.MakeSelected(on.entity(0));
    SS.TW.Show();
    CHECK_TRUE(FindRow("broken in A") >= 0);
    CHECK_TRUE(FindRow("by the body with " + SK.GetEntity(arm.lowerLink)->DescriptionString()) >= 0);
    // Made a work area, from there, and then not one.
    CHECK_TRUE(Click("[make it a work area]"));
    CHECK_TRUE(SK.GetRequest(on)->obstacle == Request::WORK_AREA);
    CHECK_TRUE(FindRow("WORK AREA") >= 0);
    CHECK_TRUE(Click("[not a work area]"));
    CHECK_TRUE(SK.GetRequest(on)->obstacle == 0);
    CHECK_TRUE(FindRow("OBSTACLE") < 0);
}

// How many pixels of two pictures of the same size differ.
static int Differing(const std::shared_ptr<Pixmap> &a, const std::shared_ptr<Pixmap> &b) {
    int n = 0;
    for(size_t i = 0; i < a->data.size() && i < b->data.size(); i++) {
        if(a->data[i] != b->data[i]) n++;
    }
    return n;
}

// Drawn as an obstacle, shaded, and round it how far clear the moves keep.
TEST_CASE(obstacle_drawn) {
    CHECK_LOAD("../poses/workplane.slvs");
    StubUndoMenus();
    hRequest post = Post(Vector::From(0, 0, 0), 3);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.offset = Vector::From(0, 0, 0);
    SS.GW.scale  = 10;
    std::shared_ptr<Pixmap> plain = Test::RenderGraphics(200, 200);
    MakeObstacle({ post.entity(0) });
    std::shared_ptr<Pixmap> obstacle = Test::RenderGraphics(200, 200);
    CHECK_TRUE(Differing(plain, obstacle) > 500);
    CHECK_TRUE(SS.SetObstacleClearance(post.entity(0), 2));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    std::shared_ptr<Pixmap> clear = Test::RenderGraphics(200, 200);
    CHECK_TRUE(Differing(obstacle, clear) > 100);
}

// How long a walk takes, and a push, with many obstacles round the arm, run
// only with OBSTACLE_TIMING set.
TEST_CASE(obstacle_timing) {
    if(!getenv("OBSTACLE_TIMING")) return;
    for(int obstacles : { 0, 1, 10, 40 }) {
        CHECK_LOAD("../poses/workplane.slvs");
        Arm arm = ThreePoses();
        SS.SetPoseSoft(arm.shoulderAngle, 1, true);
        SS.SetPoseSoft(arm.elbowAngle, 1, true);
        std::vector<hEntity> posts;
        for(int i = 0; i < obstacles; i++) {
            double t = 2 * PI * i / max(obstacles, 1);
            posts.push_back(Post(Vector::From(22 * cos(t), 22 * sin(t), 0), 0.8).entity(0));
        }
        if(!posts.empty()) MakeObstacle(posts);
        auto leastOf = [](int times) {
            double least = VERY_POSITIVE;
            for(int i = 0; i < times; i++) {
                auto t0 = std::chrono::steady_clock::now();
                SolveSpaceUI::PoseWalkResult r;
                SS.WalkPoseWith(SS.GW.activeGroup, {}, &r);
                least = min(least, std::chrono::duration<double, std::milli>(
                                       std::chrono::steady_clock::now() - t0).count());
            }
            return least;
        };
        leastOf(3);
        double walk = leastOf(20);
        // And one dragged onto the tip's way.
        hRequest post = ObstaclePost(TipAt(0.5).Plus(Vector::From(6.3, 0, 0)), 0.5);
        StartDrag(post.entity(1));
        double most = 0, total = 0;
        Vector from = At(post.entity(1)), to = TipAt(0.5).Plus(Vector::From(0.3, 0, 0));
        int frames = 24;
        for(int i = 1; i <= frames; i++) {
            auto t0 = std::chrono::steady_clock::now();
            DragTo(post.entity(1), from.Plus(to.Minus(from).ScaledBy((double)i / frames)), 1);
            double ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0).count();
            most = max(most, ms);
            total += ms;
        }
        SS.GW.ClearPending();
        fprintf(stderr, "%d obstacles round the arm: a walk %.2f ms; dragged on, %.1f ms a step, "
                        "the longest %.1f ms\n", obstacles, walk, total / frames, most);
    }
    // And an obstacle of 200 lines, a loop, near where the arm goes.
    CHECK_LOAD("../poses/workplane.slvs");
    ThreePoses();
    std::vector<Vector> corners;
    for(int i = 0; i < 200; i++) {
        double t = 2 * PI * i / 200;
        corners.push_back(Vector::From(4 + 2 * cos(t), 20 + 2 * sin(t), 0));
    }
    MakeObstacle(LoopFrom(FixedLoop(corners), 200));
    double least = VERY_POSITIVE;
    for(int i = 0; i < 10; i++) {
        auto t0 = std::chrono::steady_clock::now();
        SolveSpaceUI::PoseWalkResult r;
        SS.WalkPoseWith(SS.GW.activeGroup, {}, &r);
        least = min(least, std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - t0).count());
    }
    fprintf(stderr, "an obstacle of 200 lines: a walk %.2f ms\n", least);
}

// A work area not closed round, which has no inside, isn't kept; and doesn't
// stop anything else being pushed.
TEST_CASE(work_area_open_isnt_kept) {
    CHECK_LOAD("../poses/workplane.slvs");
    ThreePoses();
    Vector p[4] = { Vector::From(-30, -30, 0), Vector::From(30, -30, 0),
                    Vector::From(30, 30, 0), Vector::From(-30, 30, 0) };
    std::vector<hEntity> sides;
    for(int i = 0; i < 3; i++) {
        hRequest hr = AddLine(p[i], p[i + 1]);
        for(int e : { 1, 2 }) Fix(hr.entity(e));
        sides.push_back(hr.entity(0));
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    MakeObstacle(sides, Request::WORK_AREA);
    int open = 0;
    for(hEntity side : sides) {
        hConstraint rule = RuleOf(side);
        std::string why;
        CHECK_FALSE(SS.ObstacleRuleCounts(*Get(rule), &why));
        if(why.find("isn't closed round") != std::string::npos) open++;
        CHECK_TRUE(SS.OverlapParts(*Get(rule)) == 0);
    }
    // Each its own, as they're not a loop.
    CHECK_TRUE(open == 3);
    // An obstacle on the tip's way pushed clear, by B, all the same.
    hRequest post = ObstaclePost(TipAt(0.5).Plus(Vector::From(0.3, 0, 0)), 0.5);
    hConstraint rule = RuleOf(post.entity(0));
    CHECK_TRUE(Least(MarginsAlong(rule)) < 0);
    CHECK_TRUE(SS.PushProdsClear(SS.GW.activeGroup));
    CHECK_TRUE(Least(MarginsAlong(rule)) >= 0);
}

// Shaping a pose, the tip dragged into a post that's fixed where it is, its
// size held, as one left by the push brush is: it stops at the post, and,
// dragged on, slides round it toward where it's dragged; the post as it was.
TEST_CASE(obstacle_stop_slides_round_a_fixed_post) {
    CHECK_LOAD("../poses/workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->PoseShaping());
    // Beside the tip, round the shoulder from it, as far out, so within the
    // arm's reach, and ahead of the lower link, which trails the other way.
    Vector tip = At(arm.tip), out = tip.WithMagnitude(1), side = Vector::From(-out.y, out.x, 0);
    hRequest post = ObstaclePost(tip.Plus(side.ScaledBy(3)), 1);
    hConstraint rule = RuleOf(post.entity(0));
    CHECK_TRUE(rule.v != 0);
    Vector centre = At(post.entity(1));
    // Into it, to a place in it nearer the shoulder: the tip meets it at
    // first 0.49 of the way round toward the shoulder, and nearest that place,
    // on it, is 0.83.
    Vector to = centre.Plus(side.ScaledBy(-0.4)).Plus(out.ScaledBy(-0.6));
    SS.GW.pending.point = arm.tip;
    for(int i = 1; i <= 30; i++) {
        SK.GetEntity(arm.tip)->PointForceTo(tip.Plus(to.Minus(tip).ScaledBy(i / 30.0)));
        SS.MarkGroupDirty(hg);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    SS.GW.pending.point = {};
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->IsSolvedOkay());
    CHECK_TRUE(At(post.entity(1)).Equals(centre, 1e-6));
    double d = At(arm.tip).Minus(centre).Magnitude();
    CHECK_TRUE(d >= 1 - 1e-3 && d <= 1.05);
    CHECK_TRUE(At(arm.tip).Minus(centre).WithMagnitude(1).Dot(out) < -0.7);
    CHECK_FALSE(Get(rule)->overlapBroken);
}

// Nor is an obstacle pushed by what has no joints, whose angles the solver
// would rather turn than move anything: a link, its length held, turned
// about a fixed end by dragging the other into a post that nothing holds.
TEST_CASE(obstacle_not_pushed_by_a_link_without_joints) {
    CHECK_LOAD("../poses/workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hRequest link = AddLine(Vector::From(0, 0, 0), Vector::From(10, 0, 0));
    Fix(link.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link.entity(1), link.entity(2), {}, {}, 10);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->PoseShaping());
    hRequest post = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    Vector centre = Vector::From(10, 3, 0);
    SK.GetEntity(post.entity(1))->PointForceTo(centre);
    SK.GetEntity(post.entity(64))->DistanceForceTo(1);
    AddConstraint(Constraint::Type::DIAMETER, {}, {}, post.entity(0), {}, 2);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    MakeObstacle({ post.entity(0) });
    hConstraint rule = RuleOf(post.entity(0));
    CHECK_TRUE(rule.v != 0);
    hEntity tip = link.entity(2);
    Vector from = At(tip), to = Vector::From(10, 5, 0);
    SS.GW.pending.point = tip;
    for(int i = 1; i <= 20; i++) {
        SK.GetEntity(tip)->PointForceTo(from.Plus(to.Minus(from).ScaledBy(i / 20.0)));
        SS.MarkGroupDirty(hg);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    SS.GW.pending.point = {};
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(G()->IsSolvedOkay());
    CHECK_TRUE(At(post.entity(1)).Equals(centre, 1e-9));
    CHECK_EQ_EPS(At(tip).Magnitude(), 10);
    // Turned up to it, and stopped there.
    CHECK_TRUE(At(tip).y > 1);
    CHECK_TRUE(SS.OverlapMargin(*Get(rule)) >= -1e-3);
    CHECK_FALSE(Get(rule)->overlapBroken);
}

// Before the moves are known, as while the first pose is shaped, what's
// fixed where it is, as the base, isn't of what moves, and nothing of it is
// filled: a post on the base, or within a loop of lines that move, isn't
// broken.
TEST_CASE(obstacle_before_the_moves_are_known) {
    CHECK_LOAD("../poses/workplane.slvs");
    StubUndoMenus();
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    SS.SetPoseMode(hg, true);
    // A triangle of lines, joined, free, away from the arm.
    Vector a = Vector::From(-20, 10, 0), b = Vector::From(-10, 10, 0), c = Vector::From(-15, 18, 0);
    hRequest ab = AddLine(a, b), bc = AddLine(b, c), ca = AddLine(c, a);
    Constraint::ConstrainCoincident(ab.entity(2), bc.entity(1));
    Constraint::ConstrainCoincident(bc.entity(2), ca.entity(1));
    Constraint::ConstrainCoincident(ca.entity(2), ab.entity(1));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hRequest onBase = ObstaclePost(Vector::From(-5, 0.2, 0), 0.5);
    hRequest inLoop = ObstaclePost(Vector::From(-15, 12.5, 0), 0.5);
    for(hRequest post : { onBase, inLoop }) {
        hConstraint rule = RuleOf(post.entity(0));
        CHECK_TRUE(SS.ObstacleRuleCounts(*Get(rule)));
        CHECK_FALSE(Get(rule)->overlapBroken);
        std::vector<hEntity> moving = SS.OverlapSideCurves(*Get(rule), false);
        CHECK_TRUE(Has(moving, arm.upperLink) && Has(moving, ab.entity(0)));
        CHECK_FALSE(Has(moving, arm.baseLine) || Has(moving, arm.acrossLine));
        CHECK_FALSE(SS.OverlapSideIsRegion(*Get(rule), false));
    }
}

// The push brush, sized as the obstacle is, which a step of the drag that
// can't push may have put back: sized from that, and left that size.
TEST_CASE(push_brush_sized_as_it_is) {
    CHECK_LOAD("../poses/workplane.slvs");
    ThreePoses();
    SS.GW.pushBrush.radius = 0.5;
    CHECK_TRUE(SS.GW.BeginBrushPush(Vector::From(-25, 25, 0)));
    hRequest brush = SS.GW.pushBrush.circle;
    SK.GetEntity(brush.entity(64))->DistanceForceTo(0.7);
    SS.GW.pushBrush.radius = 1.3;
    SS.GW.SizePushBrush(0);
    CHECK_EQ_EPS(SS.GW.pushBrush.radius, 0.7);
    SS.GW.pushBrush.radius = 1.3;
    SS.GW.pushBrush.leave = true;
    SS.GW.ClearPending();
    CHECK_EQ_EPS(SS.GW.pushBrush.radius, 0.7);
    bool sized = false;
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::DIAMETER && c.entityA == brush.entity(0)) {
            sized = fabs(c.valA - 1.4) < 1e-9;
        }
    }
    CHECK_TRUE(sized);
    SS.GW.ClearPending();
}

// A wall's clearance drawn round it, both sides, and nowhere else.
TEST_CASE(obstacle_wall_clearance_drawn_round_it) {
    CHECK_LOAD("../poses/workplane.slvs");
    StubUndoMenus();
    hRequest wall = AddLine(Vector::From(40, 40, 0), Vector::From(50, 40, 0));
    for(int e : { 1, 2 }) Fix(wall.entity(e));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    MakeObstacle({ wall.entity(0) });
    SS.GW.offset = Vector::From(-25, -20, 0);
    SS.GW.scale  = 5;
    std::shared_ptr<Pixmap> none = Test::RenderGraphics(400, 300);
    CHECK_TRUE(SS.SetObstacleClearance(wall.entity(0), 2));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    std::shared_ptr<Pixmap> clear = Test::RenderGraphics(400, 300);
    // On the screen, the wall from x 275 to 325, so with its clearance, from
    // 265 to 335.
    int differ = 0, elsewhere = 0;
    size_t bpp = clear->GetBytesPerPixel();
    for(size_t i = 0; i < clear->data.size() && i < none->data.size(); i++) {
        if(clear->data[i] == none->data[i]) continue;
        size_t x = (i % clear->stride) / bpp;
        differ++;
        if(x < 255 || x > 345) elsewhere++;
    }
    CHECK_TRUE(differ > 50);
    CHECK_TRUE(elsewhere == 0);
}

// A prod's push clear, from its page, just it: kept clear, the rest no
// worse, though an obstacle elsewhere can't be pushed clear at all.
TEST_CASE(push_clear_of_one_keeps_the_rest_no_worse) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    hRequest post = Post(TipAt(0.5).Plus(Vector::From(0.3, 0, 0)), 0.5);
    hConstraint prod = AddConstraint(Constraint::Type::OVERLAP_APART, {}, {}, arm.tip,
                                     post.entity(0), 0.2);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.SetReshapesPoses(prod, true);
    double a = 30 * PI / 180;
    hRequest other = ObstaclePost(Vector::From(5 * cos(a), 5 * sin(a), 0), 0.4);
    hConstraint otherRule = RuleOf(other.entity(0));
    double worst = Least(MarginsAlong(otherRule));
    CHECK_TRUE(worst < 0);
    CHECK_TRUE(Least(MarginsAlong(prod)) < 0);
    // Every prod at once can't be, the obstacle on the upper link at A, which
    // is locked.
    CHECK_FALSE(SS.PushProdsClear(hg));
    std::vector<hConstraint> focus = { prod };
    CHECK_TRUE(SS.PushProdsClear(hg, &focus));
    CHECK_TRUE(Least(MarginsAlong(prod)) >= 0);
    CHECK_TRUE(Least(MarginsAlong(otherRule)) >= worst - 1e-3);
}

// Its clearance typed, so that the moves break it, pushes the poses.
TEST_CASE(obstacle_clearance_typed_pushes) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    Vector at = TipAt(0.5);
    hRequest post = ObstaclePost(at.Plus(at.WithMagnitude(1.5)), 0.5);
    hConstraint rule = RuleOf(post.entity(0));
    CHECK_TRUE(Least(MarginsAlong(rule)) > 0.5);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    StubUndoMenus();
    CHECK_TRUE(SS.SetObstacleClearance(post.entity(0), 1.5));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Least(MarginsAlong(rule)) < 0);
    SS.PushObstacleAfterEdit(post.entity(0));
    CHECK_TRUE(Least(MarginsAlong(rule)) >= 0);
    // By B's joints, soft there by default; A and C, locked, as they were.
    std::vector<double> now = PoseValues(arm.shoulderAngle), elbowNow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(now[1] != shoulder[1] || elbowNow[1] != elbow[1]);
    CHECK_TRUE(EXACT(now[0] == shoulder[0] && now[2] == shoulder[2] &&
                     elbowNow[0] == elbow[0] && elbowNow[2] == elbow[2]));
}


// With drive sets, the move to B by the tip, a straight line, and the move from
// it by the joints. B is changed as one: by the joints, which the move from it
// goes from, and the tip's x and y, which the move to it goes to, following,
// as B then is; so the two moves still meet at B. An obstacle dragged onto the
// straight way pushes B, as with both moves by the joints; A and C as they
// were. Neither the joints nor the tip could be soft at B, so nothing could
// change there, and only A and C were said to hold it. The tip's y ticked hard
// at B stays where it is, the joints still pushed. And what was last pushed is
// forgotten with the sketch.
TEST_CASE(obstacle_between_moves_by_other_drive_sets) {
    for(int way : { 0, 1, 2, 3 }) {
        bool mixed = way < 2, keepY = way == 1, outByTip = way == 3;
        CHECK_LOAD("../poses/workplane.slvs");
        Arm arm = MakeArm(30, 45, 10, 8);
        hGroup hg = SS.GW.activeGroup;
        CHECK_TRUE(SS.NewDriveSet(hg, { arm.shoulderAngle, arm.elbowAngle }));
        CHECK_TRUE(SS.NewDriveSet(hg, { arm.tipX, arm.tipY }));
        SS.TeachPose(hg, 0);
        SetValue(arm.shoulderAngle, 60);
        SetValue(arm.elbowAngle, 30);
        SS.TeachPose(hg, 1);
        SetValue(arm.shoulderAngle, 90);
        SetValue(arm.elbowAngle, 10);
        SS.TeachPose(hg, 2);
        SS.SetPoseMode(hg, true);
        if(mixed || outByTip) {
            CHECK_TRUE(SS.MovePoseTo(hg, mixed ? 0.5 : 1.5));
            CHECK_TRUE(SS.SwitchDriveSet(hg, 2));
        }
        CHECK_TRUE(G()->MoveDriveSet(1) == (mixed ? 2 : 1) && G()->MoveDriveSet(2) == (outByTip ? 2 : 1));
        // The joints soft at B, and in the move by the tip, the tip following;
        // or the other way round, the tip soft and the joints following.
        CHECK_TRUE(Get(arm.shoulderAngle)->SoftAtPose(1) && Get(arm.elbowAngle)->SoftAtPose(1));
        CHECK_TRUE(Get(arm.tipX)->SoftAtPose(1));
        CHECK_TRUE(Get(arm.tipX)->ArrivesOnlyAt(1) == mixed);
        CHECK_TRUE(Get(arm.shoulderAngle)->ArrivesOnlyAt(1) == outByTip);
        // Or the tip's y ticked hard there, to keep it where it is.
        if(keepY) SS.SetPoseSoft(arm.tipY, 1, false);
        CHECK_TRUE(Get(arm.tipY)->SoftAtPose(1) == !keepY);
        // Onto the tip's way, halfway from A to B, whichever way it goes.
        CHECK_TRUE(SS.MovePoseTo(hg, 0.5));
        Vector on = At(arm.tip).Plus(Vector::From(0.3, 0, 0)), clear = on.Plus(Vector::From(6, 0, 0));
        CHECK_TRUE(SS.MovePoseTo(hg, 0));
        hRequest post = ObstaclePost(clear, 0.5);
        hEntity centre = post.entity(1);
        hConstraint rule = RuleOf(post.entity(0));
        std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                            elbow = PoseValues(arm.elbowAngle), tipY = PoseValues(arm.tipY);
        StartDrag(centre);
        CHECK_TRUE(SS.prodDrag.active);
        DragTo(centre, on, 12);
        SS.GW.ClearPending();
        std::vector<double> now = PoseValues(arm.shoulderAngle), elbowNow = PoseValues(arm.elbowAngle);
        CHECK_TRUE(At(centre).Equals(on, 1e-6));
        CHECK_TRUE(Least(MarginsAlong(rule)) >= 0);
        CHECK_TRUE(fabs(now[1] - shoulder[1]) + fabs(elbowNow[1] - elbow[1]) > 0.1);
        CHECK_TRUE(EXACT(now[0] == shoulder[0] && now[2] == shoulder[2] &&
                         elbowNow[0] == elbow[0] && elbowNow[2] == elbow[2]));
        CHECK_TRUE(SS.prodBlocked.said.empty() && !SS.prodPushed.empty());
        // The tip at B where the joints there put it, so the moves meet.
        if(mixed || outByTip) {
            CHECK_TRUE(SS.MovePoseTo(hg, 1));
            Vector arrived = At(arm.tip);
            CHECK_TRUE(SS.MovePoseTo(hg, 1.0001));
            CHECK_TRUE(At(arm.tip).Equals(arrived, 0.01));
            CHECK_TRUE(SS.MovePoseTo(hg, 1));
            double a1 = now[1] * PI / 180, a2 = a1 + elbowNow[1] * PI / 180;
            Vector byJoints = Vector::From(10 * cos(a1) + 8 * cos(a2), 10 * sin(a1) + 8 * sin(a2), 0);
            CHECK_TRUE(arrived.Equals(byJoints, 1e-6));
            SS.UpdatePoseWalk();
            CHECK_TRUE(SS.poseWalk.group == hg);
            for(int m : SS.poseWalk.mismatch) CHECK_FALSE(m);
            if(keepY) CHECK_TRUE(fabs(PoseValues(arm.tipY)[1] - tipY[1]) < 1e-6);
        }
        CHECK_LOAD("../poses/workplane.slvs");
        CHECK_TRUE(SS.prodPushed.empty());
    }
}

// How far a point is from a line between two others.
static double FromSegment(Vector p, Vector a, Vector b) {
    Vector d = b.Minus(a);
    double t = max(0.0, min(1.0, p.Minus(a).Dot(d) / d.Dot(d)));
    return p.Minus(a.Plus(d.ScaledBy(t))).Magnitude();
}

// Of the three poses' arm, at step k of the moves, where the elbow and the tip
// are, the joints going straight from each pose's values to the next's.
static void ArmAt(int k, int steps, Vector *elbow, Vector *tip) {
    const double shoulder[] = { 30, 60, 90 }, bend[] = { 45, 30, 10 };
    int m = min(1, k / steps);
    double u = (double)(k - m * steps) / steps;
    double a1 = (shoulder[m] + (shoulder[m + 1] - shoulder[m]) * u) * PI / 180,
           a2 = a1 + (bend[m] + (bend[m + 1] - bend[m]) * u) * PI / 180;
    *elbow = Vector::From(10 * cos(a1), 10 * sin(a1), 0);
    *tip = elbow->Plus(Vector::From(8 * cos(a2), 8 * sin(a2), 0));
}

// How near each body comes to an obstacle through the moves, and when, as
// found from where the links are at each step; and where S is now. Of a post
// far off, only at least so much.
TEST_CASE(clearance_of_each_body) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    Vector at = Vector::From(2, 12, 0);
    hRequest post = ObstaclePost(at, 1, 0.25);
    hRequest far = ObstaclePost(Vector::From(-60, -60, 0), 1);
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.group == hg);
    int steps = G()->PoseSteps(), last = 2 * steps;
    double upper = VERY_POSITIVE, lower = VERY_POSITIVE;
    int upperAt = -1, lowerAt = -1;
    for(int k = 0; k <= last; k++) {
        Vector elbow, tip;
        ArmAt(k, steps, &elbow, &tip);
        double u = FromSegment(at, Vector::From(0, 0, 0), elbow) - 1,
               l = FromSegment(at, elbow, tip) - 1;
        if(u < upper) { upper = u; upperAt = k; }
        if(l < lower) { lower = l; lowerAt = k; }
    }
    const SolveSpaceUI::ObstacleClearance *oc = SS.ObstacleClearanceOf(post.entity(0));
    CHECK_TRUE(oc != NULL);
    CHECK_TRUE(oc->counts && oc->bodies.size() == 2);
    CHECK_TRUE(fabs(oc->clearance - 0.25) < 1e-12);
    bool upperFound = false, lowerFound = false;
    for(const SolveSpaceUI::BodyClearance &b : oc->bodies) {
        CHECK_FALSE(b.leastBound);
        bool isUpper = (b.standIn == arm.upperLink);
        CHECK_TRUE(isUpper || b.standIn == arm.lowerLink);
        (isUpper ? upperFound : lowerFound) = true;
        double want = isUpper ? upper : lower;
        CHECK_TRUE(fabs(b.least - want) < 1e-6);
        CHECK_TRUE(b.leastAt == (isUpper ? upperAt : lowerAt));
        // Where, on the body and on the post, that far apart; or crossed,
        // where it's furthest in, and the edge nearest that.
        CHECK_TRUE(fabs(b.leastNear.at.Minus(b.leastNear.to).Magnitude() - fabs(want)) < 1e-6);
        CHECK_TRUE(fabs(b.leastNear.to.Minus(at).Magnitude() - 1) < 1e-6);
        CHECK_TRUE(b.leastNear.on == (isUpper ? arm.upperLink : arm.lowerLink));
        CHECK_TRUE(b.leastNear.of == post.entity(0));
        // And where S is now, at A.
        Vector elbow, tip;
        ArmAt(0, steps, &elbow, &tip);
        double now = isUpper ? FromSegment(at, Vector::From(0, 0, 0), elbow) - 1
                             : FromSegment(at, elbow, tip) - 1;
        CHECK_TRUE(fabs(b.now - now) < 1e-6);
    }
    CHECK_TRUE(upperFound && lowerFound);
    // The nearest first, and the obstacle by it.
    CHECK_TRUE(oc->bodies[0].least <= oc->bodies[1].least);
    CHECK_TRUE(fabs(oc->least - min(upper, lower)) < 1e-6);
    CHECK_TRUE(SS.ObstacleClearances()[0].obstacle == post.entity(0));
    // Far off, at least so far, through the moves; and exactly, now.
    const SolveSpaceUI::ObstacleClearance *ofFar = SS.ObstacleClearanceOf(far.entity(0));
    CHECK_TRUE(ofFar != NULL && ofFar->bodies.size() == 2);
    for(const SolveSpaceUI::BodyClearance &b : ofFar->bodies) {
        CHECK_TRUE(b.leastBound);
        CHECK_TRUE(b.least > 60 && b.least <= b.now + 1e-9);
        CHECK_FALSE(b.nowBound);
    }
    CHECK_TRUE(SS.ClearanceText(2.5, false, false) == "2.50 mm");
    CHECK_TRUE(SS.ClearanceText(-0.5, false, false) == "crossed by 0.50 mm");
    CHECK_TRUE(SS.ClearanceText(-0.5, false, true) == "out by 0.50 mm");
}

// A goal, of all its loop, saved, and undone as one change; and the poses
// pushed to it, at B, which is soft, the least, so that every body is kept as
// clear all along the moves; undone as one change too. One that can't be
// reached all the way is pushed part of the way, and said so.
TEST_CASE(clearance_pushed_to_a_goal) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    Vector at = TipAt(0.5);
    hRequest post = ObstaclePost(at.Plus(at.WithMagnitude(2.5)), 0.5, 0.25);
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    double before = SS.ObstacleClearanceOf(post.entity(0))->least;
    CHECK_TRUE(before > 0.25 && before < 2);
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle);
    CHECK_FALSE(SS.PushToGoals(hg));
    CHECK_TRUE(SS.clearances.pushed.find("no obstacle has a goal") != std::string::npos);
    CHECK_TRUE(SS.SetObstacleGoal(post.entity(0), 2));
    CHECK_TRUE(SK.GetRequest(post)->obstacleGoal == 2);
    SS.UndoUndo();
    CHECK_TRUE(SK.GetRequest(post)->obstacleGoal == 0);
    SS.UndoRedo();
    CHECK_TRUE(SK.GetRequest(post)->obstacleGoal == 2);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.PushToGoals(hg));
    CHECK_TRUE(SS.clearances.pushed.find("pushed to the goals: B: ") == 0);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.UpdatePoseWalk();
    const SolveSpaceUI::ObstacleClearance *oc = SS.ObstacleClearanceOf(post.entity(0));
    CHECK_TRUE(oc->least >= 2 - 1e-6);
    std::vector<double> now = PoseValues(arm.shoulderAngle);
    CHECK_TRUE(now[1] != shoulder[1]);
    CHECK_TRUE(EXACT(now[0] == shoulder[0] && now[2] == shoulder[2]));
    SS.UndoUndo();
    CHECK_TRUE(PoseValues(arm.shoulderAngle) == shoulder);
    CHECK_TRUE(SK.GetRequest(post)->obstacleGoal == 2);

    // Too far to reach, with only B to push, and A and C locked: part of the
    // way, the bodies kept further than they were.
    CHECK_TRUE(SS.SetObstacleGoal(post.entity(0), 30));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.UpdatePoseWalk();
    CHECK_FALSE(SS.PushToGoals(hg));
    CHECK_TRUE(SS.clearances.pushed.find("the goals can't all be reached, so pushed") == 0 ||
               SS.clearances.pushed.find("the goals can't be reached, even part") == 0);
    CHECK_FALSE(SS.progress.shown);
}

// How long the group's own walk takes with many obstacles round the arm, each
// body's clearance to each measured at every step, and without, to compare;
// run only with CLEARANCE_TIMING set.
TEST_CASE(clearance_timing) {
    if(!getenv("CLEARANCE_TIMING")) return;
    for(int obstacles : { 1, 10, 40 }) {
        for(double radius : { 22.0, 12.0 }) {
            CHECK_LOAD("../poses/workplane.slvs");
            ThreePoses();
            std::vector<hEntity> posts;
            for(int i = 0; i < obstacles; i++) {
                double t = 2 * PI * i / obstacles;
                posts.push_back(Post(Vector::From(radius * cos(t), radius * sin(t), 0), 0.8)
                                    .entity(0));
            }
            MakeObstacle(posts);
            auto leastOf = [](bool measure) {
                SS.poseWalk.measureNear = measure;
                double least = VERY_POSITIVE;
                for(int i = 0; i < 12; i++) {
                    SS.ForgetPoseWalkCache();
                    SS.poseWalk.dirty = true;
                    int64_t t0 = GetMilliseconds();
                    auto c0 = std::chrono::steady_clock::now();
                    SS.UpdatePoseWalk();
                    (void)t0;
                    least = min(least, std::chrono::duration<double, std::milli>(
                                           std::chrono::steady_clock::now() - c0).count());
                }
                SS.poseWalk.measureNear = true;
                return least;
            };
            double without = leastOf(false), with = leastOf(true);
            fprintf(stderr, "%d obstacles %g from the shoulder: the walk %.2f ms, measuring "
                            "every body's clearance %.2f ms\n",
                    obstacles, radius, without, with);
        }
    }
}

static std::string MWRowText(int r) {
    std::string s;
    for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
        uint32_t ch = SS.MW.text[r][c];
        s += (ch < 0x80) ? (char)ch : '?';
    }
    return s;
}

static int MWFindRow(const std::string &what, int from = 0) {
    for(int r = from; r < SS.MW.rows; r++) {
        if(MWRowText(r).find(what) != std::string::npos) return r;
    }
    return -1;
}

// What's in the motion window at a row and column, clicked, or hovered over.
static bool MWAct(int r, const std::string &what, bool click) {
    if(r < 0) return false;
    size_t c = MWRowText(r).find(what);
    if(c == std::string::npos) return false;
    auto item = SS.MW.meta[r][c];
    if(item.link == TextGridWindow::NOT_A_LINK) return false;
    if(click) {
        if(!item.f) return false;
        item.f(item.link, item.data);
        SS.MW.Show();
    } else {
        if(!item.h) return false;
        SS.GW.hover.Clear();
        item.h(item.link, item.data);
    }
    return true;
}

// The obstacles in the checks tab, nearest first: hovered over, the obstacle
// is in the sketch, and clicked, selected, with its page; opened, each of its
// bodies, which hovered over is the body, and clicked, selected, with its
// page; when, clicked, goes there, not undone. Its clearance and goal typed
// there, each undone as one change; and pushed to its goal from there, said
// so. Hovering over the page's links is the same.
TEST_CASE(clearances_clicked_through) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    Vector at = TipAt(0.5);
    hRequest near = ObstaclePost(at.Plus(at.WithMagnitude(2.5)), 0.5, 0.25);
    hRequest far = ObstaclePost(Vector::From(-30, 25, 0), 1);
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    TextWindowShown shown;
    // Shown at the checks tab; and as it was after, however this ends.
    struct ChecksShown {
        ChecksShown() {
            SS.MW.canvas = std::make_shared<CairoPixmapRenderer>();
            SS.MW.tab = MotionWindow::TAB_CHECKS;
        }
        ~ChecksShown() {
            SS.MW.canvas = nullptr;
            SS.MW.tab = MotionWindow::TAB_TIMING;
            SS.MW.edit.meaning = TextWindow::Edit::NOTHING;
            SS.clearances.expanded.clear();
            SS.clearances.pushed.clear();
        }
    } checksShown;
    SS.MW.Show();
    std::string nearName = SS.ObstacleName(near.entity(0)), farName = SS.ObstacleName(far.entity(0));
    int rowNear = MWFindRow(nearName), rowFar = MWFindRow(farName);
    CHECK_TRUE(MWFindRow("obstacles") >= 0);
    CHECK_TRUE(rowNear >= 0 && rowFar > rowNear);
    // Hovered over, and clicked.
    CHECK_TRUE(MWAct(rowNear, nearName, /*click=*/false));
    CHECK_TRUE(SS.GW.hover.entity == near.entity(0) && !SS.GW.hover.body);
    CHECK_TRUE(MWAct(rowNear, nearName, /*click=*/true));
    CHECK_TRUE(SS.GW.selection.n == 1 && SS.GW.selection[0].entity == near.entity(0));
    SS.TW.Show();
    CHECK_TRUE(FindRow("nearest along the moves") >= 0);
    CHECK_TRUE(FindRow("goal none") >= 0);
    // Opened, its bodies.
    CHECK_TRUE(MWAct(rowNear, "+", /*click=*/true));
    rowNear = MWFindRow(nearName);
    std::string upper = "body of " + SK.GetEntity(arm.upperLink)->DescriptionString(),
                lower = "body of " + SK.GetEntity(arm.lowerLink)->DescriptionString();
    int rowUpper = MWFindRow(upper, rowNear), rowLower = MWFindRow(lower, rowNear);
    CHECK_TRUE(rowUpper > rowNear && rowLower > rowNear && rowLower < rowFar + 3);
    CHECK_TRUE(MWAct(rowLower, lower, /*click=*/false));
    CHECK_TRUE(SS.GW.hover.body && SS.GW.hover.entity == arm.lowerLink);
    CHECK_TRUE(MWAct(rowLower, lower, /*click=*/true));
    CHECK_TRUE(SS.GW.selection.n == 1 && SS.GW.selection[0].body &&
               SS.GW.selection[0].entity == arm.lowerLink);
    SS.TW.Show();
    CHECK_TRUE(FindRow("NEAREST TO EACH OBSTACLE, ALONG THE MOVES") >= 0);
    CHECK_TRUE(FindRow(nearName) >= 0 && FindRow(farName) >= 0);
    // Gone to where it's nearest: S there, the gap as least, and not undone.
    const SolveSpaceUI::ObstacleClearance *oc = SS.ObstacleClearanceOf(near.entity(0));
    const SolveSpaceUI::BodyClearance *lowerBody = NULL;
    for(const auto &b : oc->bodies) if(b.standIn == arm.lowerLink) lowerBody = &b;
    CHECK_TRUE(lowerBody != NULL);
    int k = lowerBody->leastAt;
    double least = lowerBody->least;
    int undoWas = SS.undo.cnt;
    rowLower = MWFindRow(lower);
    CHECK_TRUE(MWAct(rowLower, " s, ", /*click=*/true));
    CHECK_TRUE(fabs(G()->poseS - (double)k / G()->PoseSteps()) < 1e-9);
    CHECK_TRUE(SS.undo.cnt == undoWas);
    oc = SS.ObstacleClearanceOf(near.entity(0));
    for(const auto &b : oc->bodies) {
        if(b.standIn == arm.lowerLink) CHECK_TRUE(fabs(b.now - least) < 1e-6);
    }
    // Its goal typed, and its clearance, each undone as one change.
    SS.MW.Show();
    rowNear = MWFindRow(nearName);
    CHECK_TRUE(MWAct(rowNear, "none", /*click=*/true));
    CHECK_TRUE(SS.MW.edit.meaning == TextWindow::Edit::CLEARANCE_GOAL);
    CHECK_TRUE(SS.MW.EditTabDone("2"));
    CHECK_TRUE(SK.GetRequest(near)->obstacleGoal == 2);
    SS.MW.edit.meaning = TextWindow::Edit::CLEARANCE_OF;
    SS.MW.edit.point = near.entity(0);
    CHECK_TRUE(SS.MW.EditTabDone("0.3"));
    CHECK_TRUE(SK.GetRequest(near)->obstacleClearance == 0.3);
    SS.UndoUndo();
    CHECK_TRUE(SK.GetRequest(near)->obstacleClearance == 0.25);
    CHECK_TRUE(SK.GetRequest(near)->obstacleGoal == 2);
    SS.UndoUndo();
    CHECK_TRUE(SK.GetRequest(near)->obstacleGoal == 0);
    SS.UndoRedo();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.UpdatePoseWalk();
    // Pushed from its row, and said so.
    SS.MW.Show();
    rowNear = MWFindRow(nearName);
    CHECK_TRUE(MWAct(rowNear, "[push]", /*click=*/true));
    // Said in the status strip, not in a row of the tab, above the obstacles'.
    CHECK_TRUE(SS.clearances.pushed.find("pushed to the goals: B:") == 0);
    CHECK_TRUE(MWFindRow("pushed to the goals") < 0);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.ObstacleClearanceOf(near.entity(0))->least >= 2 - 1e-6);
    // Shown in the sketch, by its box, or not.
    CHECK_FALSE(SS.clearances.shown);
    int rowShown = MWFindRow("gaps in the sketch");
    CHECK_TRUE(rowShown >= 0);
    int box = (int)MWRowText(rowShown).find("gaps in the sketch") - 2;
    auto item = SS.MW.meta[rowShown][box];
    CHECK_TRUE(item.link != TextGridWindow::NOT_A_LINK && item.f);
    item.f(item.link, item.data);
    CHECK_TRUE(SS.clearances.shown);
    item.f(item.link, item.data);
    CHECK_FALSE(SS.clearances.shown);
    (void)hg;
}

// Drawn over the sketch, if that's shown: the gap where each obstacle's
// nearest body comes nearest, and where S is now; and of a body hovered over,
// as it is there, its paths previewed.
TEST_CASE(clearances_drawn) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    Vector at = TipAt(0.5);
    hRequest post = ObstaclePost(at.Plus(at.WithMagnitude(2.5)), 0.5, 0.25);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(SS.GW.activeGroup);
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    SS.GW.ClearSelection();
    SS.GW.hover.Clear();
    SS.GW.offset = Vector::From(-6, -10, 0);
    SS.GW.scale  = 12;
    SS.clearances.shown = false;
    std::shared_ptr<Pixmap> plain = Test::RenderGraphics(300, 300);
    SS.clearances.shown = true;
    std::shared_ptr<Pixmap> gaps = Test::RenderGraphics(300, 300);
    CHECK_TRUE(Differing(plain, gaps) > 100);
    SS.GW.hover.entity = arm.lowerLink;
    SS.GW.hover.body = true;
    std::shared_ptr<Pixmap> hovered = Test::RenderGraphics(300, 300);
    CHECK_TRUE(Differing(gaps, hovered) > 100);
    // An obstacle hovered over: the body nearest it, and the nearest path.
    SS.GW.hover.Clear();
    SS.clearances.shown = false;
    SS.GW.hover.entity = post.entity(0);
    std::shared_ptr<Pixmap> obstacle = Test::RenderGraphics(300, 300);
    CHECK_TRUE(Differing(plain, obstacle) > 100);
    if(const char *to = getenv("CLEARANCE_PNG")) {
        gaps->WritePng(Platform::Path::From(std::string(to) + "gaps.png"));
        hovered->WritePng(Platform::Path::From(std::string(to) + "hovered.png"));
        obstacle->WritePng(Platform::Path::From(std::string(to) + "obstacle.png"));
    }
    SS.GW.hover.Clear();
    SS.clearances.shown = false;
}

// Exported for analysis: how near each body comes to each obstacle, a row of
// each, in clearances.csv; the nearest of each tabled on the page; and one
// closer than its goal warned of.
TEST_CASE(clearances_exported) {
    CHECK_LOAD("../poses/workplane.slvs");
    ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    Vector at = TipAt(0.5);
    hRequest post = ObstaclePost(at.Plus(at.WithMagnitude(2.5)), 0.5, 0.25);
    CHECK_TRUE(SS.SetObstacleGoal(post.entity(0), 5));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.UpdatePoseWalk();
    Platform::Path page = helper->GetAssetPath(__FILE__, "analysis.html", "out");
    CHECK_TRUE(SS.ExportAnalysis(hg, page));
    Platform::Path dir = page.Parent().Join("1 " + G()->MotionSetName(0));
    std::string csv, warnings, html;
    CHECK_TRUE(Platform::ReadFile(dir.Join("clearances.csv"), &csv));
    CHECK_TRUE(csv.find("obstacle,body,least,at least,time (s),move,clearance,goal,unit\n") == 0);
    std::string name = SS.ObstacleName(post.entity(0));
    int rows = 0;
    for(size_t i = 0; (i = csv.find("\n" + name + ",body of ", i)) != std::string::npos; i++) rows++;
    CHECK_TRUE(rows == 2);
    CHECK_TRUE(csv.find(",0.25,5.00,mm\n") != std::string::npos);
    CHECK_TRUE(Platform::ReadFile(dir.Join("warnings.txt"), &warnings));
    CHECK_TRUE(warnings.find(name + ": body of ") != std::string::npos);
    CHECK_TRUE(warnings.find("closer than its goal of 5.00") != std::string::npos);
    CHECK_TRUE(Platform::ReadFile(page, &html));
    CHECK_TRUE(html.find("<th>obstacle</th><th>nearest</th>") != std::string::npos);
    CHECK_TRUE(html.find("clearances.csv\">clearances</a>") != std::string::npos);
    for(const char *file : { "pose A.png", "pose B.png", "pose C.png", "dimensions.csv",
                             "clearances.csv", "paths.png", "paths.svg", "trajectory.csv",
                             "trajectory.svg", "warnings.txt", "moves.mp4" }) {
        Platform::RemoveFile(dir.Join(file));
    }
    Platform::RemoveEmptyDirectory(dir);
    Platform::RemoveFile(page);
    CHECK_FALSE(Platform::FileExists(dir.Join("warnings.txt")));
}

// Pasted into a group in pose mode, many things at once: its moves aren't
// walked as each is pasted, which in a large sketch took seconds each, but
// once, after; and each pasted where it was copied from.
TEST_CASE(pasted_into_a_posed_group_walks_once) {
    CHECK_LOAD("../poses/workplane.slvs");
    ThreePoses();
    StubUndoMenus();
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    std::vector<hRequest> lines;
    for(int i = 0; i < 10; i++) {
        lines.push_back(AddLine(Vector::From(30, i, 0), Vector::From(35, i, 0)));
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.UpdatePoseWalk();
    SS.GW.ClearSelection();
    for(hRequest hr : lines) SS.GW.MakeSelected(hr.entity(0));
    SS.GW.CopySelection();
    SS.GW.ClearSelection();
    SS.poseWalk.solvedFully = 0;
    int requests = SK.request.n;
    SS.GW.PasteClipboard(Vector::From(0, 20, 0), 0, 1);
    CHECK_TRUE(SK.request.n == requests + 10);
    CHECK_TRUE(SS.poseWalk.solvedFully == 0);
    CHECK_TRUE(SS.poseWalk.dirty && !SS.poseWalk.hold);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hRequest last = SK.request[SK.request.n - 1].h;
    CHECK_TRUE(At(last.entity(1)).Equals(Vector::From(30, 29, 0)));
    CHECK_TRUE(At(last.entity(2)).Equals(Vector::From(35, 29, 0)));
}

// Undone, or redone, back to moves as they were walked before: what was found
// of them then used again, not walked again; and as it was.
TEST_CASE(undo_walks_nothing_again) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = ThreePoses();
    hGroup hg = SS.GW.activeGroup;
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    std::vector<std::vector<Vector>> before = SS.posePreview.paths;
    CHECK_TRUE(!before.empty() && !before[0].empty());
    // Typed, which is remembered for undo as it was, once.
    int undos = SS.undo.cnt;
    SetValue(arm.lowerLength, 9);
    CHECK_TRUE(SS.undo.cnt == undos + 1);
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.samplesSolved > 0);
    std::vector<std::vector<Vector>> changed = SS.posePreview.paths;
    CHECK_FALSE(changed[0].back().Equals(before[0].back()));
    SS.UndoUndo();
    CHECK_TRUE(Get(arm.lowerLength)->valA == 8);
    for(int i = 0; i < 3; i++) CHECK_TRUE(Get(arm.lowerLength)->poseValue[i] == 8);
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.samplesSolved == 0);
    CHECK_TRUE(SS.posePreview.paths.size() == before.size());
    for(size_t i = 0; i < before.size(); i++) {
        for(size_t j = 0; j < before[i].size(); j++) {
            CHECK_TRUE(SS.posePreview.paths[i][j].Equals(before[i][j]));
        }
    }
    SS.UndoRedo();
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.poseWalk.samplesSolved == 0);
    CHECK_TRUE(SS.posePreview.paths[0].back().Equals(changed[0].back()));
}

// Lines round a circle, joined end to end into a loop; every other one drawn
// the other way, if asked.
static std::vector<hEntity> LinesRound(int n, Vector centre, double r, bool alternate) {
    std::vector<hEntity> lines;
    auto at = [&](int i) {
        double t = 2 * PI * (i % n) / n;
        return centre.Plus(Vector::From(r * cos(t), r * sin(t), 0));
    };
    for(int i = 0; i < n; i++) {
        Vector a = at(i), b = at(i + 1);
        lines.push_back((alternate && i % 2) ? AddLine(b, a).entity(0) : AddLine(a, b).entity(0));
    }
    return lines;
}

// What each of an obstacle's lines is of, its loop or just it, is the same
// whichever of them is asked first, and whichever way each is drawn: as if
// each were asked alone. Of loops, of a chain not closed, and of a loop with
// a line off one corner, which isn't one.
TEST_CASE(obstacle_shape_the_same_from_each_line) {
    CHECK_LOAD("../poses/workplane.slvs");
    StubUndoMenus();
    std::vector<hEntity> all, mixed = LinesRound(12, Vector::From(30, 0, 0), 5, true),
                              same = LinesRound(8, Vector::From(-30, 0, 0), 5, false),
                              cornered = LinesRound(6, Vector::From(0, -40, 0), 5, true);
    std::vector<hEntity> chain;
    for(int i = 0; i < 6; i++) {
        Vector a = Vector::From(3.0 * i, 40, 0), b = Vector::From(3.0 * (i + 1), 40 + (i % 2), 0);
        chain.push_back((i % 3 == 1) ? AddLine(b, a).entity(0) : AddLine(a, b).entity(0));
    }
    hEntity spur = AddLine(Vector::From(5, -40, 0), Vector::From(9, -40, 0)).entity(0);
    for(const auto *list : { &mixed, &same, &cornered, &chain }) {
        all.insert(all.end(), list->begin(), list->end());
    }
    all.push_back(spur);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    MakeObstacle(all);
    // Each asked alone: a stamp of its own, so that none is found from another.
    std::vector<std::vector<hEntity>> alone;
    for(size_t i = 0; i < all.size(); i++) alone.push_back(SS.ObstacleShapeOf(all[i], 1000 + i));
    for(hEntity he : mixed) CHECK_TRUE(SS.ObstacleShapeOf(he, 999).size() == 12);
    for(hEntity he : same) CHECK_TRUE(SS.ObstacleShapeOf(he, 999).size() == 8);
    for(hEntity he : chain) CHECK_TRUE(SS.ObstacleShapeOf(he, 999).size() == 1);
    // Asked in turn, first to last, and last to first, each as it was alone.
    for(uint64_t stamp : { 1ULL, 2ULL }) {
        for(size_t n = 0; n < all.size(); n++) {
            size_t i = (stamp == 1) ? n : all.size() - 1 - n;
            CHECK_TRUE(SS.ObstacleShapeOf(all[i], stamp) == alone[i]);
        }
    }
    // And from the middle of each.
    for(size_t i : { (size_t)5, (size_t)15, (size_t)27, (size_t)29 }) {
        CHECK_TRUE(SS.ObstacleShapeOf(all[i], 3) == alone[i]);
    }
    for(size_t i = 0; i < all.size(); i++) CHECK_TRUE(SS.ObstacleShapeOf(all[i], 3) == alone[i]);
}

// How long what each of many obstacles' lines is of takes to find, as it's
// drawn, after the sketch is made again: each line asked; run only with
// OBSTACLE_TIMING set.
TEST_CASE(obstacle_shape_timing) {
    if(!getenv("OBSTACLE_TIMING")) return;
    for(int n : { 100, 400, 1600 }) {
        CHECK_LOAD("../poses/workplane.slvs");
        StubUndoMenus();
        std::vector<hEntity> lines = LinesRound(n, Vector::From(0, 0, 0), 50, true);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        MakeObstacle(lines);
        double least = VERY_POSITIVE;
        for(uint64_t stamp = 1; stamp <= 3; stamp++) {
            auto t0 = std::chrono::steady_clock::now();
            for(hEntity he : lines) CHECK_TRUE(SS.ObstacleShapeOf(he, stamp).size() == (size_t)n);
            least = min(least, std::chrono::duration<double, std::milli>(
                                   std::chrono::steady_clock::now() - t0).count());
        }
        fprintf(stderr, "a loop of %d lines, each asked what it's of: %.2f ms\n", n, least);
    }
}

// The pieces of each line previewed, at each step, where its ends are then:
// of a link that's still through one move and moves through the next, as of
// one that moves through both; with circles that never move beside them.
TEST_CASE(preview_pieces_of_a_link_still_then_moving) {
    CHECK_LOAD("../poses/workplane.slvs");
    Arm arm = MakeArm(30, 45, 10, 8);
    hGroup hg = SS.GW.activeGroup;
    for(int i = 0; i < 4; i++) Post(Vector::From(-30 + 4 * i, -30, 0), 1);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.TeachPose(hg, 0);
    SetValue(arm.elbowAngle, 30);
    SS.TeachPose(hg, 1);
    SetValue(arm.shoulderAngle, 60);
    SetValue(arm.elbowAngle, 10);
    SS.TeachPose(hg, 2);
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.elbow);
    SS.GW.MakeSelected(arm.tip);
    SS.TogglePosePreview(hg);
    SS.poseWalk.dirty = true;
    SS.UpdatePoseWalk();
    const auto &pv = SS.posePreview;
    CHECK_TRUE(pv.curves.size() == 2);
    CHECK_TRUE(pv.curves[0] == arm.upperLink && pv.curves[1] == arm.lowerLink);
    int elbowAt = -1, tipAt = -1;
    for(size_t i = 0; i < pv.points.size(); i++) {
        if(pv.points[i] == arm.elbow) elbowAt = (int)i;
        if(pv.points[i] == arm.tip) tipAt = (int)i;
    }
    CHECK_TRUE(elbowAt >= 0 && tipAt >= 0);
    int checked = 0;
    for(size_t j = 0; j < pv.frames.size(); j++) {
        if(pv.flags[j] != SolveSpaceUI::POSE_SAMPLE_OK) continue;
        const auto &frame = pv.frames[j];
        CHECK_TRUE(frame.size() == 2);
        Vector elbow = pv.paths[elbowAt][j], tip = pv.paths[tipAt][j];
        CHECK_TRUE(frame[0].first.Equals(Vector::From(0, 0, 0), 1e-9));
        CHECK_TRUE(frame[0].second.Equals(elbow, 1e-9));
        CHECK_TRUE(frame[1].first.Equals(elbow, 1e-9) && frame[1].second.Equals(tip, 1e-9));
        checked++;
    }
    CHECK_TRUE(checked == 2 * G()->PoseSteps() + 1);
}

// How long the preview of everything takes to walk, with circles beside the
// arm that never move, and without; run only with OBSTACLE_TIMING set.
TEST_CASE(preview_pieces_timing) {
    if(!getenv("OBSTACLE_TIMING")) return;
    for(int circles : { 0, 60 }) {
        CHECK_LOAD("../poses/workplane.slvs");
        Arm arm = MakeArm(30, 45, 10, 8);
        hGroup hg = SS.GW.activeGroup;
        for(int i = 0; i < circles; i++) Post(Vector::From(-40 + 4 * (i % 20), -30 - 4 * (i / 20), 0), 1);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        SS.TeachPose(hg, 0);
        SetValue(arm.shoulderAngle, 60);
        SetValue(arm.elbowAngle, 30);
        SS.TeachPose(hg, 1);
        SetValue(arm.shoulderAngle, 90);
        SetValue(arm.elbowAngle, 10);
        SS.TeachPose(hg, 2);
        SS.SetPoseMode(hg, true);
        SS.MovePoseTo(hg, 0);
        SS.GW.ClearSelection();
        SS.TogglePosePreview(hg);
        double least = VERY_POSITIVE;
        for(int i = 0; i < 10; i++) {
            SS.ForgetPoseWalkCache();
            SS.poseWalk.dirty = true;
            auto t0 = std::chrono::steady_clock::now();
            SS.UpdatePoseWalk();
            least = min(least, std::chrono::duration<double, std::milli>(
                                   std::chrono::steady_clock::now() - t0).count());
        }
        CHECK_TRUE(SS.posePreview.frames.size() == (size_t)(2 * G()->PoseSteps() + 1));
        fprintf(stderr, "the preview of everything walked, %d circles still beside: %.2f ms\n",
                circles, least);
    }
}
