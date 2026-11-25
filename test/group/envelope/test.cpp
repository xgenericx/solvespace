#include <chrono>
#include "solvespace.h"

#include "harness.h"

// The outline of all that a group's previewed lines and curves sweep through
// as it goes along its moves.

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

typedef std::vector<std::vector<std::pair<Vector, Vector>>> Frames;
static const Vector ORIGIN = Vector::From(0, 0, 0), X = Vector::From(1, 0, 0),
                    Y = Vector::From(0, 1, 0);

// A link from r0 to r1 out from the origin, turned from a0 to a1 degrees, in
// so many steps.
static Frames Turning(double r0, double r1, double a0, double a1, int steps) {
    Frames frames;
    for(int j = 0; j <= steps; j++) {
        double a = (a0 + (a1 - a0) * j / steps) * PI / 180;
        Vector d = Vector::From(cos(a), sin(a), 0);
        frames.push_back({ { d.ScaledBy(r0), d.ScaledBy(r1) } });
    }
    return frames;
}

static double Area(const std::vector<Vector> &loop) {
    double area = 0;
    for(size_t k = 1; k < loop.size(); k++) {
        area += loop[k - 1].x * loop[k].y - loop[k].x * loop[k - 1].y;
    }
    return area / 2;
}

static double Radius(const Vector &p, bool most, const std::vector<Vector> &loop) {
    double r = most ? 0 : VERY_POSITIVE;
    for(const Vector &q : loop) r = most ? max(r, q.Magnitude()) : min(r, q.Magnitude());
    return r;
}

// A link turned through a quarter turn sweeps a quarter of a disc: one loop
// round it, the outside, as near as the steps and the grid allow.
TEST_CASE(quarter_disc) {
    Frames frames = Turning(0, 10, 0, 90, 30);
    std::vector<int> flags(frames.size(), SolveSpaceUI::POSE_SAMPLE_OK);
    std::vector<std::vector<Vector>> loops;
    std::vector<char> hole;
    SolveSpaceUI::SweptOutline(frames, flags, ORIGIN, X, Y, 600, &loops, &hole);
    CHECK_TRUE(loops.size() == 1);
    CHECK_FALSE(hole[0]);
    // Closed, and round it the way that leaves it on the left.
    CHECK_TRUE(loops[0].front().Equals(loops[0].back()));
    double polygon = 0.5 * 100 * 30 * sin(3 * PI / 180);
    CHECK_TRUE(fabs(Area(loops[0]) - polygon) < 0.02 * polygon);
    double h = 10.0 / 600;
    CHECK_TRUE(Radius(ORIGIN, /*most=*/true, loops[0]) < 10 + 2 * h);
    CHECK_TRUE(Radius(ORIGIN, /*most=*/true, loops[0]) > 10 - 2 * h);
    // Straightened: far fewer corners than cells round it.
    CHECK_TRUE(loops[0].size() < 200);
}

// The outline exactly on the edge of what's swept, not as a grid has it: every
// corner of it on that edge, and every corner of that edge on it, within a
// twentieth of a cell; and so with the grid half as fine. They were off by as
// much as a cell, and the tip's arc faceted.
TEST_CASE(outline_on_the_edge) {
    Frames frames = Turning(0, 10, 0, 90, 30);
    std::vector<int> flags(frames.size(), SolveSpaceUI::POSE_SAMPLE_OK);
    std::vector<Vector> edge = { ORIGIN };
    for(const auto &frame : frames) edge.push_back(frame[0].second);
    edge.push_back(ORIGIN);
    auto between = [](const Vector &p, const std::vector<Vector> &loop) {
        double d = VERY_POSITIVE;
        for(size_t k = 1; k < loop.size(); k++) {
            Vector ab = loop[k].Minus(loop[k - 1]);
            double t = max(0.0, min(1.0, p.Minus(loop[k - 1]).Dot(ab) /
                                            max(ab.MagSquared(), 1e-30)));
            d = min(d, p.Minus(loop[k - 1].Plus(ab.ScaledBy(t))).Magnitude());
        }
        return d;
    };
    for(int cells : { 600, 300 }) {
        std::vector<std::vector<Vector>> loops;
        std::vector<char> hole;
        SolveSpaceUI::SweptOutline(frames, flags, ORIGIN, X, Y, cells, &loops, &hole);
        CHECK_TRUE(loops.size() == 1);
        double off = 0, missed = 0;
        for(const Vector &p : loops[0]) off = max(off, between(p, edge));
        for(const Vector &c : edge) missed = max(missed, between(c, loops[0]));
        CHECK_TRUE(off < 1e-9);
        CHECK_TRUE(missed < 10.0 / cells / 20);
        // And not many more corners than the edge has.
        CHECK_TRUE(loops[0].size() < 2 * edge.size());
    }
}

// Out from a radius, turned all the way round, it sweeps a ring: the outside,
// and round the hole in the middle, where nothing goes.
TEST_CASE(ring_with_a_hole) {
    Frames frames = Turning(5, 10, 0, 360, 72);
    std::vector<int> flags(frames.size(), SolveSpaceUI::POSE_SAMPLE_OK);
    std::vector<std::vector<Vector>> loops;
    std::vector<char> hole;
    SolveSpaceUI::SweptOutline(frames, flags, ORIGIN, X, Y, 600, &loops, &hole);
    CHECK_TRUE(loops.size() == 2);
    int outside = hole[0] ? 1 : 0, inside = 1 - outside;
    CHECK_FALSE(hole[outside]);
    CHECK_TRUE(hole[inside]);
    CHECK_TRUE(fabs(Area(loops[outside]) - PI * 100) < 0.02 * PI * 100);
    CHECK_TRUE(fabs(-Area(loops[inside]) - PI * 25) < 0.03 * PI * 25);
    CHECK_TRUE(Radius(ORIGIN, /*most=*/false, loops[inside]) > 4.8);
    CHECK_TRUE(Radius(ORIGIN, /*most=*/true, loops[inside]) < 5.2);
}

// Not what's beyond the poses, nor what failed to solve, which the group
// doesn't go through; but across a pose that it arrives at otherwise than it
// leaves, as the paths are drawn through it.
TEST_CASE(only_where_it_goes) {
    Frames frames = Turning(0, 10, 0, 90, 30);
    std::vector<int> flags(frames.size(), SolveSpaceUI::POSE_SAMPLE_OK);
    frames.push_back({ { Vector::From(100, 0, 0), Vector::From(110, 0, 0) } });
    flags.push_back(SolveSpaceUI::POSE_SAMPLE_EXTRAPOLATED);
    frames.push_back({ { Vector::From(-100, 0, 0), Vector::From(-110, 0, 0) } });
    flags.push_back(SolveSpaceUI::POSE_SAMPLE_FAILED);
    std::vector<std::vector<Vector>> loops;
    std::vector<char> hole;
    SolveSpaceUI::SweptOutline(frames, flags, ORIGIN, X, Y, 600, &loops, &hole);
    CHECK_TRUE(loops.size() == 1);
    CHECK_TRUE(Radius(ORIGIN, /*most=*/true, loops[0]) < 10.1);

    // Two eighths of a turn with a step between that failed: two sweeps, each
    // all of its own, not what's between them.
    Frames two = Turning(2, 10, 0, 45, 15), second = Turning(2, 10, 135, 180, 15);
    std::vector<int> twoFlags(two.size(), SolveSpaceUI::POSE_SAMPLE_OK);
    two.push_back({ { Vector::From(0, 2, 0), Vector::From(0, 10, 0) } });
    twoFlags.push_back(SolveSpaceUI::POSE_SAMPLE_FAILED);
    two.insert(two.end(), second.begin(), second.end());
    twoFlags.resize(two.size(), SolveSpaceUI::POSE_SAMPLE_OK);
    SolveSpaceUI::SweptOutline(two, twoFlags, ORIGIN, X, Y, 600, &loops, &hole);
    CHECK_TRUE(loops.size() == 2);
    double eighth = 0.5 * (100 - 4) * 15 * sin(3 * PI / 180);
    for(const auto &loop : loops) CHECK_TRUE(fabs(Area(loop) - eighth) < 0.03 * eighth);

    // Arriving otherwise part way, it's swept through all the same.
    flags.assign(frames.size(), SolveSpaceUI::POSE_SAMPLE_OK);
    flags[15] = SolveSpaceUI::POSE_SAMPLE_MISMATCH;
    frames.resize(31);
    flags.resize(31);
    SolveSpaceUI::SweptOutline(frames, flags, ORIGIN, X, Y, 600, &loops, &hole);
    CHECK_TRUE(loops.size() == 1);
    double quarter = 0.5 * 100 * 30 * sin(3 * PI / 180);
    CHECK_TRUE(fabs(Area(loops[0]) - quarter) < 0.02 * quarter);

    // And nothing at all from nothing.
    SolveSpaceUI::SweptOutline({}, {}, ORIGIN, X, Y, 600, &loops, &hole);
    CHECK_TRUE(loops.empty());
}

// Of a two-link arm, as the preview has it, piece by piece: the first link and
// a bracket fixed to it, turning about the origin; the second link, and a
// curve of three pieces fixed to it, turning about the first's end the other
// way; a rod that stretches between the two; and one drawn in more pieces at
// some steps than others. The links are two bodies, the rod and the last each
// one of their own.
TEST_CASE(bodies_from_the_motion) {
    Frames frames;
    std::vector<std::vector<int>> curvePieces;
    std::vector<int> flags;
    for(int j = 0; j <= 20; j++) {
        double a = (10 + 4.0 * j) * PI / 180, b = (-30.0 * j / 20) * PI / 180 + a;
        Vector d = Vector::From(cos(a), sin(a), 0), n = Vector::From(-sin(a), cos(a), 0),
               e = Vector::From(cos(b), sin(b), 0), m = Vector::From(-sin(b), cos(b), 0);
        Vector elbow = d.ScaledBy(10), tip = elbow.Plus(e.ScaledBy(8));
        std::vector<std::pair<Vector, Vector>> frame;
        frame.push_back({ ORIGIN, elbow });
        frame.push_back({ d.ScaledBy(5), d.ScaledBy(5).Plus(n.ScaledBy(2)) });
        frame.push_back({ elbow, tip });
        Vector c0 = elbow.Plus(e.ScaledBy(4)), c1 = c0.Plus(m.ScaledBy(1)),
               c2 = c1.Plus(e.ScaledBy(1)), c3 = c2.Plus(m.ScaledBy(-1));
        frame.push_back({ c0, c1 });
        frame.push_back({ c1, c2 });
        frame.push_back({ c2, c3 });
        frame.push_back({ d.ScaledBy(5), elbow.Plus(e.ScaledBy(4)) });
        int split = (j % 2) ? 2 : 1;
        for(int k = 0; k < split; k++) {
            frame.push_back({ tip.Plus(n.ScaledBy((double)k / split)),
                              tip.Plus(n.ScaledBy((double)(k + 1) / split)) });
        }
        frames.push_back(frame);
        curvePieces.push_back({ 1, 1, 1, 3, 1, split });
        flags.push_back(SolveSpaceUI::POSE_SAMPLE_OK);
    }
    // Not told by what failed to solve, nor what's beyond the poses.
    frames[7][1].second = Vector::From(500, 500, 0);
    flags[7] = SolveSpaceUI::POSE_SAMPLE_FAILED;
    frames[20][2].second = Vector::From(-500, 0, 0);
    flags[20] = SolveSpaceUI::POSE_SAMPLE_EXTRAPOLATED;
    std::vector<int> bodyOf;
    int bodies = SolveSpaceUI::PreviewBodies(frames, curvePieces, flags, &bodyOf);
    CHECK_TRUE(bodies == 4);
    CHECK_TRUE(bodyOf == std::vector<int>({ 0, 0, 1, 1, 2, 3 }));

    // Where its joint doesn't turn, the second link moves with the first.
    for(size_t j = 0; j < frames.size(); j++) {
        double a = (10 + 4.0 * j) * PI / 180;
        Vector d = Vector::From(cos(a), sin(a), 0);
        frames[j] = { { ORIGIN, d.ScaledBy(10) }, { d.ScaledBy(10), d.ScaledBy(18) } };
        curvePieces[j] = { 1, 1 };
    }
    flags.assign(frames.size(), SolveSpaceUI::POSE_SAMPLE_OK);
    bodies = SolveSpaceUI::PreviewBodies(frames, curvePieces, flags, &bodyOf);
    CHECK_TRUE(bodies == 1);
    CHECK_TRUE(bodyOf == std::vector<int>({ 0, 0 }));

    // But links made rigid each on their own are two bodies, though they move
    // as one; and what moves with them both goes with the first, without
    // making the two one.
    for(size_t j = 0; j < frames.size(); j++) {
        double a = (10 + 4.0 * j) * PI / 180;
        Vector d = Vector::From(cos(a), sin(a), 0), n = Vector::From(-sin(a), cos(a), 0);
        frames[j].push_back({ d.ScaledBy(5), d.ScaledBy(5).Plus(n) });
        frames[j].push_back({ d.ScaledBy(14), d.ScaledBy(14).Plus(n) });
        curvePieces[j] = { 1, 1, 1, 1 };
    }
    std::vector<int> defined = { 0, 1, -1, -1 };
    bodies = SolveSpaceUI::PreviewBodies(frames, curvePieces, flags, &bodyOf, &defined);
    CHECK_TRUE(bodies == 2);
    CHECK_TRUE(bodyOf == std::vector<int>({ 0, 1, 0, 0 }));
    CHECK_TRUE(SolveSpaceUI::PreviewBodies(frames, curvePieces, flags, &bodyOf) == 1);

    // And nothing, where it's not told which piece is of which.
    curvePieces.clear();
    CHECK_TRUE(SolveSpaceUI::PreviewBodies(frames, curvePieces, flags, &bodyOf) == 0);
    CHECK_TRUE(bodyOf.empty());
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

static void SetValue(hConstraint hc, double value) {
    SK.GetConstraint(hc)->ApplyEditedValue(ssprintf("%.17g", value));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

// Whether p is within the loop, or within tol of it.
static bool InsideOrNear(Vector p, const std::vector<Vector> &loop, double tol) {
    bool in = false;
    for(size_t k = 1; k < loop.size(); k++) {
        Vector a = loop[k - 1], b = loop[k];
        if(p.DistanceToLine(a, b.Minus(a)) < tol &&
           p.Minus(a).Dot(b.Minus(a)) >= -tol && p.Minus(b).Dot(a.Minus(b)) >= -tol) {
            return true;
        }
        if((a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y)) {
            in = !in;
        }
    }
    return in;
}

// A two-link arm on a fixed base, moving between two poses, in pose mode.
static hGroup MakeArm(hConstraint *elbowOut) {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hRequest base = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0));
    hRequest link1 = AddLine(Vector::From(0, 0, 0), Vector::From(10, 0, 0));
    hRequest link2 = AddLine(Vector::From(10, 0, 0), Vector::From(18, 0, 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(base.entity(2), link1.entity(1));
    Constraint::ConstrainCoincident(link1.entity(2), link2.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link1.entity(1), link1.entity(2), {}, {}, 10);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link2.entity(1), link2.entity(2), {}, {}, 8);
    hConstraint shoulder = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                         base.entity(0), link1.entity(0), 0);
    hConstraint elbow = AddConstraint(Constraint::Type::ANGLE, {}, {},
                                      link1.entity(0), link2.entity(0), 0);
    SK.GetConstraint(shoulder)->ModifyToSatisfy();
    SK.GetConstraint(elbow)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    for(hConstraint hc : { shoulder, elbow }) {
        SS.GW.ClearSelection();
        SS.GW.MakeSelected(hc);
        Constraint::MenuConstrain(Command::JOINT_ANGLE);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }
    hGroup hg = SS.GW.activeGroup;
    SetValue(shoulder, 10);
    SetValue(elbow, 20);
    SS.TeachPose(hg, 0);
    SetValue(shoulder, 120);
    SetValue(elbow, 60);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    *elbowOut = elbow;
    return hg;
}

// The arm previewed with its envelope: by the checkbox, which turns the
// preview on with it; round everything that moves, at every step; and found
// again when the moves change.
TEST_CASE(arm_envelope) {
    CHECK_LOAD("workplane.slvs");
    SS.poseEnvelope.shown = SS.poseEnvelope.perBody = false;
    hConstraint elbow;
    hGroup hg = MakeArm(&elbow);
    CHECK_TRUE(SK.GetGroup(hg)->PoseModeActive());

    CHECK_FALSE(SS.posePreview.group == hg);
    SS.GW.ClearSelection();
    TextWindow::ScreenPoseEnvelope(0, hg.v);
    CHECK_TRUE(SS.poseEnvelope.shown);
    CHECK_TRUE(SS.posePreview.group == hg);
    CHECK_FALSE(SS.posePreview.frames.empty());
    SS.UpdatePoseEnvelope();
    const auto &env = SS.poseEnvelope;
    CHECK_TRUE(!env.loops.empty());
    int outside = -1;
    for(size_t i = 0; i < env.loops.size(); i++) {
        if(!env.hole[i]) outside = (int)i;
    }
    CHECK_TRUE(outside >= 0);
    // Every end of every line that moves, at every step, is within it.
    double h = 0;
    for(const auto &frame : SS.posePreview.frames) {
        for(const auto &piece : frame) h = max(h, max(piece.first.Magnitude(), piece.second.Magnitude()));
    }
    h = 2 * h / 600;
    bool all = true;
    for(size_t j = 0; j < SS.posePreview.frames.size(); j++) {
        if(SS.posePreview.flags[j] != SolveSpaceUI::POSE_SAMPLE_OK) continue;
        for(const auto &piece : SS.posePreview.frames[j]) {
            for(const Vector &p : { piece.first, piece.second }) {
                if(!InsideOrNear(p, env.loops[outside], 2 * h)) all = false;
            }
        }
    }
    CHECK_TRUE(all);
    SS.GW.offset = Vector::From(-4, -7, 0);
    SS.GW.scale = 14;
    CHECK_RENDER("render.png");
    uint64_t key = env.key;
    auto outsideArea = [&]() {
        double area = 0;
        for(size_t i = 0; i < env.loops.size(); i++) {
            if(!env.hole[i]) area += Area(env.loops[i]);
        }
        return area;
    };
    double area = outsideArea();
    CHECK_TRUE(area > 0);

    // Found again when the moves change.
    SS.EditPose(hg, 1);
    SetValue(elbow, 0);
    SS.StopPoseEdit(hg);
    SS.UpdatePoseWalk();
    SS.UpdatePoseEnvelope();
    CHECK_TRUE(env.key != key);
    CHECK_TRUE(fabs(outsideArea() - area) > 1);

    // Unticked, nothing, and the preview stays.
    TextWindow::ScreenPoseEnvelope(0, hg.v);
    CHECK_FALSE(SS.poseEnvelope.shown);
    SS.UpdatePoseEnvelope();
    CHECK_TRUE(env.loops.empty());
    CHECK_TRUE(SS.posePreview.group == hg);
}

// One of each body: by its checkbox, which shows the envelope, and with it the
// preview; the two links, each round all of its own and not of the other's,
// the fixed base none; and one of all again, unticked.
TEST_CASE(envelope_per_body) {
    CHECK_LOAD("workplane.slvs");
    SS.poseEnvelope.shown = SS.poseEnvelope.perBody = false;
    hConstraint elbow;
    hGroup hg = MakeArm(&elbow);
    TextWindow::ScreenPoseEnvelope('b', hg.v);
    CHECK_TRUE(SS.poseEnvelope.perBody);
    CHECK_TRUE(SS.poseEnvelope.shown);
    CHECK_TRUE(SS.posePreview.group == hg);
    SS.UpdatePoseEnvelope();
    const auto &env = SS.poseEnvelope;
    CHECK_TRUE(env.bodies == 2);
    CHECK_TRUE(env.body.size() == env.loops.size());
    // Each body's outside, one each, as the links are, first to last.
    int outside[2] = { -1, -1 };
    for(size_t i = 0; i < env.loops.size(); i++) {
        if(env.hole[i]) continue;
        CHECK_TRUE(outside[env.body[i]] < 0);
        outside[env.body[i]] = (int)i;
    }
    CHECK_TRUE(outside[0] >= 0 && outside[1] >= 0);
    const auto &frames = SS.posePreview.frames;
    CHECK_TRUE(SS.posePreview.curvePieces.size() == frames.size());
    double h = 2 * 18.0 / 600;
    bool own = true, others = false;
    for(size_t j = 0; j < frames.size(); j++) {
        if(SS.posePreview.flags[j] != SolveSpaceUI::POSE_SAMPLE_OK) continue;
        CHECK_TRUE(SS.posePreview.curvePieces[j] == std::vector<int>({ 1, 1 }));
        for(int b : { 0, 1 }) {
            for(const Vector &p : { frames[j][b].first, frames[j][b].second }) {
                if(!InsideOrNear(p, env.loops[outside[b]], 2 * h)) own = false;
            }
        }
        Vector middle = frames[j][0].first.Plus(frames[j][0].second).ScaledBy(0.5);
        if(InsideOrNear(middle, env.loops[outside[1]], 2 * h)) others = true;
        if(InsideOrNear(frames[j][1].second, env.loops[outside[0]], 2 * h)) others = true;
    }
    CHECK_TRUE(own);
    // The first link never reaches out to where the second's end goes, nor
    // the second back to the first's middle.
    CHECK_FALSE(others);
    SS.GW.offset = Vector::From(-4, -7, 0);
    SS.GW.scale = 14;
    CHECK_RENDER("render-bodies.png");

    TextWindow::ScreenPoseEnvelope('b', hg.v);
    CHECK_FALSE(SS.poseEnvelope.perBody);
    CHECK_TRUE(SS.poseEnvelope.shown);
    SS.UpdatePoseEnvelope();
    CHECK_TRUE(env.bodies == 1);
    for(int b : env.body) CHECK_TRUE(b == 0);
    SS.poseEnvelope.shown = false;
}

// A canvas as the path preview is cached in, which keeps the colour and width
// of each line drawn.
class StrokesDrawn : public BatchCanvas {
public:
    std::vector<Stroke> drawn;
    void DrawLine(const Vector &, const Vector &, hStroke hcs) override {
        drawn.push_back(*strokes.FindById(hcs));
    }
    void DrawEdges(const SEdgeList &, hStroke) override {}
    bool DrawBeziers(const SBezierList &, hStroke) override { return false; }
    void DrawOutlines(const SOutlineList &, hStroke, DrawOutlinesAs) override {}
    void DrawVectorText(const std::string &, double, const Vector &, const Vector &,
                        const Vector &, hStroke) override {}
    void DrawQuad(const Vector &, const Vector &, const Vector &, const Vector &,
                  hFill) override {}
    void DrawPoint(const Vector &, hStroke) override {}
    void DrawPolygon(const SPolygon &, hFill) override {}
    void DrawMesh(const SMesh &, hFill, hFill) override {}
    void DrawFaces(const SMesh &, const std::vector<uint32_t> &, hFill) override {}
    void DrawPixmap(std::shared_ptr<const Pixmap>, const Vector &, const Vector &,
                    const Vector &, const Point2d &, const Point2d &, hFill) override {}
    void InvalidatePixmap(std::shared_ptr<const Pixmap>) override {}
    void Finalize() override {}
    void Draw() override {}
};

// The paths previewed, while the envelope's shown, each in the colour of the
// body its point is an end of, thinly: the first link's ends in one, the
// second's in another; all in the one colour of the envelope of all; and in
// the paths' own colour, as wide as they were, with no envelope.
TEST_CASE(paths_in_their_bodies_colours) {
    CHECK_LOAD("workplane.slvs");
    SS.poseEnvelope.shown = SS.poseEnvelope.perBody = false;
    hConstraint elbow;
    hGroup hg = MakeArm(&elbow);
    hRequest link1 = SK.request[SK.request.n - 2].h, link2 = SK.request[SK.request.n - 1].h;
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(link1.entity(0));
    SS.GW.MakeSelected(link2.entity(0));
    TextWindow::ScreenPoseEnvelope('b', hg.v);
    CHECK_TRUE(SS.posePreview.group == hg);
    SS.UpdatePoseWalk();
    CHECK_TRUE(SS.posePreview.points.size() == 4);
    auto colours = [&]() {
        SS.GW.UpdatePreviewPathBodies();
        StrokesDrawn canvas;
        SS.GW.DrawPosePreview(&canvas, /*cached=*/true);
        std::vector<std::pair<RgbaColor, double>> of;
        for(const Canvas::Stroke &s : canvas.drawn) {
            if(s.zIndex != 3 || s.color.alpha != 255) continue;
            bool seen = false;
            for(const auto &o : of) seen = seen || (o.first.Equals(s.color) && o.second == s.width);
            if(!seen) of.push_back({ s.color, s.width });
        }
        return of;
    };
    std::vector<std::pair<RgbaColor, double>> of = colours();
    CHECK_TRUE(SS.poseEnvelope.bodies == 2);
    std::vector<hEntity> ends = { link1.entity(1), link1.entity(2), link2.entity(1),
                                  link2.entity(2) };
    for(size_t i = 0; i < 4; i++) {
        size_t k = std::find(ends.begin(), ends.end(), SS.posePreview.points[i]) - ends.begin();
        CHECK_TRUE(SS.GW.previewPathBodies[i] == (k < 2 ? 0 : 1));
    }
    CHECK_TRUE(of.size() == 2);
    for(const auto &o : of) CHECK_TRUE(o.second == 1);
    CHECK_FALSE(of[0].first.Equals(of[1].first));

    TextWindow::ScreenPoseEnvelope('b', hg.v);
    of = colours();
    CHECK_TRUE(SS.GW.previewPathBodies == std::vector<int>(4, 0));
    CHECK_TRUE(of.size() == 1 && of[0].second == 1);

    TextWindow::ScreenPoseEnvelope(0, hg.v);
    CHECK_FALSE(SS.poseEnvelope.shown);
    of = colours();
    CHECK_TRUE(SS.GW.previewPathBodies.empty());
    CHECK_TRUE(of.size() == 1);
    CHECK_TRUE(of[0].first.Equals(Style::Color(Style::ANALYZE)));
    CHECK_TRUE(of[0].second == Style::Stroke(Style::ANALYZE).width);
}

// The preview drawn as a drawing, as it's shown: the frames of the links at
// each step, faded; the paths over them, and the envelope's outline, each in
// its body's colour while that's shown, and in the paths' own without; and
// nothing left of the styles each colour was written in.
TEST_CASE(preview_exported_as_drawn) {
    CHECK_LOAD("workplane.slvs");
    SS.poseEnvelope.shown = SS.poseEnvelope.perBody = false;
    hConstraint elbow;
    hGroup hg = MakeArm(&elbow);
    hRequest link1 = SK.request[SK.request.n - 2].h, link2 = SK.request[SK.request.n - 1].h;
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(link1.entity(0));
    SS.GW.MakeSelected(link2.entity(0));
    TextWindow::ScreenPoseEnvelope('b', hg.v);
    SS.UpdatePoseWalk();
    CHECK_FALSE(SS.posePreview.frames.empty());
    int styles = SK.style.n;
    Platform::Path path = helper->GetAssetPath(__FILE__, "preview.svg", "out");
    // Of each colour, how many lines and curves are drawn in it.
    auto drawn = [&]() -> std::map<std::string, int> {
        SS.ExportViewOrWireframeTo(path, /*exportWireframe=*/false, /*withPreview=*/true);
        SS.exportMode = false;
        std::string svg;
        if(!ReadFile(path, &svg)) return {};
        RemoveFile(path);
        std::map<std::string, std::string> colourOf;
        for(size_t at = svg.find("\n."); at != std::string::npos; at = svg.find("\n.", at + 1)) {
            size_t name = at + 2, stroke = svg.find("stroke:#", at);
            colourOf[svg.substr(name, svg.find(' ', name) - name)] = svg.substr(stroke + 8, 6);
        }
        std::map<std::string, int> count;
        for(size_t at = svg.find("class='"); at != std::string::npos;
            at = svg.find("class='", at + 1)) {
            size_t name = at + 7;
            count[colourOf[svg.substr(name, svg.find('\'', name) - name)]]++;
        }
        return count;
    };
    auto hex = [](RgbaColor c) { return ssprintf("%02x%02x%02x", c.red, c.green, c.blue); };
    std::map<std::string, int> count = drawn();
    CHECK_TRUE(SK.style.n == styles);
    // The frames faded cyan; the two bodies' colours, of their outlines and
    // paths; and not the paths' own, with each in its body's.
    CHECK_TRUE(count["8cffff"] > 10);
    CHECK_TRUE(count[hex(GraphicsWindow::BodyColor(0))] > 2);
    CHECK_TRUE(count[hex(GraphicsWindow::BodyColor(1))] > 2);
    CHECK_TRUE(count[hex(Style::Color(Style::ANALYZE))] == 0);

    TextWindow::ScreenPoseEnvelope('b', hg.v);
    TextWindow::ScreenPoseEnvelope(0, hg.v);
    CHECK_FALSE(SS.poseEnvelope.shown);
    count = drawn();
    CHECK_TRUE(SK.style.n == styles);
    CHECK_TRUE(count["8cffff"] > 10);
    CHECK_TRUE(count[hex(GraphicsWindow::BodyColor(1))] == 0);
    CHECK_TRUE(count[hex(Style::Color(Style::ANALYZE))] > 0);
}

// Given ENVELOPE_TIMING, how long finding the outline takes: an arm of three
// links, each a curve of 20 pieces, through many steps; and how far from the
// edge of what's swept, exactly known, a link turned a quarter turn is
// outlined: the most any corner of it is off that edge, and the most any of
// that edge's corners is off it.
TEST_CASE(envelope_timing) {
    if(!getenv("ENVELOPE_TIMING")) return;
    for(int steps : { 120, 480 }) {
        Frames frames;
        for(int j = 0; j <= steps; j++) {
            double s = (double)j / steps;
            double a[3] = { (20 + 70 * s) * PI / 180, (-40 + 90 * s) * PI / 180,
                            (30 - 120 * s) * PI / 180 };
            Vector at = ORIGIN;
            double turned = 0;
            std::vector<std::pair<Vector, Vector>> frame;
            for(int l = 0; l < 3; l++) {
                turned += a[l];
                double length = 10 - 2 * l;
                Vector d = Vector::From(cos(turned), sin(turned), 0),
                       n = Vector::From(-sin(turned), cos(turned), 0);
                Vector prev = at;
                for(int k = 1; k <= 20; k++) {
                    double t = (double)k / 20;
                    Vector p = at.Plus(d.ScaledBy(length * t))
                                 .Plus(n.ScaledBy(0.8 * sin(PI * t)));
                    frame.push_back({ prev, p });
                    prev = p;
                }
                at = at.Plus(d.ScaledBy(length));
            }
            frames.push_back(frame);
        }
        std::vector<int> flags(frames.size(), SolveSpaceUI::POSE_SAMPLE_OK);
        for(int cells : { 600, 300 }) {
            std::vector<std::vector<Vector>> loops;
            std::vector<char> hole;
            double best = VERY_POSITIVE;
            for(int run = 0; run < 3; run++) {
                auto started = std::chrono::steady_clock::now();
                SolveSpaceUI::SweptOutline(frames, flags, ORIGIN, X, Y, cells, &loops, &hole);
                best = min(best, std::chrono::duration<double, std::milli>(
                                     std::chrono::steady_clock::now() - started).count());
            }
            size_t corners = 0;
            for(const auto &loop : loops) corners += loop.size();
            fprintf(stderr, "%d steps, %d pieces a step, %d cells: %.1f ms, %d loops, %d corners\n",
                    steps, (int)frames[0].size(), cells, best, (int)loops.size(), (int)corners);
        }
    }
    // A link of 10 turned a quarter turn in 30 steps sweeps the polygon of
    // the origin and its tip at each step.
    Frames frames = Turning(0, 10, 0, 90, 30);
    std::vector<int> flags(frames.size(), SolveSpaceUI::POSE_SAMPLE_OK);
    std::vector<Vector> edge = { ORIGIN };
    for(const auto &frame : frames) edge.push_back(frame[0].second);
    edge.push_back(ORIGIN);
    auto offEdge = [&](const Vector &p) {
        double d = VERY_POSITIVE;
        for(size_t k = 1; k < edge.size(); k++) {
            Vector ab = edge[k].Minus(edge[k - 1]);
            double t = p.Minus(edge[k - 1]).Dot(ab) / ab.MagSquared();
            t = max(0.0, min(1.0, t));
            d = min(d, p.Minus(edge[k - 1].Plus(ab.ScaledBy(t))).Magnitude());
        }
        return d;
    };
    for(int cells : { 600, 300 }) {
        std::vector<std::vector<Vector>> loops;
        std::vector<char> hole;
        SolveSpaceUI::SweptOutline(frames, flags, ORIGIN, X, Y, cells, &loops, &hole);
        double worst = 0, corner = 0;
        for(const Vector &p : loops[0]) worst = max(worst, offEdge(p));
        for(const Vector &c : edge) {
            double d = VERY_POSITIVE;
            for(size_t k = 1; k < loops[0].size(); k++) {
                Vector a = loops[0][k - 1], ab = loops[0][k].Minus(a);
                double t = c.Minus(a).Dot(ab) / max(ab.MagSquared(), 1e-30);
                t = max(0.0, min(1.0, t));
                d = min(d, c.Minus(a.Plus(ab.ScaledBy(t))).Magnitude());
            }
            corner = max(corner, d);
        }
        fprintf(stderr, "quarter turn, %d cells: corners off the edge by at most %.5f, the "
                        "edge's corners off it by at most %.5f, of a cell %.5f; %d corners\n",
                cells, worst, corner, 10.0 / cells, (int)loops[0].size());
    }
}
