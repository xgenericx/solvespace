#include "solvespace.h"

#include "harness.h"

// Branch flips: the other arrangements that the constraints allow, each where
// some of the sketch hangs from two points of the rest and is mirrored across
// the line through them; found, counted, and gone through in turn.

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

static Group *G() {
    return SK.GetGroup(SS.GW.activeGroup);
}

static bool Solved() {
    return G()->IsSolvedOkay();
}

static void Regenerate() {
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

// Without the fixture's two free lines, so that what's drawn is all there is.
static void Clear() {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    Regenerate();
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

static void Pin(hEntity point) {
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, point, Entity::NO_ENTITY,
                          Entity::NO_ENTITY, Entity::NO_ENTITY);
}

namespace {
// Lines between places, each joined where they meet, with its length held;
// the places are where the first line to each put its point.
struct Net {
    std::vector<Vector>     at;
    std::vector<hEntity>    point;
    std::vector<hRequest>   lines;

    int Place(Vector p) {
        at.push_back(p);
        point.push_back({});
        return (int)at.size() - 1;
    }
    hRequest Line(int i, int j, bool length = true) {
        hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
        SK.GetEntity(hr.entity(1))->PointForceTo(at[i]);
        SK.GetEntity(hr.entity(2))->PointForceTo(at[j]);
        for(int k : { i, j }) {
            hEntity mine = hr.entity(k == i ? 1 : 2);
            if(point[k].v) {
                Constraint::ConstrainCoincident(point[k], mine);
            } else {
                point[k] = mine;
            }
        }
        if(length) {
            AddConstraint(Constraint::Type::PT_PT_DISTANCE, hr.entity(1), hr.entity(2), {}, {},
                          at[i].Minus(at[j]).Magnitude());
        }
        lines.push_back(hr);
        return hr;
    }
};
}

static double Length(hRequest hr) {
    return PointAt(hr.entity(1)).Minus(PointAt(hr.entity(2))).Magnitude();
}

static bool Near(Vector a, Vector b, double tol = 1e-6) {
    return a.Minus(b).Magnitude() < tol;
}

static int Find(const std::vector<hEntity> &selection) {
    std::string why;
    if(!SS.FindBranchFlips(selection, &why)) return -1;
    return (int)SS.branchFlips.flips.size();
}

// An arm of two links, its base and its tip pinned: with the base held, the
// elbow can bend either way, one flip, which moves the elbow, and back again;
// but with a link held, its end, the elbow, is too, and nothing flips.
TEST_CASE(elbow_flipped_and_back) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Net net;
    int base = net.Place(Vector::From(0, 0, 0)), elbow = net.Place(Vector::From(6, 8, 0)),
        tip = net.Place(Vector::From(12, 0, 0));
    hRequest link1 = net.Line(base, elbow), link2 = net.Line(elbow, tip);
    Pin(net.point[base]);
    Pin(link2.entity(2));
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);

    CHECK_TRUE(Find({ net.point[base] }) == 1);
    CHECK_TRUE(SS.BranchFlipsFoundFor({ net.point[base] }));
    CHECK_TRUE(SS.BranchArrangement() == 0);
    CHECK_TRUE(SS.MakeBranchFlip(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(net.point[elbow]), Vector::From(6, -8, 0), 1e-5));
    CHECK_TRUE(Near(PointAt(net.point[tip]), Vector::From(12, 0, 0), 1e-5));
    CHECK_TRUE(fabs(Length(link1) - 10) < 1e-6 && fabs(Length(link2) - 10) < 1e-6);
    CHECK_TRUE(SS.BranchArrangement() == 1);
    CHECK_TRUE(SS.StepBranchArrangement(+1));
    CHECK_TRUE(Near(PointAt(net.point[elbow]), Vector::From(6, 8, 0), 1e-5));
    CHECK_TRUE(SS.BranchArrangement() == 0);

    // Nor with the tip held, which doesn't move in it either.
    CHECK_TRUE(Find({ link2.entity(2) }) == 1);
    // A link held holds the elbow.
    CHECK_TRUE(Find({ link2.entity(0) }) == 0);
    CHECK_TRUE(Find({ link1.entity(0) }) == 0);
    CHECK_FALSE(SS.BranchFlipsFoundFor({ net.point[base] }));
}

// A strip of three triangles from a pinned base: each triangle can fold over
// the edge it hangs from, three flips, eight arrangements; gone through in
// turn, each one flip from the last, all eight different, and every length
// kept, back to the first after the last.
TEST_CASE(triangle_strip_every_arrangement) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Net net;
    int p0 = net.Place(Vector::From(0, 0, 0)), p1 = net.Place(Vector::From(10, 0, 0)),
        p2 = net.Place(Vector::From(5, 6, 0)), p3 = net.Place(Vector::From(15, 6, 0)),
        p4 = net.Place(Vector::From(10, 12, 0));
    net.Line(p0, p1, /*length=*/false);
    net.Line(p0, p2);
    net.Line(p1, p2);
    net.Line(p1, p3);
    net.Line(p2, p3);
    net.Line(p2, p4);
    net.Line(p3, p4);
    Pin(net.point[p0]);
    Pin(net.point[p1]);
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    std::vector<double> lengths;
    for(hRequest hr : net.lines) lengths.push_back(Length(hr));

    // With its middle held, only the two outside it; with its end held, none.
    CHECK_TRUE(Find({ net.point[p2] }) == 2);
    CHECK_TRUE(Find({ net.point[p4] }) == 0);
    CHECK_TRUE(Find({}) == 3);
    auto where = [&]() {
        return std::vector<Vector>{ PointAt(net.point[p2]), PointAt(net.point[p3]),
                                    PointAt(net.point[p4]) };
    };
    std::vector<std::vector<Vector>> seen = { where() };
    for(int i = 1; i <= 8; i++) {
        uint64_t before = SS.BranchArrangement();
        CHECK_TRUE(SS.StepBranchArrangement(+1));
        CHECK_TRUE(Solved());
        uint64_t after = SS.BranchArrangement(), changed = before ^ after;
        CHECK_TRUE(changed != 0 && (changed & (changed - 1)) == 0);
        for(size_t k = 0; k < net.lines.size(); k++) {
            CHECK_TRUE(fabs(Length(net.lines[k]) - lengths[k]) < 1e-6);
        }
        if(i < 8) seen.push_back(where());
    }
    // Back where it started, after all eight.
    CHECK_TRUE(SS.BranchArrangement() == 0);
    for(size_t k = 0; k < 3; k++) CHECK_TRUE(Near(where()[k], seen[0][k], 1e-5));
    int distinct = 0;
    for(size_t i = 0; i < seen.size(); i++) {
        bool other = true;
        for(size_t j = 0; j < i; j++) {
            bool same = true;
            for(size_t k = 0; k < 3; k++) same = same && Near(seen[i][k], seen[j][k], 1e-4);
            if(same) other = false;
        }
        if(other) distinct++;
    }
    CHECK_TRUE(distinct == 8);
    // And going back the other way, the arrangement before the first is the last.
    CHECK_TRUE(SS.StepBranchArrangement(-1));
    CHECK_TRUE(SS.BranchArrangement() != 0);
}

// A four-bar, pinned at its two pivots, its crank set by an angle from the
// ground: the coupler and rocker can cross over; but not the crank fold under
// the ground, whether by a plain angle, which is kept the way round it is, or
// a joint angle, which is signed, so with a pivot held there's just the one
// flip. With its crank held, only the crossing; with its rocker held, nothing,
// since the crank's angle holds the coupler's other end.
static void FourBar(bool joint, bool crankAngle, Net *net, hRequest *crank, hRequest *rocker) {
    int g1 = net->Place(Vector::From(0, 0, 0)), g2 = net->Place(Vector::From(10, 0, 0)),
        c = net->Place(Vector::From(2, 3.4641016, 0)), r = net->Place(Vector::From(12.5, 7.6, 0));
    hRequest ground = net->Line(g1, g2, /*length=*/false);
    *crank = net->Line(g1, c);
    net->Line(c, r);
    *rocker = net->Line(r, g2);
    Pin(net->point[g1]);
    Pin(net->point[g2]);
    if(crankAngle) {
        hConstraint angle = AddConstraint(Constraint::Type::ANGLE, {}, {}, ground.entity(0),
                                          crank->entity(0), 60);
        SK.GetConstraint(angle)->ModifyToSatisfy();
        Regenerate();
        if(joint) {
            SS.GW.ClearSelection();
            SS.GW.MakeSelected(angle);
            Constraint::MenuConstrain(Command::JOINT_ANGLE);
            SS.GW.ClearSelection();
        }
    }
    Regenerate();
}

TEST_CASE(four_bar_crossed) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Net net;
    hRequest crank, rocker;
    FourBar(/*joint=*/false, /*crankAngle=*/true, &net, &crank, &rocker);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(Find({ crank.entity(1) }) == 1);
    CHECK_TRUE(Find({ crank.entity(0) }) == 1);
    CHECK_TRUE(Find({ rocker.entity(0) }) == 0);
}

TEST_CASE(four_bar_joint_crank) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Net net;
    hRequest crank, rocker;
    FourBar(/*joint=*/true, /*crankAngle=*/true, &net, &crank, &rocker);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(Find({ crank.entity(1) }) == 1);
    CHECK_TRUE(SS.branchFlips.failed >= 1);
    Vector r = PointAt(rocker.entity(1));
    CHECK_TRUE(SS.MakeBranchFlip(0));
    CHECK_TRUE(Solved());
    CHECK_FALSE(Near(PointAt(rocker.entity(1)), r, 1e-3));
    CHECK_TRUE(Find({ crank.entity(0) }) == 1);
    CHECK_TRUE(Find({ rocker.entity(0) }) == 0);
}

// Without the crank's angle, it's free to turn, and so is all that hangs from
// it: turning it takes each joint from one side to the other of the lines
// that the flips would mirror across, or may, so none is listed, each said
// to be free instead; but with the crank held, the coupler and rocker can
// cross over, as when it's dimensioned; and with the rocker held, the crank
// and coupler.
TEST_CASE(free_unless_held) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Net net;
    hRequest crank, rocker;
    FourBar(/*joint=*/false, /*crankAngle=*/false, &net, &crank, &rocker);
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 1);
    CHECK_TRUE(Find({ crank.entity(1) }) == 0);
    CHECK_TRUE(SS.branchFlips.free >= 1);
    CHECK_TRUE(Find({ rocker.entity(0) }) == 1);
    CHECK_TRUE(Find({ crank.entity(0) }) == 1);
    Vector c = PointAt(crank.entity(2)), r = PointAt(rocker.entity(1));
    CHECK_TRUE(SS.MakeBranchFlip(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(crank.entity(2)), c, 1e-6));
    CHECK_FALSE(Near(PointAt(rocker.entity(1)), r, 1e-3));
}

// A rigid link isn't mirrored as its elbow flips, but turned, so that it's
// the same shape, with its bracket on the same side of it; and a rigid
// triangle hung from two pinned points can't flip at all, which would mirror
// it.
TEST_CASE(rigid_bodies_turn) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Net net;
    int base = net.Place(Vector::From(0, 0, 0)), elbow = net.Place(Vector::From(6, 8, 0)),
        tip = net.Place(Vector::From(12, 0, 0));
    net.Line(base, elbow);
    hRequest link2 = net.Line(elbow, tip);
    hRequest bracket = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(bracket.entity(1))->PointForceTo(Vector::From(8, 6, 0));
    SK.GetEntity(bracket.entity(2))->PointForceTo(Vector::From(11, 5, 0));
    Pin(net.point[base]);
    Pin(link2.entity(2));
    Regenerate();
    CHECK_TRUE(SS.MakeRigid({ link2.entity(0), bracket.entity(0) }));
    CHECK_TRUE(Solved());
    auto across = [&]() {
        Vector e = PointAt(link2.entity(1)), t = PointAt(link2.entity(2));
        Vector b = PointAt(bracket.entity(2));
        return t.Minus(e).Cross(b.Minus(e)).z;
    };
    double before = across();
    CHECK_TRUE(Find({ net.point[base] }) == 1);
    CHECK_TRUE(SS.MakeBranchFlip(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(Near(PointAt(net.point[elbow]), Vector::From(6, -8, 0), 1e-5));
    CHECK_TRUE(fabs(across() - before) < 1e-6);

    CHECK_LOAD("workplane.slvs");
    Clear();
    Net tri;
    int a = tri.Place(Vector::From(0, 0, 0)), b = tri.Place(Vector::From(10, 0, 0)),
        c = tri.Place(Vector::From(4, 5, 0));
    hRequest ab = tri.Line(a, b, /*length=*/false), bc = tri.Line(b, c, false),
             ca = tri.Line(c, a, false);
    Regenerate();
    CHECK_TRUE(SS.MakeRigid({ ab.entity(0), bc.entity(0), ca.entity(0) }));
    Pin(tri.point[a]);
    AddConstraint(Constraint::Type::HORIZONTAL, {}, {}, ab.entity(0), {}, 0);
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(G()->solved.dof == 0);
    CHECK_TRUE(Find({ tri.point[a] }) == 0);
    CHECK_TRUE(SS.branchFlips.mirrored >= 1);
}

// Many at once: fifty arms, each with its base and tip pinned, are fifty
// flips, found without running out of time; and a strip of thirty triangles,
// each within the one before, thirty, each told apart from those within it.
TEST_CASE(many_found_at_once) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Net net;
    const int ARMS = 50;
    for(int i = 0; i < ARMS; i++) {
        double x = 30.0 * i;
        int base = net.Place(Vector::From(x, 0, 0)), elbow = net.Place(Vector::From(x + 6, 8, 0)),
            tip = net.Place(Vector::From(x + 12, 0, 0));
        net.Line(base, elbow);
        hRequest link2 = net.Line(elbow, tip);
        Pin(net.point[base]);
        Pin(link2.entity(2));
    }
    Regenerate();
    CHECK_TRUE(Solved());
    int64_t t0 = GetMilliseconds();
    CHECK_TRUE(Find({}) == ARMS);
    int64_t took = GetMilliseconds() - t0;
    fprintf(stderr, "  info: %d arms, %d params: found %d flips in %d ms\n", ARMS,
            (int)SK.param.n, (int)SS.branchFlips.flips.size(), (int)took);
    CHECK_FALSE(SS.branchFlips.stopped);
    CHECK_TRUE(SS.StepBranchArrangement(+1));
    CHECK_TRUE(SS.BranchArrangement() == 1);

    CHECK_LOAD("workplane.slvs");
    Clear();
    Net strip;
    const int TRIANGLES = 30;
    std::vector<int> at;
    for(int i = 0; i < TRIANGLES + 2; i++) {
        at.push_back(strip.Place(Vector::From(5.0 * i, (i % 2) ? 6 : 0, 0)));
    }
    strip.Line(at[0], at[1], /*length=*/false);
    for(int i = 2; i < TRIANGLES + 2; i++) {
        strip.Line(at[i - 2], at[i]);
        strip.Line(at[i - 1], at[i]);
    }
    Pin(strip.point[at[0]]);
    Pin(strip.point[at[1]]);
    Regenerate();
    CHECK_TRUE(Solved());
    t0 = GetMilliseconds();
    CHECK_TRUE(Find({}) == TRIANGLES);
    took = GetMilliseconds() - t0;
    fprintf(stderr, "  info: strip of %d triangles: found %d flips in %d ms\n", TRIANGLES,
            (int)SS.branchFlips.flips.size(), (int)took);
    CHECK_TRUE(SS.BranchArrangement() == 0);
    for(int i = 0; i < 40; i++) {
        uint64_t before = SS.BranchArrangement();
        CHECK_TRUE(SS.StepBranchArrangement(+1));
        uint64_t changed = before ^ SS.BranchArrangement();
        CHECK_TRUE(changed != 0 && (changed & (changed - 1)) == 0);
        CHECK_TRUE(SS.BranchArrangement() == ((uint64_t)(i + 1) ^ ((uint64_t)(i + 1) >> 1)));
    }
}

static void SetValue(hConstraint hc, double value) {
    SK.GetConstraint(hc)->ApplyEditedValue(ssprintf("%.17g", value));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static double PoseValue(hConstraint hc, int pose) {
    return SK.GetConstraint(hc)->poseValue[pose];
}

// An arm whose tip is put by how far it is from the base and a joint angle
// round it, taught at A, and at B a whole turn further round; the joints of
// the arm only measure. Its elbow flipped in just the one pose, B, being
// edited, B is flipped and A isn't, so the move to B arrives otherwise than
// B is; flipped back, and then flipped moving between them, it's flipped in
// both, the move arriving as B is, and the shoulder still a whole turn
// further round at B, its turns counted along the move, not at each pose
// alone.
TEST_CASE(every_pose_keeps_turns) {
    CHECK_LOAD("workplane.slvs");
    Clear();
    Net net;
    int ground = net.Place(Vector::From(-10, 0, 0)), base = net.Place(Vector::From(0, 0, 0)),
        elbow = net.Place(Vector::From(6, 8, 0)), tip = net.Place(Vector::From(12, 0, 0));
    hRequest groundLine = net.Line(ground, base, /*length=*/false);
    hRequest link1 = net.Line(base, elbow), link2 = net.Line(elbow, tip);
    hRequest reach = net.Line(base, tip, /*length=*/false);
    SK.GetRequest(reach)->construction = true;
    Pin(net.point[ground]);
    Pin(net.point[base]);
    hConstraint distance = AddConstraint(Constraint::Type::PT_PT_DISTANCE, net.point[base],
                                         net.point[tip], {}, {}, 12);
    hConstraint turn = AddConstraint(Constraint::Type::ANGLE, {}, {}, groundLine.entity(0),
                                     reach.entity(0), 0);
    hConstraint shoulder = AddConstraint(Constraint::Type::ANGLE, {}, {}, groundLine.entity(0),
                                         link1.entity(0), 0);
    hConstraint elbowJoint = AddConstraint(Constraint::Type::ANGLE, {}, {}, link1.entity(0),
                                           link2.entity(0), 0);
    for(hConstraint hc : { turn, shoulder, elbowJoint }) SK.GetConstraint(hc)->ModifyToSatisfy();
    Regenerate();
    for(hConstraint hc : { turn, shoulder, elbowJoint }) {
        SS.GW.ClearSelection();
        SS.GW.MakeSelected(hc);
        Constraint::MenuConstrain(Command::JOINT_ANGLE);
        SS.GW.ClearSelection();
        Regenerate();
    }
    SK.GetConstraint(shoulder)->reference = true;
    SK.GetConstraint(elbowJoint)->reference = true;
    Regenerate();
    CHECK_TRUE(Solved());
    hGroup hg = SS.GW.activeGroup;
    double at = SK.GetConstraint(turn)->JointAngleValue();
    SetValue(turn, at + 10);
    SS.TeachPose(hg, 0);
    // A whole turn round, a little at a time, so that the joints count it.
    for(int i = 1; i <= 18; i++) SetValue(turn, at + 10 + 20 * i);
    SS.TeachPose(hg, 1);
    SS.SetPoseMode(hg, true);
    CHECK_TRUE(G()->PoseModeActive());
    SS.UpdatePoseWalk();
    double shoulderTurn = PoseValue(shoulder, 1) - PoseValue(shoulder, 0);
    CHECK_TRUE(fabs(shoulderTurn - 360) < 1e-3);
    double elbowA = PoseValue(elbowJoint, 0), elbowB = PoseValue(elbowJoint, 1);
    CHECK_TRUE(fabs(elbowA - elbowB) < 1e-3);

    CHECK_TRUE(Find({ net.point[base] }) == 1);

    // In B alone, as it's edited.
    SS.EditPose(hg, 1);
    CHECK_TRUE(G()->PoseEditing() == 1);
    SS.branchFlips.everyPose = false;
    CHECK_TRUE(SS.MakeBranchFlip(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(fabs(PoseValue(elbowJoint, 0) - elbowA) < 1e-6);
    CHECK_TRUE(fabs(PoseValue(elbowJoint, 1) + elbowB) < 1e-3);
    // And back.
    CHECK_TRUE(SS.MakeBranchFlip(0));
    CHECK_TRUE(fabs(PoseValue(elbowJoint, 1) - elbowB) < 1e-3);
    SS.StopPoseEdit(hg);
    CHECK_TRUE(SS.MovePoseTo(hg, 0.5));

    // Moving between them, in both.
    CHECK_TRUE(G()->PosesMove());
    CHECK_TRUE(SS.MakeBranchFlip(0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(fabs(PoseValue(elbowJoint, 0) + elbowA) < 1e-3);
    CHECK_TRUE(fabs(PoseValue(elbowJoint, 1) + elbowB) < 1e-3);
    CHECK_TRUE(fabs(PoseValue(shoulder, 1) - PoseValue(shoulder, 0) - 360) < 1e-3);
    CHECK_TRUE(fabs(G()->poseS - 0.5) < 1e-9);
    CHECK_TRUE(SS.BranchArrangement() == 1);
    SS.UpdatePoseWalk();
    for(int m : SS.poseWalk.mismatch) CHECK_TRUE(m == 0);
    for(const auto &off : SS.poseWalk.offDefined) CHECK_TRUE(off.empty());
    // All along the moves, at the poses too, the elbow bent the other way, its
    // turns unchanged.
    for(int i = 0; i <= 10; i++) {
        CHECK_TRUE(SS.MovePoseTo(hg, 0.1 * i));
        CHECK_TRUE(fabs(SK.GetConstraint(elbowJoint)->JointAngleValue() + elbowA) < 1e-3);
    }
}
