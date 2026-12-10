#include "solvespace.h"
#include "bridge.h"

#include "harness.h"
// Of the bridge's tests' own fixture too, which this one's isn't.
#pragma GCC diagnostic ignored "-Wunused-function"
#include "../bridge/bridgetest.h"

// What's done over the sketch with the mouse, as the user does it: the
// wheel, a stroke through several points, a box drawn to select, a
// dimension's label dragged, the push brush. two_points.slvs is two points
// 10 mm apart, c:1 their distance, in a workplane, in g:2.

static std::string At(Vector p) {
    return ssprintf("%.6f %.6f %.6f", p.x, p.y, p.z);
}

TEST_CASE(a_box_drawn_selects_whats_in_it) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    Vector a = PointAt(0x40000), b = PointAt(0x50000);
    Vector least = Vector::From(min(a.x, b.x), min(a.y, b.y), 0),
           most  = Vector::From(max(a.x, b.x), max(a.y, b.y), 0);
    Vector from = least.Minus(Vector::From(4, 4, 0)), to = most.Plus(Vector::From(4, 4, 0));
    std::string answer = SS.bridge.Answer("1 mouse select-box " + At(from) + " " + At(to));
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(SS.GW.IsSelected(hEntity{ 0x40000 }));
    CHECK_TRUE(SS.GW.IsSelected(hEntity{ 0x50000 }));
    CHECK_TRUE(Has(answer, "\"h\": \"e:40000\""));
    CHECK_TRUE(Has(answer, "\"h\": \"e:50000\""));
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    // Nothing moved.
    CHECK_TRUE(PointAt(0x40000).Equals(a) && PointAt(0x50000).Equals(b));
    // In one step, the box as far as it's dragged too, as the user's is,
    // whose mouse moves on once the box is begun.
    SS.bridge.Answer("1 clear-selection");
    answer = SS.bridge.Answer("1 mouse select-box " + At(from) + " " + At(to) + " steps 1");
    CHECK_TRUE(SS.GW.IsSelected(hEntity{ 0x40000 }) && SS.GW.IsSelected(hEntity{ 0x50000 }));
    // Not from over a point, which a drag would drag; nor a box too small
    // to be one; nor with a tool waiting for the mouse.
    SS.bridge.Answer("2 clear-selection");
    CHECK_TRUE(Has(SS.bridge.Answer("3 mouse select-box " + At(a) + " " + At(to)),
                   "would take e:40000, not draw a box"));
    CHECK_TRUE(PointAt(0x40000).Equals(a));
    CHECK_TRUE(Has(SS.bridge.Answer("4 mouse select-box " + At(from) + " " +
                                    At(from.Plus(Vector::From(0.01, 0, 0)))),
                   "more than 10 pixels"));
    SS.bridge.Answer("5 command line-segment");
    CHECK_TRUE(Has(SS.bridge.Answer("6 mouse select-box " + At(from) + " " + At(to)),
                   "the mouse is busy"));
    SS.bridge.Answer("7 key esc");
    CHECK_TRUE(SS.GW.selection.IsEmpty());
    CHECK_TRUE(Has(SS.bridge.Answer("8 mouse select-box 0 0 0"), "mouse move|click"));
}

TEST_CASE(a_labels_dragged_from_where_its_drawn) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hConstraint hc = { 1 };
    Vector offset = SK.GetConstraint(hc)->disp.offset,
           label  = SK.GetConstraint(hc)->GetLabelPos(SS.GW.GetCamera());
    Vector to = label.Plus(Vector::From(3, 4, 0));
    int undos = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("1 mouse drag-label c:1 " + At(to));
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(Has(answer, "\"label\": "));
    // Moved as far as the mouse was, on the screen, which in the workplane
    // is as far in the sketch; one step to undo; nothing else moved.
    Vector moved = SK.GetConstraint(hc)->disp.offset.Minus(offset);
    CHECK_TRUE(moved.Equals(Vector::From(3, 4, 0), 0.05));
    CHECK_TRUE(SK.GetConstraint(hc)->GetLabelPos(SS.GW.GetCamera()).Equals(to, 0.05));
    CHECK_TRUE(SS.undo.cnt == undos + 1);
    CHECK_EQ_EPS(Apart(), 10);
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    SS.bridge.Answer("2 undo");
    CHECK_TRUE(SK.GetConstraint(hc)->disp.offset.Equals(offset));
    // In one step, as far: the move that begins the drag moves nothing, and
    // the user's mouse moves on from there.
    undos = SS.undo.cnt;
    CHECK_TRUE(Has(SS.bridge.Answer("2 mouse drag-label c:1 " + At(to) + " steps 1"),
                   "\"ok\": true"));
    CHECK_TRUE(SK.GetConstraint(hc)->GetLabelPos(SS.GW.GetCamera()).Equals(to, 0.05));
    CHECK_TRUE(SS.undo.cnt == undos + 1);
    SS.bridge.Answer("2 undo");
    // Not one that isn't there, nor one with no label to drag.
    CHECK_TRUE(Has(SS.bridge.Answer("3 mouse drag-label c:99 0 0 0"), "there's no c:99"));
    Constraint horizontal = {};
    horizontal.type      = Constraint::Type::HORIZONTAL;
    horizontal.group     = hGroup{ 2 };
    horizontal.workplane = SK.GetGroup(hGroup{ 2 })->h.entity(0);
    horizontal.ptA       = hEntity{ 0x40000 };
    horizontal.ptB       = hEntity{ 0x50000 };
    SK.constraint.AddAndAssignId(&horizontal);
    CHECK_TRUE(Has(SS.bridge.Answer(ssprintf("4 mouse drag-label c:%x 0 0 0",
                                             horizontal.h.v)), "has no label to drag"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 mouse drag-label e:40000 0 0 0"), "mouse move|click"));
}

// The same, to within a part in a million, as the zoom's own constant is.
static bool Near(double a, double b) {
    return fabs(a / b - 1) < 1e-6;
}

TEST_CASE(the_wheel_zooms_about_where_it_is) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    Vector p = PointAt(0x50000);
    Point2d was = SS.GW.ProjectPoint(p);
    double scale = SS.GW.scale;
    std::string answer = SS.bridge.Answer("1 mouse wheel " + At(p) + " 1");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(Has(answer, "\"view\": {\"projRight\""));
    CHECK_TRUE(Has(answer, "\"brush\": null"));
    // A click of the wheel 1.2 times as close, what's under the mouse kept
    // under it; and kept so, as the user's wheel leaves it.
    CHECK_TRUE(Near(SS.GW.scale, scale * 1.2));
    CHECK_TRUE(SS.GW.ProjectPoint(p).DistanceTo(was) < 0.5);
    SS.bridge.Answer("2 mouse wheel " + At(p) + " -2 shift");
    CHECK_TRUE(Near(SS.GW.scale, scale * 1.2 * pow(1.2, -0.2)));
    CHECK_TRUE(Has(SS.bridge.Answer("3 mouse wheel " + At(p)), "mouse move|click"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 mouse wheel " + At(p) + " 1000"), "mouse move|click"));

    // With the push brush waiting to push, it's sized; with Ctrl, zoomed.
    SS.GW.pending.operation = GraphicsWindow::Pending::COMMAND;
    SS.GW.pending.command   = Command::PUSH_BRUSH;
    SS.GW.pushBrush.radius  = 1;
    scale = SS.GW.scale;
    answer = SS.bridge.Answer("5 mouse wheel " + At(p) + " 1");
    CHECK_TRUE(Has(answer, "\"brush\": 1.2"));
    CHECK_EQ_EPS(SS.GW.pushBrush.radius, 1.2);
    CHECK_TRUE(Near(SS.GW.scale, scale));
    SS.bridge.Answer("6 mouse wheel " + At(p) + " 1 ctrl");
    CHECK_EQ_EPS(SS.GW.pushBrush.radius, 1.2);
    CHECK_TRUE(Near(SS.GW.scale, scale * 1.2));
    // Off the window, panned to for as long as it takes, and then put back;
    // the view answered as it's left.
    Vector off = p.Plus(SS.GW.projRight.ScaledBy(1e5 / SS.GW.scale));
    Vector offset = SS.GW.offset;
    answer = SS.bridge.Answer("7 mouse wheel " + At(off) + " 1");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(SS.GW.offset.Equals(offset));
    CHECK_TRUE(Has(answer, "\"view\": " + ForTool::View()));
    SS.GW.ClearPending();
}

TEST_CASE(a_stroke_through_several_points) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    Vector a = PointAt(0x50000);
    Vector mid = a.Plus(Vector::From(0, 6, 0)), end = a.Plus(Vector::From(4, 10, 0));
    int undos = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("1 mouse path " + At(a) + " " + At(mid) + " " +
                                          At(end) + " steps 6");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    // The point dragged along it, as far as its distance lets it be; and
    // let go, in one step to undo.
    CHECK_EQ_EPS(Apart(), 10);
    CHECK_TRUE(PointAt(0x50000).y > a.y + 5);
    CHECK_FALSE(SS.GW.orig.mouseDown);
    CHECK_TRUE(SS.undo.cnt == undos + 1);
    SS.bridge.Answer("2 undo");
    CHECK_TRUE(PointAt(0x50000).Equals(a));
    CHECK_TRUE(Has(SS.bridge.Answer("3 mouse path " + At(a)), "mouse move|click"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 mouse path " + At(a) + " " + At(end) + " 1 2"),
                   "mouse move|click"));
    // So many moves at most, all of it, as a drag has.
    std::string many;
    for(int i = 0; i < 12; i++) many += " " + At(a.Plus(Vector::From(0, i % 2, 0)));
    undos = SS.undo.cnt;
    CHECK_TRUE(Has(SS.bridge.Answer("5 mouse path" + many + " steps 1000"),
                   "a stroke is 10000 moves at most"));
    CHECK_TRUE(SS.undo.cnt == undos);
    CHECK_TRUE(PointAt(0x50000).Equals(a));
}

// A planar arm, as group/obstacles has it: a fixed base line along x to the
// shoulder at the origin, then two links, 10 and 8 long, at joint angles of
// 30 and 45 degrees; taught at three poses, A, B and C, by its joints, in
// pose mode.
namespace {
struct Arm {
    hConstraint shoulderAngle, elbowAngle;
};

hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

hConstraint AddConstraint(Constraint::Type type, hEntity ptA, hEntity ptB, hEntity entityA,
                          hEntity entityB, double value) {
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

void JointAngle(hConstraint hc) {
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(hc);
    Constraint::MenuConstrain(Command::JOINT_ANGLE);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

void SetValue(hConstraint hc, double value) {
    SK.GetConstraint(hc)->ApplyEditedValue(ssprintf("%.17g", value));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

Arm ThreePoses() {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Arm arm = {};
    double a1 = 30 * PI / 180, a2 = 75 * PI / 180;
    Vector elbow = Vector::From(10 * cos(a1), 10 * sin(a1), 0);
    Vector tip = elbow.Plus(Vector::From(8 * cos(a2), 8 * sin(a2), 0));
    hRequest base  = AddLine(Vector::From(-10, 0, 0), Vector::From(0, 0, 0));
    hRequest link1 = AddLine(Vector::From(0, 0, 0), elbow);
    hRequest link2 = AddLine(elbow, tip);
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    Constraint::ConstrainCoincident(base.entity(2), link1.entity(1));
    Constraint::ConstrainCoincident(link1.entity(2), link2.entity(1));
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link1.entity(1), link1.entity(2), {}, {},
                  10);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, link2.entity(1), link2.entity(2), {}, {},
                  8);
    arm.shoulderAngle = AddConstraint(Constraint::Type::ANGLE, {}, {}, base.entity(0),
                                      link1.entity(0), 0);
    arm.elbowAngle = AddConstraint(Constraint::Type::ANGLE, {}, {}, link1.entity(0),
                                   link2.entity(0), 0);
    SK.GetConstraint(arm.shoulderAngle)->ModifyToSatisfy();
    SK.GetConstraint(arm.elbowAngle)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    JointAngle(arm.shoulderAngle);
    JointAngle(arm.elbowAngle);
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
Vector TipAt(double u) {
    double a1 = (30 + 30 * u) * PI / 180, a2 = a1 + (45 - 15 * u) * PI / 180;
    return Vector::From(10 * cos(a1) + 8 * cos(a2), 10 * sin(a1) + 8 * sin(a2), 0);
}

std::vector<double> PoseValues(hConstraint hc) {
    std::vector<double> v;
    Group *g = SK.GetGroup(SS.GW.activeGroup);
    for(int i = 0; i < g->PoseCount(); i++) v.push_back(SK.GetConstraint(hc)->poseValue[i]);
    return v;
}
}

// Of that radius, pressed beside the tip's way between A and B and stroked
// onto it, pushing B; let go with Shift, a post left there, of that size; and
// waiting to push again. One step to undo, back to before it was pressed.
TEST_CASE(the_push_brush_stroked) {
    CHECK_LOAD("../../group/poses/workplane.slvs");
    InEnglish();
    Windows windows;
    Arm arm = ThreePoses();
    SS.GW.scale = 20;
    std::vector<double> shoulder = PoseValues(arm.shoulderAngle),
                        elbow = PoseValues(arm.elbowAngle);
    Vector on = TipAt(0.5).Plus(Vector::From(0.3, 0, 0)), clear = on.Plus(Vector::From(6, 0, 0));
    int requests = SK.request.n, undos = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("1 mouse brush 0.6 " + At(clear) + " " + At(on) +
                                          " steps 12 shift");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(Has(answer, "\"brush\": 0.6"));
    CHECK_FALSE(SS.prodDrag.active);
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::COMMAND &&
               SS.GW.pending.command == Command::PUSH_BRUSH);
    CHECK_TRUE(SK.request.n == requests + 1);
    hRequest post = {};
    for(const Request &r : SK.request) post = r.h;
    CHECK_TRUE(SK.GetEntity(post.entity(1))->PointGetNum().Equals(on, 1e-6));
    bool sized = false;
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::DIAMETER && c.entityA == post.entity(0)) {
            sized = fabs(c.valA - 1.2) < 1e-9;
        }
    }
    CHECK_TRUE(sized);
    std::vector<double> now = PoseValues(arm.shoulderAngle),
                        elbowNow = PoseValues(arm.elbowAngle);
    CHECK_TRUE(now[1] != shoulder[1] || elbowNow[1] != elbow[1]);
    CHECK_TRUE(EXACT(now[0] == shoulder[0] && now[2] == shoulder[2] &&
                     elbowNow[0] == elbow[0] && elbowNow[2] == elbow[2]));
    CHECK_TRUE(SS.undo.cnt == undos + 1);
    // Esc, then undone.
    SS.bridge.Answer("2 key esc");
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    SS.bridge.Answer("3 undo");
    CHECK_TRUE(SK.request.n == requests);
    CHECK_TRUE(EXACT(PoseValues(arm.shoulderAngle)[1] == shoulder[1]));
}

// Refused, not begun, nor anything it begins with done: what's selected kept.
TEST_CASE(the_push_brush_not_begun_if_refused) {
    CHECK_LOAD("../../group/poses/workplane.slvs");
    InEnglish();
    Windows windows;
    Arm arm = ThreePoses();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.shoulderAngle);
    std::string answer = SS.bridge.Answer("1 mouse brush 1 0 0 0 " +
                                          At(Vector::From(1e9, 0, 0)));
    CHECK_TRUE(Has(answer, "can't be shown in the window"));
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    CHECK_TRUE(SS.GW.selection.n == 1);
}

TEST_CASE(the_push_brush_only_in_pose_mode) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    Vector a = PointAt(0x50000);
    CHECK_TRUE(Has(SS.bridge.Answer("1 mouse brush 2 " + At(a) + " " +
                                    At(a.Plus(Vector::From(5, 0, 0)))),
                   "the push brush pushes the moves between poses"));
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    CHECK_TRUE(PointAt(0x50000).Equals(a));
    CHECK_TRUE(Has(SS.bridge.Answer("2 mouse brush 0 " + At(a)), "mouse move|click"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 mouse brush 2 " + At(a) + " ctrl"), "mouse move|click"));
}

// Over the label of a dimension that's selected, in pose mode, the wheel
// steps it, as its spinners do, once whatever the clicks; the view as it was.
TEST_CASE(the_wheel_steps_a_dimension_selected) {
    CHECK_LOAD("../../group/poses/workplane.slvs");
    InEnglish();
    Windows windows;
    Arm arm = ThreePoses();
    SS.GW.scale = 20;
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(arm.shoulderAngle);
    Vector label = SK.GetConstraint(arm.shoulderAngle)->GetLabelPos(SS.GW.GetCamera());
    double value = SK.GetConstraint(arm.shoulderAngle)->valA, scale = SS.GW.scale;
    std::string answer = SS.bridge.Answer("1 mouse wheel " + At(label) + " 3");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(SK.GetConstraint(arm.shoulderAngle)->valA != value);
    CHECK_TRUE(Near(SS.GW.scale, scale));
    double once = SK.GetConstraint(arm.shoulderAngle)->valA - value;
    SS.bridge.Answer("2 mouse wheel " + At(label) + " 1");
    CHECK_EQ_EPS(SK.GetConstraint(arm.shoulderAngle)->valA - value, 2 * once);
}

// Waiting to push, as Push Brush left it, but with a pose being edited since,
// so that there are no moves to push: refused, as it is if it isn't waiting,
// not stroked to do nothing.
TEST_CASE(the_push_brush_waiting_refused_with_no_moves) {
    CHECK_LOAD("../../group/poses/workplane.slvs");
    InEnglish();
    Windows windows;
    ThreePoses();
    SS.GW.scale = 20;
    Vector on = TipAt(0.5).Plus(Vector::From(0.3, 0, 0)), clear = on.Plus(Vector::From(6, 0, 0));
    SS.bridge.Answer("1 command push-brush");
    SS.EditPose(SS.GW.activeGroup, 1);
    CHECK_FALSE(SK.GetGroup(SS.GW.activeGroup)->PosesMove());
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::COMMAND &&
               SS.GW.pending.command == Command::PUSH_BRUSH);
    int undos = SS.undo.cnt;
    CHECK_TRUE(Has(SS.bridge.Answer("2 mouse brush 0.6 " + At(clear) + " " + At(on)),
                   "the push brush pushes the moves between poses"));
    CHECK_TRUE(SS.undo.cnt == undos);
    SS.StopPoseEdit(SS.GW.activeGroup);
}

// No bigger than a sketch could be, which pressed would fail an assertion as
// the obstacle it makes is let go of again, nor so small it's nothing; nor
// sized past that by the wheel. Refused, nothing begun, nor its size changed.
TEST_CASE(the_push_brush_of_a_size_a_sketch_could_have) {
    CHECK_LOAD("../../group/poses/workplane.slvs");
    InEnglish();
    Windows windows;
    ThreePoses();
    SS.GW.scale = 20;
    Vector on = TipAt(0.5).Plus(Vector::From(0.3, 0, 0)), clear = on.Plus(Vector::From(6, 0, 0));
    int requests = SK.request.n, undos = SS.undo.cnt;
    for(const char *radius : { "1e12", "1e10", "1e-9" }) {
        std::string answer = SS.bridge.Answer(std::string("1 mouse brush ") + radius + " " +
                                              At(clear) + " " + At(on));
        CHECK_TRUE(Has(answer, "the push brush's radius is"));
        CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    }
    CHECK_TRUE(SK.request.n == requests && SS.undo.cnt == undos);
    // Waiting to push, the wheel sizes it, so far.
    SS.bridge.Answer("2 command push-brush");
    SS.GW.pushBrush.radius = 1;
    CHECK_TRUE(Has(SS.bridge.Answer("3 mouse wheel " + At(clear) + " 100"), "\"ok\": true"));
    double radius = SS.GW.pushBrush.radius;
    CHECK_TRUE(radius > 1e7);
    CHECK_TRUE(Has(SS.bridge.Answer("4 mouse wheel " + At(clear) + " 100"),
                   "the push brush's radius is"));
    CHECK_TRUE(EXACT(SS.GW.pushBrush.radius == radius));
    // But zoomed, with ctrl, as ever.
    CHECK_TRUE(Has(SS.bridge.Answer("5 mouse wheel " + At(clear) + " 100 ctrl"), "\"ok\": true"));
    CHECK_TRUE(EXACT(SS.GW.pushBrush.radius == radius));
}

// A value being typed, as a dimension's, kept, whatever's refused before
// the press would close it, as Esc would: a stroke that can't be shown, a
// box too small to be one. So a refused gesture changes nothing, as a
// sandbox has it.
TEST_CASE(a_value_being_typed_kept_if_refused) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    Vector label = SK.GetConstraint(hConstraint{ 1 })->GetLabelPos(SS.GW.GetCamera());
    CHECK_TRUE(Has(SS.bridge.Answer("1 mouse double-click " + At(label)), "\"editing\": \"c:1\""));
    Vector a = PointAt(0x40000), from = a.Plus(Vector::From(-4, -4, 0));
    CHECK_TRUE(Has(SS.bridge.Answer("2 mouse path " + At(a) + " " + At(Vector::From(1e9, 0, 0))),
                   "can't be shown"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 state"), "\"editing\": \"c:1\""));
    CHECK_TRUE(Has(SS.bridge.Answer("4 mouse select-box " + At(from) + " " +
                                    At(from.Plus(Vector::From(0.01, 0, 0)))),
                   "more than 10 pixels"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 state"), "\"editing\": \"c:1\""));
    // And closed, as the gesture's begun.
    CHECK_TRUE(Has(SS.bridge.Answer("6 mouse click " + At(from)), "\"editing\": null"));
}
