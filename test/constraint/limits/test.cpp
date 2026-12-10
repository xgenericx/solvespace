#include "solvespace.h"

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

static Constraint *Get(hConstraint hc) {
    return SK.GetConstraint(hc);
}

static Vector PointAt(hEntity he) {
    return SK.GetEntity(he)->PointGetNum();
}

static bool Solved() {
    return SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay();
}

static void Regenerate() {
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
}

static void Empty() {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    Regenerate();
}

static void Lock(hEntity point) {
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, point,
                          Entity::NO_ENTITY, Entity::NO_ENTITY);
}

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

namespace {
// A link of length 8 turning about the origin, from a fixed stub of a base
// along x: its joint angle, which only measures, and its tip, to drag.
struct Pivot {
    hConstraint angle, length;
    hEntity     tip, base, link;
};
}

static Pivot MakePivot(double degrees, bool joint) {
    Empty();
    Pivot p;
    hRequest base = AddLine(Vector::From(-6, 0, 0), Vector::From(0, 0, 0));
    for(int i : { 1, 2 }) Lock(base.entity(i));
    double a = degrees * PI / 180;
    hRequest link = AddLine(Vector::From(0, 0, 0), Vector::From(8*cos(a), 8*sin(a), 0));
    Constraint::ConstrainCoincident(base.entity(2), link.entity(1));
    p.length = Constraint::Constrain(Constraint::Type::PT_PT_DISTANCE,
                                     link.entity(1), link.entity(2), Entity::NO_ENTITY);
    Get(p.length)->valA = 8;
    p.angle = Constraint::Constrain(Constraint::Type::ANGLE, Entity::NO_ENTITY,
                                    Entity::NO_ENTITY, base.entity(0), link.entity(0));
    Get(p.angle)->ModifyToSatisfy();
    Regenerate();
    if(joint) {
        SS.GW.ClearSelection();
        SS.GW.MakeSelected(p.angle);
        Constraint::MenuConstrain(Command::JOINT_ANGLE);
        SS.GW.ClearSelection();
    }
    Get(p.angle)->reference = true;
    Regenerate();
    p.tip = link.entity(2);
    p.base = base.entity(0);
    p.link = link.entity(0);
    return p;
}

// Dragged there, as with the mouse, a little at a time.
static void DragTo(hEntity point, Vector target) {
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    SS.GW.pending.point = point;
    Vector from = PointAt(point);
    for(int i = 1; i <= 20; i++) {
        SK.GetEntity(point)->PointForceTo(from.Plus(target.Minus(from).ScaledBy(i / 20.0)));
        Regenerate();
    }
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    SS.GW.pending.point = {};
    Regenerate();
}

static Vector OnCircle(double radius, double degrees) {
    double a = degrees * PI / 180;
    return Vector::From(radius * cos(a), radius * sin(a), 0);
}

static bool Near(Vector a, Vector b, double tol = 1e-4) {
    return a.Minus(b).Magnitude() < tol;
}

// A joint angle that only measures stops at its most, as the link is
// dragged round past it; the tip slides round to it; and dragged back, it's
// free again.
TEST_CASE(drag_stops_a_joint_angle) {
    CHECK_LOAD("workplane.slvs");
    Pivot p = MakePivot(60, /*joint=*/true);
    CHECK_TRUE(SS.SetConstraintLimit(p.angle, Constraint::LIMIT_MAX, "90"));
    CHECK_TRUE(SS.SetConstraintLimit(p.angle, Constraint::LIMIT_MIN, "-45"));
    DragTo(p.tip, OnCircle(12, 130));
    CHECK_TRUE(Solved());
    CHECK_TRUE(fabs(Get(p.angle)->valA - 90) < 1e-6);
    CHECK_TRUE(Near(PointAt(p.tip), OnCircle(8, 90)));
    DragTo(p.tip, OnCircle(8, 30));
    CHECK_TRUE(Solved());
    CHECK_TRUE(fabs(Get(p.angle)->valA - 30) < 1e-4);
    CHECK_TRUE(Get(p.angle)->limitHeld == 0);
    // And at its least, the other way, with its sign.
    DragTo(p.tip, OnCircle(8, -80));
    CHECK_TRUE(fabs(Get(p.angle)->valA + 45) < 1e-6);
}

// A plain angle, which is how much, not which way.
TEST_CASE(drag_stops_a_plain_angle) {
    CHECK_LOAD("workplane.slvs");
    Pivot p = MakePivot(60, /*joint=*/false);
    CHECK_TRUE(SS.SetConstraintLimit(p.angle, Constraint::LIMIT_MAX, "100"));
    DragTo(p.tip, OnCircle(8, 150));
    CHECK_TRUE(Solved());
    CHECK_TRUE(fabs(fabs(Get(p.angle)->valA) - 100) < 1e-4);
}

// A length that only measures: its end, dragged far off, stops at the most,
// on the way toward where it's dragged.
TEST_CASE(drag_stops_a_length) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hRequest datum = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(datum.entity(0))->PointForceTo(Vector::From(0, 0, 0));
    Lock(datum.entity(0));
    hRequest free = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(free.entity(0))->PointForceTo(Vector::From(3, 0, 0));
    hConstraint reach = Constraint::Constrain(Constraint::Type::PT_PT_DISTANCE,
                                              datum.entity(0), free.entity(0),
                                              Entity::NO_ENTITY);
    Get(reach)->reference = true;
    Regenerate();
    // A length can't be less than nothing.
    CHECK_FALSE(SS.SetConstraintLimit(reach, Constraint::LIMIT_MIN, "-1"));
    CHECK_TRUE(SS.SetConstraintLimit(reach, Constraint::LIMIT_MAX, "5"));
    DragTo(free.entity(0), Vector::From(20, 20, 0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(fabs(Get(reach)->valA - 5) < 1e-6);
    Vector at = PointAt(free.entity(0));
    CHECK_TRUE(fabs(at.Magnitude() - 5) < 1e-6);
    // Toward where it was dragged, about.
    CHECK_TRUE(at.x > 0 && at.y > 0);
}

// A distance with a sign, from a point to a line in the workplane, stops at
// its least, which is less than nothing, on the far side.
TEST_CASE(drag_stops_a_signed_distance) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hRequest line = AddLine(Vector::From(-10, 0, 0), Vector::From(10, 0, 0));
    for(int i : { 1, 2 }) Lock(line.entity(i));
    hRequest pt = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(pt.entity(0))->PointForceTo(Vector::From(0, 1, 0));
    hConstraint off = Constraint::Constrain(Constraint::Type::PT_LINE_DISTANCE,
                                            pt.entity(0), Entity::NO_ENTITY, line.entity(0));
    Get(off)->reference = true;
    Regenerate();
    // Which side is less than nothing is the line's to say; the point starts
    // a unit from it, on the side whose sign is that of side.
    double side = (Get(off)->valA > 0) ? 1 : -1;
    CHECK_TRUE(SS.SetConstraintLimit(off, Constraint::LIMIT_MIN, "-2"));
    CHECK_TRUE(SS.SetConstraintLimit(off, Constraint::LIMIT_MAX, "3"));
    // Dragged far the way that makes it less, it stops at -2.
    DragTo(pt.entity(0), Vector::From(0, -10 * side, 0));
    CHECK_TRUE(Solved());
    CHECK_TRUE(fabs(Get(off)->valA + 2) < 1e-6);
    CHECK_TRUE(fabs(PointAt(pt.entity(0)).y + 2 * side) < 1e-6);
    // And dragged far the first way, it stops at 3.
    DragTo(pt.entity(0), Vector::From(0, 10 * side, 0));
    CHECK_TRUE(fabs(Get(off)->valA - 3) < 1e-6);
}

// What's typed outside its limits is refused, and the spinners don't go past.
TEST_CASE(typed_values_refused) {
    CHECK_LOAD("workplane.slvs");
    Pivot p = MakePivot(60, /*joint=*/true);
    CHECK_TRUE(SS.SetConstraintLimit(p.length, Constraint::LIMIT_MIN, "5"));
    CHECK_TRUE(SS.SetConstraintLimit(p.length, Constraint::LIMIT_MAX, "15"));
    CHECK_FALSE(Get(p.length)->ApplyEditedValue("20"));
    CHECK_TRUE(fabs(Get(p.length)->valA - 8) < 1e-9);
    CHECK_FALSE(Get(p.length)->ApplyEditedValue("4"));
    CHECK_TRUE(Get(p.length)->ApplyEditedValue("15"));
    Regenerate();
    CHECK_TRUE(fabs(Get(p.length)->valA - 15) < 1e-9);
    SS.nudgeLength = 1;
    CHECK_FALSE(Get(p.length)->Nudge(1));
    CHECK_TRUE(fabs(Get(p.length)->valA - 15) < 1e-9);
    CHECK_TRUE(Get(p.length)->Nudge(-1));
}

// Limits that can't be: the least more than the most, or what it is now
// outside them, which would make it jump.
TEST_CASE(limits_that_cannot_be) {
    CHECK_LOAD("workplane.slvs");
    Pivot p = MakePivot(60, /*joint=*/true);
    CHECK_TRUE(SS.SetConstraintLimit(p.angle, Constraint::LIMIT_MAX, "90"));
    CHECK_FALSE(SS.SetConstraintLimit(p.angle, Constraint::LIMIT_MIN, "100"));
    CHECK_FALSE(SS.SetConstraintLimit(p.angle, Constraint::LIMIT_MIN, "70"));
    CHECK_FALSE(SS.SetConstraintLimit(p.angle, Constraint::LIMIT_MAX, "50"));
    CHECK_FALSE(SS.SetConstraintLimit(p.angle, Constraint::LIMIT_MAX, "nonsense+"));
    CHECK_TRUE(Get(p.angle)->limits == Constraint::LIMIT_MAX);
    CHECK_EQ_STR(Get(p.angle)->LimitsString(), "at most 90°");
    // Cleared, and undone.
    CHECK_TRUE(SS.SetConstraintLimit(p.angle, Constraint::LIMIT_MAX, ""));
    CHECK_TRUE(Get(p.angle)->limits == 0);
    SS.UndoUndo();
    CHECK_TRUE(Get(p.angle)->limits == Constraint::LIMIT_MAX);
}

// What can't be held within its limits, since the rest sets what it measures,
// is shown past them: > or < after its value, in the sketch, and in red; what's
// exported is just the value.
TEST_CASE(past_limits_shown) {
    CHECK_LOAD("workplane.slvs");
    Empty();
    hRequest a = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(a.entity(0))->PointForceTo(Vector::From(0, 0, 0));
    Lock(a.entity(0));
    hRequest b = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(b.entity(0))->PointForceTo(Vector::From(10, 0, 0));
    hConstraint length = Constraint::Constrain(Constraint::Type::PT_PT_DISTANCE,
                                               a.entity(0), b.entity(0), Entity::NO_ENTITY);
    Get(length)->valA = 10;
    hConstraint measure = Constraint::Constrain(Constraint::Type::PT_PT_DISTANCE,
                                                a.entity(0), b.entity(0), Entity::NO_ENTITY);
    Get(measure)->reference = true;
    Regenerate();
    CHECK_TRUE(SS.SetConstraintLimit(measure, Constraint::LIMIT_MIN, "8"));
    CHECK_TRUE(SS.SetConstraintLimit(measure, Constraint::LIMIT_MAX, "15"));
    CHECK_TRUE(Get(measure)->PastLimits() == 0);
    CHECK_TRUE(Get(measure)->ShownLabel().find('<') == std::string::npos);

    CHECK_TRUE(Get(length)->ApplyEditedValue("6"));
    Regenerate();
    CHECK_TRUE(Solved());
    CHECK_TRUE(fabs(Get(measure)->valA - 6) < 1e-6);
    CHECK_TRUE(Get(measure)->PastLimits() == -1);
    CHECK_TRUE(Get(measure)->ShownLabel().find(" < REF") != std::string::npos);
    CHECK_TRUE(Get(measure)->Label().find('<') == std::string::npos);

    CHECK_TRUE(Get(length)->ApplyEditedValue("20"));
    Regenerate();
    CHECK_TRUE(Get(measure)->PastLimits() == 1);
    CHECK_TRUE(Get(measure)->ShownLabel().find(" > REF") != std::string::npos);
}

TEST_CASE(limits_saved) {
    CHECK_LOAD("workplane.slvs");
    Pivot p = MakePivot(60, /*joint=*/true);
    Platform::Path file = helper->GetAssetPath(__FILE__, "limited.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(file));
    std::string text;
    CHECK_TRUE(ReadFile(file, &text));
    CHECK_TRUE(text.find("Constraint.limit") == std::string::npos);

    CHECK_TRUE(SS.SetConstraintLimit(p.angle, Constraint::LIMIT_MIN, "-30"));
    CHECK_TRUE(SS.SetConstraintLimit(p.angle, Constraint::LIMIT_MAX, "120"));
    CHECK_TRUE(SS.SaveToFile(file));
    CHECK_TRUE(SS.LoadFromFile(file));
    SS.AfterNewFile();
    CHECK_TRUE(Get(p.angle)->limits == (Constraint::LIMIT_MIN | Constraint::LIMIT_MAX));
    CHECK_TRUE(Get(p.angle)->limitMin == -30 && Get(p.angle)->limitMax == 120);
    remove(file.raw.c_str());
}

// In the moves between poses, what goes past its limits is only shown: in
// the moves' walk, the path previewed, and the motion window; the moves are
// as they were taught.
TEST_CASE(moves_past_limits_flagged) {
    CHECK_LOAD("workplane.slvs");
    Pivot p = MakePivot(30, /*joint=*/true);
    // The joint driving, from 30 to 150 degrees; and how far the tip is
    // from a point off to the side, which only measures.
    Get(p.angle)->reference = false;
    hRequest datum = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(datum.entity(0))->PointForceTo(Vector::From(10, 0, 0));
    Lock(datum.entity(0));
    hConstraint gap = Constraint::Constrain(Constraint::Type::PT_PT_DISTANCE,
                                            datum.entity(0), p.tip, Entity::NO_ENTITY);
    Get(gap)->reference = true;
    Regenerate();
    hGroup hg = SS.GW.activeGroup;
    SS.TeachPose(hg, 0);
    Get(p.angle)->ApplyEditedValue("150");
    Regenerate();
    SS.TeachPose(hg, 1);
    CHECK_TRUE(SS.SetConstraintAlias(gap, "GAP"));
    // At 30 degrees the gap is about 5.4; at 150, about 17.3.
    CHECK_TRUE(SS.SetConstraintLimit(gap, Constraint::LIMIT_MAX, "17.5"));
    SS.SetPoseMode(hg, true);
    SS.MovePoseTo(hg, 0);
    Regenerate();
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(p.tip);
    SS.TogglePosePreview(hg);
    SS.GW.ClearSelection();
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(SS.poseWalk.pastLimits.size() == 1 && SS.poseWalk.pastLimits[0].empty());

    CHECK_TRUE(SS.SetConstraintLimit(gap, Constraint::LIMIT_MAX, "12"));
    CHECK_TRUE(SS.PoseTimingReady(hg));
    CHECK_TRUE(SS.poseWalk.pastLimits[0].size() == 1 && SS.poseWalk.pastLimits[0][0] == gap);
    bool flagged = false;
    for(int f : SS.posePreview.flags) {
        if(f == SolveSpaceUI::POSE_SAMPLE_PAST_LIMIT) flagged = true;
    }
    CHECK_TRUE(flagged);
    // Not held there as the moves are made.
    SS.MovePoseTo(hg, 1);
    CHECK_TRUE(Solved());
    CHECK_TRUE(fabs(Get(p.angle)->valA - 150) < 1e-6);
    CHECK_FALSE(Get(gap)->LimitsAllow(Get(gap)->valA));
    CHECK_TRUE(Get(gap)->ShownLabel().find("GAP ") == 0);
    CHECK_TRUE(Get(gap)->ShownLabel().find(" > REF") != std::string::npos);

    // In English, on the timing tab, whatever the tests before left them at.
    SetLocale("en_US");
    SS.MW.tab = MotionWindow::TAB_TIMING;
    SS.MW.canvas = std::make_shared<CairoPixmapRenderer>();
    SS.MW.Show();
    bool said = false;
    for(int r = 0; r < SS.MW.rows; r++) {
        std::string s;
        for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
            uint32_t ch = SS.MW.text[r][c];
            s += (ch < 0x80) ? (char)ch : '?';
        }
        if(s.find("past the limits of GAP") != std::string::npos) said = true;
    }
    SS.MW.canvas = nullptr;
    CHECK_TRUE(said);
}
