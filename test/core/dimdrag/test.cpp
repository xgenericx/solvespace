#include "solvespace.h"

#include "harness.h"

// A dimension's value dragged by the grip beside its label: as stepping it
// is, so that what else is held stays as it is; refused where it can't go,
// said along the foot of the window; taken back by one undo.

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

static hConstraint AddConstraint(Constraint::Type type, hEntity ptA, hEntity ptB, double value) {
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = type;
    c.ptA = ptA;
    c.ptB = ptB;
    c.valA = value;
    return Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
}

namespace {
// A graphics window that shows nothing, 800 by 600, so that the mouse can be
// moved over it, pressed and let go, as it is over the real one.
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
// window's refresh would. With the window, the menus' items that it shows
// ticked, those there aren't stood in for.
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
        SS.GW.gripOf = {};
        SS.GW.hoveredGrip = false;
        SS.GW.wheelOf = {};
        SS.GW.window = nullptr;
        for(Platform::MenuItemRef *item : stoodIn) *item = nullptr;
    }
    std::vector<Platform::MenuItemRef *> stoodIn;
    void Move(Point2d p, bool leftDown) {
        SS.GW.havePainted = true;
        SS.GW.MouseMoved(p.x, p.y, leftDown, false, false, false, false);
        SS.Refresh();
    }
};
}


static double Length(hRequest r) {
    Vector a = SK.GetEntity(r.entity(1))->PointGetNum(), b = SK.GetEntity(r.entity(2))->PointGetNum();
    return b.Minus(a).Magnitude();
}

static std::string StatusLine(const std::string &key) {
    for(const auto &s : SS.status) {
        if(s.key == key) return s.text;
    }
    return "";
}

// Two links end to end, the first fixed at its start, each its length held,
// and the second's turn from the first, which a drag of the first's length
// must leave: the first's length dragged moves the second along.
TEST_CASE(dimension_dragged_by_its_grip) {
    CHECK_LOAD("../../analysis/dxf_import/workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hRequest a = AddLine(Vector::From(0, 0, 0), Vector::From(20, 0, 0)),
             b = AddLine(Vector::From(20, 0, 0), Vector::From(20, 15, 0));
    Constraint::ConstrainCoincident(a.entity(2), b.entity(1));
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, a.entity(1),
                          Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    Constraint::Constrain(Constraint::Type::HORIZONTAL, Entity::NO_ENTITY, Entity::NO_ENTITY,
                          a.entity(0), Entity::NO_ENTITY);
    Constraint::Constrain(Constraint::Type::VERTICAL, Entity::NO_ENTITY, Entity::NO_ENTITY,
                          b.entity(0), Entity::NO_ENTITY);
    hConstraint first = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                      a.entity(1), a.entity(2), 20);
    hConstraint second = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                       b.entity(1), b.entity(2), 15);
    SK.GetConstraint(first)->disp.offset = Vector::From(0, -12, 0);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());
    SS.GW.scale = 5;
    int undoable = SS.undo.cnt;
    MouseOver mouse;

    // Over the label, the grip's there for it; over the grip, that's hovered,
    // and the label's drag isn't taken.
    Point2d label = SS.GW.ProjectPoint(SK.GetConstraint(first)->GetLabelPos(SS.GW.GetCamera()));
    mouse.Move(label.Plus(Point2d::From(10, -4)), false);
    CHECK_TRUE(SS.GW.hover.constraint.v == first.v);
    CHECK_TRUE(SS.GW.gripOf.v == first.v && !SS.GW.hoveredGrip);
    Point2d grip = SS.GW.GripAt(SK.GetConstraint(first));
    mouse.Move(grip, false);
    CHECK_TRUE(SS.GW.gripOf.v == first.v && SS.GW.hoveredGrip);

    // 25 pixels right is 5 mm at 5 pixels to the mm.
    SS.GW.MouseLeftDown(grip.x, grip.y, false, false);
    bool began = false;
    for(int i = 1; i <= 25; i++) {
        mouse.Move(grip.Plus(Point2d::From(i, 0)), true);
        began = began || SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_DIM_VALUE;
    }
    CHECK_TRUE(began);
    Point2d last = grip.Plus(Point2d::From(25, 0));
    SS.GW.MouseLeftUp(last.x, last.y, false, false);
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    CHECK_TRUE(fabs(SK.GetConstraint(first)->valA - 25) < 0.011);
    CHECK_TRUE(fabs(Length(a) - 25) < 0.011);
    // What else was held, still: the other link's length, and its direction.
    CHECK_TRUE(fabs(Length(b) - 15) < 1e-6);
    CHECK_TRUE(fabs(SK.GetConstraint(second)->valA - 15) < 1e-9);
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());
    // One step to undo, however many the drag took.
    CHECK_TRUE(SS.undo.cnt == undoable + 1);
    SS.UndoUndo();
    CHECK_TRUE(fabs(SK.GetConstraint(first)->valA - 20) < 1e-9);
    CHECK_TRUE(fabs(Length(a) - 20) < 1e-6);
    SS.GW.ClearSelection();
}

// Dragged back past zero, it stops there, and says so along the foot, with no
// box over the drag; and the mouse coming back brings it on again, as far as it is from where
// it was taken.
TEST_CASE(dimension_dragged_to_where_it_cant_go) {
    CHECK_LOAD("../../analysis/dxf_import/workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hRequest a = AddLine(Vector::From(0, 0, 0), Vector::From(4, 0, 0));
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, a.entity(1),
                          Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    Constraint::Constrain(Constraint::Type::HORIZONTAL, Entity::NO_ENTITY, Entity::NO_ENTITY,
                          a.entity(0), Entity::NO_ENTITY);
    hConstraint len = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                    a.entity(1), a.entity(2), 4);
    SK.GetConstraint(len)->disp.offset = Vector::From(0, -12, 0);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.scale = 5;
    MouseOver mouse;
    Point2d label = SS.GW.ProjectPoint(SK.GetConstraint(len)->GetLabelPos(SS.GW.GetCamera()));
    mouse.Move(label.Plus(Point2d::From(10, -4)), false);
    Point2d grip = SS.GW.GripAt(SK.GetConstraint(len));
    mouse.Move(grip, false);
    CHECK_TRUE(SS.GW.hoveredGrip);
    SS.GW.MouseLeftDown(grip.x, grip.y, false, false);
    // 100 pixels left is 20 mm back, which would be past zero.
    for(int i = 1; i <= 100; i++) mouse.Move(grip.Plus(Point2d::From(-i, 0)), true);
    CHECK_TRUE(SK.GetConstraint(len)->valA > 0);
    CHECK_TRUE(SK.GetConstraint(len)->valA < 0.5);
    CHECK_TRUE(!StatusLine("dim").empty());
    // Back to the right, it follows the mouse again.
    for(int i = 99; i >= 0; i--) mouse.Move(grip.Plus(Point2d::From(-i, 0)), true);
    SS.GW.MouseLeftUp(grip.x, grip.y, false, false);
    CHECK_TRUE(fabs(SK.GetConstraint(len)->valA - 4) < 0.5);
    SS.GW.ClearSelection();
}

// A triangle's side dragged longer than the other two let it be: it stops at
// the last value that solved, with the group solved, and says why.
TEST_CASE(dimension_dragged_past_what_solves) {
    CHECK_LOAD("../../analysis/dxf_import/workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hRequest a = AddLine(Vector::From(0, 0, 0), Vector::From(4, 0, 0)),
             b = AddLine(Vector::From(4, 0, 0), Vector::From(4, 3, 0)),
             c = AddLine(Vector::From(4, 3, 0), Vector::From(0, 0, 0));
    Constraint::ConstrainCoincident(a.entity(2), b.entity(1));
    Constraint::ConstrainCoincident(b.entity(2), c.entity(1));
    Constraint::ConstrainCoincident(c.entity(2), a.entity(1));
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, a.entity(1),
                          Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    Constraint::Constrain(Constraint::Type::HORIZONTAL, Entity::NO_ENTITY, Entity::NO_ENTITY,
                          a.entity(0), Entity::NO_ENTITY);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, a.entity(1), a.entity(2), 4);
    AddConstraint(Constraint::Type::PT_PT_DISTANCE, b.entity(1), b.entity(2), 3);
    hConstraint side = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                     c.entity(1), c.entity(2), 5);
    SK.GetConstraint(side)->disp.offset = Vector::From(0, 12, 0);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());
    SS.GW.scale = 5;
    MouseOver mouse;
    Point2d label = SS.GW.ProjectPoint(SK.GetConstraint(side)->GetLabelPos(SS.GW.GetCamera()));
    mouse.Move(label.Plus(Point2d::From(10, 4)), false);
    CHECK_TRUE(SS.GW.gripOf.v == side.v);
    Point2d grip = SS.GW.GripAt(SK.GetConstraint(side));
    mouse.Move(grip, false);
    CHECK_TRUE(SS.GW.hoveredGrip);
    int undoable = SS.undo.cnt;
    SS.GW.MouseLeftDown(grip.x, grip.y, false, false);
    // 60 pixels is 12 mm, which would make the side 17, past the 7 of 4 and 3.
    for(int i = 1; i <= 60; i++) mouse.Move(grip.Plus(Point2d::From(i, 0)), true);
    SS.GW.MouseLeftUp(grip.x + 60, grip.y, false, false);
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());
    CHECK_TRUE(SK.GetConstraint(side)->valA > 5);
    CHECK_TRUE(SK.GetConstraint(side)->valA < 7.01);
    CHECK_TRUE(!StatusLine("dim").empty());
    // The whole drag, the failed tries too, one step to undo.
    CHECK_TRUE(SS.undo.cnt == undoable + 1);
    SS.GW.ClearSelection();
}

// The wheel over a selected dimension's label steps it and doesn't zoom, nor
// the rest of a turn of it, once the label's gone from under the mouse.
TEST_CASE(wheel_over_a_label_steps_and_doesnt_zoom) {
    CHECK_LOAD("../../analysis/dxf_import/workplane.slvs");
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    hRequest a = AddLine(Vector::From(0, 0, 0), Vector::From(4, 0, 0));
    Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, a.entity(1),
                          Entity::NO_ENTITY, Entity::NO_ENTITY, Entity::NO_ENTITY);
    Constraint::Constrain(Constraint::Type::HORIZONTAL, Entity::NO_ENTITY, Entity::NO_ENTITY,
                          a.entity(0), Entity::NO_ENTITY);
    hConstraint len = AddConstraint(Constraint::Type::PT_PT_DISTANCE,
                                    a.entity(1), a.entity(2), 4);
    SK.GetConstraint(len)->disp.offset = Vector::From(0, -12, 0);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.scale = 5;
    MouseOver mouse;
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(len);
    Point2d label = SS.GW.ProjectPoint(SK.GetConstraint(len)->GetLabelPos(SS.GW.GetCamera()));
    Point2d over = label.Plus(Point2d::From(10, -4));
    mouse.Move(over, false);
    CHECK_TRUE(SS.GW.hover.constraint.v == len.v);
    double scale = SS.GW.scale;
    Platform::MouseEvent event = {};
    event.type = Platform::MouseEvent::Type::SCROLL_VERT;
    event.x = over.x + 400;
    event.y = 300 - over.y;
    event.scrollDelta = 1;
    for(int i = 0; i < 6; i++) {
        SS.GW.MouseEvent(event);
        // The label gone from under the mouse, as stepping it takes it.
        SS.GW.hover.Clear();
    }
    CHECK_TRUE(SS.GW.scale == scale);
    CHECK_TRUE(fabs(SK.GetConstraint(len)->valA - 10) < 1e-6);
    SS.GW.ClearSelection();
}
