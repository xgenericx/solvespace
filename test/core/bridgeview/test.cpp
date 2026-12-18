#include "solvespace.h"
#include "bridge.h"

#include "harness.h"
#include "../bridge/bridgetest.h"

// The bridge: the view, the window's size, and the Property Browser's and the
// motion window's plots, tips, icons and colours. two_points.slvs is two
// points 10 mm apart, e:40000 and e:50000, in a workplane; blend_demo.slvs an
// arm with four poses, its moves timed, in pose mode.

static bool Near(Vector a, Vector b) {
    return a.Minus(b).Magnitude() < 1e-9;
}

TEST_CASE(the_view_seen_and_set) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    std::string answer = SS.bridge.Answer("1 view");
    CHECK_TRUE(Has(answer, "\"width\": 800, \"height\": 600"));
    CHECK_TRUE(Has(answer, "\"perspective\": false"));
    // Set as given, and the two directions made square to each other, and
    // unit.
    answer = SS.bridge.Answer("2 view set projRight 2 0 0 projUp 1 3 0 offset 1 2 3 scale 4");
    CHECK_TRUE(Has(answer, "\"projRight\": [1, 0, 0], \"projUp\": [0, 1, 0], "
                           "\"offset\": [1, 2, 3], \"scale\": 4"));
    CHECK_TRUE(Near(SS.GW.projUp, Vector::From(0, 1, 0)));
    CHECK_EQ_EPS(SS.GW.scale, 4);
    // Seen again, as it was set.
    std::string seen = SS.bridge.Answer("3 view");
    CHECK_TRUE(Has(seen, "\"offset\": [1, 2, 3], \"scale\": 4"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 view set projRight 1 0 0 projUp 2 0 0"),
                   "two different directions"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 view set scale -1"), "view set"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 view sideways"), "view set"));
    // Not undone, as a change of the view isn't.
    CHECK_TRUE(SS.undo.cnt == 0);
}

TEST_CASE(the_view_turned_zoomed_and_moved) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.bridge.Answer("1 view set projRight 1 0 0 projUp 0 1 0 offset 0 0 0 scale 2");
    // Zoomed in, twice as close, about the middle.
    SS.bridge.Answer("2 view zoom 2");
    CHECK_EQ_EPS(SS.GW.scale, 4);
    CHECK_TRUE(Near(SS.GW.offset, Vector::From(0, 0, 0)));
    // A point in the middle.
    SS.bridge.Answer("3 view center 5 -5 0");
    CHECK_TRUE(Near(SS.GW.offset, Vector::From(-5, 5, 0)));
    Point2d at = SS.GW.ProjectPoint(Vector::From(5, -5, 0));
    CHECK_EQ_EPS(at.x, 0);
    CHECK_EQ_EPS(at.y, 0);
    // Turned a quarter about up, then about right.
    SS.bridge.Answer("4 view rotate 90 0");
    CHECK_TRUE(Near(SS.GW.projRight, Vector::From(0, 0, -1)));
    CHECK_TRUE(Near(SS.GW.projUp, Vector::From(0, 1, 0)));
    SS.bridge.Answer("5 view rotate 0 90");
    CHECK_TRUE(Near(SS.GW.projUp, Vector::From(1, 0, 0)));
    CHECK_TRUE(Has(SS.bridge.Answer("6 view rotate 90"), "view rotate"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 view zoom 0"), "view zoom"));
    // And the sketch as it was.
    CHECK_EQ_EPS(Apart(), 10);
}

TEST_CASE(a_line_drawn_as_the_view_changes) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    // Begun, then the view zoomed and moved before it's finished: its end
    // is still where it was given.
    SS.bridge.Answer("1 command line-segment");
    SS.bridge.Answer("2 mouse click 0 -10 0");
    SS.bridge.Answer("3 view zoom 1.5");
    SS.bridge.Answer("4 view center 30 -20 0");
    SS.bridge.Answer("5 mouse click 20 -16 0");
    SS.bridge.Answer("6 key esc");
    hRequest line = {};
    for(Request &r : SK.request) {
        if(r.type == Request::Type::LINE_SEGMENT) line = r.h;
    }
    CHECK_TRUE(line.v != 0);
    CHECK_TRUE(Near(PointAt(line.entity(1).v), Vector::From(0, -10, 0)));
    CHECK_TRUE(Near(PointAt(line.entity(2).v), Vector::From(20, -16, 0)));
    // And another, drawn in the view as it is now.
    SS.bridge.Answer("7 view zoom 0.5");
    hRequest next = DrawLine("-20 10 0", "-5 14 0");
    CHECK_TRUE(Near(PointAt(next.entity(2).v), Vector::From(-5, 14, 0)));
}

TEST_CASE(the_view_along_an_axis_and_fitted) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.bridge.Answer("1 view set projRight 0 1 0 projUp 0 0 1 offset 100 100 0 scale 3");
    // From the front, the sketch's middle in the middle, and the scale kept.
    std::string answer = SS.bridge.Answer("2 view front");
    CHECK_TRUE(Has(answer, "\"projRight\": [1, 0, 0], \"projUp\": [0, 1, 0]"));
    CHECK_EQ_EPS(SS.GW.scale, 3);
    Vector middle = SS.GW.offset;
    CHECK_TRUE(middle.Minus(Vector::From(100, 100, 0)).Magnitude() > 10);
    SS.bridge.Answer("3 view top");
    CHECK_TRUE(Near(SS.GW.projUp, Vector::From(0, 0, -1)));
    SS.bridge.Answer("4 view iso");
    CHECK_TRUE(Near(SS.GW.projRight, Vector::From(1, 0, -1).WithMagnitude(1)));
    CHECK_TRUE(Near(SS.GW.projUp, Vector::From(-1, 2, -1).WithMagnitude(1)));
    // Fitted, as Zoom to Fit would: the same in the middle, and the two
    // points far across the window.
    SS.bridge.Answer("5 view front");
    SS.bridge.Answer("6 view fit");
    CHECK_TRUE(Near(SS.GW.offset, middle));
    Point2d a = SS.GW.ProjectPoint(PointAt(0x40000)), b = SS.GW.ProjectPoint(PointAt(0x50000));
    CHECK_TRUE(std::max(fabs(a.x - b.x) / 800, fabs(a.y - b.y) / 600) > 0.5);
}

TEST_CASE(the_window_resized_headless) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    // Only for a SolveSpace with no window, which this one isn't.
    CHECK_TRUE(Has(SS.bridge.Answer("1 resize 640x480"), "only for a SolveSpace with no window"));
    SS.bridge.headless = true;
    CHECK_TRUE(Has(SS.bridge.Answer("2 resize 640x480"), "no window that isn't there"));
    int width = 0, height = 0;
    ForTool::resizeWindow = [&](int w, int h) {
        width  = w;
        height = h;
    };
    CHECK_TRUE(Has(SS.bridge.Answer("3 resize 640x480"), "\"ok\": true"));
    CHECK_TRUE(width == 640 && height == 480);
    CHECK_TRUE(Has(SS.bridge.Answer("4 resize 640"), "resize <width>x<height>"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 resize 0x10"), "resize <width>x<height>"));
    ForTool::resizeWindow = nullptr;
    SS.bridge.headless = false;
}

TEST_CASE(the_icons_seen_and_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    std::string answer = SS.bridge.Answer("1 icons");
    CHECK_TRUE(Has(answer, "{\"name\": \"workplanes\", \"on\": "));
    CHECK_TRUE(Has(answer, "{\"name\": \"constraints\", \"on\": true, \"state\": \"all\""));
    CHECK_TRUE(Has(answer, "\"name\": \"occluded-lines\""));
    bool was = SS.GW.showPoints;
    answer = SS.bridge.Answer("2 click-icon points");
    CHECK_TRUE(SS.GW.showPoints == !was);
    CHECK_TRUE(Has(answer, "\"clicked\": \"points\""));
    CHECK_TRUE(Has(answer, std::string("{\"name\": \"points\", \"on\": ") +
                           (was ? "false" : "true")));
    SS.bridge.Answer("3 click-icon points");
    CHECK_TRUE(SS.GW.showPoints == was);
    // Three ways, in turn.
    SS.bridge.Answer("4 click-icon constraints");
    CHECK_TRUE(SS.GW.showConstraints == GraphicsWindow::ShowConstraintMode::SCM_SHOW_DIM);
    answer = SS.bridge.Answer("5 click-icon constraints");
    CHECK_TRUE(Has(answer, "{\"name\": \"constraints\", \"on\": false, \"state\": \"none\""));
    SS.bridge.Answer("6 click-icon constraints");
    CHECK_TRUE(SS.GW.showConstraints == GraphicsWindow::ShowConstraintMode::SCM_SHOW_ALL);
    CHECK_TRUE(Has(SS.bridge.Answer("7 click-icon sideways"), "one of: workplanes"));
}

TEST_CASE(a_colour_typed_into_its_box) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.bridge.Answer("1 click property \"line styles\"");
    std::string answer = SS.bridge.Answer("2 click property s001-#def-active-grp");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    hStyle hs = { Style::ACTIVE_GRP };
    Style::Get(hs)->color = RGBi(10, 20, 30);
    answer = SS.bridge.Answer("3 click property [change]");
    CHECK_TRUE(Has(answer, "\"colour\": \"#0a141e\""));
    answer = SS.bridge.Answer("4 type property #ff8001");
    CHECK_TRUE(Has(answer, "\"edit\": null"));
    RgbaColor c = Style::Get(hs)->color;
    CHECK_TRUE(c.red == 255 && c.green == 128 && c.blue == 1);
    // As three numbers, given apart or together.
    SS.bridge.Answer("5 click property [change]");
    SS.bridge.Answer("6 type property 1 2 3");
    c = Style::Get(hs)->color;
    CHECK_TRUE(c.red == 1 && c.green == 2 && c.blue == 3);
    SS.bridge.Answer("7 click property [change]");
    SS.bridge.Answer("8 type property \"254 253 252\"");
    c = Style::Get(hs)->color;
    CHECK_TRUE(c.red == 254 && c.green == 253 && c.blue == 252);
    // And as the box takes it, from 0 to 1.
    SS.bridge.Answer("9 click property [change]");
    SS.bridge.Answer("10 type property \"0, 1, 0\"");
    c = Style::Get(hs)->color;
    CHECK_TRUE(c.red == 0 && c.green == 255 && c.blue == 0);
    SS.bridge.Answer("11 click property [change]");
    CHECK_TRUE(Has(SS.bridge.Answer("12 type property 300 0 0"), "a colour is #rrggbb"));
    CHECK_TRUE(Has(SS.bridge.Answer("13 type property #12345"), "a colour is #rrggbb"));
}

TEST_CASE(a_link_hovered) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.bridge.Answer("1 click property g002-sketch-in-plane");
    std::string answer = SS.bridge.Answer("2 hover property c001-pt-pt-distance");
    CHECK_TRUE(Has(answer, "\"hover\": {\"h\": \"c:1\""));
    CHECK_TRUE(SS.GW.hover.constraint.v == 1);
    CHECK_TRUE(Has(answer, "\"tip\": null"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 hover property nothing-like-this"), "there's no link"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 tips property"), "how far the spinners step lengths"));
}

TEST_CASE(the_motion_scrubbed_and_its_tips) {
    CHECK_LOAD("blend_demo.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    std::string answer = SS.bridge.Answer("1 tips motion");
    CHECK_TRUE(Has(answer, "{\"row\": "));
    CHECK_TRUE(Has(answer, "\"text\": \"timing: moves and plots"));
    // What the colours mean, and the plots, are in tips, not rows.
    CHECK_TRUE(Has(answer, "blue: click to change;  white: worked out"));
    CHECK_TRUE(Has(answer, "click or drag on them to move S to that time"));
    CHECK_TRUE(SS.MW.totalTime > 1);
    double half = floor(SS.MW.totalTime / 2);
    int undo = SS.undo.cnt;
    answer = SS.bridge.Answer(ssprintf("2 scrub %g", half));
    CHECK_TRUE(Has(answer, "\"window\": \"motion\""));
    CHECK_EQ_EPS(SS.MW.nowTime, half);
    CHECK_EQ_EPS(SK.GetGroup(SS.MW.group)->poseS, SS.PoseSAtTime(SS.MW.group, half));
    CHECK_TRUE(Has(answer, ssprintf("at %.3f s", half)));
    CHECK_TRUE(SS.undo.cnt == undo + 1);
    // Past the end, as far as it goes.
    SS.bridge.Answer("3 scrub 1000");
    CHECK_EQ_EPS(SK.GetGroup(SS.MW.group)->poseS, 3);
    CHECK_TRUE(fabs(SS.MW.nowTime - SS.MW.totalTime) < 1e-4);
    CHECK_TRUE(Has(SS.bridge.Answer("4 scrub soon"), "scrub <seconds>"));
    // Over the name of a dimension that drives the moves: it's hovered in
    // the sketch, and what's said there is said.
    answer = SS.bridge.Answer("5 hover motion c007-joint-angle");
    CHECK_TRUE(Has(answer, "\"hover\": {\"h\": \"c:7\""));
    CHECK_TRUE(Has(answer, "\"tip\": \"click to select it in the sketch\""));
    CHECK_TRUE(SS.GW.hover.constraint.v != 0);
    // Not on the other tabs, where there are no plots.
    SS.MW.tab = MotionWindow::TAB_DESIGN;
    SS.MW.Show();
    std::string onDesign = SS.bridge.Answer("6 scrub 1");
    // The tab put back, for the tests after this one.
    SS.MW.tab = MotionWindow::TAB_TIMING;
    CHECK_TRUE(Has(onDesign, "no timing plots"));
}
