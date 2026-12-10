#include <chrono>

#include "solvespace.h"

#include "harness.h"

using Kind = ImageFitFeature::Kind;
using Found = ImageFitFeatureResult::Found;

static ImageFitFeature Line(double ax, double ay, double bx, double by) {
    ImageFitFeature f = {};
    f.kind = Kind::LINE;
    f.a = Point2d::From(ax, ay);
    f.b = Point2d::From(bx, by);
    return f;
}

static ImageFitFeature Circle(double cx, double cy, double r) {
    ImageFitFeature f = {};
    f.kind = Kind::CIRCLE;
    f.center = Point2d::From(cx, cy);
    f.radius = r;
    return f;
}

static ImageFitFeature Arc(double cx, double cy, double r, double fromDeg, double sweepDeg) {
    ImageFitFeature f = Circle(cx, cy, r);
    f.kind  = Kind::ARC;
    f.from  = fromDeg*PI/180;
    f.sweep = sweepDeg*PI/180;
    return f;
}

static ImageFitFeature Moved(ImageFitFeature f, double dx, double dy) {
    Point2d d = Point2d::From(dx, dy);
    f.a = f.a.Plus(d);
    f.b = f.b.Plus(d);
    f.center = f.center.Plus(d);
    return f;
}

// How far point p, on the workplane, is from the feature drawn as f.
static double DistanceTo(const ImageFitFeature &f, Point2d p) {
    if(f.kind == Kind::LINE) {
        return p.DistanceToLine(f.a, f.b.Minus(f.a), /*asSegment=*/true);
    }
    Point2d d = p.Minus(f.center);
    if(f.kind == Kind::ARC) {
        double th = atan2(d.y, d.x) - f.from;
        while(th < 0) th += 2*PI;
        while(th >= 2*PI) th -= 2*PI;
        if(th > f.sweep) {
            Point2d e0 = f.center.Plus(Point2d::FromPolar(f.radius, f.from)),
                    e1 = f.center.Plus(Point2d::FromPolar(f.radius, f.from + f.sweep));
            return std::min(p.DistanceTo(e0), p.DistanceTo(e1));
        }
    }
    return fabs(d.Magnitude() - f.radius);
}

// A drawing: what is drawn on it, where it's placed, and how it's drawn.
struct Drawing {
    int         width = 800, height = 600;
    ImagePlace  place;
    double      stroke = 1.5;       // pixels wide
    bool        lightOnDark = false;
    double      noise = 0.03;
};

// Draws the features into an image, anti-aliased, each as a stroke so many
// pixels wide, with a little noise over everything.
static std::shared_ptr<Pixmap> Draw(const Drawing &dr, const std::vector<ImageFitFeature> &drawn) {
    std::vector<float> ink((size_t)dr.width*dr.height, 0.0f);
    double s = dr.place.Scale(), halfWidth = dr.stroke/2;
    for(const ImageFitFeature &f : drawn) {
        // Only the pixels near the feature.
        double x0 = 1e30, y0 = 1e30, x1 = -1e30, y1 = -1e30;
        auto grow = [&](Point2d p) {
            Point2d px = dr.place.PixelOf(p);
            x0 = std::min(x0, px.x); x1 = std::max(x1, px.x);
            y0 = std::min(y0, px.y); y1 = std::max(y1, px.y);
        };
        if(f.kind == Kind::LINE) {
            grow(f.a);
            grow(f.b);
        } else {
            grow(f.center.Plus(Point2d::From(-f.radius, -f.radius)));
            grow(f.center.Plus(Point2d::From( f.radius,  f.radius)));
            grow(f.center.Plus(Point2d::From(-f.radius,  f.radius)));
            grow(f.center.Plus(Point2d::From( f.radius, -f.radius)));
        }
        int i0 = std::max(0, (int)floor(x0 - dr.stroke - 2)), i1 = std::min(dr.width - 1, (int)ceil(x1 + dr.stroke + 2));
        int j0 = std::max(0, (int)floor(y0 - dr.stroke - 2)), j1 = std::min(dr.height - 1, (int)ceil(y1 + dr.stroke + 2));
        for(int j = j0; j <= j1; j++) {
            for(int i = i0; i <= i1; i++) {
                double d = DistanceTo(f, dr.place.At(Point2d::From(i + 0.5, j + 0.5)))/s;
                float cover = (float)std::max(0.0, std::min(1.0, halfWidth + 0.5 - d));
                float &k = ink[(size_t)j*dr.width + i];
                k = std::max(k, cover);
            }
        }
    }

    std::shared_ptr<Pixmap> pm = Pixmap::Create(Pixmap::Format::RGB, dr.width, dr.height);
    uint32_t seed = 12345;
    for(int j = 0; j < dr.height; j++) {
        for(int i = 0; i < dr.width; i++) {
            seed = seed*1664525u + 1013904223u;
            double n = dr.noise*(((seed >> 8) & 0xffff)/65535.0 - 0.5)*2;
            double g = 0.95 - 0.85*ink[(size_t)j*dr.width + i] + n;
            if(dr.lightOnDark) g = 1 - g;
            uint8_t v = (uint8_t)std::max(0.0, std::min(255.0, g*255 + 0.5));
            uint8_t *p = &pm->data[(size_t)j*pm->stride + 3*i];
            p[0] = p[1] = p[2] = v;
        }
    }
    return pm;
}

static ImagePlace PlaceOf(double mmPerPixel, double turnDeg, double tx, double ty) {
    ImagePlace pl = {};
    pl.a  = mmPerPixel*cos(turnDeg*PI/180);
    pl.b  = mmPerPixel*sin(turnDeg*PI/180);
    pl.tx = tx;
    pl.ty = ty;
    return pl;
}

// The same place, moved, turned and scaled about pixel center by a little.
static ImagePlace Nudged(const ImagePlace &pl, Point2d center,
                         double dxPx, double dyPx, double scale, double turnDeg) {
    double c = cos(turnDeg*PI/180), s = sin(turnDeg*PI/180);
    auto at = [&](Point2d px) {
        Point2d r = px.Minus(center);
        Point2d q = Point2d::From(center.x + scale*(c*r.x - s*r.y) + dxPx,
                                  center.y + scale*(s*r.x + c*r.y) + dyPx);
        return pl.At(q);
    };
    Point2d p1 = Point2d::From(0, 0), p2 = Point2d::From(1000, 0);
    return ImagePlace::Through(p1, at(p1), p2, at(p2));
}

// The farthest, in pixels, that any corner of the image is from where it
// should be.
static double CornerError(const ImagePlace &got, const ImagePlace &want, int w, int h) {
    double worst = 0;
    Point2d corners[4] = { Point2d::From(0, 0), Point2d::From(w, 0),
                           Point2d::From(0, h), Point2d::From(w, h) };
    for(Point2d c : corners) {
        worst = std::max(worst, got.At(c).DistanceTo(want.At(c))/want.Scale());
    }
    return worst;
}

// A plate: its outline, holes, a slot with rounded ends, and a big arc.
static std::vector<ImageFitFeature> Plate() {
    return {
        Line(0, 0, 60, 0), Line(60, 0, 60, 40), Line(60, 40, 0, 40), Line(0, 40, 0, 0),
        Circle(8, 8, 3), Circle(52, 8, 3), Circle(52, 32, 3), Circle(8, 32, 3),
        Circle(30, 20, 6),
        Line(20, 8, 40, 8), Line(20, 13, 40, 13),
        Arc(40, 10.5, 2.5, -90, 180), Arc(20, 10.5, 2.5, 90, 180),
        Arc(30, 20, 12, 30, 120),
    };
}

// Lines that are in the drawing and not in the sketch: dimensions, a hatch,
// a title block's text.
static std::vector<ImageFitFeature> Clutter() {
    std::vector<ImageFitFeature> c;
    // Dimension lines below and beside the plate, with their extension lines.
    c.push_back(Line(0, -6, 60, -6));
    c.push_back(Line(0, -1.5, 0, -8));
    c.push_back(Line(60, -1.5, 60, -8));
    c.push_back(Line(66, 0, 66, 40));
    // A hatch over part of the plate.
    for(int i = 0; i < 6; i++) {
        c.push_back(Line(42 + 2*i, 22, 46 + 2*i, 26));
    }
    // Something like lettering.
    for(int i = 0; i < 8; i++) {
        c.push_back(Line(5 + 3*i, 46, 6 + 3*i, 48.5));
        c.push_back(Line(6 + 3*i, 48.5, 7 + 3*i, 46));
    }
    // Centerlines through the middle hole.
    c.push_back(Line(30, 11, 30, 18));
    c.push_back(Line(21, 20, 28, 20));
    return c;
}

static Drawing PlateDrawing() {
    Drawing dr;
    dr.width = 900;
    dr.height = 700;
    // Ten pixels to the millimetre, a little turned, the plate about the
    // middle.
    dr.place = PlaceOf(0.1, 0.4, -12, 52);
    return dr;
}

TEST_CASE(place_maps_both_ways) {
    ImagePlace pl = PlaceOf(0.37, 23, 5, -7);
    Point2d px = Point2d::From(123.5, 45.25);
    CHECK_TRUE(pl.PixelOf(pl.At(px)).DistanceTo(px) < 1e-9);
    // Down the image is the workplane's down, turned.
    Point2d down = pl.At(Point2d::From(0, 1)).Minus(pl.At(Point2d::From(0, 0)));
    CHECK_TRUE(fabs(down.x - 0.37*sin(23*PI/180)) < 1e-12);
    CHECK_TRUE(fabs(down.y + 0.37*cos(23*PI/180)) < 1e-12);
    ImagePlace through = ImagePlace::Through(Point2d::From(1, 2), pl.At(Point2d::From(1, 2)),
                                             Point2d::From(70, -3), pl.At(Point2d::From(70, -3)));
    CHECK_TRUE(fabs(through.a - pl.a) < 1e-12 && fabs(through.b - pl.b) < 1e-12);
    CHECK_TRUE(fabs(through.tx - pl.tx) < 1e-9 && fabs(through.ty - pl.ty) < 1e-9);
}

TEST_CASE(fit_finds_the_place) {
    ForgetImageEdges();
    Drawing dr = PlateDrawing();
    std::vector<ImageFitFeature> sketch = Plate(), drawn = Plate();
    for(const ImageFitFeature &c : Clutter()) drawn.push_back(c);
    std::shared_ptr<Pixmap> pm = Draw(dr, drawn);

    // Placed by eye: some pixels off, a couple of percent too big, and
    // turned the other way.
    Point2d mid = Point2d::From(dr.width/2.0, dr.height/2.0);
    ImagePlace start = Nudged(dr.place, mid, 9, -6, 1.025, -1.0);
    CHECK_TRUE(CornerError(start, dr.place, dr.width, dr.height) > 15);

    ImageFitResult r = FitImage(pm, sketch, start);
    CHECK_TRUE(r.ok);
    CHECK_TRUE(r.matched == (int)sketch.size());
    CHECK_FALSE(r.unsure);
    CHECK_TRUE(CornerError(r.place, dr.place, dr.width, dr.height) < 0.25);
    CHECK_TRUE(r.worst < 0.03);
    CHECK_TRUE(r.typical <= r.worst);
}

// Kept turned as it starts: only moved and scaled, to as near the place as
// that can be; exactly there, if it was turned right to start with.
TEST_CASE(fit_keeping_its_turn) {
    ForgetImageEdges();
    Drawing dr = PlateDrawing();
    std::vector<ImageFitFeature> sketch = Plate(), drawn = Plate();
    for(const ImageFitFeature &c : Clutter()) drawn.push_back(c);
    std::shared_ptr<Pixmap> pm = Draw(dr, drawn);
    Point2d mid = Point2d::From(dr.width/2.0, dr.height/2.0);
    auto turnOf = [](const ImagePlace &pl) { return atan2(pl.b, pl.a); };

    // Turned right, but off and too big: found, and not turned at all.
    ImagePlace start = Nudged(dr.place, mid, 9, -6, 1.025, 0);
    ImageFitResult r = FitImage(pm, sketch, start, /*keepTurn=*/true);
    CHECK_TRUE(r.ok && r.matched == (int)sketch.size());
    CHECK_TRUE(fabs(turnOf(r.place) - turnOf(start)) < 1e-12);
    CHECK_TRUE(CornerError(r.place, dr.place, dr.width, dr.height) < 0.25);

    // Turned a degree wrong: still turned so, and as near as that allows;
    // which turned, it isn't.
    start = Nudged(dr.place, mid, 9, -6, 1.025, -1.0);
    r = FitImage(pm, sketch, start, /*keepTurn=*/true);
    CHECK_TRUE(fabs(turnOf(r.place) - turnOf(start)) < 1e-12);
    CHECK_TRUE(fabs(r.place.Scale() - dr.place.Scale()) < 0.01*dr.place.Scale());
    ImageFitResult turned = FitImage(pm, sketch, start);
    CHECK_TRUE(fabs(turnOf(turned.place) - turnOf(dr.place)) < 1e-3);
}

TEST_CASE(place_through_two_points_keeping_its_turn) {
    ImagePlace pl = PlaceOf(0.37, 23, 5, -7);
    Point2d px1 = Point2d::From(1, 2), px2 = Point2d::From(70, -3);
    // Turned as the place is, the place itself.
    ImagePlace got = ImagePlace::ThroughTurnedAs(px1, pl.At(px1), px2, pl.At(px2),
                                                 PlaceOf(1.5, 23, 0, 0));
    CHECK_TRUE(fabs(got.a - pl.a) < 1e-12 && fabs(got.b - pl.b) < 1e-12);
    CHECK_TRUE(fabs(got.tx - pl.tx) < 1e-9 && fabs(got.ty - pl.ty) < 1e-9);
    // Turned otherwise, still turned so, its middle where theirs is.
    got = ImagePlace::ThroughTurnedAs(px1, pl.At(px1), px2, pl.At(px2), PlaceOf(1, 10, 0, 0));
    CHECK_TRUE(fabs(atan2(got.b, got.a) - 10*PI/180) < 1e-12);
    Point2d m = px1.Plus(px2).ScaledBy(0.5);
    CHECK_TRUE(got.At(m).DistanceTo(pl.At(m)) < 1e-9);
}

TEST_CASE(fit_reports_what_is_off) {
    ForgetImageEdges();
    Drawing dr = PlateDrawing();
    std::vector<ImageFitFeature> sketch = Plate(), drawn = Plate();
    // In the drawing, one hole is 1.8 mm from where the sketch has it, and
    // the middle hole isn't there at all.
    drawn[5] = Moved(drawn[5], 1.8, 0);
    drawn.erase(drawn.begin() + 8);
    for(const ImageFitFeature &c : Clutter()) drawn.push_back(c);
    std::shared_ptr<Pixmap> pm = Draw(dr, drawn);

    Point2d mid = Point2d::From(dr.width/2.0, dr.height/2.0);
    ImagePlace start = Nudged(dr.place, mid, -7, 5, 0.985, 0.6);
    ImageFitResult r = FitImage(pm, sketch, start);
    CHECK_TRUE(r.ok);
    CHECK_TRUE(r.features[5].found == Found::OFF);
    CHECK_TRUE(fabs(r.features[5].centerMiss - 1.8) < 0.05);
    CHECK_TRUE(r.features[5].radiusMiss < 0.05);
    CHECK_TRUE(r.features[8].found == Found::NOT_FOUND);
    CHECK_TRUE(r.matched == (int)sketch.size() - 2);
    // And they don't drag the rest off.
    CHECK_TRUE(CornerError(r.place, dr.place, dr.width, dr.height) < 0.25);
}

TEST_CASE(fit_finds_the_middle_of_thick_strokes) {
    ForgetImageEdges();
    Drawing dr = PlateDrawing();
    dr.stroke = 5;
    std::vector<ImageFitFeature> sketch = Plate();
    std::shared_ptr<Pixmap> pm = Draw(dr, sketch);
    Point2d mid = Point2d::From(dr.width/2.0, dr.height/2.0);
    ImageFitResult r = FitImage(pm, sketch, Nudged(dr.place, mid, 4, 4, 1.01, 0.3));
    CHECK_TRUE(r.ok);
    CHECK_TRUE(r.matched == (int)sketch.size());
    CHECK_TRUE(CornerError(r.place, dr.place, dr.width, dr.height) < 0.25);
}

TEST_CASE(fit_light_lines_on_dark) {
    ForgetImageEdges();
    Drawing dr = PlateDrawing();
    dr.lightOnDark = true;
    std::vector<ImageFitFeature> sketch = Plate();
    std::shared_ptr<Pixmap> pm = Draw(dr, sketch);
    Point2d mid = Point2d::From(dr.width/2.0, dr.height/2.0);
    ImageFitResult r = FitImage(pm, sketch, Nudged(dr.place, mid, -5, 3, 0.99, 0.5));
    CHECK_TRUE(r.ok);
    CHECK_TRUE(r.matched == (int)sketch.size());
    CHECK_TRUE(CornerError(r.place, dr.place, dr.width, dr.height) < 0.25);
}

TEST_CASE(fit_with_circles_and_lines_only) {
    ForgetImageEdges();
    Drawing dr = PlateDrawing();
    std::vector<ImageFitFeature> sketch = {
        Line(0, 0, 60, 0), Line(0, 40, 0, 0), Circle(52, 32, 3), Circle(30, 20, 6),
    };
    std::shared_ptr<Pixmap> pm = Draw(dr, Plate());
    Point2d mid = Point2d::From(dr.width/2.0, dr.height/2.0);
    ImageFitResult r = FitImage(pm, sketch, Nudged(dr.place, mid, 6, -8, 1.02, 0.0));
    CHECK_TRUE(r.ok);
    CHECK_TRUE(r.matched == 4);
    CHECK_TRUE(CornerError(r.place, dr.place, dr.width, dr.height) < 0.3);
}

TEST_CASE(fit_with_arcs_only) {
    ForgetImageEdges();
    Drawing dr = PlateDrawing();
    std::vector<ImageFitFeature> sketch = {
        Arc(40, 10.5, 2.5, -90, 180), Arc(20, 10.5, 2.5, 90, 180), Arc(30, 20, 12, 30, 120),
    };
    std::shared_ptr<Pixmap> pm = Draw(dr, Plate());
    Point2d mid = Point2d::From(dr.width/2.0, dr.height/2.0);
    ImageFitResult r = FitImage(pm, sketch, Nudged(dr.place, mid, 3, 2, 1.01, 0.3));
    CHECK_TRUE(r.ok);
    CHECK_TRUE(r.matched == 3);
    CHECK_TRUE(CornerError(r.place, dr.place, dr.width, dr.height) < 0.5);
}

TEST_CASE(fit_turned_rectangle) {
    ForgetImageEdges();
    // A rectangle that the drawing has turned by a few degrees.
    Drawing dr;
    dr.place = PlaceOf(0.05, 0, -10, 25);
    double c = cos(4*PI/180), s = sin(4*PI/180);
    auto at = [&](double x, double y) { return Point2d::From(5 + c*x - s*y, 3 + s*x + c*y); };
    Point2d p[4] = { at(0, 0), at(25, 0), at(25, 15), at(0, 15) };
    std::vector<ImageFitFeature> sketch;
    for(int i = 0; i < 4; i++) {
        sketch.push_back(Line(p[i].x, p[i].y, p[(i + 1)%4].x, p[(i + 1)%4].y));
    }
    std::shared_ptr<Pixmap> pm = Draw(dr, sketch);
    Point2d mid = Point2d::From(dr.width/2.0, dr.height/2.0);
    ImageFitResult r = FitImage(pm, sketch, Nudged(dr.place, mid, -6, 7, 0.98, 1.5));
    CHECK_TRUE(r.ok);
    CHECK_TRUE(r.matched == 4);
    CHECK_FALSE(r.unsure);
    CHECK_TRUE(CornerError(r.place, dr.place, dr.width, dr.height) < 0.3);
}

TEST_CASE(fit_unsure_of_parallel_lines) {
    ForgetImageEdges();
    Drawing dr = PlateDrawing();
    // Lines that all run the same way can't say where along them it goes.
    std::vector<ImageFitFeature> sketch = { Line(0, 0, 60, 0), Line(60, 40, 0, 40),
                                            Line(20, 8, 40, 8) };
    std::shared_ptr<Pixmap> pm = Draw(dr, Plate());
    Point2d mid = Point2d::From(dr.width/2.0, dr.height/2.0);
    ImageFitResult r = FitImage(pm, sketch, Nudged(dr.place, mid, 0, 3, 1, 0));
    CHECK_TRUE(r.ok);
    CHECK_TRUE(r.unsure);
    CHECK_EQ_STR(r.unsureOf, "its position");
}

TEST_CASE(fit_too_little_found) {
    ForgetImageEdges();
    Drawing dr = PlateDrawing();
    std::shared_ptr<Pixmap> pm = Draw(dr, Plate());
    std::vector<ImageFitFeature> sketch = { Circle(-30, -30, 4), Line(100, 100, 120, 100) };
    ImageFitResult r = FitImage(pm, sketch, dr.place);
    CHECK_FALSE(r.ok);
    CHECK_TRUE(r.place.a == dr.place.a && r.place.tx == dr.place.tx);
}

TEST_CASE(fit_is_quick) {
    ForgetImageEdges();
    // A big screenshot, of a big layout.
    Drawing dr;
    dr.width = 3200;
    dr.height = 2200;
    dr.place = PlaceOf(0.05, 0, -5, 105);
    std::vector<ImageFitFeature> sketch;
    for(int row = 0; row < 8; row++) {
        for(int col = 0; col < 12; col++) {
            double x = 8 + col*12.5, y = 8 + row*12.5;
            sketch.push_back(Circle(x, y, 2 + 0.25*((row + col) % 4)));
            sketch.push_back(Line(x - 5, y + 5, x + 5, y + 5));
        }
    }
    sketch.push_back(Line(0, 0, 150, 0));
    sketch.push_back(Line(150, 0, 150, 100));
    std::shared_ptr<Pixmap> pm = Draw(dr, sketch);

    Point2d mid = Point2d::From(dr.width/2.0, dr.height/2.0);
    ImagePlace start = Nudged(dr.place, mid, 10, -12, 1.01, 0.3);
    ImageFitResult first = FitImage(pm, sketch, start);
    ImageFitResult again = FitImage(pm, sketch, start);
    CHECK_TRUE(first.ok);
    CHECK_TRUE(first.matched == (int)sketch.size());
    CHECK_TRUE(CornerError(first.place, dr.place, dr.width, dr.height) < 0.3);
    CHECK_TRUE(first.milliseconds < 1500);
    CHECK_TRUE(again.milliseconds < 500);
}

//-----------------------------------------------------------------------------
// In the sketch: an image entity, over lines, circles and arcs drawn as
// requests.
//-----------------------------------------------------------------------------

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

static Vector In3d(Point2d p) {
    Entity *wp = SK.GetEntity(SS.GW.ActiveWorkplane());
    return wp->WorkplaneGetOffset().Plus(wp->Normal()->NormalU().ScaledBy(p.x))
                                   .Plus(wp->Normal()->NormalV().ScaledBy(p.y));
}

static hEntity Draft(const ImageFitFeature &f) {
    hRequest hr;
    switch(f.kind) {
        case Kind::LINE:
            hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
            SK.GetEntity(hr.entity(1))->PointForceTo(In3d(f.a));
            SK.GetEntity(hr.entity(2))->PointForceTo(In3d(f.b));
            break;
        case Kind::CIRCLE:
            hr = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
            SK.GetEntity(hr.entity(1))->PointForceTo(In3d(f.center));
            SK.GetEntity(hr.entity(64))->DistanceForceTo(f.radius);
            break;
        case Kind::ARC:
            hr = SS.GW.AddRequest(Request::Type::ARC_OF_CIRCLE, /*rememberForUndo=*/false);
            SK.GetEntity(hr.entity(1))->PointForceTo(In3d(f.center));
            SK.GetEntity(hr.entity(2))->PointForceTo(
                In3d(f.center.Plus(Point2d::FromPolar(f.radius, f.from))));
            SK.GetEntity(hr.entity(3))->PointForceTo(
                In3d(f.center.Plus(Point2d::FromPolar(f.radius, f.from + f.sweep))));
            break;
    }
    return hr.entity(0);
}

// The fixture's workplane, with its two lines made construction, so that
// they're not fitted to; then the plate, drawn; then its drawing, as an
// image placed at start.
struct PlateSketch {
    std::vector<hEntity> features;
    hEntity              image;
    Platform::Path       file;
    Drawing              drawing;
};

static PlateSketch MakePlateSketch(const ImagePlace *start = NULL) {
    PlateSketch ps;
    StubUndoMenus();
    for(Request &r : SK.request) {
        if(r.type == Request::Type::LINE_SEGMENT) r.construction = true;
    }
    for(const ImageFitFeature &f : Plate()) ps.features.push_back(Draft(f));

    ps.drawing = PlateDrawing();
    std::vector<ImageFitFeature> drawn = Plate();
    for(const ImageFitFeature &c : Clutter()) drawn.push_back(c);
    ps.file = Platform::Path::From("C:/image_fit_test/plate.png");
    SS.images[ps.file] = Draw(ps.drawing, drawn);

    hRequest hr = SS.GW.AddRequest(Request::Type::IMAGE, /*rememberForUndo=*/false);
    Request *r = SK.GetRequest(hr);
    r->file = ps.file;
    r->construction = true;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    ps.image = hr.entity(0);

    Point2d mid = Point2d::From(ps.drawing.width/2.0, ps.drawing.height/2.0);
    ImagePlace at = start ? *start : Nudged(ps.drawing.place, mid, 9, -6, 1.02, -0.8);
    PlaceImage(SK.GetEntity(ps.image), at);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return ps;
}

static void ForgetPlateSketch(const PlateSketch &ps) {
    SS.images.erase(ps.file);
    SS.imageFit = {};
    ForgetImageEdges();
}

static ImagePlace ImageNow(const PlateSketch &ps) {
    return ImagePlaceOf(SK.GetEntity(ps.image));
}

static int Locks(const PlateSketch &ps) {
    int n = 0;
    Entity *image = SK.GetEntity(ps.image);
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::WHERE_DRAGGED &&
           (c.ptA == image->point[0] || c.ptA == image->point[1])) n++;
    }
    return n;
}

TEST_CASE(sketch_image_place_round_trip) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakePlateSketch();
    // Where it was put is where it says it is; and its corners are where the
    // image's own equations put them.
    Point2d mid = Point2d::From(ps.drawing.width/2.0, ps.drawing.height/2.0);
    ImagePlace want = Nudged(ps.drawing.place, mid, 9, -6, 1.02, -0.8);
    CHECK_TRUE(CornerError(ImageNow(ps), want, ps.drawing.width, ps.drawing.height) < 1e-6);
    Entity *image = SK.GetEntity(ps.image);
    Point2d corners[4] = { Point2d::From(0, 0), Point2d::From(0, ps.drawing.height),
                           Point2d::From(ps.drawing.width, ps.drawing.height),
                           Point2d::From(ps.drawing.width, 0) };
    for(int i = 0; i < 4; i++) {
        Point2d at = InImagePlane(image, SK.GetEntity(image->point[i])->PointGetNum());
        CHECK_TRUE(at.DistanceTo(want.At(corners[i])) < 1e-6);
    }
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());
    ForgetPlateSketch(ps);
}

TEST_CASE(sketch_fit_moves_and_locks_the_image) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakePlateSketch();
    Entity *image = SK.GetEntity(ps.image);
    // Something holding the image, which would pull it back.
    Constraint c = {};
    c.group = SS.GW.activeGroup;
    c.workplane = SS.GW.ActiveWorkplane();
    c.type = Constraint::Type::PT_PT_DISTANCE;
    c.ptA = image->point[0];
    c.ptB = image->point[1];
    c.valA = SK.GetEntity(image->point[0])->PointGetNum().Minus(
             SK.GetEntity(image->point[1])->PointGetNum()).Magnitude();
    Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    ImagePlace before = ImageNow(ps);

    // With nothing chosen, all of them; and the fixture's lines, which are
    // construction, not.
    CHECK_TRUE(SS.FitImageToSketch(ps.image, {}));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.imageFit.features.size() == ps.features.size());
    CHECK_TRUE(SS.imageFit.result.matched == (int)ps.features.size());
    CHECK_TRUE(SS.imageFit.freed == 1);
    CHECK_TRUE(CornerError(ImageNow(ps), ps.drawing.place,
                           ps.drawing.width, ps.drawing.height) < 0.3);
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());

    // Locked, it stays wherever it's put; and fitted again, it's still
    // locked.
    SS.LockFittedImage(true);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.FittedImageLocked());
    CHECK_TRUE(Locks(ps) == 2);
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());
    PlaceImage(SK.GetEntity(ps.image), before);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(CornerError(ImageNow(ps), before, ps.drawing.width, ps.drawing.height) < 1e-6);
    CHECK_TRUE(SS.FitImageToSketch(ps.image, {}));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.imageFit.freed == 0);
    CHECK_TRUE(Locks(ps) == 2);
    CHECK_TRUE(CornerError(ImageNow(ps), ps.drawing.place,
                           ps.drawing.width, ps.drawing.height) < 0.3);

    // Undone, it's back where it was put.
    SS.UndoUndo();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(CornerError(ImageNow(ps), before, ps.drawing.width, ps.drawing.height) < 1e-6);

    SS.LockFittedImage(false);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Locks(ps) == 0);
    ForgetPlateSketch(ps);
}

TEST_CASE(sketch_fit_to_chosen_features) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakePlateSketch();
    // Just the outline and the middle hole.
    std::vector<hEntity> chosen = { ps.features[0], ps.features[1], ps.features[2],
                                    ps.features[3], ps.features[8] };
    CHECK_TRUE(SS.FitImageToSketch(ps.image, chosen));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.imageFit.features.size() == 5);
    CHECK_TRUE(SS.imageFit.result.matched == 5);
    CHECK_TRUE(CornerError(ImageNow(ps), ps.drawing.place,
                           ps.drawing.width, ps.drawing.height) < 0.3);
    ForgetPlateSketch(ps);
}

TEST_CASE(sketch_fit_features_in_the_plane) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakePlateSketch();
    std::vector<ImageFitFeature> got = ImageFitFeaturesFor(SK.GetEntity(ps.image), {});
    std::vector<ImageFitFeature> want = Plate();
    CHECK_TRUE(got.size() == want.size());
    for(size_t k = 0; k < got.size(); k++) {
        CHECK_TRUE(got[k].kind == want[k].kind);
        CHECK_TRUE(got[k].a.DistanceTo(want[k].a) < 1e-9 && got[k].b.DistanceTo(want[k].b) < 1e-9);
        CHECK_TRUE(got[k].center.DistanceTo(want[k].center) < 1e-9);
        CHECK_TRUE(fabs(got[k].radius - want[k].radius) < 1e-9);
        if(got[k].kind == Kind::ARC) {
            double d = fmod(got[k].from - want[k].from + 4*PI, 2*PI);
            CHECK_TRUE(d < 1e-9 || d > 2*PI - 1e-9);
            CHECK_TRUE(fabs(got[k].sweep - want[k].sweep) < 1e-9);
        }
    }
    ForgetPlateSketch(ps);
}

TEST_CASE(sketch_place_by_two_points) {
    CHECK_LOAD("workplane.slvs");
    // So far off, and so wrongly scaled, that no rough search would find it.
    Drawing dr = PlateDrawing();
    Point2d mid = Point2d::From(dr.width/2.0, dr.height/2.0);
    ImagePlace far = Nudged(dr.place, mid, 260, 180, 0.7, 12);
    PlateSketch ps = MakePlateSketch(&far);
    SS.imageFit.image = ps.image;

    // A hole's center, by hovering the hole; then where the image has it,
    // clicked two pixels out. Then another, and the same.
    Entity *image = SK.GetEntity(ps.image);
    auto clickImage = [&](Point2d onSketch, Point2d slip) {
        Point2d px = ps.drawing.place.PixelOf(onSketch).Plus(slip);
        return FromImagePlane(image, ImageNow(ps).At(px));
    };
    SS.StartImageFitPicking();
    CHECK_TRUE(SS.GW.pending.command == Command::IMAGE_FIT_PICK);
    SS.PickImageFitPoint(In3d(Point2d::From(9, 9)), ps.features[4]);
    SS.PickImageFitPoint(clickImage(Point2d::From(8, 8), Point2d::From(2, -1)), {});
    SS.PickImageFitPoint(In3d(Point2d::From(52, 32)), {});
    SS.PickImageFitPoint(clickImage(Point2d::From(52, 32), Point2d::From(-1, 2)), {});
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.imageFit.byPoints);
    CHECK_TRUE(SS.imageFit.result.ok);
    CHECK_TRUE(CornerError(ImageNow(ps), ps.drawing.place,
                           ps.drawing.width, ps.drawing.height) < 0.3);
    ForgetPlateSketch(ps);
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
        SS.TW.scrollPos = 0;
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
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.TW.Show();
    return true;
}

// Draws the sketch, with the fit drawn over it.
static void DrawItAll() {
    Camera camera = {};
    camera.pixelRatio = 1;
    camera.width = 300;
    camera.height = 300;
    camera.projUp = SS.GW.projUp;
    camera.projRight = SS.GW.projRight;
    camera.scale = SS.GW.scale;
    CairoPixmapRenderer canvas;
    canvas.SetLighting(SS.GW.GetLighting());
    canvas.SetCamera(camera);
    canvas.Init();
    canvas.StartFrame();
    SS.GW.Draw(&canvas);
    canvas.FlushFrame();
    canvas.FinishFrame();
    canvas.Clear();
}

TEST_CASE(sketch_fit_shown) {
    CHECK_LOAD("workplane.slvs");
    // One hole that isn't where the drawing has it.
    PlateSketch ps = MakePlateSketch();
    SK.GetEntity(ps.features[5].request().entity(1))->PointForceTo(In3d(Point2d::From(50.5, 8)));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    TextWindowShown shown;
    CHECK_TRUE(SS.FitImageToSketch(ps.image, {}));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.TW.Show();
    CHECK_TRUE(FindRow("FIT IMAGE TO SKETCH") >= 0);
    CHECK_TRUE(FindRow("fitted to 13 of 14 lines, circles and arcs") >= 0);
    CHECK_TRUE(FindRow("circle 6.00 across  off by 1.50 mm") >= 0);
    // The drawing is turned 0.4 degrees.
    double turned = 0;
    CHECK_TRUE(FindRow("turned") >= 0);
    CHECK_TRUE(sscanf(RowText(FindRow("turned")).c_str(), " turned %lf", &turned) == 1);
    CHECK_TRUE(fabs(turned - 0.4) < 0.02);
    DrawItAll();

    CHECK_TRUE(Click("[lock the image where it is]"));
    CHECK_TRUE(Locks(ps) == 2);
    CHECK_TRUE(FindRow("The image is locked where it is.") >= 0);
    CHECK_TRUE(Click("[unlock]"));
    CHECK_TRUE(Locks(ps) == 0);
    CHECK_TRUE(Click("[fit again]"));
    CHECK_TRUE(FindRow("fitted to 13 of 14") >= 0);
    CHECK_TRUE(Click("[place by two points]"));
    CHECK_TRUE(SS.GW.pending.command == Command::IMAGE_FIT_PICK);
    SS.PickImageFitPoint(In3d(Point2d::From(8, 8)), {});
    DrawItAll();
    SS.GW.ClearPending();
    DrawItAll();
    ForgetPlateSketch(ps);
}

// Fitted without turning it, as chosen on its page, which says so; then turned
// to match, from there; and from the menu, as asked, or not at all.
TEST_CASE(sketch_fit_keeping_its_turn) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakePlateSketch();
    double before = atan2(ImageNow(ps).b, ImageNow(ps).a);
    TextWindowShown shown;
    SS.fitImageRotates = false;
    CHECK_TRUE(SS.FitImageToSketch(ps.image, {}));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.imageFit.keptTurn);
    CHECK_TRUE(fabs(atan2(ImageNow(ps).b, ImageNow(ps).a) - before) < 1e-9);
    SS.TW.Show();
    CHECK_TRUE(FindRow("(as it was)") >= 0);
    CHECK_TRUE(FindRow("rotate the image to match") >= 0);
    // Turned to match, it's turned as the drawing is, 0.4 degrees.
    {
        // Its checkbox, the first thing on its row that's a link.
        int r = FindRow("rotate the image to match");
        bool clicked = false;
        for(int c = 0; c < TextGridWindow::MAX_COLS && !clicked; c++) {
            auto item = SS.TW.meta[r][c];
            if(item.link == TextGridWindow::NOT_A_LINK || !item.f) continue;
            item.f(item.link, item.data);
            clicked = true;
        }
        CHECK_TRUE(clicked);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        SS.TW.Show();
    }
    CHECK_TRUE(SS.fitImageRotates && !SS.imageFit.keptTurn);
    CHECK_TRUE(fabs(atan2(ImageNow(ps).b, ImageNow(ps).a) - 0.4*PI/180) < 1e-3);

    // From the menu: kept as it is, as answered; or, cancelled, not fitted.
    SS.fitImageRotatesAnswer = []() { return 0; };
    SS.GW.ClearSelection();
    SS.GW.MenuRequest(Command::FIT_IMAGE);
    CHECK_TRUE(!SS.fitImageRotates && SS.imageFit.keptTurn);
    SS.imageFit = {};
    SS.fitImageRotatesAnswer = []() { return -1; };
    SS.GW.MenuRequest(Command::FIT_IMAGE);
    CHECK_TRUE(SS.imageFit.image.v == 0);
    SS.fitImageRotatesAnswer = nullptr;
    SS.fitImageRotates = true;
    ForgetPlateSketch(ps);
}

TEST_CASE(sketch_fit_from_the_menu) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakePlateSketch();
    // With nothing selected, the only image there is.
    SS.GW.ClearSelection();
    SS.GW.MenuRequest(Command::FIT_IMAGE);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.imageFit.image == ps.image);
    CHECK_TRUE(SS.imageFit.result.ok);
    CHECK_TRUE(SS.TW.shown.screen == TextWindow::Screen::IMAGE_FIT);
    // With the image and two features selected, just those two.
    SS.GW.MakeSelected(ps.image);
    SS.GW.MakeSelected(ps.features[0]);
    SS.GW.MakeSelected(ps.features[8]);
    SS.GW.MenuRequest(Command::FIT_IMAGE);
    CHECK_TRUE(SS.imageFit.features.size() == 2);
    ForgetPlateSketch(ps);
}

// A drawing like one from a CAD program: the plate, with a border, its
// dimensions with their arrows and figures, a hatch, and a title block.
static std::vector<ImageFitFeature> CadDrawing() {
    std::vector<ImageFitFeature> d = Plate();
    for(const ImageFitFeature &c : Clutter()) d.push_back(c);
    auto arrow = [&](double x, double y, double dx, double dy) {
        d.push_back(Line(x, y, x - 1.2*dx + 0.4*dy, y - 1.2*dy + 0.4*dx));
        d.push_back(Line(x, y, x - 1.2*dx - 0.4*dy, y - 1.2*dy - 0.4*dx));
    };
    arrow(0, -6, -1, 0);
    arrow(60, -6, 1, 0);
    arrow(66, 0, 0, -1);
    d.push_back(Line(61.5, 0, 68, 0));
    d.push_back(Line(61.5, 40, 68, 40));
    arrow(66, 40, 0, 1);
    // Figures, roughly.
    for(int i = 0; i < 3; i++) {
        d.push_back(Circle(27.5 + 2*i, -8.5, 0.8));
        d.push_back(Circle(69.5, 18 + 2*i, 0.8));
    }
    // The border, and a title block in its corner.
    d.push_back(Line(-10, -14, 76, -14));
    d.push_back(Line(76, -14, 76, 52));
    d.push_back(Line(76, 52, -10, 52));
    d.push_back(Line(-10, 52, -10, -14));
    d.push_back(Line(46, -14, 46, -10));
    d.push_back(Line(46, -10, 76, -10));
    return d;
}

// Writes a demo, when asked to by IMAGE_FIT_DEMO naming a directory: the
// plate sketched, with one hole a millimetre and a half from where its
// drawing has it, and the drawing as an image linked from a file, placed
// over the sketch by eye.
TEST_CASE(write_demo) {
    const char *dir = getenv("IMAGE_FIT_DEMO");
    if(!dir) return;
    CHECK_LOAD("workplane.slvs");
    StubUndoMenus();
    for(Request &r : SK.request) {
        if(r.type == Request::Type::LINE_SEGMENT) r.construction = true;
    }
    std::vector<ImageFitFeature> plate = Plate();
    plate[5] = Moved(plate[5], -1.5, 0);
    for(const ImageFitFeature &f : plate) Draft(f);

    Drawing dr;
    dr.width  = 900;
    dr.height = 700;
    dr.place  = PlaceOf(0.1, 0, -12, 54);
    dr.stroke = 2;
    Platform::Path png = Platform::Path::From(dir).Join("plate_drawing.png");
    std::shared_ptr<Pixmap> pm = Draw(dr, CadDrawing());
    CHECK_TRUE(pm->WritePng(png));
    SS.images[png] = pm;

    hRequest hr = SS.GW.AddRequest(Request::Type::IMAGE, /*rememberForUndo=*/false);
    Request *r = SK.GetRequest(hr);
    r->file = png;
    r->construction = true;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Point2d mid = Point2d::From(dr.width/2.0, dr.height/2.0);
    PlaceImage(SK.GetEntity(hr.entity(0)), Nudged(dr.place, mid, 14, -9, 1.03, 0.6));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SS.SaveToFile(Platform::Path::From(dir).Join("image_fit_demo.slvs")));

    // And how it looks, before the fit and after, with the fit drawn over it.
    auto view = [&](const char *name) {
        SS.GW.offset    = In3d(Point2d::From(33, 19)).ScaledBy(-1);
        SS.GW.projRight = Vector::From(1, 0, 0);
        SS.GW.projUp    = Vector::From(0, 1, 0);
        SS.GW.scale     = 8;
        Camera camera = {};
        camera.pixelRatio = 1;
        camera.width      = 800;
        camera.height     = 600;
        camera.offset     = SS.GW.offset;
        camera.projUp     = SS.GW.projUp;
        camera.projRight  = SS.GW.projRight;
        camera.scale      = SS.GW.scale;
        CairoPixmapRenderer canvas;
        canvas.SetLighting(SS.GW.GetLighting());
        canvas.SetCamera(camera);
        canvas.Init();
        canvas.StartFrame();
        SS.GW.Draw(&canvas);
        canvas.FlushFrame();
        canvas.FinishFrame();
        canvas.ReadFrame()->WritePng(Platform::Path::From(dir).Join(name), /*flip=*/true);
        canvas.Clear();
    };
    view("view_before.png");
    CHECK_TRUE(SS.FitImageToSketch(hr.entity(0), {}));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    view("view_after.png");
    SS.images.erase(png);
    SS.imageFit = {};
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
}

//-----------------------------------------------------------------------------
// Snapping what's drawn over the image onto it, as it's drawn.
//-----------------------------------------------------------------------------

// The plate's drawing, placed just where it belongs, with nothing yet drawn
// over it; then a drawing begun.
static PlateSketch MakeSnapSketch() {
    Drawing dr = PlateDrawing();
    PlateSketch ps = MakePlateSketch(&dr.place);
    // Without the plate sketched, so that only what's drawn now is there.
    SK.request.ClearTags();
    for(hEntity he : ps.features) SK.GetRequest(he.request())->tag = 1;
    SK.request.RemoveTagged();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    ps.features.clear();
    SS.snapToImage = true;
    SS.StartImageSnap();
    return ps;
}

static hRequest DrawCircle(Point2d c, double r) {
    ImageFitFeature f = Circle(c.x, c.y, r);
    return Draft(f).request();
}

static hRequest DrawLine(Point2d a, Point2d b) {
    return Draft(Line(a.x, a.y, b.x, b.y)).request();
}

static Point2d Where(hEntity point) {
    Vector p = SK.GetEntity(point)->PointGetNum();
    return Point2d::From(p.x, p.y);
}

TEST_CASE(snap_circle) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakeSnapSketch();
    // A hole, drawn by eye.
    hRequest hr = DrawCircle(Point2d::From(8.3, 7.75), 3.3);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.SnapDrawnToImage({ hr });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Where(hr.entity(1)).DistanceTo(Point2d::From(8, 8)) < 0.02);
    CHECK_TRUE(fabs(SK.GetEntity(hr.entity(0))->CircleGetRadiusNum() - 3) < 0.02);

    // Undone, it's as drawn.
    SS.UndoUndo();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Where(hr.entity(1)).DistanceTo(Point2d::From(8.3, 7.75)) < 1e-6);
    ForgetPlateSketch(ps);
}

TEST_CASE(snap_arc) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakeSnapSketch();
    // The big arc over the middle hole, drawn a little small and off.
    ImageFitFeature f = Arc(30.4, 20.3, 11.6, 35, 110);
    hRequest hr = Draft(f).request();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.SnapDrawnToImage({ hr });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Where(hr.entity(1)).DistanceTo(Point2d::From(30, 20)) < 0.05);
    for(int i = 2; i <= 3; i++) {
        CHECK_TRUE(fabs(Where(hr.entity(i)).DistanceTo(Point2d::From(30, 20)) - 12) < 0.05);
    }
    ForgetPlateSketch(ps);
}

TEST_CASE(snap_line_to_its_ends) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakeSnapSketch();
    // The dimension line beside the plate, which stands on its own.
    hRequest hr = DrawLine(Point2d::From(66.3, 0.5), Point2d::From(65.8, 39.6));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.SnapDrawnToImage({ hr });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Where(hr.entity(1)).DistanceTo(Point2d::From(66, 0)) < 0.12);
    CHECK_TRUE(Where(hr.entity(2)).DistanceTo(Point2d::From(66, 40)) < 0.12);
    CHECK_TRUE(fabs(Where(hr.entity(1)).x - 66) < 0.02 && fabs(Where(hr.entity(2)).x - 66) < 0.02);
    ForgetPlateSketch(ps);
}

TEST_CASE(snap_lines_meet_at_the_corner) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakeSnapSketch();
    // Up the plate's left side, then along its top, as one drawing.
    hRequest first = DrawLine(Point2d::From(0.4, 25), Point2d::From(0.3, 39.6));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.SnapDrawnToImage({ first });
    hRequest second = DrawLine(Where(first.entity(2)), Point2d::From(20, 40.4));
    Constraint::ConstrainCoincident(first.entity(2), second.entity(1));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.SnapDrawnToImage({ second });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Where(first.entity(2)).DistanceTo(Point2d::From(0, 40)) < 0.03);
    CHECK_TRUE(Where(second.entity(1)).DistanceTo(Point2d::From(0, 40)) < 0.03);
    CHECK_TRUE(fabs(Where(first.entity(1)).x) < 0.02);
    CHECK_TRUE(fabs(Where(second.entity(2)).y - 40) < 0.02);
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());
    ForgetPlateSketch(ps);
}

TEST_CASE(snap_rectangle) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakeSnapSketch();
    // As the rectangle tool draws one: four sides, each one's first point on
    // the next one's second, held vertical and horizontal by turns; around
    // the plate's outline, a little off.
    Point2d c0 = Point2d::From(-0.4, 0.3), c1 = Point2d::From(60.5, 40.35);
    Point2d corner[4] = { c0, Point2d::From(c0.x, c1.y), c1, Point2d::From(c1.x, c0.y) };
    std::vector<hRequest> sides;
    for(int i = 0; i < 4; i++) {
        sides.push_back(DrawLine(corner[(i + 1) % 4], corner[i]));
    }
    for(int i = 0; i < 4; i++) {
        Constraint::ConstrainCoincident(sides[i].entity(1), sides[(i + 1) % 4].entity(2));
        Constraint::Constrain((i % 2) ? Constraint::Type::HORIZONTAL : Constraint::Type::VERTICAL,
                              Entity::NO_ENTITY, Entity::NO_ENTITY, sides[i].entity(0));
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());
    SS.SnapDrawnToImage(sides);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());
    Point2d want[4] = { Point2d::From(0, 40), Point2d::From(60, 40),
                        Point2d::From(60, 0), Point2d::From(0, 0) };
    for(int i = 0; i < 4; i++) {
        bool near = false;
        for(int j = 0; j < 4; j++) {
            if(Where(sides[i].entity(1)).DistanceTo(want[j]) < 0.03) near = true;
        }
        CHECK_TRUE(near);
    }
    ForgetPlateSketch(ps);
}

TEST_CASE(snap_keeps_what_is_tied) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakeSnapSketch();
    // A circle centered on a point that was there before: its center stays,
    // and only its radius snaps.
    hRequest pt = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
    SK.GetEntity(pt.entity(0))->PointForceTo(In3d(Point2d::From(30.2, 20.1)));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.StartImageSnap();
    hRequest hr = DrawCircle(Point2d::From(30.2, 20.1), 6.3);
    Constraint::ConstrainCoincident(pt.entity(0), hr.entity(1));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.SnapDrawnToImage({ hr });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Where(hr.entity(1)).DistanceTo(Point2d::From(30.2, 20.1)) < 1e-6);
    CHECK_TRUE(fabs(SK.GetEntity(hr.entity(0))->CircleGetRadiusNum() - 6) < 0.25);
    ForgetPlateSketch(ps);
}

TEST_CASE(snap_only_when_asked_and_over_the_image) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakeSnapSketch();
    hRequest hr = DrawCircle(Point2d::From(8.3, 7.75), 3.3);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.snapToImage = false;
    SS.SnapDrawnToImage({ hr });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_TRUE(Where(hr.entity(1)).DistanceTo(Point2d::From(8.3, 7.75)) < 1e-6);
    SS.snapToImage = true;
    // Nowhere near the image, or over it with nothing like it there.
    hRequest off = DrawCircle(Point2d::From(200, 200), 3);
    hRequest none = DrawCircle(Point2d::From(25, 30), 2);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SolveSpaceUI::ImageSnapMove move;
    CHECK_FALSE(SS.ImageSnapFor({ off }, &move));
    CHECK_FALSE(SS.ImageSnapFor({ none }, &move));
    ForgetPlateSketch(ps);
}

TEST_CASE(snap_shown_while_drawing) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakeSnapSketch();
    hRequest hr = DrawCircle(Point2d::From(52.2, 31.8), 2.8);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_NEW_RADIUS;
    SS.GW.pending.circle = hr.entity(0);
    CHECK_TRUE(SS.BeingDrawn().size() == 1);
    SolveSpaceUI::ImageSnapMove move;
    CHECK_TRUE(SS.ImageSnapFor(SS.BeingDrawn(), &move));
    CHECK_TRUE(move.ghosts.size() == 1);
    CHECK_TRUE(move.ghosts[0].center.DistanceTo(Point2d::From(52, 32)) < 0.02);
    DrawItAll();
    SS.GW.ClearPending();
    ForgetPlateSketch(ps);
}

// Drawing a circle over the image as the mouse does, with the snap shown,
// then cancelling it with Esc, which takes it away again by undoing.
TEST_CASE(snap_shown_then_cancelled) {
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = MakeSnapSketch();
    // As clicking the center does, then dragging out the radius.
    hRequest hr = SS.GW.AddRequest(Request::Type::CIRCLE);
    SK.GetEntity(hr.entity(1))->PointForceTo(In3d(Point2d::From(30.1, 19.9)));
    SK.GetEntity(hr.entity(64))->DistanceForceTo(0);
    SS.GW.AddToPending(hr);
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_NEW_RADIUS;
    SS.GW.pending.circle = hr.entity(0);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    DrawItAll();
    SK.GetEntity(hr.entity(64))->DistanceForceTo(6.2);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SolveSpaceUI::ImageSnapMove move;
    CHECK_TRUE(SS.ImageSnapFor(SS.BeingDrawn(), &move));
    DrawItAll();
    SS.GW.MenuEdit(Command::UNSELECT_ALL);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    DrawItAll();
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    ForgetPlateSketch(ps);
}

// How long snapping a circle takes, in a sketch named by SNAP_TIMING_FILE,
// over the circle of its image at pixel SNAP_TIMING_AT (x,y,r); when asked.
TEST_CASE(snap_timing) {
    const char *file = getenv("SNAP_TIMING_FILE"), *at = getenv("SNAP_TIMING_AT");
    if(!file || !at) return;
    double x, y, r;
    CHECK_TRUE(sscanf(at, "%lf,%lf,%lf", &x, &y, &r) == 3);
    StubUndoMenus();
    CHECK_TRUE(SS.LoadFromFile(Platform::Path::From(file)));
    SS.AfterNewFile();
    auto now = []() { return std::chrono::steady_clock::now(); };
    auto ms = [](std::chrono::steady_clock::time_point since) {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - since).count();
    };
    Entity *image = NULL;
    for(Entity &e : SK.entity) if(e.type == Entity::Type::IMAGE) image = &e;
    CHECK_TRUE(image != NULL);
    hEntity himage = image->h;
    SS.GW.activeGroup = image->group;
    SS.snapToImage = true;
    ImagePlace place = ImagePlaceOf(image);
    double s = place.Scale();
    Point2d c = place.At(Point2d::From(x + 5, y - 4));

    auto t = now();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    fprintf(stderr, "generate all: %.0f ms\n", ms(t));

    SS.StartImageSnap();
    hRequest hr = SS.GW.AddRequest(Request::Type::CIRCLE);
    SK.GetRequest(hr)->workplane = SK.GetEntity(himage)->workplane;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SK.GetEntity(hr.entity(1))->PointForceTo(FromImagePlane(SK.GetEntity(himage), c));
    SK.GetEntity(hr.entity(64))->DistanceForceTo(1.06*r*s);
    SS.MarkGroupDirty(SK.GetRequest(hr)->group);
    t = now();
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    fprintf(stderr, "generate after drawing, as each drag does: %.0f ms\n", ms(t));

    SolveSpaceUI::ImageSnapMove move;
    t = now();
    bool found = SS.ImageSnapFor({ hr }, &move);
    fprintf(stderr, "finding the snap: %.1f ms (found %d)\n", ms(t), found);
    t = now();
    found = SS.ImageSnapFor({ hr }, &move);
    fprintf(stderr, "finding it again: %.1f ms\n", ms(t));

    t = now();
    SS.UndoRemember();
    fprintf(stderr, "remembering for undo: %.1f ms\n", ms(t));
    t = now();
    SS.SnapDrawnToImage({ hr });
    fprintf(stderr, "snapping, all told: %.1f ms\n", ms(t));
    t = now();
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    fprintf(stderr, "generate after the snap: %.0f ms\n", ms(t));
    SS.poseWalk.dirty = true;
    t = now();
    SS.UpdatePoseWalk();
    fprintf(stderr, "walking the poses: %.0f ms\n", ms(t));
}

// The pictures of fitting and snapping for the document of what's new, when
// asked to, by FEATURE_DOCS naming a directory.
static void DocsView(double cx, double cy, double scale) {
    SS.GW.offset    = In3d(Point2d::From(cx, cy)).ScaledBy(-1);
    SS.GW.projRight = Vector::From(1, 0, 0);
    SS.GW.projUp    = Vector::From(0, 1, 0);
    SS.GW.scale     = scale;
}

static void DocsShot(const char *name, int w, int h) {
    Test::WritePicture(Test::RenderGraphics(w, h), getenv("FEATURE_DOCS"), name);
}

// The plate sketched, with one hole a millimetre and a half from where its
// drawing has it, the drawing placed over it by eye.
static PlateSketch DocsPlate() {
    PlateSketch ps;
    StubUndoMenus();
    for(Request &r : SK.request) {
        if(r.type == Request::Type::LINE_SEGMENT) r.construction = true;
    }
    std::vector<ImageFitFeature> plate = Plate();
    plate[5] = Moved(plate[5], -1.5, 0);
    for(const ImageFitFeature &f : plate) ps.features.push_back(Draft(f));
    ps.drawing.width  = 900;
    ps.drawing.height = 700;
    ps.drawing.place  = PlaceOf(0.1, 0, -12, 54);
    ps.drawing.stroke = 2;
    ps.file = Platform::Path::From("C:/image_fit_docs/plate_drawing.png");
    SS.images[ps.file] = Draw(ps.drawing, CadDrawing());
    hRequest hr = SS.GW.AddRequest(Request::Type::IMAGE, /*rememberForUndo=*/false);
    SK.GetRequest(hr)->file = ps.file;
    SK.GetRequest(hr)->construction = true;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    ps.image = hr.entity(0);
    Point2d mid = Point2d::From(ps.drawing.width/2.0, ps.drawing.height/2.0);
    PlaceImage(SK.GetEntity(ps.image), Nudged(ps.drawing.place, mid, 14, -9, 1.03, 0.6));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return ps;
}

TEST_CASE(docs_fit_image) {
    const char *dir = getenv("FEATURE_DOCS");
    if(!dir) return;
    CHECK_LOAD("workplane.slvs");
    PlateSketch ps = DocsPlate();
    TextWindowShown shown;
    DocsView(33, 19, 8);
    DocsShot("fit_before.png", 760, 600);

    CHECK_TRUE(SS.FitImageToSketch(ps.image, {}));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    DocsShot("fit_after.png", 760, 600);
    // Close up, the hole that isn't where the drawing has it.
    DocsView(50, 8, 40);
    DocsShot("fit_off.png", 440, 300);
    std::shared_ptr<Pixmap> tw = Test::RenderTextGrid(&SS.TW, 560);
    int r0 = FindRow("FIT IMAGE TO SKETCH");
    CHECK_TRUE(r0 >= 0);
    int y0 = std::max(0, Test::RowTop(&SS.TW, r0) - 4);
    Test::WritePicture(Test::Crop(tw, 0, y0, 560, (int)tw->height - y0), dir, "fit_results.png");

    // Placed by two points: picked on the sketch, then on the image.
    PlaceImage(SK.GetEntity(ps.image),
               Nudged(ps.drawing.place, Point2d::From(450, 350), 120, 80, 0.85, 6));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.StartImageFitPicking();
    ImagePlace now = ImageNow(ps);
    auto onImage = [&](Point2d p) {
        return FromImagePlane(SK.GetEntity(ps.image), now.At(ps.drawing.place.PixelOf(p)));
    };
    SS.PickImageFitPoint(In3d(Point2d::From(8, 8)), ps.features[4]);
    SS.PickImageFitPoint(onImage(Point2d::From(8, 8)), {});
    SS.PickImageFitPoint(In3d(Point2d::From(52, 32)), ps.features[6]);
    // The last, as it's about to be clicked; clicking it would place the
    // image, and fit it.
    SS.imageFit.picked.push_back(InImagePlane(SK.GetEntity(ps.image),
                                              onImage(Point2d::From(52, 32))));
    DocsView(30, 18, 7);
    DocsShot("fit_two_points.png", 760, 560);
    SS.GW.ClearPending();
    SS.images.erase(ps.file);
    SS.imageFit = {};
}

TEST_CASE(docs_snap_to_image) {
    const char *dir = getenv("FEATURE_DOCS");
    if(!dir) return;
    CHECK_LOAD("workplane.slvs");
    Drawing dr = PlateDrawing();
    PlateSketch ps = MakeSnapSketch();
    (void)dr;
    // A hole drawn by eye, its radius being dragged: where it'll snap to, in
    // cyan.
    hRequest hr = DrawCircle(Point2d::From(52.6, 31.4), 3.5);
    SS.GW.AddToPending(hr);
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_NEW_RADIUS;
    SS.GW.pending.circle = hr.entity(0);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    DocsView(52, 32, 40);
    DocsShot("snap_ghost.png", 440, 340);
    std::vector<hRequest> drawn = SS.BeingDrawn();
    SS.GW.ClearPending();
    SS.SnapDrawnToImage(drawn);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    DocsShot("snap_done.png", 440, 340);

    // A line round a corner, as it's drawn: the segment being drawn, and
    // where it'll go.
    DocsView(5, 36, 32);
    SS.StartImageSnap();
    hRequest first = DrawLine(Point2d::From(0.25, 28), Point2d::From(0.2, 39.6));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.SnapDrawnToImage({ first });
    hRequest second = DrawLine(Where(first.entity(2)), Point2d::From(14, 40.3));
    Constraint::ConstrainCoincident(first.entity(2), second.entity(1));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.AddToPending(second);
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_NEW_LINE_POINT;
    SS.GW.pending.request = second;
    SS.GW.pending.point = second.entity(2);
    DocsShot("snap_corner.png", 560, 360);
    SS.GW.ClearPending();
    SS.SnapDrawnToImage({ second });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    DocsShot("snap_corner_done.png", 560, 360);
    ForgetPlateSketch(ps);
}
