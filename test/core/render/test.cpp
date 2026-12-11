#include "solvespace.h"

#include "harness.h"

// What's drawn found again as quickly however much there is: each stroke and
// fill by its print, the faces of a mesh in one pass; and the property
// browser and the motion window drawn again only when what they show changes.

namespace {

// A canvas that draws nothing, for what's kept of strokes and fills.
class Kept : public SurfaceRenderer {
public:
    void StartFrame() override {}
    void FlushFrame() override {}
    void FinishFrame() override {}
    std::shared_ptr<Pixmap> ReadFrame() override { return NULL; }
    void GetIdent(const char **, const char **, const char **) override {}
    bool CanOutputCurves() const override { return false; }
    bool CanOutputTriangles() const override { return true; }
    void OutputStart() override {}
    void OutputBezier(const SBezier &, hStroke) override {}
    void OutputTriangle(const STriangle &) override {}
    void OutputEnd() override {}
};

// Rows of text, as Printf would leave them; which, with no canvas to draw on,
// as when testing, it doesn't.
void ShowRows(TextGridWindow *w, int rows) {
    w->ClearScreen();
    for(int r = 0; r < rows; r++) {
        std::string line = ssprintf("row %d of what's shown, and more of it", r);
        for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
            w->text[r][c] = (c < (int)line.size()) ? line[c] : ' ';
            w->meta[r][c].fg = 'd';
            w->meta[r][c].bg = 'd';
            w->meta[r][c].bgRgb = {};
            w->meta[r][c].link = TextGridWindow::NOT_A_LINK;
            w->meta[r][c].data = 0;
            w->meta[r][c].f = NULL;
            w->meta[r][c].h = NULL;
        }
        w->top[r] = 2 * r;
    }
    w->rows = rows;
}

Canvas::Stroke StrokeOf(RgbaColor color, double width) {
    Canvas::Stroke s = {};
    s.layer = Canvas::Layer::NORMAL;
    s.zIndex = 1;
    s.color = color;
    s.width = width;
    s.unit = Canvas::Unit::PX;
    s.stipplePattern = StipplePattern::CONTINUOUS;
    s.stippleScale = 1;
    return s;
}

}

TEST_CASE(strokes_and_fills_are_found_again_by_what_they_are) {
    Kept kept;
    std::vector<Canvas::hStroke> made;
    for(int i = 0; i < 300; i++) {
        made.push_back(kept.GetStroke(StrokeOf(RGBi(i % 256, i / 256, 7), 1 + i % 3)));
    }
    CHECK_TRUE(kept.strokes.n == 300);
    // Each the same as it was made, and none made again.
    bool same = true;
    for(int i = 0; i < 300; i++) {
        same = same && kept.GetStroke(StrokeOf(RGBi(i % 256, i / 256, 7), 1 + i % 3)).v ==
                       made[i].v;
    }
    CHECK_TRUE(same);
    CHECK_TRUE(kept.strokes.n == 300);
    // Nought is nought, whichever its sign, as Equals has it.
    Canvas::hStroke plus = kept.GetStroke(StrokeOf(RGBi(1, 2, 3), 0.0));
    Canvas::hStroke minus = kept.GetStroke(StrokeOf(RGBi(1, 2, 3), -0.0));
    CHECK_TRUE(plus.v == minus.v);
    // Anything different, different.
    Canvas::Stroke other = StrokeOf(RGBi(1, 2, 3), 0.0);
    other.stippleScale = 2;
    CHECK_TRUE(kept.GetStroke(other).v != plus.v);
    other = StrokeOf(RGBi(1, 2, 3), 0.0);
    other.zIndex = 2;
    CHECK_TRUE(kept.GetStroke(other).v != plus.v);

    // Fills too, a texture told apart by which it is.
    Canvas::Fill fill = {};
    fill.color = RGBi(10, 20, 30);
    Canvas::hFill plain = kept.GetFill(fill);
    fill.texture = Pixmap::Create(Pixmap::Format::RGBA, 2, 2);
    Canvas::hFill textured = kept.GetFill(fill);
    CHECK_TRUE(plain.v != textured.v);
    CHECK_TRUE(kept.GetFill(fill).v == textured.v);
    fill.texture = NULL;
    CHECK_TRUE(kept.GetFill(fill).v == plain.v);

    // And cleared, all made again from the first.
    kept.Clear();
    CHECK_TRUE(kept.strokes.n == 0);
    Canvas::hStroke again = kept.GetStroke(StrokeOf(RGBi(1, 2, 3), 0.0));
    CHECK_TRUE(again.v == 1);
    CHECK_TRUE(kept.GetStroke(StrokeOf(RGBi(1, 2, 3), 0.0)).v == 1);
    CHECK_TRUE(kept.strokes.n == 1);
}

TEST_CASE(faces_drawn_are_the_triangles_of_those_faces) {
    // Six faces of two triangles each, and three of them drawn: in the
    // mesh's order, each once; each in its own colour, with none filled in.
    SMesh m = {};
    for(uint32_t f = 1; f <= 6; f++) {
        for(int k = 0; k < 2; k++) {
            STriangle t = {};
            t.meta.face = f;
            t.meta.color = RGBi((int)f, 0, 0);
            t.a = Vector::From(f, k, 0);
            t.b = Vector::From(f + 1, k, 0);
            t.c = Vector::From(f, k + 1, 0);
            m.AddTriangle(&t);
        }
    }
    Camera camera = {};
    camera.width = 100;
    camera.height = 100;
    camera.scale = 1;
    camera.pixelRatio = 1;
    camera.projRight = Vector::From(1, 0, 0);
    camera.projUp = Vector::From(0, 1, 0);
    Kept kept;
    kept.SetCamera(camera);
    Canvas::Fill fill = {};
    fill.layer = Canvas::Layer::NORMAL;
    kept.DrawFaces(m, { 5, 2, 4 }, kept.GetFill(fill));
    std::string faces;
    for(const STriangle &t : kept.mesh.l) faces += ssprintf("%d ", (int)t.meta.color.red);
    CHECK_EQ_STR(faces, "2 2 4 4 5 5 ");
    m.Clear();
}

TEST_CASE(what_the_motion_window_shows_is_told_by_its_print) {
    MotionWindow &mw = SS.MW;
    ShowRows(&mw, 50);
    uint64_t was = mw.ShownPrint();
    CHECK_TRUE(mw.ShownPrint() == was);
    // A character changed, or a colour, or where a row is.
    mw.text[20][3] = 'x';
    uint64_t changed = mw.ShownPrint();
    CHECK_TRUE(changed != was);
    mw.meta[20][3].fg = 'r';
    CHECK_TRUE(mw.ShownPrint() != changed);
    changed = mw.ShownPrint();
    mw.meta[30][1].bgRgb = RGBi(1, 2, 3);
    CHECK_TRUE(mw.ShownPrint() != changed);
    changed = mw.ShownPrint();
    mw.top[40]++;
    CHECK_TRUE(mw.ShownPrint() != changed);
    changed = mw.ShownPrint();
    mw.scrollPos++;
    CHECK_TRUE(mw.ShownPrint() != changed);
    mw.scrollPos--;
    CHECK_TRUE(mw.ShownPrint() == changed);
    mw.ClearScreen();
}

TEST_CASE(what_the_property_browser_draws_is_told_by_its_print) {
    TextWindow &tw = SS.TW;
    ShowRows(&tw, 40);
    // As scrolled to the top of a window of 30 rows.
    int halfRowsWere = tw.halfRows, scrollPosWas = tw.scrollPos;
    tw.scrollPos = 0;
    tw.halfRows = 60;
    uint64_t was = tw.ShownPrint();
    CHECK_TRUE(tw.ShownPrint() == was);
    // Its text, the link under the mouse, an icon, and the colour picker,
    // each changed and put back.
    tw.text[10][2] = 'q';
    CHECK_TRUE(tw.ShownPrint() != was);
    tw.text[10][2] = 'o';
    tw.meta[10][2].link = 'f';
    CHECK_TRUE(tw.ShownPrint() != was);
    ShowRows(&tw, 40);
    CHECK_TRUE(tw.ShownPrint() == was);
    tw.hoveredRow = 3;
    tw.hoveredCol = 4;
    uint64_t hovered = tw.ShownPrint();
    CHECK_TRUE(hovered != was);
    tw.hoveredRow = tw.hoveredCol = 0;
    uint64_t unhovered = tw.ShownPrint();
    SS.GW.showWorkplanes = !SS.GW.showWorkplanes;
    CHECK_TRUE(tw.ShownPrint() != unhovered);
    SS.GW.showWorkplanes = !SS.GW.showWorkplanes;
    CHECK_TRUE(tw.ShownPrint() == unhovered);
    unsigned constraintsWere = (unsigned)SS.GW.showConstraints;
    SS.GW.showConstraints = GraphicsWindow::ShowConstraintMode::SCM_NOSHOW;
    uint64_t noConstraints = tw.ShownPrint();
    SS.GW.showConstraints = GraphicsWindow::ShowConstraintMode::SCM_SHOW_DIM;
    CHECK_TRUE(tw.ShownPrint() != noConstraints);
    SS.GW.showConstraints = (GraphicsWindow::ShowConstraintMode)constraintsWere;
    CHECK_TRUE(tw.ShownPrint() == unhovered);
    tw.editControl.colorPicker.show = true;
    uint64_t picker = tw.ShownPrint();
    CHECK_TRUE(picker != unhovered);
    tw.editControl.colorPicker.h += 0.25;
    CHECK_TRUE(tw.ShownPrint() != picker);
    tw.editControl.colorPicker.h -= 0.25;
    tw.editControl.colorPicker.show = false;
    CHECK_TRUE(tw.ShownPrint() == unhovered);
    // A row below the window, not drawn, changed: nothing drawn is; but
    // scrolled down to, it is.
    tw.text[35][0] = 'z';
    CHECK_TRUE(tw.ShownPrint() == unhovered);
    tw.scrollPos = 20;
    uint64_t scrolled = tw.ShownPrint();
    tw.text[35][0] = 'r';
    CHECK_TRUE(tw.ShownPrint() != scrolled);
    tw.scrollPos = scrollPosWas;
    tw.halfRows = halfRowsWere;
    tw.ClearScreen();
}
