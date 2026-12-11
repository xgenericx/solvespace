#include "solvespace.h"
#include "bridge.h"

#include "harness.h"
// Of the bridge's tests' own fixture too, which this one's isn't.
#pragma GCC diagnostic ignored "-Wunused-function"
#include "../bridge/bridgetest.h"

// The bridge's actions on styles, and the configuration's choices, done as
// the user does them, by clicking the link, on one load, and by the action,
// or the setting, on another; and what each did is the same. two_points.slvs
// is two points 10 mm apart, c:1, in a workplane, in g:2.

// Where the link that calls f with that link is, as click takes it, @row:col;
// or "" if it isn't shown.
static std::string LinkAt(TextGridWindow::LinkFunction *f, int link) {
    for(int r = 0; r < SS.TW.rows && r < TextGridWindow::MAX_ROWS; r++) {
        for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
            const auto &m = SS.TW.meta[r][c];
            if(m.f == f && m.link == link) return ssprintf("@%d:%d", r, c);
        }
    }
    return "";
}

static bool Click(TextGridWindow::LinkFunction *f, int link) {
    std::string at = LinkAt(f, link);
    if(at.empty()) return false;
    return Has(SS.bridge.Answer("90 click property " + at), "\"ok\": true");
}

static void ShowStyle(hStyle hs) {
    TextWindow::ScreenShowStyleInfo(0, hs.v);
    SS.TW.Show();
}

static std::string H(hStyle hs) {
    return ssprintf("s:%x", hs.v);
}

TEST_CASE(a_custom_style_made_and_deleted) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    // As the user does it: made from the list, and deleted from its page.
    int styles = SK.style.n;
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_STYLES);
    SS.TW.Show();
    CHECK_TRUE(Click(&TextWindow::ScreenCreateCustomStyle, 'l'));
    CHECK_TRUE(SK.style.n == styles + 1);
    hStyle clicked = { (uint32_t)SK.style.MaximumId() };
    CHECK_TRUE(clicked.v >= Style::FIRST_CUSTOM);
    CHECK_EQ_STR(Style::Get(clicked)->name, "new-custom-style");
    ShowStyle(clicked);
    int undos = SS.undo.cnt;
    CHECK_TRUE(Click(&TextWindow::ScreenDeleteStyle, 'l'));
    CHECK_TRUE(SK.style.FindByIdNoOops(clicked) == NULL);
    CHECK_TRUE(SS.undo.cnt == undos + 1);
    CHECK_TRUE(SS.TW.shown.screen == TextWindow::Screen::LIST_OF_STYLES);

    CHECK_LOAD("two_points.slvs");
    Windows again;
    undos = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("1 act new-style scaffold lines");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(Has(answer, "\"h\": \"" + H(clicked) + "\""));
    CHECK_TRUE(Has(answer, "\"name\": \"scaffold lines\""));
    CHECK_TRUE(SS.undo.cnt == undos + 1);
    CHECK_TRUE(Has(SS.bridge.Answer("2 act new-style"), "\"name\": \"new-custom-style\""));
    hStyle second = { (uint32_t)SK.style.MaximumId() };
    // Its page, shown, goes with it, as the link does.
    ShowStyle(clicked);
    answer = SS.bridge.Answer("3 act delete-style " + H(clicked));
    CHECK_TRUE(Has(answer, "\"deleted\": true"));
    CHECK_TRUE(SK.style.FindByIdNoOops(clicked) == NULL);
    CHECK_TRUE(SS.TW.shown.screen == TextWindow::Screen::LIST_OF_STYLES);
    // Not one every sketch has, whose page doesn't offer it; nor one that
    // isn't there.
    hStyle construction = { Style::CONSTRUCTION };
    CHECK_TRUE(Has(SS.bridge.Answer("4 act delete-style " + H(construction)),
                   "doesn't offer deleting it"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 act delete-style " + H(clicked)), "there's no"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 act delete-style"), "act delete-style s:<style>"));
    // And undone, one step at a time.
    SS.bridge.Answer("7 undo");
    CHECK_TRUE(SK.style.FindByIdNoOops(clicked) != NULL);
    CHECK_EQ_STR(Style::Get(clicked)->name, "scaffold lines");
    SS.bridge.Answer("8 undo");
    CHECK_TRUE(SK.style.FindByIdNoOops(second) == NULL);
}

TEST_CASE(a_stipple_pattern_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hStyle hs = { Style::CONSTRUCTION };
    ShowStyle(hs);
    int undos = SS.undo.cnt;
    // The third of them, dashed, as its radio button is told.
    CHECK_TRUE(Click(&TextWindow::ScreenChangeStylePatternType,
                     (int)StipplePattern::DASH + 1));
    CHECK_TRUE(Style::Get(hs)->stippleType == StipplePattern::DASH);
    // Remembered to undo, as the link didn't, before.
    CHECK_TRUE(SS.undo.cnt == undos + 1);

    CHECK_LOAD("two_points.slvs");
    Windows again;
    undos = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("1 act set-style-stipple " + H(hs) + " dash");
    CHECK_TRUE(Has(answer, "\"stipple\": \"dash\""));
    CHECK_TRUE(Style::Get(hs)->stippleType == StipplePattern::DASH);
    CHECK_TRUE(SS.undo.cnt == undos + 1);
    SS.bridge.Answer("2 act set-style-stipple " + H(hs) + " dash-dot-dot");
    CHECK_TRUE(Style::Get(hs)->stippleType == StipplePattern::DASH_DOT_DOT);
    CHECK_TRUE(Has(SS.bridge.Answer("3 act set-style-stipple " + H(hs) + " wavy"),
                   "continuous|short-dash|dash"));
    SS.bridge.Answer("4 undo");
    CHECK_TRUE(Style::Get(hs)->stippleType == StipplePattern::DASH);
    SS.bridge.Answer("5 undo");
    CHECK_TRUE(Style::Get(hs)->stippleType == StipplePattern::CONTINUOUS);
}

TEST_CASE(a_styles_choices_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    // In mm, to begin with, as a new one isn't.
    hStyle hs = { Style::CreateCustomStyle() };
    Style::Get(hs)->widthAs = Style::Get(hs)->textHeightAs = Style::UnitsAs::MM;
    ShowStyle(hs);
    double width = Style::Get(hs)->width, height = Style::Get(hs)->textHeight;
    for(char link : { 'W', 'G', 'e', 'v', 'f', 'R', 'T' }) {
        int undos = SS.undo.cnt;
        CHECK_TRUE(Click(&TextWindow::ScreenChangeStyleYesNo, link));
        CHECK_TRUE(SS.undo.cnt == undos + 1);
        SS.TW.Show();
    }
    Style clicked = *Style::Get(hs);
    CHECK_TRUE(clicked.widthAs == Style::UnitsAs::PIXELS);
    CHECK_TRUE(clicked.textHeightAs == Style::UnitsAs::PIXELS);
    CHECK_EQ_EPS(clicked.width, width * SS.GW.scale);
    CHECK_EQ_EPS(clicked.textHeight, height * SS.GW.scale);
    CHECK_TRUE((uint32_t)clicked.textOrigin ==
               ((uint32_t)Style::TextOrigin::RIGHT | (uint32_t)Style::TextOrigin::TOP));

    CHECK_LOAD("two_points.slvs");
    Windows again;
    hs = { Style::CreateCustomStyle() };
    Style::Get(hs)->widthAs = Style::Get(hs)->textHeightAs = Style::UnitsAs::MM;
    std::string h = H(hs);
    int undos = SS.undo.cnt;
    CHECK_TRUE(Has(SS.bridge.Answer("1 act set-style-units " + h + " width pixels"),
                   "\"widthUnits\": \"pixels\""));
    SS.bridge.Answer("2 act set-style-units " + h + " text-height pixels");
    SS.bridge.Answer("3 act set-style-option " + h + " exportable " +
                     (clicked.exportable ? "on" : "off"));
    SS.bridge.Answer("4 act set-style-option " + h + " visible " +
                     (clicked.visible ? "on" : "off"));
    SS.bridge.Answer("5 act set-style-option " + h + " filled " +
                     (clicked.filled ? "on" : "off"));
    SS.bridge.Answer("6 act set-style-text-origin " + h + " right");
    std::string answer = SS.bridge.Answer("7 act set-style-text-origin " + h + " top");
    CHECK_TRUE(Has(answer, "\"textOrigin\": [\"right\", \"top\"]"));
    CHECK_TRUE(SS.undo.cnt == undos + 7);
    Style *s = Style::Get(hs);
    CHECK_TRUE(s->widthAs == clicked.widthAs && s->textHeightAs == clicked.textHeightAs);
    CHECK_EQ_EPS(s->width, clicked.width);
    CHECK_EQ_EPS(s->textHeight, clicked.textHeight);
    CHECK_EQ_EPS(s->stippleScale, clicked.stippleScale);
    CHECK_TRUE(s->exportable == clicked.exportable && s->visible == clicked.visible &&
               s->filled == clicked.filled && s->textOrigin == clicked.textOrigin);
    // The middle, either way, is neither.
    SS.bridge.Answer("8 act set-style-text-origin " + h + " center");
    CHECK_TRUE(Has(SS.bridge.Answer("9 act set-style-text-origin " + h + " middle"),
                   "\"textOrigin\": [\"center\", \"middle\"]"));
    CHECK_TRUE(Style::Get(hs)->textOrigin == Style::TextOrigin::NONE);
    // Back to mm, the size it's drawn at kept.
    SS.bridge.Answer("10 act set-style-units " + h + " width mm");
    CHECK_EQ_EPS(Style::Get(hs)->width, width);
    // And one undo, one step.
    SS.bridge.Answer("11 undo");
    CHECK_TRUE(Style::Get(hs)->widthAs == Style::UnitsAs::PIXELS);

    // One every sketch has may only be exported or not, as its page has it.
    hStyle construction = { Style::CONSTRUCTION };
    std::string c = H(construction);
    CHECK_TRUE(Has(SS.bridge.Answer("12 act set-style-option " + c + " exportable on"),
                   "\"exportable\": true"));
    CHECK_TRUE(Style::Get(construction)->exportable);
    CHECK_TRUE(Has(SS.bridge.Answer("13 act set-style-option " + c + " visible off"),
                   "doesn't offer whether it's shown"));
    CHECK_TRUE(Has(SS.bridge.Answer("14 act set-style-option " + c + " filled on"),
                   "doesn't offer filling its contours"));
    CHECK_TRUE(Has(SS.bridge.Answer("15 act set-style-units " + c + " width pixels"),
                   "doesn't offer its units"));
    CHECK_TRUE(Has(SS.bridge.Answer("16 act set-style-text-origin " + c + " left"),
                   "doesn't offer where its text is put from"));
    CHECK_TRUE(Has(SS.bridge.Answer("17 act set-style-option " + h + " shiny on"),
                   "exportable|visible|filled on|off"));
    CHECK_TRUE(Has(SS.bridge.Answer("18 act set-style-units " + h + " width inches"),
                   "width|text-height mm|pixels"));
}

// A style's units changed at the zoom given, as a sandbox's journal gives it,
// not the view's, which is answered when none is given; and a click on the
// units link answers the zoom it was done at, for the journal to record.
TEST_CASE(style_units_at_the_zoom_given) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hStyle hs = { Style::CreateCustomStyle() };
    Style::Get(hs)->widthAs = Style::Get(hs)->textHeightAs = Style::UnitsAs::MM;
    double width = Style::Get(hs)->width, height = Style::Get(hs)->textHeight;
    std::string h = H(hs);
    double zoom = SS.GW.scale;
    std::string answer = SS.bridge.Answer("1 act set-style-units " + h + " width pixels");
    CHECK_TRUE(Has(answer, "\"widthUnits\": \"pixels\""));
    CHECK_TRUE(Has(answer, "\"scale\": " + ssprintf("%.17g", zoom)));
    CHECK_EQ_EPS(Style::Get(hs)->width, width * zoom);
    // At another zoom than the view's: as at that.
    answer = SS.bridge.Answer("2 act set-style-units " + h + " text-height pixels 2.5");
    CHECK_TRUE(Has(answer, "\"scale\": 2.5"));
    CHECK_EQ_EPS(Style::Get(hs)->textHeight, height * 2.5);
    CHECK_TRUE(SS.GW.scale == zoom);
    SS.bridge.Answer("3 act set-style-units " + h + " width mm 4");
    CHECK_EQ_EPS(Style::Get(hs)->width, width * zoom / 4);
    for(const char *bad : { "0", "-1", "big", "inf" }) {
        CHECK_TRUE(Has(SS.bridge.Answer(std::string("4 act set-style-units ") + h +
                                        " width pixels " + bad),
                       "is a number of pixels to the mm"));
    }
    CHECK_TRUE(Style::Get(hs)->widthAs == Style::UnitsAs::MM);
    // By its link: the zoom answered with what was clicked.
    ShowStyle(hs);
    answer = SS.bridge.Answer("5 click property id:change-style-yes-no.W:" +
                              ssprintf("%x", hs.v));
    CHECK_TRUE(Has(answer, "\"scale\": " + ssprintf("%.17g", zoom)));
    CHECK_TRUE(Style::Get(hs)->widthAs == Style::UnitsAs::PIXELS);
    ShowStyle(hs);
    answer = SS.bridge.Answer("6 click property id:change-style-yes-no.e:" +
                              ssprintf("%x", hs.v));
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_FALSE(Has(answer, "\"scale\""));
}

TEST_CASE(factory_default_styles_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hStyle hs = { Style::CONSTRUCTION };
    RgbaColor background = SS.backgroundColor;
    SS.bridge.Answer("1 act set-style-color " + H(hs) + " line #ff8000");
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_STYLES);
    SS.TW.Show();
    int undos = SS.undo.cnt;
    CHECK_TRUE(Click(&TextWindow::ScreenLoadFactoryDefaultStyles, 'l'));
    RgbaColor clicked = Style::Get(hs)->color;
    CHECK_FALSE(clicked.red == 255 && clicked.green == 128);
    CHECK_TRUE(SS.undo.cnt == undos + 1);

    CHECK_LOAD("two_points.slvs");
    Windows again;
    SS.bridge.Answer("2 act set-style-color " + H(hs) + " line #ff8000");
    undos = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("3 act factory-default-styles");
    CHECK_TRUE(Has(answer, "\"h\": \"" + H(hs) + "\""));
    CHECK_TRUE(Style::Get(hs)->color.Equals(clicked));
    CHECK_TRUE(SS.undo.cnt == undos + 1);
    CHECK_TRUE(Has(SS.bridge.Answer("4 act factory-default-styles now"),
                   "act factory-default-styles"));
    // Undone as the styles are; the background, a setting, isn't.
    SS.bridge.Answer("5 undo");
    CHECK_TRUE(Style::Get(hs)->color.red == 255 && Style::Get(hs)->color.green == 128);
    SS.backgroundColor = background;
    Style::LoadFactoryDefaults();
    SS.backgroundColor = background;
}

// The background, which the factory defaults make black, is the user's
// setting: in their SolveSpace, left to them, as config set leaves it, while
// they don't let tools change their settings; but the styles put back, if
// it's black already.
TEST_CASE(factory_default_styles_leave_the_users_background) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    RgbaColor background = SS.backgroundColor;
    bool may = ForTool::ToolsMaySetConfig(), headless = SS.bridge.headless;
    SS.bridge.headless = false;
    ForTool::SetToolsMaySetConfig(false);
    SS.backgroundColor = RGBi(255, 255, 255);
    int undos = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("1 act factory-default-styles");
    bool refused = Has(answer, "\"ok\": false") && Has(answer, "left to them");
    bool white = SS.backgroundColor.Equals(RGBi(255, 255, 255));
    bool nothing = (SS.undo.cnt == undos);
    SS.backgroundColor = RGBi(0, 0, 0);
    bool black = Has(SS.bridge.Answer("2 act factory-default-styles"), "\"ok\": true");
    ForTool::SetToolsMaySetConfig(true);
    SS.backgroundColor = RGBi(255, 255, 255);
    bool let = Has(SS.bridge.Answer("3 act factory-default-styles"), "\"ok\": true") &&
               SS.backgroundColor.Equals(RGBi(0, 0, 0));
    ForTool::SetToolsMaySetConfig(may);
    SS.bridge.headless = headless;
    SS.backgroundColor = background;
    CHECK_TRUE(refused);
    CHECK_TRUE(white);
    CHECK_TRUE(nothing);
    CHECK_TRUE(black);
    CHECK_TRUE(let);
}

TEST_CASE(a_style_assigned_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hRequest line = DrawLine("0 -10 0", "20 -10 0");
    CHECK_TRUE(line.v != 0);
    hStyle hs = { Style::CreateCustomStyle() };
    // Its page shown, which unselects all, as its link does; then what's to
    // be given it selected, and the page shown with it.
    ShowStyle(hs);
    SS.bridge.Answer(ssprintf("2 select e:%x", line.entity(0).v));
    SS.TW.Show();
    int undos = SS.undo.cnt;
    CHECK_TRUE(Click(&TextWindow::ScreenAssignSelectionToStyle, 'l'));
    CHECK_TRUE(SK.GetRequest(line)->style == hs);
    CHECK_TRUE(SS.undo.cnt == undos + 1);
    CHECK_TRUE(SS.GW.selection.IsEmpty());

    CHECK_LOAD("two_points.slvs");
    Windows again;
    line = DrawLine("0 -10 0", "20 -10 0");
    hs = { Style::CreateCustomStyle() };
    std::string e = ssprintf("e:%x", line.entity(0).v);
    undos = SS.undo.cnt;
    std::string answer = SS.bridge.Answer("3 act assign-style " + H(hs) + " " + e);
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(Has(answer, "\"given\": [{\"h\": \"" + e + "\""));
    CHECK_TRUE(SK.GetRequest(line)->style == hs);
    CHECK_TRUE(SS.undo.cnt == undos + 1);
    // What's selected, with none given; and none.
    SS.bridge.Answer("4 select " + e);
    CHECK_TRUE(Has(SS.bridge.Answer("5 act assign-style none"), "\"style\": null"));
    CHECK_TRUE(SK.GetRequest(line)->style.v == 0);
    // Not one every sketch has, nor what can't be given one, nor nothing;
    // and what was selected left so.
    hStyle construction = { Style::CONSTRUCTION };
    CHECK_TRUE(Has(SS.bridge.Answer("6 act assign-style " + H(construction) + " " + e),
                   "doesn't offer giving it to what's drawn"));
    SS.bridge.Answer("7 select " + e);
    CHECK_TRUE(Has(SS.bridge.Answer("8 act assign-style " + H(hs) + " e:40000"),
                   "none of those can be given a style"));
    CHECK_TRUE(SS.GW.IsSelected(line.entity(0)));
    SS.bridge.Answer("9 clear-selection");
    CHECK_TRUE(Has(SS.bridge.Answer("10 act assign-style " + H(hs)),
                   "nothing that's selected can be given a style"));
    CHECK_TRUE(Has(SS.bridge.Answer("11 act assign-style " + H(hs) + " r:1"),
                   "only entities and constraints"));
    SS.bridge.Answer("12 undo");
    CHECK_TRUE(SK.GetRequest(line)->style == hs);
}

// What's derived from another can't be given a style: refused, nothing given
// it, with nothing to undo; as the menu does it, given only what can be, and
// nothing to undo if that's nothing.
TEST_CASE(a_style_not_given_what_is_derived) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    hRequest line = DrawLine("0 -10 0", "20 -10 0");
    SS.bridge.Answer(ssprintf("1 select e:%x", line.entity(0).v));
    SS.bridge.Answer("2 command step-translating");
    hGroup copies = SS.GW.activeGroup;
    hEntity derived = {};
    for(const Entity &e : SK.entity) {
        if(e.group == copies && e.type == Entity::Type::LINE_SEGMENT) derived = e.h;
    }
    CHECK_TRUE(derived.v != 0);
    hStyle hs = { Style::CreateCustomStyle() };
    std::string d = ssprintf("e:%x", derived.v), e = ssprintf("e:%x", line.entity(0).v);
    int undos = SS.undo.cnt;
    CHECK_TRUE(Has(SS.bridge.Answer("3 act assign-style " + H(hs) + " " + d),
                   "what's derived from another can't be given a style"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 act assign-style " + H(hs) + " " + d + " " + e),
                   "what's derived from another can't be given a style"));
    CHECK_TRUE(SK.GetRequest(line)->style.v == 0);
    CHECK_TRUE(SS.undo.cnt == undos);
    SS.bridge.Answer("5 select " + d);
    Style::AssignSelectionToStyle(hs.v);
    CHECK_TRUE(SS.undo.cnt == undos);
}

// The configuration's choices that are on or off, by their links, and by
// config: the same, and each put back as it was.
TEST_CASE(configuration_choices_as_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    const struct {
        const char                 *name;
        bool                       *on;
        TextGridWindow::LinkFunction *f;
        int                         link;
    } choices[] = {
        { "show-full-file-path",     &SS.showFullFilePath,
          &TextWindow::ScreenChangeShowFullFilePath, 'l' },
        { "fix-export-colors",       &SS.fixExportColors,
          &TextWindow::ScreenChangeFixExportColors, 'l' },
        { "export-background-color", &SS.exportBackgroundColor,
          &TextWindow::ScreenChangeExportBackgroundColor, 'l' },
        { "back-faces",              &SS.drawBackFaces,
          &TextWindow::ScreenChangeBackFaces, 'l' },
        { "show-contour-areas",      &SS.showContourAreas,
          &TextWindow::ScreenChangeShowContourAreas, 'l' },
        { "export-pwl-curves",       &SS.exportPwlCurves,
          &TextWindow::ScreenChangePwlCurves, 'l' },
        { "export-shaded-triangles", &SS.exportShadedTriangles,
          &TextWindow::ScreenChangeShadedTriangles, 'l' },
    };
    double offset = SS.exportOffset;
    SS.exportOffset = 0;
    for(const auto &c : choices) {
        bool was = *c.on;
        SS.TW.GoToScreen(TextWindow::Screen::CONFIGURATION);
        SS.TW.Show();
        CHECK_TRUE(Click(c.f, c.link));
        CHECK_TRUE(*c.on == !was);
        std::string set = std::string("1 config set ") + c.name + (was ? " on" : " off");
        std::string answer = SS.bridge.Answer(set);
        CHECK_TRUE(Has(answer, ssprintf("\"%s\": %s", c.name, was ? "true" : "false")));
        CHECK_TRUE(*c.on == was);
        if(*c.on != was) fprintf(stderr, "%s isn't as it was\n", c.name);
    }
    // The canvas's size, fixed or by margins, by its two links.
    bool automatic = SS.exportCanvasSizeAuto;
    SS.TW.GoToScreen(TextWindow::Screen::CONFIGURATION);
    SS.TW.Show();
    CHECK_TRUE(Click(&TextWindow::ScreenChangeCanvasSizeAuto, automatic ? 'f' : 't'));
    CHECK_TRUE(SS.exportCanvasSizeAuto == !automatic);
    SS.bridge.Answer(std::string("2 config set canvas-size-auto ") + (automatic ? "on" : "off"));
    CHECK_TRUE(SS.exportCanvasSizeAuto == automatic);
    CHECK_TRUE(Has(SS.bridge.Answer("3 config set back-faces maybe"), "back-faces is on or off"));
    SS.exportOffset = offset;
}

TEST_CASE(turntable_navigation_turns_the_view_at_once) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    bool was = SS.turntableNav;
    SS.bridge.Answer("1 config set turntable-navigation off");
    SS.bridge.Answer("2 view set projRight 1 0 0 projUp 0 1 0");
    // Turned on, Z is up, as the link would turn it, but at once.
    std::string answer = SS.bridge.Answer("3 config set turntable-navigation on");
    CHECK_TRUE(Has(answer, "\"turntable-navigation\": true"));
    CHECK_TRUE(SS.GW.projUp.Equals(Vector::From(0, 0, 1)));
    CHECK_TRUE(SS.GW.projRight.Equals(Vector::From(-1, 0, 0)));
    // On already, the view's left as it is.
    SS.bridge.Answer("4 view set projRight 1 0 0 projUp 0 1 0");
    SS.bridge.Answer("5 config set turntable-navigation on");
    CHECK_TRUE(SS.GW.projUp.Equals(Vector::From(0, 1, 0)));
    // And off, it's left too.
    SS.bridge.Answer("6 config set turntable-navigation off");
    CHECK_TRUE(SS.GW.projUp.Equals(Vector::From(0, 1, 0)));
    SS.turntableNav = was;
}

TEST_CASE(the_view_at_full_scale) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.bridge.Answer("1 view zoom 3");
    std::string answer = SS.bridge.Answer("2 view full-scale");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    // As the view's page has it: a mm on the screen a mm, at 96 pixels an
    // inch.
    CHECK_EQ_EPS(SS.GW.scale, 96 / 25.4);
    CHECK_TRUE(Has(SS.bridge.Answer("3 view full-scale 2"), "view full-scale"));
}
