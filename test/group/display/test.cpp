#include <chrono>
#include "solvespace.h"

#include "harness.h"

// Points, normals, construction and workplanes, shown or not by the group
// they're of, its own way, over the toolbar; or, as before, as the toolbar
// has them.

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

static Group *G() {
    return SK.GetGroup(SS.GW.activeGroup);
}

static hRequest AddLine(Vector a, Vector b) {
    hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(hr.entity(1))->PointForceTo(a);
    SK.GetEntity(hr.entity(2))->PointForceTo(b);
    return hr;
}

static bool Shown(hEntity he) {
    return SK.GetEntity(he)->IsVisible();
}

// The toolbar's toggles, as they were, put back after, so that what's drawn
// in the tests after is as it would be.
struct Toolbar {
    bool points, normals, construction, workplanes;
    Toolbar() {
        points       = SS.GW.showPoints;
        normals      = SS.GW.showNormals;
        construction = SS.GW.showConstruction;
        workplanes   = SS.GW.showWorkplanes;
        Set(true, true, true, false);
    }
    ~Toolbar() { Set(points, normals, construction, workplanes); }
    static void Set(bool p, bool n, bool c, bool w) {
        SS.GW.showPoints       = p;
        SS.GW.showNormals      = n;
        SS.GW.showConstruction = c;
        SS.GW.showWorkplanes   = w;
    }
};

// The fixture's sketch in a workplane, A, its second line made construction;
// and after it, active, a sketch in 3d, B, with a line of its own.
struct Two {
    hGroup   a, b;
    hEntity  pointA, constructionA, lineA, normalA, workplaneA;
    hEntity  pointB;
};

static Two Setup() {
    StubUndoMenus();
    Two t = {};
    t.a = SS.GW.activeGroup;
    SK.GetRequest(hRequest{ 5 })->construction = true;
    t.lineA = hRequest{ 4 }.entity(0);
    t.pointA = hRequest{ 4 }.entity(1);
    t.constructionA = hRequest{ 5 }.entity(0);

    Group g = {};
    g.type = Group::Type::DRAWING_3D;
    g.name = "sketch-in-3d";
    g.visible = true;
    g.color = RGBi(100, 100, 100);
    g.scale = 1;
    g.order = G()->order + 1;
    SK.group.AddAndAssignId(&g);
    t.b = g.h;
    SS.GW.activeGroup = t.b;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    G()->Activate();
    t.pointB = AddLine(Vector::From(0, 0, 5), Vector::From(10, 0, 5)).entity(1);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    for(const Entity &e : SK.entity) {
        if(e.group != t.a) continue;
        if(e.IsNormal()) t.normalA = e.h;
        if(e.IsWorkplane() && !e.h.isFromRequest()) t.workplaneA = e.h;
    }
    return t;
}

static std::string RowText(TextGridWindow *w, int r) {
    std::string s;
    for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
        uint32_t ch = w->text[r][c];
        s += (ch < 0x80 && ch != 0) ? (char)ch : ' ';
    }
    return s;
}
static int FindRow(TextWindow *w, const std::string &what, const std::string &also = "") {
    for(int r = 0; r < w->rows; r++) {
        std::string row = RowText(w, r);
        if(row.find(what) != std::string::npos && row.find(also) != std::string::npos) return r;
    }
    return -1;
}

// The Property Browser drawn, while it's looked at; and after, as it was.
struct PageShown {
    PageShown() { SS.TW.canvas = std::make_shared<CairoPixmapRenderer>(); }
    ~PageShown() {
        SS.TW.canvas = nullptr;
        SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    }
};

static void ShowGroupPage(hGroup hg) {
    SS.TW.GoToScreen(TextWindow::Screen::GROUP_INFO);
    SS.TW.shown.group = hg;
    SS.TW.Show();
}

// Left as they are, every group's as the toolbar has them, as before.
TEST_CASE(as_the_toolbar) {
    CHECK_LOAD("workplane.slvs");
    Toolbar keep;
    Two t = Setup();
    CHECK_TRUE(t.normalA.v != 0 && t.workplaneA.v != 0);
    for(hGroup hg : { t.a, t.b }) {
        Group *g = SK.GetGroup(hg);
        CHECK_TRUE(g->showPoints == 0 && g->showNormals == 0 &&
                   g->showConstruction == 0 && g->showWorkplanes == 0);
    }

    CHECK_TRUE(Shown(t.pointA) && Shown(t.pointB));
    CHECK_TRUE(Shown(t.normalA) && Shown(t.constructionA) && Shown(t.lineA));
    CHECK_FALSE(Shown(t.workplaneA));

    Toolbar::Set(false, false, false, true);
    CHECK_FALSE(Shown(t.pointA) || Shown(t.pointB));
    CHECK_FALSE(Shown(t.normalA) || Shown(t.constructionA));
    CHECK_TRUE(Shown(t.lineA));
    CHECK_TRUE(Shown(t.workplaneA));
}

// Each its own way: shown always, or never, whatever the toolbar has, and
// only for that group.
TEST_CASE(its_own_way) {
    CHECK_LOAD("workplane.slvs");
    Toolbar keep;
    Two t = Setup();
    Group *a = SK.GetGroup(t.a);

    a->showPoints = Group::SHOW_NEVER;
    CHECK_FALSE(Shown(t.pointA));
    CHECK_TRUE(Shown(t.pointB));
    a->showPoints = Group::SHOW_ALWAYS;
    SS.GW.showPoints = false;
    CHECK_TRUE(Shown(t.pointA));
    CHECK_FALSE(Shown(t.pointB));

    // Construction: only the construction line, not the other.
    a->showConstruction = Group::SHOW_NEVER;
    CHECK_FALSE(Shown(t.constructionA));
    CHECK_TRUE(Shown(t.lineA));
    a->showConstruction = Group::SHOW_ALWAYS;
    SS.GW.showConstruction = false;
    CHECK_TRUE(Shown(t.constructionA));

    a->showNormals = Group::SHOW_NEVER;
    CHECK_FALSE(Shown(t.normalA));
    a->showNormals = Group::SHOW_ALWAYS;
    SS.GW.showNormals = false;
    CHECK_TRUE(Shown(t.normalA));

    // Its workplane, while B's active: shown always, though the toolbar
    // hides inactive groups' workplanes; or never, though it shows them.
    a->showWorkplanes = Group::SHOW_ALWAYS;
    CHECK_TRUE(Shown(t.workplaneA));
    a->showWorkplanes = Group::SHOW_NEVER;
    SS.GW.showWorkplanes = true;
    CHECK_FALSE(Shown(t.workplaneA));
    // But, as by the toolbar, never hidden while its own group's active.
    SS.GW.activeGroup = t.a;
    CHECK_TRUE(Shown(t.workplaneA));
    SS.GW.activeGroup = t.b;

    // And a group that's hidden stays hidden, all of it.
    a->visible = false;
    CHECK_FALSE(Shown(t.pointA) || Shown(t.constructionA) || Shown(t.normalA));
}

// On the group's page, the four rows, as the toolbar, always or never; set
// from there, and undone. Its workplane only if it has one of its own.
TEST_CASE(group_page) {
    CHECK_LOAD("workplane.slvs");
    Toolbar keep;
    PageShown page;
    Two t = Setup();
    ShowGroupPage(t.a);
    TextWindow *tw = &SS.TW;
    for(const char *what : { " points ", " normals ", " construction ", " workplane " }) {
        int r = FindRow(tw, what, " as toolbar ");
        CHECK_TRUE(r >= 0);
        std::string row = RowText(tw, r);
        CHECK_TRUE(row.find(" always ") != std::string::npos &&
                   row.find(" never") != std::string::npos);
    }
    CHECK_TRUE(FindRow(tw, " workplane ", " when inactive") >= 0);

    SS.unsaved = false;
    TextWindow::ScreenChangeGroupShow('S', 0 * 3 + Group::SHOW_NEVER);
    CHECK_TRUE(SK.GetGroup(t.a)->showPoints == Group::SHOW_NEVER);
    CHECK_TRUE(SS.unsaved);
    CHECK_FALSE(Shown(t.pointA));
    TextWindow::ScreenChangeGroupShow('S', 3 * 3 + Group::SHOW_ALWAYS);
    CHECK_TRUE(SK.GetGroup(t.a)->showWorkplanes == Group::SHOW_ALWAYS);
    CHECK_TRUE(Shown(t.workplaneA));
    // Beyond the four, nothing; nor choosing what's chosen already, so
    // there's nothing to undo for either.
    TextWindow::ScreenChangeGroupShow('S', 4 * 3);
    TextWindow::ScreenChangeGroupShow('S', 3 * 3 + Group::SHOW_ALWAYS);
    SS.UndoUndo();
    CHECK_TRUE(SK.GetGroup(t.a)->showWorkplanes == Group::SHOW_AS_TOOLBAR);
    CHECK_TRUE(SK.GetGroup(t.a)->showPoints == Group::SHOW_NEVER);
    SS.UndoUndo();
    CHECK_TRUE(SK.GetGroup(t.a)->showPoints == Group::SHOW_AS_TOOLBAR);
    CHECK_TRUE(Shown(t.pointA));

    // A sketch in 3d has no workplane of its own.
    ShowGroupPage(t.b);
    CHECK_TRUE(FindRow(tw, " points ", " as toolbar ") >= 0);
    CHECK_TRUE(FindRow(tw, " workplane ", " as toolbar ") < 0);
}

// A window that only counts how often it's to be drawn again.
class CountedWindow : public Platform::Window {
public:
    int drawn = 0;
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
    void Invalidate() override { drawn++; }
};

// The mouse moved along the group's page, over plain text, then along a link
// to a request, and off it: the sketch drawn again only as what's hovered in
// it changes, and the page only as the link underlined does. Each was drawn
// again at every character crossed, which for a large sketch, as often as
// the mouse moved, left too little time for anything else.
TEST_CASE(hovered_along_the_page) {
    CHECK_LOAD("workplane.slvs");
    PageShown page;
    Two t = Setup();
    ShowGroupPage(t.a);
    TextWindow *tw = &SS.TW;
    int r = -1, c0 = -1;
    for(int i = 0; i < tw->rows && r < 0; i++) {
        for(int j = 0; j < TextGridWindow::MAX_COLS; j++) {
            if(tw->meta[i][j].h == &TextWindow::ScreenHoverRequest) {
                r = i;
                c0 = j;
                break;
            }
        }
    }
    CHECK_TRUE(r >= 0 && c0 >= 3);
    int c1 = c0;
    while(c1 + 1 < TextGridWindow::MAX_COLS && tw->meta[r][c1 + 1].link &&
          tw->meta[r][c1 + 1].data == tw->meta[r][c0].data) {
        c1++;
    }
    CHECK_TRUE(c1 >= c0 + 2);
    hRequest hr = { tw->meta[r][c0].data };

    auto sketch = std::make_shared<CountedWindow>(), browser = std::make_shared<CountedWindow>();
    Platform::WindowRef wasSketch = SS.GW.window, wasBrowser = tw->window;
    SS.GW.window = sketch;
    tw->window = browser;
    tw->scrollPos = 0;
    auto over = [&](int c) {
        tw->MouseEvent(/*leftClick=*/false, /*leftDown=*/false,
                       TextGridWindow::LEFT_MARGIN + (c + 0.5) * TextGridWindow::CHAR_WIDTH_,
                       (tw->top[r] + 1) * (TextGridWindow::LINE_HEIGHT / 2));
    };
    over(0);
    sketch->drawn = browser->drawn = 0;
    over(1);
    over(2);
    CHECK_TRUE(sketch->drawn == 0 && browser->drawn == 0);
    over(c0);
    CHECK_TRUE(SS.GW.hover.entity.v == hr.entity(0).v);
    CHECK_TRUE(sketch->drawn == 1 && browser->drawn == 1);
    for(int c = c0 + 1; c <= c1; c++) over(c);
    CHECK_TRUE(sketch->drawn == 1 && browser->drawn == 1);
    over(1);
    CHECK_TRUE(SS.GW.hover.IsEmpty());
    CHECK_TRUE(sketch->drawn == 2 && browser->drawn == 2);
    SS.GW.window = wasSketch;
    tw->window = wasBrowser;
}

// Saved with the group, and only if set; loaded as they were.
TEST_CASE(saved) {
    CHECK_LOAD("workplane.slvs");
    Toolbar keep;
    Two t = Setup();
    SK.GetGroup(t.a)->showPoints = Group::SHOW_NEVER;
    SK.GetGroup(t.a)->showWorkplanes = Group::SHOW_ALWAYS;
    SK.GetGroup(t.b)->showConstruction = Group::SHOW_ALWAYS;

    Platform::Path path = helper->GetAssetPath(__FILE__, "display.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(path));
    std::string text;
    CHECK_TRUE(ReadFile(path, &text));
    CHECK_TRUE(text.find("Group.showPoints=2") != std::string::npos);
    CHECK_TRUE(text.find("Group.showWorkplanes=1") != std::string::npos);
    CHECK_TRUE(text.find("Group.showConstruction=1") != std::string::npos);
    CHECK_TRUE(text.find("Group.showNormals") == std::string::npos);

    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    Group *a = SK.GetGroup(t.a), *b = SK.GetGroup(t.b);
    CHECK_TRUE(a->showPoints == Group::SHOW_NEVER && a->showWorkplanes == Group::SHOW_ALWAYS);
    CHECK_TRUE(a->showNormals == 0 && a->showConstruction == 0);
    CHECK_TRUE(b->showConstruction == Group::SHOW_ALWAYS && b->showPoints == 0);
}

// How long it takes, for a sketch of 30,000 entities: to find which of them
// are shown, as the toolbar has them, and with the group its own way; and to
// show the group's page. Least and median of so many runs, in microseconds.
// Only if asked for, by DISPLAY_TIMING.
static void Times(const char *what, const std::function<void()> &f, int runs) {
    std::vector<double> took;
    for(int i = 0; i < runs; i++) {
        auto start = std::chrono::steady_clock::now();
        f();
        std::chrono::duration<double, std::micro> d = std::chrono::steady_clock::now() - start;
        took.push_back(d.count());
    }
    std::sort(took.begin(), took.end());
    printf("%-40s least %9.1f us   median %9.1f us\n", what, took[0], took[took.size() / 2]);
}

TEST_CASE(timing) {
    if(!getenv("DISPLAY_TIMING")) return;
    CHECK_LOAD("workplane.slvs");
    Toolbar keep;
    Two t = Setup();
    Group *a = SK.GetGroup(t.a);
    a->suppressDofCalculation = true;
    for(int i = 0; i < 10000; i++) {
        Request r = {};
        r.type = Request::Type::LINE_SEGMENT;
        r.group = t.a;
        r.workplane = a->activeWorkplane;
        r.construction = (i % 4 == 0);
        SK.request.AddAndAssignId(&r);
    }
    SS.MarkGroupDirty(t.a);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    a = SK.GetGroup(t.a);
    printf("%d entities\n", SK.entity.n);
    volatile int shown = 0;
    auto all = [&]() {
        int n = 0;
        for(const Entity &e : SK.entity) n += e.IsVisible() ? 1 : 0;
        shown = n;
    };
    Times("which are shown, as the toolbar", all, 51);
    a->showPoints = Group::SHOW_NEVER;
    a->showConstruction = Group::SHOW_ALWAYS;
    Times("which are shown, the group its own way", all, 51);
    PageShown page;
    ShowGroupPage(t.a);
    Times("the group's page", [&]() { SS.TW.Show(); }, 21);
    ShowGroupPage(t.b);
    Times("the page of a group with no workplane", [&]() { SS.TW.Show(); }, 21);
}
