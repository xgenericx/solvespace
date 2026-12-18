//-----------------------------------------------------------------------------
// What the bridge's tests share: windows that show nothing, as solvespace-cli
// serve has them, and the fixture's two points, 10 mm apart.
//-----------------------------------------------------------------------------
#ifndef SOLVESPACE_TEST_BRIDGETEST_H
#define SOLVESPACE_TEST_BRIDGETEST_H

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

// What is said, in English, whatever another test left the language at.
static void InEnglish() {
    SetLocale("en_US");
}

static bool Has(const std::string &answer, const std::string &part) {
    return answer.find(part) != std::string::npos;
}

static double Apart() {
    Vector a = SK.GetEntity(hEntity{ 0x40000 })->PointGetNum();
    Vector b = SK.GetEntity(hEntity{ 0x50000 })->PointGetNum();
    return a.Minus(b).Magnitude();
}

namespace {
// A window that shows nothing, 800 by 600, so that the mouse can be moved
// over it, pressed and let go, as over the real one.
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
    // What's said over the window, as the last was told, and where.
    std::string tooltip;
    double tipX = 0, tipY = 0, tipW = 0, tipH = 0;
    void SetTooltip(const std::string &text, double x, double y, double width,
                    double height) override {
        tooltip = text;
        tipX = x;
        tipY = y;
        tipW = width;
        tipH = height;
    }
    // Shown and hidden as the real one is, as solvespace-cli serve's is.
    bool editorShown = false;
    bool IsEditorVisible() override { return editorShown; }
    void ShowEditor(double x, double y, double fontHeight, double minWidth, bool isMonospace,
                    const std::string &text) override { editorShown = true; }
    void HideEditor() override { editorShown = false; }
    void SetScrollbarVisible(bool visible) override {}
    void ConfigureScrollbar(double min, double max, double pageSize) override {}
    double GetScrollbarPosition() override { return 0; }
    void SetScrollbarPosition(double pos) override {}
    void Invalidate() override {}
};

// For as long as this lasts, the windows as solvespace-cli serve has them:
// the sketch's and the Property Browser's stood in for, and the text of the
// Property Browser and the motion window kept, as it would be shown.
class Windows {
public:
    Windows() {
        GraphicsWindow &gw = SS.GW;
        gw.window    = std::make_shared<NullWindow>();
        SS.TW.window = std::make_shared<NullWindow>();
        SS.TW.canvas = CreateRenderer();
        SS.MW.canvas = CreateRenderer();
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
        gw.scale = gw.ZoomToFit(gw.GetCamera());
        SS.bridge.Answer("0 home");
    }
    ~Windows() {
        SS.GW.ClearPending();
        SS.GW.window = nullptr;
        SS.TW.window = nullptr;
        SS.TW.canvas = nullptr;
        SS.MW.canvas = nullptr;
        for(Platform::MenuItemRef *item : stoodIn) *item = nullptr;
    }
    std::vector<Platform::MenuItemRef *> stoodIn;
};

Vector PointAt(uint32_t h) {
    return SK.GetEntity(hEntity{ h })->PointGetNum();
}

// A line drawn from one point to another, with the tool and the mouse; its
// request.
hRequest DrawLine(const char *from, const char *to) {
    SS.bridge.Answer("1 command line-segment");
    SS.bridge.Answer(std::string("2 mouse click ") + from);
    SS.bridge.Answer(std::string("3 mouse click ") + to);
    // Esc ends the chain of lines, as the key would.
    SS.bridge.Answer("4 key esc");
    hRequest line = {};
    for(Request &r : SK.request) {
        if(r.type == Request::Type::LINE_SEGMENT) line = r.h;
    }
    return line;
}
}

#endif
