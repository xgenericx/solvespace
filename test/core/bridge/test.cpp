#include <chrono>
#include <thread>
#include "solvespace.h"

#include "harness.h"
#if defined(WIN32)
#   include <winsock2.h>
#   include <ws2tcpip.h>
#   include <process.h>
#else
#   include <sys/socket.h>
#   include <netinet/in.h>
#   include <arpa/inet.h>
#   include <fcntl.h>
#   include <unistd.h>
#endif

// The bridge: what's open, seen and changed by a tool, a request a line and
// its answer a line of JSON. The fixture is two points 10 mm apart, c:1, in a
// workplane: e:40000 and e:50000.

#if defined(WIN32)
typedef SOCKET Socket;
static void CloseClient(Socket s) { closesocket(s); }
static void NonBlocking(Socket s) { u_long on = 1; ioctlsocket(s, FIONBIO, &on); }
#else
typedef int Socket;
static void CloseClient(Socket s) { close(s); }
static void NonBlocking(Socket s) { fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK); }
#endif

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

TEST_CASE(seen_as_it_is) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string answer = SS.bridge.Answer("1 describe c:1 e:40000");
    CHECK_TRUE(Has(answer, "\"id\": 1, \"ok\": true"));
    CHECK_TRUE(Has(answer, "\"type\": \"pt-pt-distance\""));
    CHECK_TRUE(Has(answer, "\"ptA\": \"e:40000\""));
    CHECK_TRUE(Has(answer, "\"value\": 10"));
    CHECK_TRUE(Has(answer, "\"pos\": [-5, 5, 0]"));
    answer = SS.bridge.Answer("2 state");
    CHECK_TRUE(Has(answer, "\"activeGroup\": \"g:2\""));
    CHECK_TRUE(Has(answer, "\"constraints\": 1"));
    CHECK_TRUE(Has(answer, "\"solve\": \"okay\""));
    CHECK_TRUE(Has(SS.bridge.Answer("3 list entities g:2 limit 2"), "\"group\": \"g:2\""));
    CHECK_TRUE(Has(SS.bridge.Answer("4 groups"), "\"name\": \"sketch-in-plane\""));
}

TEST_CASE(what_cant_be_answered_says_why) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    CHECK_TRUE(Has(SS.bridge.Answer("x state"), "\"id\": null, \"ok\": false"));
    CHECK_TRUE(Has(SS.bridge.Answer("1 nonsense"), "there's no verb nonsense"));
    CHECK_TRUE(Has(SS.bridge.Answer("2 describe zz"), "isn't a handle"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 describe c:99"), "there's no c:99"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 set c:1 \"12"), "a quote isn't closed"));
    // Those that would wait for the user, and those for a SolveSpace with no
    // window, which this one isn't.
    CHECK_TRUE(Has(SS.bridge.Answer("5 command open"), "left to them"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 save"), "only for a SolveSpace with no window"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 quit"), "only for a SolveSpace with no window"));
}

TEST_CASE(a_dimension_set_as_typed_and_undone) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    CHECK_TRUE(Has(SS.bridge.Answer("1 set c:1 25"), "\"value\": 25"));
    CHECK_EQ_EPS(Apart(), 25);
    CHECK_TRUE(Has(SS.bridge.Answer("2 set c:1 +=5"), "\"value\": 30"));
    CHECK_EQ_EPS(Apart(), 30);
    CHECK_TRUE(Has(SS.bridge.Answer("3 undo"), "\"ok\": true"));
    CHECK_EQ_EPS(Apart(), 25);
    CHECK_TRUE(Has(SS.bridge.Answer("4 redo"), "\"ok\": true"));
    CHECK_EQ_EPS(Apart(), 30);
}

TEST_CASE(a_command_on_what_is_selected) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    // With nothing selected, what would be in a message box is the error.
    std::string answer = SS.bridge.Answer("1 command horizontal");
    CHECK_TRUE(Has(answer, "\"ok\": false, \"error\": \"Bad selection"));
    CHECK_TRUE(Has(answer, "\"messages\": [\"Bad selection"));
    CHECK_TRUE(Has(SS.bridge.Answer("2 select e:40000 e:50000"),
                   "\"selected\": [{\"h\": \"e:40000\""));
    CHECK_TRUE(SS.GW.selection.n == 2);
    // The two are side by side, so that it must move them; tilted a little, or
    // the solver can't turn them from exactly across to exactly up.
    SS.bridge.Answer("3 move e:50000 5 7 0");
    CHECK_TRUE(Has(SS.bridge.Answer("3 command vertical"), "\"ok\": true"));
    CHECK_TRUE(SK.constraint.n == 2);
    Vector a = SK.GetEntity(hEntity{ 0x40000 })->PointGetNum();
    Vector b = SK.GetEntity(hEntity{ 0x50000 })->PointGetNum();
    CHECK_EQ_EPS(a.x, b.x);
    CHECK_EQ_EPS(Apart(), 10);
    // And, as from the menu, nothing's selected afterwards.
    CHECK_TRUE(SS.GW.selection.n == 0);
    // As named on the menus.
    CHECK_TRUE(Has(SS.bridge.Answer("4 commands"), "\"name\": \"distance-diameter\""));
    SS.bridge.Answer("5 select e:40000 e:50000");
    CHECK_TRUE(Has(SS.bridge.Answer("6 unselect e:40000"), "\"selected\": [{\"h\": \"e:50000\""));
    CHECK_TRUE(Has(SS.bridge.Answer("7 clear-selection"), "\"selected\": []"));
}

TEST_CASE(a_point_dragged_as_by_the_mouse) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    std::string answer = SS.bridge.Answer("1 move e:50000 5 25 0");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    // Still 10 apart, the other point following.
    CHECK_EQ_EPS(Apart(), 10);
    CHECK_TRUE(Has(SS.bridge.Answer("2 move e:10020 0 0 0"), "isn't a point"));
}

TEST_CASE(a_batch_undone_in_one_step) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    int before = SS.undo.cnt;
    CHECK_TRUE(Has(SS.bridge.Answer("1 batch-begin"), "\"ok\": true"));
    SS.bridge.Answer("2 set c:1 20");
    SS.bridge.Answer("3 set c:1 30");
    CHECK_TRUE(Has(SS.bridge.Answer("4 undo"), "not between batch-begin and batch-end"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 batch-end"), "\"ok\": true"));
    CHECK_TRUE(SS.undo.cnt == before + 1);
    CHECK_EQ_EPS(Apart(), 30);
    SS.bridge.Answer("6 undo");
    CHECK_EQ_EPS(Apart(), 10);
}

TEST_CASE(a_snapshot_has_the_fingerprint_of_what_it_was_saved_from) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    SS.bridge.Answer("1 set c:1 15");
    bool unsaved = SS.unsaved;
    Platform::Path copy = helper->GetAssetPath(__FILE__, "two_points.slvs", "out");
    std::string quoted;
    for(char ch : copy.raw) {
        if(ch == '"' || ch == '\\') quoted += '\\';
        quoted += ch;
    }
    std::string answer = SS.bridge.Answer("2 snapshot \"" + quoted + "\"");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    // What's open, and whether it's saved, are left as they were.
    CHECK_TRUE(SS.unsaved == unsaved);
    size_t at = answer.find("\"hash\": \"");
    CHECK_TRUE(at != std::string::npos);
    std::string hash = answer.substr(at + 9, 16);
    CHECK_TRUE(Has(SS.bridge.Answer("3 fingerprint"), hash));
    // And what's loaded from it, the same.
    CHECK_TRUE(SS.LoadFromFile(copy));
    SS.AfterNewFile();
    CHECK_TRUE(Has(SS.bridge.Answer("4 fingerprint"), hash));
    CHECK_EQ_EPS(Apart(), 15);
    Platform::RemoveFile(copy);
    SS.bridge.Answer("5 set c:1 16");
    CHECK_FALSE(Has(SS.bridge.Answer("6 fingerprint"), hash));
}

// A tool connecting, as one on this computer would.
static Socket Connect(int port) {
    Socket s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    sockaddr_in at = {};
    at.sin_family      = AF_INET;
    at.sin_port        = htons((uint16_t)port);
    at.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if(connect(s, (sockaddr *)&at, sizeof(at)) != 0) {
        CloseClient(s);
        return (Socket)-1;
    }
    NonBlocking(s);
    return s;
}

// What's answered to what's sent, the bridge polled as its timer would.
static std::string Ask(Socket s, const std::string &line) {
    std::string sent = line + "\n";
    send(s, sent.data(), (int)sent.size(), 0);
    std::string got;
    auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
    while(std::chrono::steady_clock::now() < until && got.find('\n') == std::string::npos) {
        SS.bridge.Poll();
        char buf[4096];
        int n = recv(s, buf, sizeof(buf), 0);
        if(n > 0) {
            got.append(buf, n);
            continue;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return got;
}

// Where this SolveSpace says it's listening, and with what token.
static Platform::Path InfoFile() {
#if defined(WIN32)
    Platform::Path dir = Platform::Path::From(Platform::Narrow(_wgetenv(L"LOCALAPPDATA")))
                             .Join("SolveSpace").Join("bridge");
    return dir.Join(ssprintf("bridge-%d.json", (int)_getpid()));
#else
    const char *runtime = getenv("XDG_RUNTIME_DIR");
    Platform::Path dir = runtime ? Platform::Path::From(runtime).Join("solvespace-bridge")
                                 : Platform::Path::From(getenv("HOME")).Join(".solvespace-bridge");
    return dir.Join(ssprintf("bridge-%d.json", (int)getpid()));
#endif
}

TEST_CASE(only_a_tool_with_the_token_is_answered) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    SS.bridge.port = 0;
    SS.bridge.Start();
    CHECK_EQ_STR(SS.bridge.error, "");
    CHECK_TRUE(SS.bridge.listening > 0);
    // The token, from where it's written for the same user to read.
    std::string info;
    CHECK_TRUE(Platform::ReadFile(InfoFile(), &info));
    size_t at = info.find("\"token\": \"");
    CHECK_TRUE(at != std::string::npos);
    std::string token = info.substr(at + 10, 32);

    // Without it, refused and let go: as a browser's request would be.
    Socket s = Connect(SS.bridge.listening);
    CHECK_TRUE(s != (Socket)-1);
    CHECK_TRUE(Has(Ask(s, "POST / HTTP/1.1"), "say hello <token> first"));
    CloseClient(s);
    s = Connect(SS.bridge.listening);
    CHECK_TRUE(Has(Ask(s, "hello 0123"), "\"ok\": false"));
    CloseClient(s);

    s = Connect(SS.bridge.listening);
    CHECK_TRUE(Has(Ask(s, "hello " + token), "\"id\": 0, \"ok\": true"));
    CHECK_TRUE(Has(Ask(s, "7 ping"), "{\"id\": 7, \"ok\": true, \"result\": \"pong\""));
    CHECK_TRUE(Has(Ask(s, "8 describe c:1"), "\"value\": 10"));
    CloseClient(s);
    SS.bridge.Stop();
    CHECK_FALSE(Platform::FileExists(InfoFile()));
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
    void SetTooltip(const std::string &text, double x, double y, double width,
                    double height) override {}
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

TEST_CASE(a_line_drawn_with_the_tool_and_the_mouse) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    hRequest line = DrawLine("0 -10 0", "20 -10 0");
    CHECK_TRUE(line.v != 0);
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    // Made horizontal by the tool, as the user's would be, drawn across.
    CHECK_TRUE(SK.constraint.n == 2);
    CHECK_TRUE(SK.constraint[1].type == Constraint::Type::HORIZONTAL);
    CHECK_EQ_EPS(SK.GetEntity(line.entity(1))->PointGetNum().Minus(Vector::From(0, -10, 0))
                     .Magnitude(), 0);
    CHECK_EQ_EPS(SK.GetEntity(line.entity(2))->PointGetNum().Minus(Vector::From(20, -10, 0))
                     .Magnitude(), 0);
    // And clicked on, it's selected.
    std::string answer = SS.bridge.Answer("5 mouse click 10 -10 0");
    CHECK_TRUE(Has(answer, ssprintf("\"selected\": [{\"h\": \"e:%x\"", line.entity(0).v)));
    CHECK_TRUE(Has(SS.bridge.Answer("6 key shift+f2"), "\"ok\": true"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 key nonsense"), "there's no key"));
    // Not the keys of what's left to the user.
    CHECK_TRUE(Has(SS.bridge.Answer("8 key ctrl+q"), "the key for exit"));
    CHECK_TRUE(Has(SS.bridge.Answer("8 key ctrl+o"), "the key for open"));
    CHECK_TRUE(Has(SS.bridge.Answer("8 mouse wiggle 0 0 0"), "mouse move|click"));
}

TEST_CASE(a_line_drawn_in_a_batch_kept_and_undone_in_one_step) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    int before = SS.undo.cnt;
    SS.bridge.Answer("0 batch-begin");
    // Esc, ending the chain, undoes the line the tool had begun after this
    // one; not the batch.
    hRequest line = DrawLine("0 -10 0", "20 -10 0");
    SS.bridge.Answer("5 batch-end");
    CHECK_TRUE(line.v != 0);
    CHECK_TRUE(SK.request.FindByIdNoOops(line) != NULL);
    CHECK_TRUE(SS.undo.cnt == before + 1);
    CHECK_TRUE(SS.redo.cnt == 0);
    SS.bridge.Answer("6 undo");
    CHECK_TRUE(SK.request.FindByIdNoOops(line) == NULL);
    CHECK_EQ_EPS(Apart(), 10);
}

TEST_CASE(a_click_where_the_toolbar_is_drawn_is_on_the_sketch) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.showToolbar = true;
    // Under the toolbar's first buttons, at the window's top left.
    Vector p = SS.GW.UnProjectPoint(Point2d{ -400 + 20, 300 - 40 });
    Vector offset = SS.GW.offset;
    SS.bridge.Answer("1 command line-segment");
    SS.bridge.Answer(ssprintf("2 mouse click %.6f %.6f %.6f", p.x, p.y, p.z));
    // A line begun there, as the tool would; not a button pressed.
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_NEW_LINE_POINT);
    // And the view as it was.
    CHECK_EQ_EPS(SS.GW.offset.Minus(offset).Magnitude(), 0);
    SS.bridge.Answer("3 key esc");
}

TEST_CASE(a_new_dimension_typed_into_on_the_sketch) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.immediatelyEditDimension = true;
    DrawLine("0 -10 0", "20 -16 0");
    SS.bridge.Answer("5 mouse click 10 -13 0");
    // Its value's box open on the sketch, as it would be for the user.
    std::string answer = SS.bridge.Answer("6 command distance-diameter");
    CHECK_TRUE(Has(answer, "\"editing\": \"c:2\""));
    CHECK_TRUE(Has(SS.bridge.Answer("7 state"), "\"editing\": \"c:2\""));
    CHECK_TRUE(Has(SS.bridge.Answer("8 key x"), "an edit box is open on the sketch"));
    answer = SS.bridge.Answer("9 type sketch 25");
    CHECK_TRUE(Has(answer, "\"editing\": null"));
    CHECK_TRUE(Has(answer, "\"value\": 25"));
    CHECK_TRUE(Has(SS.bridge.Answer("10 type sketch 30"), "there's no edit box open"));
    // Opened again, as by a double click, and closed by Esc.
    SS.GW.EditConstraint(hConstraint{ 2 });
    CHECK_TRUE(Has(SS.bridge.Answer("11 state"), "\"editing\": \"c:2\""));
    SS.bridge.Answer("12 key esc");
    CHECK_TRUE(Has(SS.bridge.Answer("13 state"), "\"editing\": null"));
    // And a mouse action with it open does what's asked, not only close it.
    SS.bridge.Answer("14 select c:2");
    SS.GW.EditConstraint(hConstraint{ 2 });
    CHECK_TRUE(SS.GW.window->IsEditorVisible());
    answer = SS.bridge.Answer("15 mouse click 5 5 0");
    CHECK_TRUE(Has(answer, "\"editing\": null"));
    CHECK_TRUE(Has(answer, "\"selected\": [{\"h\": \"e:50000\""));
}

TEST_CASE(a_point_dragged_with_the_mouse) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    CHECK_TRUE(Has(SS.bridge.Answer("1 mouse drag 5 5 0 5 20 0 steps 10"), "\"ok\": true"));
    // Where it was let go, or as near as the distance lets it be.
    CHECK_EQ_EPS(Apart(), 10);
    CHECK_TRUE(PointAt(0x50000).y > 10);
    CHECK_FALSE(SS.GW.orig.mouseDown);
}

TEST_CASE(links_clicked_and_typed_into) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    std::string answer = SS.bridge.Answer("1 textwindow");
    CHECK_TRUE(Has(answer, "\"text\": \"g002-sketch-in-plane\", \"n\": 1"));
    CHECK_TRUE(Has(answer, "\"edit\": null"));
    answer = SS.bridge.Answer("2 click property g002-sketch-in-plane");
    CHECK_TRUE(Has(answer, "\"clicked\": {\"text\": \"g002-sketch-in-plane\", \"n\": 1"));
    CHECK_TRUE(Has(answer, "GROUP  g002-sketch-in-plane"));
    answer = SS.bridge.Answer("3 click property rename");
    CHECK_TRUE(Has(answer, "\"value\": \"sketch-in-plane\""));
    answer = SS.bridge.Answer("4 type property renamed");
    CHECK_TRUE(Has(answer, "GROUP  g002-renamed"));
    CHECK_TRUE(Has(answer, "\"edit\": null"));
    CHECK_EQ_STR(SK.GetGroup(hGroup{ 2 })->name, "renamed");
    CHECK_TRUE(Has(SS.bridge.Answer("5 type property again"), "there's no edit box open"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 click property nothing-like-this"), "there's no link"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 click property @0:1"), "\"text\": \"home\""));
    CHECK_TRUE(Has(SS.bridge.Answer("8 click sideways home"), "property or motion"));
    // The motion window's, too.
    CHECK_TRUE(Has(SS.bridge.Answer("9 textwindow motion"), "\"window\": \"motion\""));
}

TEST_CASE(a_question_answered_as_asked_or_not) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    // A second dimension, on a line, for the alias to be wanted by too; the
    // line on a slant, or the tool makes it horizontal too, as it would.
    DrawLine("0 -10 0", "20 -16 0");
    SS.bridge.Answer("5 mouse click 10 -13 0");
    CHECK_TRUE(Has(SS.bridge.Answer("6 command distance-diameter"), "\"ok\": true"));
    CHECK_TRUE(SK.constraint.n == 2);
    SS.bridge.Answer("7 select c:1");
    SS.bridge.Answer("8 click property [set] 1");
    SS.bridge.Answer("9 type property jt1");
    CHECK_EQ_STR(SK.GetConstraint(hConstraint{ 1 })->alias, "jt1");

    SS.bridge.Answer("10 select c:2");
    SS.bridge.Answer("11 click property [set] 1");
    // Not asked for: answered no, and said so.
    std::string answer = SS.bridge.Answer("12 type property jt1");
    CHECK_TRUE(Has(answer, "is already the alias of c001-pt-pt-distance"));
    CHECK_TRUE(Has(answer, "-> no\""));
    CHECK_EQ_STR(SK.GetConstraint(hConstraint{ 1 })->alias, "jt1");
    // An answer asked for is only for the next request.
    SS.bridge.Answer("13 answer-next yes");
    SS.bridge.Answer("14 ping");
    SS.bridge.Answer("15 click property [set] 1");
    CHECK_TRUE(Has(SS.bridge.Answer("16 type property jt1"), "-> no\""));
    // And when it's next, done.
    SS.bridge.Answer("17 click property [set] 1");
    SS.bridge.Answer("18 answer-next yes");
    CHECK_TRUE(Has(SS.bridge.Answer("19 type property jt1"), "-> yes\""));
    CHECK_EQ_STR(SK.GetConstraint(hConstraint{ 1 })->alias, "");
    CHECK_EQ_STR(SK.GetConstraint(hConstraint{ 2 })->alias, "jt1");
    CHECK_FALSE(Platform::dialogsForTool.active);
}
