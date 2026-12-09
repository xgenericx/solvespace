#include <algorithm>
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

// The bridge, as more than one tool, or one that misbehaves, would have it:
// the bridge itself left to the user, what the user's in the middle of kept,
// a batch and answer-next each a tool's own, and ids as JSON has them. The
// fixture is two points 10 mm apart, c:1, in a workplane: e:40000 and
// e:50000.

#if defined(WIN32)
typedef SOCKET Socket;
static void CloseClient(Socket s) { closesocket(s); }
static void NonBlocking(Socket s) { u_long on = 1; ioctlsocket(s, FIONBIO, &on); }
static void DoneSending(Socket s) { shutdown(s, SD_SEND); }
#else
typedef int Socket;
static void CloseClient(Socket s) { close(s); }
static void NonBlocking(Socket s) { fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK); }
static void DoneSending(Socket s) { shutdown(s, SHUT_WR); }
#endif

#include "../bridge/bridgetest.h"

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

// Listening, on any port; its token.
static std::string Listen() {
    SS.bridge.port = 0;
    SS.bridge.Start();
    std::string info;
    Platform::ReadFile(InfoFile(), &info);
    size_t at = info.find("\"token\": \"");
    return (at == std::string::npos) ? "" : info.substr(at + 10, 32);
}

static Socket Connect() {
    Socket s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    sockaddr_in at = {};
    at.sin_family      = AF_INET;
    at.sin_port        = htons((uint16_t)SS.bridge.listening);
    at.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if(connect(s, (sockaddr *)&at, sizeof(at)) != 0) {
        CloseClient(s);
        return (Socket)-1;
    }
    NonBlocking(s);
    return s;
}

static void Send(Socket s, const std::string &lines) {
    send(s, lines.data(), (int)lines.size(), 0);
}

// What's arrived, until there are that many lines, or for that long, the
// bridge polled meanwhile as its timer would.
static void Hear(Socket s, std::string *got, int lines, int ms) {
    auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    for(;;) {
        SS.bridge.Poll();
        char buf[4096];
        int n;
        while((n = recv(s, buf, sizeof(buf), 0)) > 0) got->append(buf, n);
        if(std::count(got->begin(), got->end(), '\n') >= lines) break;
        if(std::chrono::steady_clock::now() >= until) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

static std::string Ask(Socket s, const std::string &line) {
    Send(s, line + "\n");
    std::string got;
    Hear(s, &got, 1, 2000);
    return got;
}

// A tool connected, that's said hello.
static Socket Greeted(const std::string &token) {
    Socket s = Connect();
    if(s != (Socket)-1) Ask(s, "hello " + token);
    return s;
}

TEST_CASE(the_bridge_itself_is_left_to_the_user) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    std::string token = Listen();
    Socket s = Greeted(token);
    CHECK_TRUE(s != (Socket)-1);
    SS.TW.GoToScreen(TextWindow::Screen::CONFIGURATION);
    SS.TW.Show();
    // Not turned off, nor its port changed, by a tool, whose connection
    // that would end.
    std::string answer = Ask(s, "1 click property id:change-bridge:0");
    CHECK_TRUE(Has(answer, "\"ok\": false, \"error\": \"the bridge itself is left to the user\""));
    CHECK_TRUE(SS.bridge.Tools() == 1);
    CHECK_TRUE(Has(Ask(s, "2 click property id:change-bridge-port:0"), "left to the user"));
    CHECK_FALSE(SS.TW.editControl.shown);
    // Nor in the box the user's opened for it.
    int port = SS.bridge.port;
    TextWindow::ScreenChangeBridgePort(0, 0);
    CHECK_TRUE(SS.TW.edit.meaning == TextWindow::Edit::BRIDGE_PORT);
    CHECK_TRUE(Has(Ask(s, ssprintf("3 type property %d", port + 1)), "left to the user"));
    CHECK_TRUE(SS.bridge.port == port);
    CHECK_TRUE(Has(Ask(s, "4 ping"), "\"id\": 4, \"ok\": true"));
    CloseClient(s);
    SS.bridge.Stop();
    if(SS.TW.editControl.shown) SS.TW.HideEditControl();
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
}

TEST_CASE(a_point_moved_while_the_user_draws_a_line) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.bridge.Answer("1 command line-segment");
    SS.bridge.Answer("2 mouse click 0 -10 0");
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_NEW_LINE_POINT);
    hEntity drawn = SS.GW.pending.point;
    CHECK_TRUE(drawn.v != 0);
    CHECK_TRUE(Has(SS.bridge.Answer("3 move e:50000 5 25 0"), "\"ok\": true"));
    // The line the user's drawing still theirs, its end following the mouse.
    CHECK_TRUE(SS.GW.pending.point.v == drawn.v);
    CHECK_TRUE(Has(SS.bridge.Answer("4 mouse move 10 -10 0"), "\"ok\": true"));
    SS.bridge.Answer("5 key esc");
}

TEST_CASE(what_was_sent_before_a_tool_stopped_sending_is_answered) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string token = Listen();
    Socket s = Connect();
    CHECK_TRUE(s != (Socket)-1);
    Send(s, "hello " + token + "\n1 ping\n2 ping\n");
    DoneSending(s);
    std::string got;
    Hear(s, &got, 3, 2000);
    CHECK_TRUE(Has(got, "{\"id\": 1, \"ok\": true"));
    CHECK_TRUE(Has(got, "{\"id\": 2, \"ok\": true"));
    CloseClient(s);
    SS.bridge.Stop();
}

TEST_CASE(only_so_many_tools_at_once) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Listen();
    std::vector<Socket> sockets;
    for(int i = 0; i < Bridge::MOST_TOOLS; i++) {
        sockets.push_back(Connect());
        std::string got;
        Hear(sockets.back(), &got, 1, 5);
    }
    // Those that haven't said hello aren't counted as tools.
    CHECK_TRUE(SS.bridge.Tools() == 0);
    Socket more = Connect();
    std::string got;
    Hear(more, &got, 1, 2000);
    CHECK_TRUE(Has(got, "as many tools are connected as may be"));
    CloseClient(more);
    for(Socket s : sockets) CloseClient(s);
    SS.bridge.Stop();
}

TEST_CASE(a_batch_and_answer_next_are_a_tools_own) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    std::string token = Listen();
    Socket a = Greeted(token), b = Greeted(token);
    CHECK_TRUE(a != (Socket)-1 && b != (Socket)-1);
    int before = SS.undo.cnt;
    CHECK_TRUE(Has(Ask(a, "1 batch-begin"), "\"ok\": true"));
    // Another's changes refused till it ends, and it's not theirs to end.
    CHECK_TRUE(Has(Ask(b, "2 set c:1 20"), "another tool's batch is open"));
    CHECK_TRUE(Has(Ask(b, "3 batch-end"), "another tool's batch is open"));
    CHECK_TRUE(Has(Ask(b, "4 describe c:1"), "\"value\": 10"));
    CHECK_TRUE(Has(Ask(a, "5 set c:1 20"), "\"ok\": true"));
    CHECK_TRUE(Has(Ask(a, "6 set c:1 30"), "\"ok\": true"));
    // And what one asks to be answered next is for its own next request.
    CHECK_TRUE(Has(Ask(a, "7 answer-next yes"), "\"ok\": true"));
    CHECK_FALSE(Has(Ask(b, "8 ping"), "not taken"));
    CHECK_TRUE(Has(Ask(a, "9 ping"), "answer-next: not taken: yes"));
    // Its tool gone, the batch is ended, as one step, though the other's
    // still there.
    CloseClient(a);
    auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
    while(SS.bridge.Tools() == 2 && std::chrono::steady_clock::now() < until) {
        SS.bridge.Poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    CHECK_FALSE(SS.bridge.batching);
    CHECK_TRUE(SS.undo.cnt == before + 1);
    CHECK_TRUE(Has(Ask(b, "10 set c:1 25"), "\"ok\": true"));
    CloseClient(b);
    SS.bridge.Stop();
}

TEST_CASE(a_batch_ended_as_the_bridge_stops) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    int before = SS.undo.cnt;
    SS.bridge.Answer("1 batch-begin");
    SS.bridge.Answer("2 set c:1 20");
    SS.bridge.Answer("3 set c:1 30");
    SS.bridge.Stop();
    CHECK_FALSE(SS.bridge.batching);
    CHECK_TRUE(SS.undo.cnt == before + 1);
    CHECK_EQ_EPS(Apart(), 30);
}

TEST_CASE(an_id_is_digits) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    for(const char *bad : { "\"\" ping", "+5 ping", "-5 ping", "05 ping", "1e3 ping",
                            "1234567890123456789 ping" }) {
        std::string answer = SS.bridge.Answer(bad);
        CHECK_TRUE(Has(answer, "{\"id\": null, \"ok\": false"));
        CHECK_TRUE(Has(answer, "the id is a number"));
    }
    CHECK_TRUE(Has(SS.bridge.Answer("0 ping"), "{\"id\": 0, \"ok\": true"));
    CHECK_TRUE(Has(SS.bridge.Answer("123456789012345678 ping"),
                   "{\"id\": 123456789012345678, \"ok\": true"));
}

TEST_CASE(nothing_done_while_the_users_menu_is_open) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    SS.GW.context.active = true;
    std::string answer = SS.bridge.Answer("1 select e:40000");
    std::string describe = SS.bridge.Answer("2 describe c:1");
    std::string ping = SS.bridge.Answer("3 ping");
    SS.GW.context.active = false;
    CHECK_TRUE(Has(answer, "a menu is open, waiting for the user"));
    CHECK_TRUE(Has(describe, "a menu is open"));
    CHECK_TRUE(Has(ping, "\"ok\": true"));
    CHECK_TRUE(SS.GW.selection.n == 0);
}

TEST_CASE(answer_next_not_taken_by_a_request_refused) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    SS.bridge.Answer("1 answer-next yes");
    CHECK_TRUE(Has(SS.bridge.Answer("2 nonsense"), "answer-next: not taken: yes"));
    SS.bridge.Answer("3 answer-next yes");
    CHECK_TRUE(Has(SS.bridge.Answer("4 set c:1 \"12"), "answer-next: not taken: yes"));
    CHECK_FALSE(Has(SS.bridge.Answer("5 ping"), "not taken"));
}

TEST_CASE(a_line_made_an_obstacle_by_act) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    hRequest line = DrawLine("0 -10 0", "20 -16 0");
    CHECK_TRUE(line.v != 0);
    std::string answer =
        SS.bridge.Answer(ssprintf("1 act set-obstacle-kind e:%x obstacle", line.entity(0).v));
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(SK.GetRequest(line)->obstacle == Request::OBSTACLE);
    // And by a point of it, made not.
    answer = SS.bridge.Answer(ssprintf("2 act set-obstacle-kind e:%x none", line.entity(1).v));
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(SK.GetRequest(line)->obstacle == 0);
}

TEST_CASE(edit_only_what_its_box_would_be_opened_for) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    CHECK_TRUE(Has(SS.bridge.Answer("1 edit group-name g:1 x"), "references group's page"));
    CHECK_TRUE(Has(SS.bridge.Answer("2 edit times-repeated g:2 3"), "isn't a step and repeat"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 edit group-scale g:2 2"), "isn't a linked file"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 edit helix-pitch g:2 2"), "isn't a helix"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 edit ttf-text r:4 x"), "r:4 isn't text"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 edit point-max-speed g:2 e:10020 3"), "isn't a point"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 edit drive-set-name g:2 i 0 x"), "numbered from 1"));
    // A reference is measured, not set; nothing remembered to undo.
    SS.bridge.Answer("8 act set-reference c:1 on");
    int undo = SS.undo.cnt;
    CHECK_TRUE(Has(SS.bridge.Answer("9 edit constraint-value c:1 25"), "is a reference"));
    CHECK_TRUE(SS.undo.cnt == undo);
    CHECK_EQ_EPS(Apart(), 10);
    // And the box the view's up is opened in after its right, closed.
    Vector right = SS.GW.projRight, up = SS.GW.projUp;
    CHECK_TRUE(Has(SS.bridge.Answer("10 edit view-proj-right \"1, 0, 0\""), "\"ok\": true"));
    CHECK_FALSE(SS.TW.editControl.shown);
    CHECK_TRUE(SS.TW.edit.meaning == TextWindow::Edit::NOTHING);
    SS.GW.projRight = right;
    SS.GW.projUp    = up;
}

TEST_CASE(a_pose_choice_that_isnt_made_says_so) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.bridge.Answer("1 act set-pose-mode g:2 on");
    SS.bridge.Answer("2 act teach-pose g:2 next");
    SS.bridge.Answer("3 set c:1 20");
    SS.bridge.Answer("4 act teach-pose g:2 next");
    SS.bridge.Answer("5 act set-pose-soft c:1 B off");
    CHECK_FALSE(SK.GetConstraint(hConstraint{ 1 })->SoftAtPose(1));
    // Locked against drags, it's hard at every pose.
    SS.bridge.Answer("6 act lock-against-shaping c:1 on");
    std::string answer = SS.bridge.Answer("7 act set-pose-soft c:1 B on");
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_TRUE(Has(answer, "can't be made soft at pose B"));
    CHECK_TRUE(Has(answer, "is locked against drags"));
}

TEST_CASE(act_closes_an_edit_box_first) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.bridge.Answer("1 click property g002-sketch-in-plane");
    SS.bridge.Answer("2 click property rename");
    CHECK_TRUE(SS.TW.editControl.shown);
    CHECK_TRUE(Has(SS.bridge.Answer("3 act rename-group g:2 renamed"), "\"ok\": true"));
    CHECK_FALSE(SS.TW.editControl.shown);
}

namespace {
// A window that's hidden, as the motion window is once it's closed.
class HiddenWindow : public NullWindow {
public:
    bool IsVisible() override { return false; }
};
// One that's minimized, which has no size.
class MinimizedWindow : public NullWindow {
public:
    void GetContentSize(double *width, double *height) override {
        *width  = 0;
        *height = 0;
    }
};
}

TEST_CASE(the_motion_window_hidden_isnt_clicked) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.MW.window = std::make_shared<HiddenWindow>();
    std::string shown = SS.bridge.Answer("1 textwindow motion");
    std::string clicked = SS.bridge.Answer("2 click motion @0:1");
    std::string typed = SS.bridge.Answer("3 type motion 5");
    SS.MW.window = nullptr;
    CHECK_TRUE(Has(shown, "the motion window is hidden"));
    CHECK_TRUE(Has(clicked, "the motion window is hidden"));
    CHECK_TRUE(Has(typed, "the motion window is hidden"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 textwindow motion"), "\"ok\": true"));
}

TEST_CASE(a_point_is_three_finite_numbers) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    Vector offset = SS.GW.offset;
    for(const char *bad : { "1 mouse click nan 0 0", "2 mouse move inf 0 0",
                            "3 mouse move 0 1e999 0", "4 mouse move 0 0 1e13",
                            "5 view center nan 0 0", "6 context-menu 0 inf 0" }) {
        CHECK_TRUE(Has(SS.bridge.Answer(bad), "\"ok\": false"));
    }
    CHECK_TRUE(SS.GW.offset.Equals(offset));
    CHECK_TRUE(std::isfinite(SS.GW.orig.mouse.x) && std::isfinite(SS.GW.orig.mouse.y));
}

TEST_CASE(zoom_to_fit_chosen_from_the_menu_is_kept) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    // Zoomed out a long way, so that the points are near the middle.
    SS.GW.scale /= 50;
    double scale = SS.GW.scale;
    std::string answer = SS.bridge.Answer("1 context-menu 5 5 0 choose \"Zoom to Fit\"");
    CHECK_TRUE(Has(answer, "\"chosen\": \"Zoom to Fit\""));
    CHECK_TRUE(SS.GW.scale > scale * 2);
}

TEST_CASE(nothing_changed_while_the_user_pans_or_scrubs) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.GW.orig.middleOrRightDown = true;
    std::string panning = SS.bridge.Answer("1 view zoom 2");
    std::string selecting = SS.bridge.Answer("2 select e:40000");
    SS.GW.orig.middleOrRightDown = false;
    SS.MW.scrubbing = true;
    std::string scrubbing = SS.bridge.Answer("3 select e:40000");
    SS.MW.scrubbing = false;
    CHECK_TRUE(Has(panning, "\"ok\": false"));
    CHECK_TRUE(Has(selecting, "the user is dragging something"));
    CHECK_TRUE(Has(scrubbing, "the user is dragging something"));
    CHECK_TRUE(SS.GW.selection.n == 0);
}

TEST_CASE(what_an_error_says_is_its_code_when_its_all_put_in) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string answer = SS.bridge.Answer("1 act set-alias c:1 1jt");
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_TRUE(Has(answer, "\"codes\": [\""));
    CHECK_FALSE(Has(answer, "\"codes\": [\"message\""));
}

TEST_CASE(the_view_panned_across_and_back_in_perspective) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    bool perspective = SS.usePerspectiveProj;
    Vector right = SS.GW.projRight, up = SS.GW.projUp;
    SS.usePerspectiveProj = true;
    SS.bridge.Answer("1 view iso");
    Vector offset = SS.GW.offset;
    double scale = SS.GW.scale;
    Point2d down = { 37, -12 };
    SS.GW.orig.mouseOnButtonDown = down;
    // Far out of the window, so it's panned to it, and back.
    CHECK_TRUE(Has(SS.bridge.Answer("2 mouse move 3000 0 0"), "\"ok\": true"));
    bool back = SS.GW.offset.Equals(offset) && SS.GW.scale == scale;
    double drift = Point2d{ SS.GW.orig.mouseOnButtonDown.x - down.x,
                            SS.GW.orig.mouseOnButtonDown.y - down.y }.Magnitude();
    SS.usePerspectiveProj = perspective;
    SS.GW.projRight = right;
    SS.GW.projUp    = up;
    CHECK_TRUE(back);
    CHECK_TRUE(drift < 1e-6);
}

TEST_CASE(the_window_minimized_has_no_mouse) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.GW.window = std::make_shared<MinimizedWindow>();
    std::string clicked = SS.bridge.Answer("1 mouse click 5 5 0");
    std::string menu = SS.bridge.Answer("2 context-menu 5 5 0");
    SS.GW.window = std::make_shared<NullWindow>();
    CHECK_TRUE(Has(clicked, "minimized"));
    CHECK_TRUE(Has(menu, "minimized"));
}

TEST_CASE(an_ok_only_dialog_takes_no_answer) {
    InEnglish();
    Platform::DialogsForTool &d = Platform::dialogsForTool;
    d.active  = true;
    d.answers = { "ok" };
    Platform::MessageDialogRef dialog = Platform::CreateMessageDialog(nullptr);
    dialog->SetMessage("Done.");
    dialog->AddButton("OK", Platform::MessageDialog::Response::OK, true);
    bool ok = (dialog->RunModal() == Platform::MessageDialog::Response::OK);
    std::vector<std::string> left = d.answers;
    d.active = false;
    d.answers.clear();
    d.said.clear();
    d.codes.clear();
    CHECK_TRUE(ok);
    CHECK_TRUE(left.size() == 1 && left[0] == "ok");
}

TEST_CASE(a_mouse_move_leaves_an_edit_box_open) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.bridge.Answer("1 click property g002-sketch-in-plane");
    SS.bridge.Answer("2 click property rename");
    CHECK_TRUE(SS.TW.editControl.shown);
    CHECK_TRUE(Has(SS.bridge.Answer("3 mouse move 5 5 0"), "\"ok\": true"));
    CHECK_TRUE(SS.TW.editControl.shown);
    SS.bridge.Answer("4 mouse click 5 5 0");
    CHECK_FALSE(SS.TW.editControl.shown);
}
