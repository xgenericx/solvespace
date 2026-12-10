#include <algorithm>
#include <chrono>
#include <thread>
#include "solvespace.h"
#include "bridge.h"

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

// Nothing that would be remembered to undo is done while the user draws a
// line, since Esc, ending it, undoes the last step remembered, which would
// then be that, and the line left half drawn.
TEST_CASE(a_point_moved_while_the_user_draws_a_line) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    int requests = SK.request.n;
    Vector was = PointAt(0x50000);
    SS.bridge.Answer("1 command line-segment");
    SS.bridge.Answer("2 mouse click 0 -10 0");
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_NEW_LINE_POINT);
    hEntity drawn = SS.GW.pending.point;
    CHECK_TRUE(drawn.v != 0);
    for(const char *refused : { "3 move e:50000 5 25 0", "3 set c:1 20", "3 undo",
                                "3 batch-begin", "3 command delete" }) {
        std::string answer = SS.bridge.Answer(refused);
        CHECK_TRUE(Has(answer, "a line or curve is being drawn; finish it, or key esc, first"));
    }
    CHECK_TRUE(PointAt(0x50000).Equals(was));
    // The line the user's drawing still theirs, its end following the mouse;
    // and the view's still the tool's to change.
    CHECK_TRUE(SS.GW.pending.point.v == drawn.v);
    CHECK_TRUE(Has(SS.bridge.Answer("4 mouse move 10 -10 0"), "\"ok\": true"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 command zoom-to-fit"), "\"ok\": true"));
    // Esc takes the line away, and nothing else.
    CHECK_TRUE(Has(SS.bridge.Answer("6 key esc"), "\"ok\": true"));
    CHECK_TRUE(SK.request.n == requests);
    CHECK_TRUE(PointAt(0x50000).Equals(was));
    CHECK_EQ_EPS(Apart(), 10);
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

// In a batch, not back past where it began, however the undo's asked for:
// by the command or its key too. And what the user undoes past it, as they
// may meanwhile, is theirs to redo, after.
TEST_CASE(a_batch_not_undone_past_by_the_command_or_key) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
    CHECK_TRUE(Has(SS.bridge.Answer("1 set c:1 20"), "\"ok\": true"));
    int before = SS.undo.cnt;
    SS.bridge.Answer("2 batch-begin");
    for(const char *undo : { "3 undo", "3 command undo", "3 key ctrl+z" }) {
        CHECK_TRUE(Has(SS.bridge.Answer(undo), "not back past where the batch began"));
    }
    CHECK_EQ_EPS(Apart(), 20);
    CHECK_TRUE(Has(SS.bridge.Answer("4 set c:1 30"), "\"ok\": true"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 key ctrl+z"), "\"ok\": true"));
    CHECK_EQ_EPS(Apart(), 20);
    // The user's undone it all, as they can meanwhile.
    SS.UndoUndo();
    SS.UndoUndo();
    int redo = SS.redo.cnt;
    CHECK_EQ_EPS(Apart(), 10);
    SS.bridge.Answer("6 batch-end");
    CHECK_TRUE(SS.redo.cnt == redo);
    SS.UndoRedo();
    SS.UndoRedo();
    CHECK_EQ_EPS(Apart(), 20);
    CHECK_TRUE(SS.undo.cnt == before + 1);
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
}

// A batch with nothing done in it leaves no step to undo, and what could be
// redone before it as it was.
TEST_CASE(an_empty_batch_leaves_no_trace) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
    SS.bridge.Answer("1 set c:1 20");
    SS.bridge.Answer("2 set c:1 30");
    SS.bridge.Answer("3 undo");
    int undo = SS.undo.cnt, redo = SS.redo.cnt;
    std::string steps = SS.bridge.Answer("4 state");
    steps = steps.substr(steps.find("\"steps\": "), 12);
    CHECK_TRUE(Has(SS.bridge.Answer("5 batch-begin"), "\"ok\": true"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 batch-end"), "\"folded\": 0"));
    CHECK_TRUE(SS.undo.cnt == undo && SS.redo.cnt == redo);
    CHECK_TRUE(Has(SS.bridge.Answer("7 state"), steps));
    CHECK_EQ_EPS(Apart(), 20);
    SS.bridge.Answer("8 redo");
    CHECK_EQ_EPS(Apart(), 30);
    // And so as the bridge stops, as when its tool goes.
    SS.bridge.Answer("9 undo");
    SS.bridge.Answer("10 batch-begin");
    SS.bridge.Stop();
    CHECK_TRUE(SS.undo.cnt == undo && SS.redo.cnt == redo);
    // But one in which something's done is a step, as ever, and lets go of
    // what could be redone.
    SS.bridge.Answer("11 batch-begin");
    SS.bridge.Answer("12 set c:1 40");
    SS.bridge.Answer("13 batch-end");
    CHECK_TRUE(SS.undo.cnt == undo + 1 && SS.redo.cnt == 0);
    SS.UndoClearStack(&SS.undo);
    SS.UndoClearStack(&SS.redo);
}

// Every step remembered, undone and redone counted, past where the history's
// full and stops counting.
TEST_CASE(steps_counted_past_a_full_history) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    uint64_t was = SS.undoSteps;
    for(int i = 0; i < SolveSpaceUI::MAX_UNDO + 5; i++) SS.UndoRemember();
    CHECK_TRUE(SS.undo.cnt == SolveSpaceUI::MAX_UNDO);
    SS.UndoUndo();
    SS.UndoRedo();
    CHECK_TRUE(SS.undoSteps == was + SolveSpaceUI::MAX_UNDO + 7);
    CHECK_TRUE(Has(SS.bridge.Answer("1 state"),
                   ssprintf("\"steps\": %d", (int)SS.undoSteps)));
    CHECK_LOAD("two_points.slvs");
    CHECK_TRUE(SS.undoSteps == 0);
}

// Why something wasn't done is what was said of it, with its code, when the
// verb itself says nothing more.
TEST_CASE(what_wasnt_done_says_what_was_said) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    std::string answer = SS.bridge.Answer("1 set c:1 abc");
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_FALSE(Has(answer, "\"error\": \"\""));
    CHECK_TRUE(Has(answer, "\"code\": \""));
    size_t error = answer.find("\"error\": \""), said = answer.find("\"messages\": [\"");
    CHECK_TRUE(error != std::string::npos && said != std::string::npos);
    size_t end = answer.find("\", \"code\": ", error);
    CHECK_TRUE(end != std::string::npos);
    std::string why = answer.substr(error + 10, end - error - 10);
    CHECK_TRUE(answer.compare(said + 14, why.size(), why) == 0);
}

// A point's moved only to where three finite numbers say.
TEST_CASE(moved_only_to_a_finite_point) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Vector was = PointAt(0x50000);
    for(const char *bad : { "1 move e:50000 nan 0 0", "1 move e:50000 0 inf 0",
                            "1 move e:50000 0 0 1e400", "1 move e:50000 0 0 x" }) {
        CHECK_TRUE(Has(SS.bridge.Answer(bad), "\"ok\": false"));
    }
    CHECK_TRUE(PointAt(0x50000).Equals(was));
}

// The middle button let go of outside the window, which then hears nothing
// of it, isn't held when the mouse has left; nor is it let go by a move with
// the left held too.
TEST_CASE(the_middle_button_let_go_outside) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    Platform::MouseEvent press = {};
    press.type   = Platform::MouseEvent::Type::PRESS;
    press.button = Platform::MouseEvent::Button::MIDDLE;
    press.x = 400;
    press.y = 300;
    SS.GW.MouseEvent(press);
    CHECK_TRUE(SS.GW.orig.middleOrRightDown);
    Platform::MouseEvent both = press;
    both.type   = Platform::MouseEvent::Type::MOTION;
    both.button = Platform::MouseEvent::Button::LEFT;
    SS.GW.MouseEvent(both);
    CHECK_TRUE(SS.GW.orig.middleOrRightDown);
    Platform::MouseEvent leave = {};
    leave.type = Platform::MouseEvent::Type::LEAVE;
    SS.GW.MouseEvent(leave);
    CHECK_FALSE(SS.GW.orig.middleOrRightDown);
    CHECK_TRUE(Has(SS.bridge.Answer("1 select e:40000"), "\"ok\": true"));
    SS.GW.orig.mouseDown = false;
}

// The motion window's text isn't answered while it's hidden, as what it
// showed last may be gone.
TEST_CASE(the_motion_window_hidden_isnt_answered) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    SS.MW.window = std::make_shared<HiddenWindow>();
    double speed = SS.posePlay.speed;
    std::string answer = SS.bridge.Answer("1 act play-speed 3");
    SS.MW.window = nullptr;
    SS.posePlay.speed = speed;
    CHECK_TRUE(Has(answer, "\"ok\": true, \"result\": null"));
}

// What was sent before a tool stopped sending answered, a wait and what's
// after it too; and answer-next given before a wait, which it doesn't take,
// said not to be.
TEST_CASE(a_wait_sent_before_a_tool_stopped_sending_is_answered) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string token = Listen();
    Socket s = Connect();
    CHECK_TRUE(s != (Socket)-1);
    Send(s, "hello " + token + "\n1 answer-next yes\n2 wait 200\n3 ping\n");
    DoneSending(s);
    std::string got;
    Hear(s, &got, 4, 3000);
    CHECK_TRUE(Has(got, "{\"id\": 2, \"ok\": true"));
    CHECK_TRUE(Has(got, "{\"id\": 3, \"ok\": true"));
    size_t wait = got.find("{\"id\": 2,");
    CHECK_TRUE(wait != std::string::npos &&
               got.find("answer-next: not taken: yes", wait) < got.find("{\"id\": 3,"));
    CloseClient(s);
    SS.bridge.Stop();
}

// One refused hears why, though it's sent something already, which on
// Windows, closed unread, would lose what it was told.
TEST_CASE(those_refused_hear_why) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string token = Listen();
    std::vector<Socket> sockets;
    for(int i = 0; i < Bridge::MOST_TOOLS; i++) sockets.push_back(Greeted(token));
    CHECK_TRUE(SS.bridge.Tools() == Bridge::MOST_TOOLS);
    Socket more = Connect();
    Send(more, "hello " + token + "\n1 ping\n");
    std::string got;
    Hear(more, &got, 1, 2000);
    CHECK_TRUE(Has(got, "as many tools are connected as may be"));
    CloseClient(more);
    for(Socket s : sockets) CloseClient(s);
    SS.bridge.Stop();
    // Nor one that doesn't say hello first.
    token = Listen();
    Socket rude = Connect();
    Send(rude, "1 ping\n2 ping\n");
    got.clear();
    Hear(rude, &got, 1, 2000);
    CHECK_TRUE(Has(got, "say hello <token> first"));
    CloseClient(rude);
    SS.bridge.Stop();
}

// A hello that's arrived while SolveSpace was busy for longer than a tool
// has to say it is taken, not let go unread.
TEST_CASE(a_hello_kept_waiting_is_taken) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string token = Listen();
    Socket s = Connect();
    SS.bridge.Poll();
    Send(s, "hello " + token + "\n");
    std::this_thread::sleep_for(std::chrono::milliseconds(Bridge::HELLO_MS + 200));
    std::string got;
    Hear(s, &got, 1, 2000);
    CHECK_TRUE(Has(got, "{\"id\": 0, \"ok\": true"));
    CHECK_TRUE(SS.bridge.Tools() == 1);
    CloseClient(s);
    SS.bridge.Stop();
}

// The settings that change what's done: read anywhere; set only where
// there's no window, the user's being theirs, as the configuration screen
// would set them.
TEST_CASE(config_seen_and_set_headless) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    std::string config = SS.bridge.Answer("1 config");
    for(const char *name : { "\"units\": \"", "\"edit-new-dimensions\": ",
                             "\"automatic-line-constraints\": ", "\"grid-spacing\": ",
                             "\"chord-tolerance\": ", "\"obstacle-clearance\": ",
                             "\"digits-mm\": " }) {
        CHECK_TRUE(Has(config, name));
    }
    // Live, only if the user lets tools change their settings.
    bool may = ForTool::ToolsMaySetConfig();
    ForTool::SetToolsMaySetConfig(false);
    CHECK_TRUE(Has(SS.bridge.Answer("2 config set units in"), "left to them"));
    ForTool::SetToolsMaySetConfig(may);
    bool headless = SS.bridge.headless;
    bool edit = SS.immediatelyEditDimension, autoLines = SS.automaticLineConstraints;
    double grid = SS.gridSpacing;
    Unit units = SS.viewUnits;
    int digits = SS.afterDecimalMm;
    SS.bridge.headless = true;
    CHECK_TRUE(Has(SS.bridge.Answer("3 config set units in"), "\"units\": \"in\""));
    CHECK_TRUE(SS.viewUnits == Unit::INCHES);
    CHECK_TRUE(Has(SS.bridge.Answer("4 config set units ft-in"), "\"units\": \"ft-in\""));
    CHECK_TRUE(Has(SS.bridge.Answer("5 config set units furlongs"), "units are mm, m, in"));
    for(const char *off : { "off", "false", "0" }) {
        SS.immediatelyEditDimension = true;
        SS.bridge.Answer(std::string("6 config set edit-new-dimensions ") + off);
        CHECK_FALSE(SS.immediatelyEditDimension);
    }
    for(const char *on : { "on", "true", "1" }) {
        SS.automaticLineConstraints = false;
        SS.bridge.Answer(std::string("7 config set automatic-line-constraints ") + on);
        CHECK_TRUE(SS.automaticLineConstraints);
    }
    CHECK_TRUE(Has(SS.bridge.Answer("8 config set snap-grid maybe"), "is on or off"));
    CHECK_TRUE(Has(SS.bridge.Answer("9 config set grid-spacing 2.5"), "\"grid-spacing\": 2.5"));
    CHECK_TRUE(Has(SS.bridge.Answer("10 config set grid-spacing 0"), "from 0.001 to 10000"));
    CHECK_TRUE(Has(SS.bridge.Answer("11 config set grid-spacing 2mm"), "is a number"));
    CHECK_TRUE(Has(SS.bridge.Answer("12 config set digits-mm 9"), "a whole number from 0 to 8"));
    CHECK_TRUE(Has(SS.bridge.Answer("13 config set digits-mm 4"), "\"digits-mm\": 4"));
    CHECK_TRUE(Has(SS.bridge.Answer("14 config set obstacle-clearance -1"),
                   "A clearance can't be less than none."));
    CHECK_TRUE(Has(SS.bridge.Answer("15 config set nothing 1"), "there's no setting nothing"));
    SS.bridge.headless = headless;
    SS.immediatelyEditDimension = edit;
    SS.automaticLineConstraints = autoLines;
    SS.gridSpacing = grid;
    SS.viewUnits = units;
    SS.afterDecimalMm = digits;
}

// A batch isn't ended while a line's being drawn, since Esc, ending it, would
// undo the step it was begun with, which would be the batch's then, and what
// was done in it with it.
TEST_CASE(a_batch_not_ended_while_a_line_is_drawn) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    int before = SS.undo.cnt;
    SS.bridge.Answer("1 batch-begin");
    SS.bridge.Answer("2 set c:1 20");
    SS.bridge.Answer("3 command line-segment");
    SS.bridge.Answer("4 mouse click 0 -10 0");
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_NEW_LINE_POINT);
    CHECK_TRUE(Has(SS.bridge.Answer("5 batch-end"),
                   "\"error\": \"a line or curve is being drawn; finish it, or key esc, first\""));
    CHECK_TRUE(SS.bridge.batching);
    SS.bridge.Answer("6 key esc");
    CHECK_EQ_EPS(Apart(), 20);
    CHECK_TRUE(Has(SS.bridge.Answer("7 batch-end"), "\"ok\": true"));
    CHECK_TRUE(SS.undo.cnt == before + 1);
    SS.UndoUndo();
    CHECK_EQ_EPS(Apart(), 10);
}

// Nor as the bridge stops, nor as its tool goes: it's ended once the line's
// done with, or the drag.
TEST_CASE(a_batch_left_while_a_line_is_drawn_ends_after) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    int before = SS.undo.cnt;
    SS.bridge.Answer("1 batch-begin");
    SS.bridge.Answer("2 set c:1 20");
    SS.bridge.Answer("3 command line-segment");
    SS.bridge.Answer("4 mouse click 0 -10 0");
    SS.bridge.Stop();
    CHECK_TRUE(SS.bridge.batching);
    SS.bridge.Poll();
    CHECK_TRUE(SS.bridge.batching);
    // The user's Esc, which takes the line away, and only it.
    GraphicsWindow::MenuEdit(Command::UNSELECT_ALL);
    CHECK_EQ_EPS(Apart(), 20);
    SS.bridge.Poll();
    CHECK_FALSE(SS.bridge.batching);
    CHECK_TRUE(SS.undo.cnt == before + 1);
    // And its tool gone, as the user drags.
    std::string token = Listen();
    Socket s = Greeted(token);
    CHECK_TRUE(s != (Socket)-1);
    CHECK_TRUE(Has(Ask(s, "5 batch-begin"), "\"ok\": true"));
    CHECK_TRUE(Has(Ask(s, "6 set c:1 30"), "\"ok\": true"));
    SS.GW.orig.mouseDown = true;
    CloseClient(s);
    auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
    while(SS.bridge.Tools() == 1 && std::chrono::steady_clock::now() < until) {
        SS.bridge.Poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    CHECK_TRUE(SS.bridge.Tools() == 0);
    CHECK_TRUE(SS.bridge.batching);
    SS.GW.orig.mouseDown = false;
    SS.bridge.Poll();
    CHECK_FALSE(SS.bridge.batching);
    CHECK_TRUE(SS.undo.cnt == before + 2);
    SS.UndoUndo();
    CHECK_EQ_EPS(Apart(), 20);
    SS.bridge.Stop();
}

// Nor is the line the user's drawing ended by home, which would leave the
// part drawn; but Esc, as Unselect All, and Anywhere In 3d, which remember
// nothing to undo, are done.
TEST_CASE(home_not_while_a_line_is_drawn) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    int requests = SK.request.n;
    SS.bridge.Answer("1 command line-segment");
    SS.bridge.Answer("2 mouse click 0 -10 0");
    CHECK_TRUE(Has(SS.bridge.Answer("3 home"), "a line or curve is being drawn"));
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_NEW_LINE_POINT);
    CHECK_TRUE(Has(SS.bridge.Answer("4 command anywhere-in-3d"), "\"ok\": true"));
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_NEW_LINE_POINT);
    CHECK_TRUE(Has(SS.bridge.Answer("5 command unselect-all"), "\"ok\": true"));
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    CHECK_TRUE(SK.request.n == requests);
}

// A batch with nothing done in it leaves the sketch as saved as it was; and
// its beginning doesn't make it unsaved, though what's done in it does.
TEST_CASE(an_empty_batch_leaves_it_saved) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    SS.unsaved = false;
    SS.bridge.Answer("1 batch-begin");
    CHECK_FALSE(SS.unsaved);
    SS.bridge.Answer("2 batch-end");
    CHECK_FALSE(SS.unsaved);
    SS.bridge.Answer("3 batch-begin");
    SS.bridge.Answer("4 set c:1 20");
    SS.bridge.Answer("5 batch-end");
    CHECK_TRUE(SS.unsaved);
    SS.unsaved = false;
}

// A tool that's said all it will, waiting, doesn't wake a SolveSpace with no
// window at once, again and again, as its connection's end would.
TEST_CASE(a_tool_thats_said_all_doesnt_spin_the_wait) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string token = Listen();
    Socket s = Connect();
    CHECK_TRUE(s != (Socket)-1);
    Send(s, "hello " + token + "\n1 wait 5000\n");
    DoneSending(s);
    std::string got;
    Hear(s, &got, 1, 2000);
    CHECK_TRUE(Has(got, "\"id\": 0, \"ok\": true"));
    for(int i = 0; i < 5; i++) {
        SS.bridge.Poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    auto began = std::chrono::steady_clock::now();
    for(int i = 0; i < 10; i++) SS.bridge.Wait(1000);
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                          began).count();
    // Each as long as a wait's looked at again, 20 ms.
    CHECK_TRUE(ms > 60);
    CloseClient(s);
    SS.bridge.Stop();
}

// Never is a setting only of near singular.
TEST_CASE(config_set_never_only_for_near_singular) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    bool headless = SS.bridge.headless;
    double perspective = SS.cameraTangent, singular = SS.poseWalk.singularBelow;
    SS.bridge.headless = true;
    CHECK_TRUE(Has(SS.bridge.Answer("1 config set perspective-factor never"),
                   "perspective-factor is a number, not 'never'"));
    CHECK_TRUE(SS.cameraTangent == perspective);
    CHECK_TRUE(Has(SS.bridge.Answer("2 config set near-singular-below never"), "\"ok\": true"));
    CHECK_TRUE(SS.poseWalk.singularBelow == 0);
    SS.bridge.headless = headless;
    SS.cameraTangent = perspective;
    SS.poseWalk.singularBelow = singular;
}

// Each nudge a tool asks for is its own step to undo, however soon after the
// last; the user's own, one soon after the other, are one, as ever.
TEST_CASE(a_tools_nudges_each_a_step) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    int before = SS.undo.cnt;
    CHECK_TRUE(Has(SS.bridge.Answer("1 click property id:nudge-constraint.+:1"), "\"ok\": true"));
    CHECK_TRUE(Has(SS.bridge.Answer("2 click property id:nudge-constraint.+:1"), "\"ok\": true"));
    CHECK_TRUE(SS.undo.cnt == before + 2);
    double twice = Apart();
    CHECK_TRUE(twice > 10);
    SS.UndoUndo();
    CHECK_TRUE(Apart() > 10 && Apart() < twice);
    SS.UndoRedo();
    // The user's, after the tool's, its own; and the next, soon after, with it.
    CHECK_TRUE(SK.GetConstraint(hConstraint{ 1 })->Nudge(+1));
    CHECK_TRUE(SS.undo.cnt == before + 3);
    CHECK_TRUE(SK.GetConstraint(hConstraint{ 1 })->Nudge(+1));
    CHECK_TRUE(SS.undo.cnt == before + 3);
    SS.lastNudge.h = {};
}

// Nor while a spline's being drawn, which Esc ends, kept as far as it's
// drawn: its step, of all of it, isn't folded into the batch half drawn, nor
// is a step remembered between it and the rest of it; and a batch left
// meanwhile is ended once it's done with.
TEST_CASE(a_batch_not_ended_while_a_spline_is_drawn) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    Windows windows;
    int before = SS.undo.cnt, requests = SK.request.n;
    SS.bridge.Answer("1 batch-begin");
    SS.bridge.Answer("2 set c:1 20");
    SS.bridge.Answer("3 command bezier-cubic-spline");
    SS.bridge.Answer("4 mouse click 0 -10 0");
    SS.bridge.Answer("5 mouse click 10 -10 0");
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::DRAGGING_NEW_CUBIC_POINT);
    CHECK_TRUE(Has(SS.bridge.Answer("6 batch-end"),
                   "\"error\": \"a line or curve is being drawn; finish it, or key esc, first\""));
    CHECK_TRUE(Has(SS.bridge.Answer("7 set c:1 30"), "a line or curve is being drawn"));
    CHECK_TRUE(Has(SS.bridge.Answer("8 home"), "a line or curve is being drawn"));
    CHECK_TRUE(SS.bridge.batching);
    SS.bridge.Stop();
    SS.bridge.Poll();
    CHECK_TRUE(SS.bridge.batching);
    // The user's Esc, which ends it, kept.
    GraphicsWindow::MenuEdit(Command::UNSELECT_ALL);
    CHECK_TRUE(SS.GW.pending.operation == GraphicsWindow::Pending::NONE);
    CHECK_TRUE(SK.request.n == requests + 1);
    SS.bridge.Poll();
    CHECK_FALSE(SS.bridge.batching);
    CHECK_TRUE(SS.undo.cnt == before + 1);
    CHECK_EQ_EPS(Apart(), 20);
    SS.UndoUndo();
    CHECK_EQ_EPS(Apart(), 10);
    CHECK_TRUE(SK.request.n == requests);
}

TEST_CASE(new_and_open_ask_first_as_for_the_user) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    Platform::Path other = helper->GetAssetPath(__FILE__, "opened.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(other));
    std::string quoted;
    for(char ch : other.raw) {
        if(ch == '"' || ch == 0x5c) quoted += (char)0x5c;
        quoted += ch;
    }
    SS.bridge.Answer("1 set c:1 20");
    CHECK_TRUE(SS.unsaved);
    // Not saved, and not told what to do: asked, cancelled, nothing put away.
    std::string answer = SS.bridge.Answer("2 command new");
    CHECK_TRUE(Has(answer, "\"ok\": true"));
    CHECK_TRUE(Has(answer, "-> cancel"));
    CHECK_EQ_EPS(Apart(), 20);
    // Nor while a batch is open, whatever's answered.
    SS.bridge.Answer("3 batch-begin");
    SS.bridge.Answer("4 answer-next no");
    CHECK_TRUE(Has(SS.bridge.Answer("5 command new"), "not while a batch is open"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 key ctrl+o"), "not while a batch is open"));
    SS.bridge.Answer("7 batch-end");
    CHECK_EQ_EPS(Apart(), 20);
    // Told not to save it: a new sketch.
    SS.bridge.Answer("8 answer-next no");
    CHECK_TRUE(Has(SS.bridge.Answer("9 command new"), "\"ok\": true"));
    CHECK_TRUE(SK.constraint.n == 0);
    // And, saved as it is, a file opened, as given.
    SS.bridge.Answer("10 answer-next file \"" + quoted + "\"");
    CHECK_TRUE(Has(SS.bridge.Answer("11 command open"), "\"ok\": true"));
    CHECK_TRUE(SK.constraint.n == 1);
    CHECK_EQ_EPS(Apart(), 10);
    // Quitting is still the user's.
    CHECK_TRUE(Has(SS.bridge.Answer("12 command exit"), "left to them"));
    Platform::RemoveFile(other);
}

TEST_CASE(the_users_settings_set_unless_they_say_not) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    bool was = ForTool::ToolsMaySetConfig();
    int digits = SS.afterDecimalMm;
    ForTool::SetToolsMaySetConfig(true);
    CHECK_TRUE(Has(SS.bridge.Answer("1 config set digits-mm 3"), "\"digits-mm\": 3"));
    CHECK_TRUE(SS.afterDecimalMm == 3);
    ForTool::SetToolsMaySetConfig(false);
    CHECK_TRUE(Has(SS.bridge.Answer("2 config set digits-mm 2"), "left to them"));
    CHECK_TRUE(SS.afterDecimalMm == 3);
    // And the choice itself is the user's: a tool's click on it does nothing.
    SS.bridge.Answer("3 command configuration");
    std::string answer = SS.bridge.Answer("4 textwindow");
    size_t at = answer.find("change-bridge-config");
    CHECK_TRUE(at != std::string::npos);
    std::string id = answer.substr(at, answer.find('"', at) - at);
    CHECK_TRUE(Has(SS.bridge.Answer("5 click property id:" + id), "left to the user"));
    CHECK_FALSE(ForTool::ToolsMaySetConfig());
    SS.afterDecimalMm = digits;
    ForTool::SetToolsMaySetConfig(was);
}

// The id of the first link on the screen whose id begins so.
static std::string LinkIdShown(const std::string &begins) {
    std::string answer = SS.bridge.Answer("0 textwindow");
    size_t at = answer.find("\"id\": \"" + begins);
    if(at == std::string::npos) return "";
    at += 7;
    return answer.substr(at, answer.find('"', at) - at);
}

TEST_CASE(the_users_settings_left_to_them_however_theyre_reached) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    Windows windows;
    bool was = ForTool::ToolsMaySetConfig();
    double grid = SS.gridSpacing, chord = SS.chordTol;
    bool backFaces = SS.drawBackFaces, stream = SS.stream.enabled;
    ForTool::SetToolsMaySetConfig(false);
    // By the box for one, by an action that sets one, by a click on its
    // link, and by typing into the box that opens.
    CHECK_TRUE(Has(SS.bridge.Answer("1 edit grid-spacing 7"), "left to them"));
    CHECK_TRUE(Has(SS.bridge.Answer("2 act set-chord-tolerance 2"), "left to them"));
    SS.bridge.Answer("3 command configuration");
    std::string back = LinkIdShown("change-back-faces");
    CHECK_FALSE(back.empty());
    CHECK_TRUE(Has(SS.bridge.Answer("4 click property id:" + back), "left to them"));
    std::string spacing = LinkIdShown("change-grid-spacing");
    CHECK_FALSE(spacing.empty());
    CHECK_TRUE(Has(SS.bridge.Answer("5 click property id:" + spacing), "left to them"));
    SS.TW.edit.meaning = TextWindow::Edit::GRID_SPACING;
    SS.TW.ShowEditControl(3, "5");
    CHECK_TRUE(Has(SS.bridge.Answer("6 type property 7"), "left to them"));
    SS.TW.HideEditControl();
    SS.TW.edit.meaning = TextWindow::Edit::NOTHING;
    CHECK_TRUE(SS.gridSpacing == grid && SS.chordTol == chord && SS.drawBackFaces == backFaces);
    // What only changes what's shown on the page still may be.
    CHECK_TRUE(Has(SS.bridge.Answer("7 home"), "\"ok\": true"));
    // Told they may, as before.
    ForTool::SetToolsMaySetConfig(true);
    CHECK_TRUE(Has(SS.bridge.Answer("8 edit grid-spacing 7"), "\"ok\": true"));
    CHECK_TRUE(SS.gridSpacing == 7);
    // Listening on the network is the user's either way.
    CHECK_TRUE(Has(SS.bridge.Answer("9 edit stream-port 1234"), "left to the user"));
    SS.bridge.Answer("10 command configuration");
    std::string streamed = LinkIdShown("change-stream-dimensions");
    CHECK_FALSE(streamed.empty());
    CHECK_TRUE(Has(SS.bridge.Answer("11 click property id:" + streamed), "left to the user"));
    CHECK_TRUE(SS.stream.enabled == stream);
    SS.gridSpacing = grid;
    ForTool::SetToolsMaySetConfig(was);
}
