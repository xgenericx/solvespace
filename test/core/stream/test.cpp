#include <chrono>
#include <thread>
#include "solvespace.h"

#include "harness.h"
#if defined(WIN32)
#   include <winsock2.h>
#   include <ws2tcpip.h>
#else
#   include <sys/socket.h>
#   include <netinet/in.h>
#   include <arpa/inet.h>
#   include <fcntl.h>
#   include <unistd.h>
#endif

#if defined(WIN32)
typedef SOCKET Socket;
static void CloseClient(Socket s) { closesocket(s); }
static void NonBlocking(Socket s) { u_long on = 1; ioctlsocket(s, FIONBIO, &on); }
#else
typedef int Socket;
static void CloseClient(Socket s) { close(s); }
static void NonBlocking(Socket s) { fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK); }
#endif

// A tool connecting to the stream, as one on this computer would.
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

// All that's been sent to it, waiting a little for it to arrive.
static std::string Received(Socket s, int waitMs = 50) {
    std::string got;
    auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(waitMs);
    while(std::chrono::steady_clock::now() < until) {
        char buf[1024];
        int n = recv(s, buf, sizeof(buf), 0);
        if(n > 0) {
            got.append(buf, n);
            continue;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return got;
}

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

static Constraint *Get(hConstraint hc) {
    return SK.GetConstraint(hc);
}

namespace {
// A link turning about a pivot, from a fixed stub of a base, with a joint
// angle between the two, aliased jt1; the link's length, len; and a distance
// from the base's end to the link's, with no alias.
struct Pivot {
    hConstraint angle, length, reach;
};
}

static Pivot MakePivot(double degrees) {
    StubUndoMenus();
    hRequest base = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(base.entity(1))->PointForceTo(Vector::From(-6, 0, 0));
    SK.GetEntity(base.entity(2))->PointForceTo(Vector::From(0, 0, 0));
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    double a = degrees * PI / 180;
    hRequest link = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(link.entity(1))->PointForceTo(Vector::From(0, 0, 0));
    SK.GetEntity(link.entity(2))->PointForceTo(Vector::From(8*cos(a), 8*sin(a), 0));
    Constraint::ConstrainCoincident(base.entity(2), link.entity(1));
    Pivot p;
    p.length = Constraint::Constrain(Constraint::Type::PT_PT_DISTANCE,
                                     link.entity(1), link.entity(2), Entity::NO_ENTITY);
    Get(p.length)->valA = 8;
    Get(p.length)->alias = "len";
    p.angle = Constraint::Constrain(Constraint::Type::ANGLE, Entity::NO_ENTITY,
                                    Entity::NO_ENTITY, base.entity(0), link.entity(0));
    Get(p.angle)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(p.angle);
    Constraint::MenuConstrain(Command::JOINT_ANGLE);
    SS.GW.ClearSelection();
    Get(p.angle)->alias = "jt1";
    p.reach = Constraint::Constrain(Constraint::Type::PT_PT_DISTANCE,
                                    base.entity(1), link.entity(2), Entity::NO_ENTITY);
    Get(p.reach)->reference = true;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return p;
}

static std::string Expected(double degrees, double length) {
    return ssprintf("{\"len\": %.10g, \"jt1\": %.10g}\n", length, degrees);
}

// A line holds each dimension with an alias, as it's shown, in its units; and
// none without.
TEST_CASE(dimensions_with_aliases_in_a_line) {
    CHECK_LOAD("../../constraint/alias/workplane.slvs");
    Pivot p = MakePivot(30);
    std::string line = DimensionStream::Line();
    CHECK_TRUE(line.back() == '\n' && line.find('\n') == line.size() - 1);
    double degrees = Get(p.angle)->JointAngleValue();
    CHECK_TRUE(fabs(degrees - 30) < 1e-6);
    CHECK_EQ_STR(line, Expected(degrees, 8));
    CHECK_TRUE(line.find(ssprintf("%.10g", Get(p.reach)->valA)) == std::string::npos);

    // In inches, the length; the angle as it was.
    SS.viewUnits = Unit::INCHES;
    CHECK_EQ_STR(DimensionStream::Line(), Expected(degrees, 8 / 25.4));
    SS.viewUnits = Unit::MM;

    // A reference dimension, given an alias, is in it too, as it measures.
    Get(p.reach)->alias = "reach";
    line = DimensionStream::Line();
    CHECK_TRUE(line.find("\"reach\": ") != std::string::npos);
    Get(p.reach)->alias = "";
}

// Too much waiting for a tool that's behind: the oldest whole lines dropped,
// but for the rest of the one being sent.
TEST_CASE(stream_drops_oldest_lines_for_a_slow_tool) {
    std::string pending;
    DimensionStream::Queue(&pending, "{\"a\": 1}\n", 30);
    DimensionStream::Queue(&pending, "{\"a\": 2}\n", 30);
    DimensionStream::Queue(&pending, "{\"a\": 3}\n", 30);
    CHECK_EQ_STR(pending, "{\"a\": 1}\n{\"a\": 2}\n{\"a\": 3}\n");
    // Part of the first sent already.
    pending.erase(0, 6);
    DimensionStream::Queue(&pending, "{\"a\": 4}\n", 29);
    CHECK_EQ_STR(pending, "1}\n{\"a\": 4}\n");
}

// Streamed to tools that connect: each given what's there as it connects;
// then a line as anything changes, once what changed it's done, and none if
// nothing has; and while dragging, again every so often. One that goes is
// let go of. And it can't listen where something else already is.
TEST_CASE(dimensions_streamed_to_tools) {
    CHECK_LOAD("../../constraint/alias/workplane.slvs");
    Pivot p = MakePivot(30);
    SS.stream.port = 0;
    SS.stream.enabled = true;
    SS.stream.Start();
    CHECK_TRUE(SS.stream.error.empty() && SS.stream.listening > 0);
    int port = SS.stream.listening;

    Socket a = Connect(port);
    CHECK_TRUE(a != (Socket)-1);
    SS.stream.Poll();
    CHECK_TRUE(SS.stream.Readers() == 1);
    CHECK_EQ_STR(Received(a), DimensionStream::Line());
    SS.stream.Poll();
    CHECK_EQ_STR(Received(a), "");

    // Changed twice before it's done: the one line, as it is after.
    Get(p.length)->valA = 9;
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll();
    Get(p.length)->valA = 10;
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll();
    SS.stream.Poll();
    std::string line = Received(a);
    CHECK_EQ_STR(line, Expected(Get(p.angle)->JointAngleValue(), 10));
    // Solved again, the same: nothing.
    SS.MarkGroupDirty(SS.GW.activeGroup);
    SS.GenerateAll();
    SS.stream.Poll();
    CHECK_EQ_STR(Received(a), "");

    // Another connects: it's given the line; the first, nothing again.
    Socket b = Connect(port);
    SS.stream.Poll();
    CHECK_TRUE(SS.stream.Readers() == 2);
    CHECK_EQ_STR(Received(b), line);
    CHECK_EQ_STR(Received(a), "");

    // Dragging, the same again to both, every so often, not at once.
    SS.GW.pending.operation = GraphicsWindow::Pending::DRAGGING_POINTS;
    std::this_thread::sleep_for(std::chrono::milliseconds(DimensionStream::DRAG_REPEAT_MS + 10));
    SS.stream.Poll();
    SS.stream.Poll();
    CHECK_EQ_STR(Received(a), line);
    CHECK_EQ_STR(Received(b), line);
    SS.GW.pending.operation = GraphicsWindow::Pending::NONE;
    std::this_thread::sleep_for(std::chrono::milliseconds(DimensionStream::DRAG_REPEAT_MS + 10));
    SS.stream.Poll();
    CHECK_EQ_STR(Received(a), "");

    // The first goes.
    CloseClient(a);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    SS.stream.Poll();
    CHECK_TRUE(SS.stream.Readers() == 1);

    // Stopped, it lets the second go.
    SS.stream.Stop();
    CHECK_TRUE(SS.stream.Readers() == 0 && SS.stream.listening == 0);
    CloseClient(b);

    // Where something else listens, it can't, and says so.
    Socket other = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    sockaddr_in at = {};
    at.sin_family      = AF_INET;
    at.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    CHECK_TRUE(bind(other, (sockaddr *)&at, sizeof(at)) == 0 && listen(other, 1) == 0);
    socklen_t size = sizeof(at);
    getsockname(other, (sockaddr *)&at, &size);
    SS.stream.port = ntohs(at.sin_port);
    SS.stream.Start();
    CHECK_TRUE(SS.stream.listening == 0 &&
               SS.stream.error == ssprintf("port %d is in use", SS.stream.port));
    CloseClient(other);

    SS.stream.Stop();
    SS.stream.enabled = false;
    SS.stream.port = DimensionStream::DEFAULT_PORT;
}
