#include <algorithm>
#include <chrono>
#include <functional>
#include <thread>
#include "solvespace.h"
#include "bridge.h"

#include "harness.h"
#if defined(WIN32)
#   include <winsock2.h>
#   include <ws2tcpip.h>
#   include <process.h>
#   include <psapi.h>
#else
#   include <sys/socket.h>
#   include <netinet/in.h>
#   include <arpa/inet.h>
#   include <fcntl.h>
#   include <unistd.h>
#endif

// The bridge: waiting for what changes, counting, lists a part at a time, a
// batch folded; and how long each verb takes on a large sketch. The fixture
// is two points 10 mm apart, c:1, in a workplane: e:40000 and e:50000.

#if defined(WIN32)
typedef SOCKET Socket;
static void CloseClient(Socket s) { closesocket(s); }
static void NonBlocking(Socket s) { u_long on = 1; ioctlsocket(s, FIONBIO, &on); }
#else
typedef int Socket;
static void CloseClient(Socket s) { close(s); }
static void NonBlocking(Socket s) { fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK); }
#endif

#include "../bridge/bridgetest.h"

static double MsSince(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t)
        .count();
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

// Listening, on any port; its token.
static std::string Listen() {
    SS.bridge.port = 0;
    SS.bridge.Start();
    std::string info;
    Platform::ReadFile(InfoFile(), &info);
    size_t at = info.find("\"token\": \"");
    return (at == std::string::npos) ? "" : info.substr(at + 10, 32);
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
    Ask(s, "hello " + token);
    return s;
}

TEST_CASE(a_wait_answered_by_what_another_tool_changes) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    std::string token = Listen();
    CHECK_TRUE(token.size() == 32);
    Socket a = Greeted(token), b = Greeted(token);
    CHECK_TRUE(a != (Socket)-1 && b != (Socket)-1);
    // Not answered, while nothing it watches changes.
    Send(a, "1 wait 5000 selection\n");
    std::string got;
    Hear(a, &got, 1, 100);
    CHECK_EQ_STR(got, "");
    // And the other tool is answered meanwhile; and what it selects answers
    // the wait.
    CHECK_TRUE(Has(Ask(b, "2 select e:40000"), "\"ok\": true"));
    Hear(a, &got, 1, 2000);
    CHECK_TRUE(Has(got, "{\"id\": 1, \"ok\": true, \"result\": {\"changed\": [\"selection\"], "
                        "\"state\": {"));
    CHECK_TRUE(Has(got, "\"selected\": 1"));
    // The sketch, changed.
    got.clear();
    Send(a, "3 wait 5000 sketch\n");
    Hear(a, &got, 1, 50);
    CHECK_EQ_STR(got, "");
    Ask(b, "4 set c:1 20");
    Hear(a, &got, 1, 2000);
    CHECK_TRUE(Has(got, "{\"id\": 3, \"ok\": true, \"result\": {\"changed\": [\"sketch\"]"));
    // Any of it, if none's named.
    got.clear();
    Send(a, "5 wait 5000\n");
    Hear(a, &got, 1, 50);
    Ask(b, "6 clear-selection");
    Hear(a, &got, 1, 2000);
    CHECK_TRUE(Has(got, "{\"id\": 5, \"ok\": true, \"result\": {\"changed\": [\"selection\""));
    CloseClient(a);
    CloseClient(b);
    SS.bridge.Stop();
}

TEST_CASE(a_wait_answered_when_its_time_is_up) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string token = Listen();
    Socket a = Greeted(token);
    auto started = std::chrono::steady_clock::now();
    Send(a, "1 wait 150 sketch view\n");
    std::string got;
    Hear(a, &got, 1, 3000);
    double ms = MsSince(started);
    CHECK_TRUE(Has(got, "{\"id\": 1, \"ok\": true, \"result\": {\"changed\": [], \"state\": {"));
    CHECK_TRUE(ms >= 145);
    // At once, for 0; and as asked other than by a tool.
    CHECK_TRUE(Has(Ask(a, "2 wait 0"), "\"changed\": []"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 wait 60000"), "\"changed\": []"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 wait soon"), "wait <ms> [selection]"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 wait 10 colours"), "'colours' isn't selection"));
    CloseClient(a);
    SS.bridge.Stop();
}

TEST_CASE(what_a_tool_asks_after_a_wait_is_answered_after_it) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string token = Listen();
    Socket a = Greeted(token), b = Greeted(token);
    Send(a, "1 wait 300 view\n2 ping\n");
    std::string got;
    Hear(a, &got, 1, 50);
    CHECK_EQ_STR(got, "");
    // Another's answered meanwhile.
    CHECK_TRUE(Has(Ask(b, "3 ping"), "\"id\": 3, \"ok\": true"));
    Hear(a, &got, 1, 0);
    CHECK_EQ_STR(got, "");
    // And the wait, then what was asked after it, in order.
    Hear(a, &got, 2, 3000);
    size_t wait = got.find("{\"id\": 1, \"ok\": true"), ping = got.find("{\"id\": 2, \"ok\": true");
    CHECK_TRUE(wait != std::string::npos && ping != std::string::npos && wait < ping);
    CloseClient(a);
    CloseClient(b);
    SS.bridge.Stop();
}

// Dropped once it's answered: a tool that's said all it will may still be
// reading, as one that's only stopped sending is, which can't be told apart.
TEST_CASE(a_wait_whose_tool_goes_is_dropped) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    std::string token = Listen();
    Socket a = Greeted(token), b = Greeted(token);
    Send(a, "1 wait 300\n");
    std::string got;
    Hear(a, &got, 1, 50);
    CHECK_TRUE(SS.bridge.Tools() == 2);
    CloseClient(a);
    auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
    while(SS.bridge.Tools() == 2 && std::chrono::steady_clock::now() < until) {
        SS.bridge.Poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    CHECK_TRUE(SS.bridge.Tools() == 1);
    CHECK_TRUE(Has(Ask(b, "2 ping"), "\"id\": 2, \"ok\": true"));
    CloseClient(b);
    SS.bridge.Stop();
}

TEST_CASE(counted_and_listed_a_part_at_a_time) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    CHECK_TRUE(Has(SS.bridge.Answer("1 count entities"),
                   ssprintf("\"result\": {\"n\": %d}", SK.entity.n)));
    CHECK_TRUE(Has(SS.bridge.Answer("2 count constraints g:2"), "\"result\": {\"n\": 1}"));
    CHECK_TRUE(Has(SS.bridge.Answer("3 count requests g:99"), "\"result\": {\"n\": 0}"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 count colours"), "\"ok\": false"));
    CHECK_TRUE(Has(SS.bridge.Answer("5 count entities limit 2"), "\"ok\": false"));
    // From the nth on.
    std::string second = ssprintf("[{\"h\": \"e:%x\"", SK.entity[1].h.v);
    CHECK_TRUE(Has(SS.bridge.Answer("6 list entities limit 1 offset 1"), second));
    std::string answer = SS.bridge.Answer("7 list entities g:2 offset 1");
    CHECK_FALSE(Has(answer, "\"h\": \"e:40000\""));
    CHECK_TRUE(Has(answer, "\"h\": \"e:50000\""));
    CHECK_TRUE(Has(SS.bridge.Answer("8 list constraints offset 5"), "\"result\": []"));
    // A line drawn is counted with the requests.
    Windows windows;
    int requests = SK.request.n;
    hRequest line = DrawLine("0 -10 0", "20 -16 0");
    CHECK_TRUE(line.v != 0);
    CHECK_EQ_EPS(PointAt(line.entity(2).v).x, 20);
    CHECK_TRUE(Has(SS.bridge.Answer("9 count requests"),
                   ssprintf("\"result\": {\"n\": %d}", requests + 1)));
    CHECK_TRUE(Has(SS.bridge.Answer(ssprintf("10 list requests offset %d", requests)),
                   ssprintf("[{\"h\": \"r:%x\"", line.v)));
}

TEST_CASE(a_batch_says_how_many_steps_it_folded) {
    CHECK_LOAD("two_points.slvs");
    InEnglish();
    StubUndoMenus();
    SS.UndoClearStack(&SS.undo);
    SS.bridge.Answer("1 batch-begin");
    SS.bridge.Answer("2 set c:1 20");
    SS.bridge.Answer("3 set c:1 30");
    std::string answer = SS.bridge.Answer("4 batch-end");
    CHECK_TRUE(Has(answer, "\"result\": {\"folded\": 2}, \"messages\": []"));
    CHECK_TRUE(SS.undo.cnt == 1);
    CHECK_TRUE(Has(SS.bridge.Answer("5 batch-end"), "\"folded\": 0"));

    // More than the undo history holds: where it began is let go of, and
    // only the last of it is undone in one step, back to as early as it can.
    SS.UndoClearStack(&SS.undo);
    SS.bridge.Answer("6 set c:1 10");
    SS.bridge.Answer("7 batch-begin");
    int n = SolveSpaceUI::MAX_UNDO + 5;
    for(int i = 1; i <= n; i++) SS.bridge.Answer(ssprintf("8 set c:1 %d", 10 + i));
    answer = SS.bridge.Answer("9 batch-end");
    CHECK_TRUE(Has(answer, ssprintf("\"folded\": %d", SolveSpaceUI::MAX_UNDO - 1)));
    CHECK_TRUE(Has(answer, "the undo history holds 100 steps"));
    CHECK_TRUE(SS.undo.cnt == 1);
    CHECK_EQ_EPS(Apart(), 10 + n);
    // Each set remembers the sketch as it was before it; the oldest kept is
    // from before the set that made it 10 + 6, the first seven having gone.
    SS.bridge.Answer("10 undo");
    CHECK_EQ_EPS(Apart(), 10 + 5);
}

//-----------------------------------------------------------------------------
// How long each verb takes on the sketch given by BRIDGE_TIME, a large one,
// as the user's are: the least and the middle of many tries.
//-----------------------------------------------------------------------------

static double Median(std::vector<double> v) {
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

static void Timed(const char *what, int n, std::function<void(int)> f) {
    std::vector<double> ms;
    for(int i = 0; i < n; i++) {
        auto t = std::chrono::steady_clock::now();
        f(i);
        ms.push_back(MsSince(t));
    }
    fprintf(stderr, "  %-34s least %9.3f  median %9.3f ms  (%d)\n", what,
            *std::min_element(ms.begin(), ms.end()), Median(ms), n);
}

// A request, timed; and its answer, if it isn't ok, said once.
static void TimedAnswer(const char *what, int n, std::function<std::string(int)> line) {
    std::string first;
    Timed(what, n, [&](int i) {
        std::string answer = SS.bridge.Answer(line(i));
        if(i == 0) first = answer;
    });
    if(!Has(first, "\"ok\": true")) fprintf(stderr, "    ! %.300s\n", first.c_str());
}

static std::string Quoted(const Platform::Path &path) {
    std::string quoted = "\"";
    for(char ch : path.raw) {
        if(ch == '"' || ch == '\\') quoted += '\\';
        quoted += ch;
    }
    return quoted + "\"";
}

#if defined(WIN32)
static double PrivateMb() {
    typedef BOOL (WINAPI *Info)(HANDLE, PPROCESS_MEMORY_COUNTERS, DWORD);
    Info info = (Info)(void *)GetProcAddress(GetModuleHandleW(L"kernel32.dll"),
                                             "K32GetProcessMemoryInfo");
    PROCESS_MEMORY_COUNTERS_EX pmc = {};
    if(!info || !info(GetCurrentProcess(), (PPROCESS_MEMORY_COUNTERS)&pmc, sizeof(pmc))) {
        return 0;
    }
    return pmc.PrivateUsage / 1e6;
}
#else
static double PrivateMb() { return 0; }
#endif

// The fingerprint as it was first worked out: saved, then each line copied,
// its number rounded, or left out if that's nothing, its links in full, and
// the whole hashed.
static std::string LineByLine() {
    Platform::Path file = ForTool::InfoDirectory().Join(ssprintf("fingerprint-%d.slvs",
                                                                 ForTool::ProcessId()));
    std::string data;
    SS.SaveToFile(file, /*autosave=*/true);
    Platform::ReadFile(file, &data);
    Platform::RemoveFile(file);
    std::vector<std::string> links[2];
    auto full = [](Platform::Path path) {
        std::string raw = path.Expand(/*fromCurrentDirectory=*/true).raw;
#if defined(WIN32)
        std::transform(raw.begin(), raw.end(), raw.begin(), ::tolower);
#endif
        return raw;
    };
    for(Group &g : SK.group) {
        if(!g.linkFile.IsEmpty()) links[0].push_back("Group.impFileRel=" + full(g.linkFile));
    }
    for(Request &r : SK.request) {
        if(!r.file.IsEmpty()) links[1].push_back("Request.file=" + full(r.file));
    }
    size_t taken[2] = {};
    std::string rounded;
    size_t at = 0;
    while(at < data.size()) {
        size_t end = data.find('\n', at);
        if(end == std::string::npos) end = data.size();
        std::string line = data.substr(at, end - at);
        at = end + 1;
        if(line.compare(0, 23, "Constraint.disp.offset.") == 0) continue;
        if(line.compare(0, 17, "Group.impFileRel=") == 0) line = links[0][taken[0]++];
        if(line.compare(0, 13, "Request.file=") == 0) line = links[1][taken[1]++];
        size_t eq = line.find('=');
        if(eq != std::string::npos && line.find('.', eq) != std::string::npos) {
            const char *value = line.c_str() + eq + 1;
            char *parsed;
            double v = strtod(value, &parsed);
            if(parsed != value && *parsed == '\0' && std::isfinite(v)) {
                v = std::round(v * 1e9) / 1e9;
                if(v == 0) continue;
                line = line.substr(0, eq + 1) + ssprintf("%.12g", v);
            }
        }
        rounded += line + "\n";
    }
    uint64_t h = 14695981039346656037ull;
    for(unsigned char ch : rounded) {
        h ^= ch;
        h *= 1099511628211ull;
    }
    return ssprintf("%016llx", (unsigned long long)h);
}

TEST_CASE(timed_on_a_large_sketch) {
    const char *file = getenv("BRIDGE_TIME");
    if(!file) return;
    InEnglish();
    Platform::Path path = Platform::Path::From(file);
    auto started = std::chrono::steady_clock::now();
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    SS.saveFile = path;
    fprintf(stderr, "%s: loaded in %.0f ms; %d groups, %d requests, %d entities, %d "
                    "constraints, %d params\n", path.FileName().c_str(), MsSince(started),
            SK.group.n, SK.request.n, SK.entity.n, SK.constraint.n, SK.param.n);
    Windows windows;
    SS.GW.ClearSelection();

    // What's asked about: the group with the most entities, a request with
    // a few, a point, and a dimension.
    std::map<uint32_t, int> inGroup;
    for(Entity &e : SK.entity) inGroup[e.group.v]++;
    uint32_t biggest = 0;
    for(auto &g : inGroup) {
        if(!biggest || g.second > inGroup[biggest]) biggest = g.first;
    }
    hRequest hr = {};
    for(Request &r : SK.request) {
        if(r.type == Request::Type::LINE_SEGMENT || r.type == Request::Type::ARC_OF_CIRCLE) {
            hr = r.h;
        }
    }
    hEntity point = {};
    for(Entity &e : SK.entity) {
        if(e.IsPoint() && e.h.isFromRequest() && e.group == SS.GW.activeGroup) point = e.h;
    }
    if(!point.v) {
        for(Entity &e : SK.entity) {
            if(e.IsPoint() && e.h.isFromRequest()) point = e.h;
        }
    }
    hConstraint dimension = {};
    for(Constraint &c : SK.constraint) {
        if(c.HasLabel() && !c.reference && c.type != Constraint::Type::COMMENT &&
           c.ValueIsDistance() && c.valA > 1) {
            dimension = c.h;
        }
    }
    std::string thousand;
    int n = 0;
    for(Entity &e : SK.entity) {
        if(n++ >= 1000) break;
        thousand += ssprintf(" e:%x", e.h.v);
    }
    fprintf(stderr, "  biggest group g:%x (%d entities); r:%x; point e:%x; dimension c:%x\n",
            biggest, inGroup[biggest], hr.v, point.v, dimension.v);
    std::string group = ssprintf("g:%x", biggest);
    const char *g = group.c_str();

    Timed("SS.Refresh(), nothing to do", 200, [](int) { SS.Refresh(); });
    TimedAnswer("ping (per request)", 200, [](int) { return std::string("1 ping"); });
    TimedAnswer("state", 100, [](int) { return std::string("1 state"); });
    TimedAnswer("selection", 100, [](int) { return std::string("1 selection"); });
    TimedAnswer("describe e (point)", 100, [&](int) {
        return ssprintf("1 describe e:%x", point.v); });
    TimedAnswer("describe r", 100, [&](int) { return ssprintf("1 describe r:%x", hr.v); });
    TimedAnswer("describe g (biggest)", 100, [&](int) { return ssprintf("1 describe %s", g); });
    TimedAnswer("describe c", 100, [&](int) {
        return ssprintf("1 describe c:%x", dimension.v); });
    TimedAnswer("groups", 100, [](int) { return std::string("1 groups"); });
    TimedAnswer("list entities limit 1000", 20, [](int) {
        return std::string("1 list entities limit 1000"); });
    TimedAnswer("list entities g limit 1000", 20, [&](int) {
        return ssprintf("1 list entities %s limit 1000", g); });
    TimedAnswer("list constraints", 20, [](int) { return std::string("1 list constraints"); });
    TimedAnswer("list requests", 20, [](int) { return std::string("1 list requests"); });
    TimedAnswer("count entities", 100, [](int) { return std::string("1 count entities"); });
    TimedAnswer("count entities g", 100, [&](int) { return ssprintf("1 count entities %s", g); });
    TimedAnswer("textwindow", 50, [](int) { return std::string("1 textwindow"); });
    TimedAnswer("commands", 50, [](int) { return std::string("1 commands"); });
    TimedAnswer("fingerprint", 5, [](int) { return std::string("1 fingerprint"); });
    Platform::Path out = path.Parent().Join("timed-snapshot.slvs");
    TimedAnswer("snapshot", 3, [&](int) { return "1 snapshot " + Quoted(out) + " overwrite"; });
    // The same, as the hash of what's saved, and of what's loaded from it.
    std::string hash = SS.bridge.Answer("1 fingerprint");
    std::string copied = SS.bridge.Answer("2 snapshot " + Quoted(out) + " overwrite");
    fprintf(stderr, "  %.80s\n  %.200s\n", hash.c_str(), copied.c_str());
    CHECK_TRUE(Has(copied, hash.substr(hash.find("\"hash\""), 26)));
    Platform::RemoveFile(out);
    // And as it was worked out before, a line at a time.
    CHECK_TRUE(Has(hash, ssprintf("\"hash\": \"%s\"", LineByLine().c_str())));
    TimedAnswer("select 1", 50, [&](int) {
        SS.GW.ClearSelection();
        return ssprintf("1 select e:%x", point.v); });
    TimedAnswer("select 1000", 10, [&](int) {
        SS.GW.ClearSelection();
        return "1 select" + thousand; });
    TimedAnswer("state, 1000 selected", 20, [](int) { return std::string("1 state"); });
    TimedAnswer("selection, 1000 selected", 20, [](int) {
        return std::string("1 selection"); });
    TimedAnswer("clear-selection, 1000 selected", 1, [](int) {
        return std::string("1 clear-selection"); });
    TimedAnswer("set (a dimension)", 6, [&](int i) {
        return ssprintf("1 set c:%x %s", dimension.v, (i % 2) ? "-=0.001" : "+=0.001"); });
    Vector at = SK.GetEntity(point)->PointGetNum();
    TimedAnswer("mouse move", 20, [&](int i) {
        return ssprintf("1 mouse move %.6f %.6f %.6f", at.x + (i % 2), at.y, at.z); });
    TimedAnswer("mouse click", 10, [&](int) {
        return ssprintf("1 mouse click %.6f %.6f %.6f", at.x, at.y, at.z); });
    SS.GW.ClearSelection();
    Platform::Path png = path.Parent().Join("timed-screenshot.png");
    TimedAnswer("screenshot", 3, [&](int) { return "1 screenshot " + Quoted(png) + " overwrite"; });
    Platform::RemoveFile(png);
    for(int k = 0; k < Bridge::WATCHES; k++) {
        static const char *names[] = { "wait's selection, a tick", "wait's sketch, a tick",
                                       "wait's view, a tick", "wait's screen, a tick" };
        uint64_t seen[Bridge::WATCHES];
        Timed(names[k], 200, [&](int) { ForTool::Watched(1u << k, seen); });
    }

    // A batch of twenty changes: what it takes, while it's open.
    StubUndoMenus();
    // What a remembered step holds, of which the undo history keeps 100.
    double was = PrivateMb();
    for(int i = 0; i < 20; i++) SS.UndoRemember();
    double remembered = PrivateMb();
    for(int i = 0; i < 20; i++) SS.UndoForget();
    size_t motion = 0;
    for(Group &gg : SK.group) {
        for(const Group::MotionSet &m : gg.motionSets) {
            motion += m.params.size() + m.values.size() + m.dimensions.size();
            for(const Group::Config &c : m.poseConfig) motion += c.size();
        }
    }
    fprintf(stderr, "  a remembered step: %.2f MB (20 of them, %.1f MB); its groups' motion "
                    "sets hold %d numbers\n", (remembered - was) / 20, remembered - was,
            (int)motion);
    double before = PrivateMb();
    started = std::chrono::steady_clock::now();
    SS.bridge.Answer("1 batch-begin");
    for(int i = 0; i < 20; i++) {
        SS.bridge.Answer(ssprintf("2 set c:%x %s", dimension.v, (i % 2) ? "-=0.001" : "+=0.001"));
    }
    double during = PrivateMb();
    std::string ended = SS.bridge.Answer("3 batch-end");
    double after = PrivateMb();
    size_t snapshot = SK.group.n * sizeof(Group) + SK.request.n * sizeof(Request) +
                      SK.constraint.n * sizeof(Constraint) + SK.param.n * sizeof(Param) +
                      SK.style.n * sizeof(Style);
    fprintf(stderr, "  a batch of 20 sets: %.0f ms; private memory %.1f MB before, %.1f MB "
                    "in it, %.1f MB after; a remembered step holds %.2f MB of lists; %s\n",
            MsSince(started), before, during, after, snapshot / 1e6, ended.c_str());
}
