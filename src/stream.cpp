//-----------------------------------------------------------------------------
// The dimensions that have aliases, streamed as newline-delimited JSON to any
// tool on this computer that connects to a port.
//-----------------------------------------------------------------------------
#include "solvespace.h"
// Microsoft headers after solvespace.h, to avoid clashes.
#if defined(WIN32)
#   include <winsock2.h>
#   include <ws2tcpip.h>
#elif !defined(__EMSCRIPTEN__)
#   include <sys/socket.h>
#   include <netinet/in.h>
#   include <arpa/inet.h>
#   include <fcntl.h>
#   include <unistd.h>
#   include <errno.h>
#endif

namespace SolveSpace {

#if defined(WIN32)
static bool WouldBlock() { return WSAGetLastError() == WSAEWOULDBLOCK; }
static void CloseSocket(intptr_t s) { closesocket((SOCKET)s); }
static bool MakeNonBlocking(intptr_t s) {
    u_long on = 1;
    return ioctlsocket((SOCKET)s, FIONBIO, &on) == 0;
}
#elif !defined(__EMSCRIPTEN__)
static bool WouldBlock() { return errno == EAGAIN || errno == EWOULDBLOCK; }
static void CloseSocket(intptr_t s) { close((int)s); }
static bool MakeNonBlocking(intptr_t s) {
    int flags = fcntl((int)s, F_GETFL, 0);
    return flags >= 0 && fcntl((int)s, F_SETFL, flags | O_NONBLOCK) == 0;
}
#endif

#if defined(MSG_NOSIGNAL)
static const int SEND_FLAGS = MSG_NOSIGNAL;
#else
static const int SEND_FLAGS = 0;
#endif

// The value as it's shown on the dimension: in degrees, or in the units of
// lengths, a radius as a radius; without a sign unless it's shown with one.
static double ShownValue(const Constraint &c) {
    double v = c.MeasuredValue();
    if(c.type == Constraint::Type::DIAMETER && c.other) v /= 2;
    if(c.ValueIsDistance()) {
        bool sign = (c.JointLeader() && c.ValueCanBeNegative()) || c.ShowsSign();
        if(!sign) v = fabs(v);
        v /= SS.MmPerUnit();
    }
    return v;
}

static bool Streamed(const Constraint &c) {
    return !c.alias.empty() && c.HasLabel() && c.type != Constraint::Type::COMMENT &&
           !c.IsOverlapRule();
}

std::string DimensionStream::Line() {
    std::string line = "{";
    for(const Constraint &c : SK.constraint) {
        if(!Streamed(c)) continue;
        double v = ShownValue(c);
        // JSON has no number that isn't finite.
        if(!std::isfinite(v)) continue;
        if(line.size() > 1) line += ", ";
        line += "\"";
        for(char ch : c.alias) {
            if(ch == '"' || ch == '\\') line += '\\';
            line += ch;
        }
        line += ssprintf("\": %.10g", v);
    }
    return line + "}\n";
}

void DimensionStream::Queue(std::string *pending, const std::string &line, size_t most) {
    if(pending->size() + line.size() > most) {
        size_t end = pending->find('\n');
        pending->erase((end == std::string::npos) ? 0 : end + 1);
    }
    *pending += line;
}

void DimensionStream::Init() {
    tick = Platform::CreateTimer();
    tick->onTimeout = [this]() {
        Poll();
        if(listener != -1) tick->RunAfter(DRAG_REPEAT_MS);
    };
    soon = Platform::CreateTimer();
    soon->onTimeout = [this]() { Poll(); };
    if(enabled) Start();
}

void DimensionStream::Start() {
    Stop();
    error = "";
#if defined(__EMSCRIPTEN__)
    error = "not in a browser";
#else
#   if defined(WIN32)
    static bool started = false;
    if(!started) {
        WSADATA wsa;
        if(WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
            error = "couldn't start networking";
            return;
        }
        started = true;
    }
#   endif
    intptr_t s = (intptr_t)socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if(s == -1 || s == (intptr_t)~(uintptr_t)0) {
        error = "couldn't make a socket";
        return;
    }
    int on = 1;
#   if defined(WIN32)
    // So that nothing else can listen on the port while it does.
    setsockopt((SOCKET)s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char *)&on, sizeof(on));
#   else
    // So that it can listen again at once on a port it's just let go of.
    setsockopt((int)s, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
#   endif
    // On this computer only.
    sockaddr_in at = {};
    at.sin_family      = AF_INET;
    at.sin_port        = htons((uint16_t)port);
    at.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if(bind(s, (sockaddr *)&at, sizeof(at)) != 0) {
        error = ssprintf("port %d is in use", port);
        CloseSocket(s);
        return;
    }
    if(listen(s, 8) != 0 || !MakeNonBlocking(s)) {
        error = ssprintf("couldn't listen on port %d", port);
        CloseSocket(s);
        return;
    }
    socklen_t size = sizeof(at);
    getsockname(s, (sockaddr *)&at, &size);
    listening = ntohs(at.sin_port);
    listener  = s;
    sent      = "";
    if(tick) tick->RunAfter(DRAG_REPEAT_MS);
#endif
}

void DimensionStream::Stop() {
#if !defined(__EMSCRIPTEN__)
    for(Reader &r : readers) CloseSocket(r.socket);
    if(listener != -1) CloseSocket(listener);
#endif
    readers.clear();
    listener  = -1;
    listening = 0;
}

void DimensionStream::Changed() {
    if(readers.empty()) return;
    changed = true;
    if(soon) soon->RunAfterProcessingEvents();
}

void DimensionStream::Send(Reader *r) {
#if !defined(__EMSCRIPTEN__)
    while(!r->pending.empty()) {
        int n = send(r->socket, r->pending.data(), (int)r->pending.size(), SEND_FLAGS);
        if(n <= 0) {
            if(n < 0 && WouldBlock()) return;
            CloseSocket(r->socket);
            r->socket = -1;
            return;
        }
        r->pending.erase(0, n);
    }
#endif
}

void DimensionStream::Poll() {
#if !defined(__EMSCRIPTEN__)
    if(listener == -1) return;
    size_t before = readers.size();
    for(;;) {
        intptr_t s = (intptr_t)accept(listener, NULL, NULL);
        if(s == -1 || s == (intptr_t)~(uintptr_t)0) break;
        if(!MakeNonBlocking(s)) {
            CloseSocket(s);
            continue;
        }
        readers.push_back({ s, "" });
    }
    bool joined = readers.size() > before;
    // What a tool sends is read only to see whether it's gone.
    for(Reader &r : readers) {
        char buf[256];
        int n = recv(r.socket, buf, sizeof(buf), 0);
        if(n == 0 || (n < 0 && !WouldBlock())) {
            CloseSocket(r.socket);
            r.socket = -1;
        }
    }

    if(!readers.empty()) {
        int64_t now = GetMilliseconds();
        int op = (int)SS.GW.pending.operation;
        bool dragging = op >= (int)GraphicsWindow::Pending::DRAGGING_POINTS &&
                        op <= (int)GraphicsWindow::Pending::DRAGGING_ALONG_PATH &&
                        op != (int)GraphicsWindow::Pending::DRAGGING_MARQUEE;
        // Ticking every so often, a little early or late; and not again just
        // after a change has been sent.
        bool again = dragging && now - sentAt >= DRAG_REPEAT_MS * 3 / 4;
        if(joined || changed || again) {
            std::string line = Line();
            bool toAll = (line != sent) || again;
            for(size_t i = 0; i < readers.size(); i++) {
                Reader &r = readers[i];
                if(r.socket == -1) continue;
                // One that's just connected is given what's there now.
                if(toAll || i >= before) Queue(&r.pending, line, MOST_PENDING);
            }
            if(toAll) {
                sent   = line;
                sentAt = now;
            }
        }
        changed = false;
        for(Reader &r : readers) {
            if(r.socket != -1) Send(&r);
        }
    }
    size_t was = readers.size();
    readers.erase(std::remove_if(readers.begin(), readers.end(),
                                 [](const Reader &r) { return r.socket == -1; }),
                  readers.end());
    if(joined || readers.size() != was) SS.ScheduleShowTW();
#endif
}

} // namespace SolveSpace
