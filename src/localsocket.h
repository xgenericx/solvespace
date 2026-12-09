//-----------------------------------------------------------------------------
// Sockets on this computer only, that never wait: what the dimension stream
// and the bridge share. Included after solvespace.h, to avoid clashes with the
// Microsoft headers.
//-----------------------------------------------------------------------------
#ifndef SOLVESPACE_LOCALSOCKET_H
#define SOLVESPACE_LOCALSOCKET_H

#if defined(WIN32)
#   include <winsock2.h>
#   include <ws2tcpip.h>
#elif !defined(__EMSCRIPTEN__)
#   include <sys/socket.h>
#   include <sys/select.h>
#   include <netinet/in.h>
#   include <arpa/inet.h>
#   include <fcntl.h>
#   include <unistd.h>
#   include <errno.h>
#endif

namespace SolveSpace {
namespace LocalSocket {

#if defined(WIN32)
inline bool WouldBlock() { return WSAGetLastError() == WSAEWOULDBLOCK; }
inline void Close(intptr_t s) { closesocket((SOCKET)s); }
inline bool MakeNonBlocking(intptr_t s) {
    u_long on = 1;
    return ioctlsocket((SOCKET)s, FIONBIO, &on) == 0;
}
#elif !defined(__EMSCRIPTEN__)
inline bool WouldBlock() { return errno == EAGAIN || errno == EWOULDBLOCK; }
inline void Close(intptr_t s) { close((int)s); }
inline bool MakeNonBlocking(intptr_t s) {
    int flags = fcntl((int)s, F_GETFL, 0);
    return flags >= 0 && fcntl((int)s, F_SETFL, flags | O_NONBLOCK) == 0;
}
#endif

#if defined(MSG_NOSIGNAL)
static const int SEND_FLAGS = MSG_NOSIGNAL;
#else
static const int SEND_FLAGS = 0;
#endif

inline bool IsInvalid(intptr_t s) {
    return s == -1 || s == (intptr_t)~(uintptr_t)0;
}

#if !defined(__EMSCRIPTEN__)
// A socket listening on 127.0.0.1, at the port, or at any if it's 0; or -1,
// with why not.
inline intptr_t Listen(int port, int *listening, std::string *error) {
#   if defined(WIN32)
    static bool started = false;
    if(!started) {
        WSADATA wsa;
        if(WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
            *error = "couldn't start networking";
            return -1;
        }
        started = true;
    }
#   endif
    intptr_t s = (intptr_t)socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if(IsInvalid(s)) {
        *error = "couldn't make a socket";
        return -1;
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
        *error = ssprintf("port %d is in use", port);
        Close(s);
        return -1;
    }
    if(listen(s, 8) != 0 || !MakeNonBlocking(s)) {
        *error = ssprintf("couldn't listen on port %d", port);
        Close(s);
        return -1;
    }
    socklen_t size = sizeof(at);
    getsockname(s, (sockaddr *)&at, &size);
    *listening = ntohs(at.sin_port);
    return s;
}

// Where there's no MSG_NOSIGNAL, as on macOS: a send to a tool that's gone
// fails, rather than stopping SolveSpace.
inline void NoSignal(intptr_t s) {
#   if defined(SO_NOSIGPIPE)
    int on = 1;
    setsockopt((int)s, SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof(on));
#   endif
}

// A tool that's connected, taken; or -1 if none has.
inline intptr_t Accept(intptr_t listener) {
    for(;;) {
        intptr_t s = (intptr_t)accept(listener, NULL, NULL);
        if(IsInvalid(s)) return -1;
        if(MakeNonBlocking(s)) {
            NoSignal(s);
            return s;
        }
        Close(s);
    }
}

// As much as can be sent now, sent; false if the tool's gone.
inline bool Send(intptr_t s, std::string *pending) {
    while(!pending->empty()) {
        int n = send(s, pending->data(), (int)pending->size(), SEND_FLAGS);
        if(n <= 0) return n < 0 && WouldBlock();
        pending->erase(0, n);
    }
    return true;
}

// Nothing more to send, but what's been sent still reaches the other end.
inline void ShutdownSending(intptr_t s) {
#   if defined(WIN32)
    shutdown((SOCKET)s, SD_SEND);
#   else
    shutdown((int)s, SHUT_WR);
#   endif
}

// What's arrived, read and let go of; false once the other end has gone, or
// has said all it will.
inline bool Drain(intptr_t s) {
    char buf[4096];
    for(;;) {
        int n = recv(s, buf, (int)sizeof(buf), 0);
        if(n > 0) continue;
        return n < 0 && WouldBlock();
    }
}

// What's arrived, added, but no more than most of it; false if the tool's
// gone, or has said all it will.
inline bool Receive(intptr_t s, std::string *got, size_t most) {
    char buf[4096];
    for(size_t taken = 0; taken < most;) {
        int n = recv(s, buf, (int)std::min(sizeof(buf), most - taken), 0);
        if(n > 0) {
            got->append(buf, n);
            taken += n;
            continue;
        }
        return n < 0 && WouldBlock();
    }
    return true;
}
#endif

}
}

#endif
