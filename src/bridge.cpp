//-----------------------------------------------------------------------------
// The bridge: what's open, seen and changed by a tool on this computer,
// through a port, a request a line and its answer a line of JSON. See
// developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "config.h"
#include "localsocket.h"
#include <random>
#if defined(WIN32)
#   include <process.h>
#else
#   include <unistd.h>
#endif

#include "bridge.h"

namespace SolveSpace {

using namespace ForTool;

namespace {

const Verbs *parts[] = { &seeVerbs, &changeVerbs, &windowsVerbs, &mouseVerbs, &viewVerbs,
                         &menuVerbs, &watchVerbs, &timersVerbs };

std::string Hello() {
    return Object()
        .Add("version", Quote(PACKAGE_VERSION))
        .Add("pid", Number(ProcessId()))
        .Add("headless", Boolean(SS.bridge.headless))
        .Add("file", SS.saveFile.IsEmpty() ? "null" : Quote(SS.saveFile.raw))
        .Done();
}

}


//-----------------------------------------------------------------------------
// Listening, and answering
//-----------------------------------------------------------------------------

void Bridge::Init() {
    tick = Platform::CreateTimer();
    tick->onTimeout = [this]() {
        Poll();
        if(listener != -1) tick->RunAfter(POLL_MS);
    };
    if(enabled) Start();
}

void Bridge::WriteInfo() {
    Platform::Path dir = InfoDirectory();
    if(dir.IsEmpty()) return;
    Platform::Path exe = Platform::Path::Executable();
#if defined(WIN32)
    Platform::Path cli = exe.Parent().Join("solvespace-cli.exe");
#else
    Platform::Path cli = exe.Parent().Join("solvespace-cli");
#endif
    infoFile = dir.Join(ssprintf("bridge-%d.json", ProcessId()));
    std::string info = Object()
        .Add("pid", Number(ProcessId()))
        .Add("port", Number(listening))
        .Add("token", Quote(token))
        .Add("headless", Boolean(headless))
        .Add("file", SS.saveFile.IsEmpty() ? "null" : Quote(SS.saveFile.raw))
        .Add("exe", Quote(exe.raw))
        .Add("cli", Quote(cli.raw))
        .Add("version", Quote(PACKAGE_VERSION))
        .Done();
    // Whole, or not at all, for a tool that reads it as it's written.
    Platform::Path part = infoFile.WithExtension("part");
    bool written = Platform::WriteFile(part, info + "\n");
#if defined(WIN32)
    written = written && MoveFileExW(Platform::Widen(part.raw).c_str(),
                                     Platform::Widen(infoFile.raw).c_str(),
                                     MOVEFILE_REPLACE_EXISTING);
#else
    written = written && rename(part.raw.c_str(), infoFile.raw.c_str()) == 0;
#endif
    if(!written) error = "couldn't write " + infoFile.raw;
}

void Bridge::Start() {
    Stop();
    error = "";
#if defined(__EMSCRIPTEN__)
    error = "not in a browser";
#else
    intptr_t s = LocalSocket::Listen(port, &listening, &error);
    if(s == -1) return;
    listener = s;
    std::random_device random;
    token = "";
    for(int i = 0; i < 4; i++) token += ssprintf("%08x", (unsigned)random());
    WriteInfo();
    lastHeard = GetMilliseconds();
    if(tick) tick->RunAfter(POLL_MS);
#endif
}

void Bridge::Stop() {
#if !defined(__EMSCRIPTEN__)
    for(Tool &t : tools) {
        if(t.socket != -1) LocalSocket::Close(t.socket);
    }
    if(listener != -1) LocalSocket::Close(listener);
#endif
    tools.clear();
    listener  = -1;
    listening = 0;
    batching  = false;
    if(!infoFile.IsEmpty()) {
        Platform::RemoveFile(infoFile);
        infoFile.Clear();
    }
}

void Bridge::EndBatch() {
    if(!batching) return;
    batching = false;
    while(SS.undo.cnt > batchUndo) SS.UndoForget();
    SS.UndoClearStack(&SS.redo);
    SS.UndoEnableMenus();
}

bool Bridge::Capture(const std::string &text, bool isError) {
    if(!answering) return false;
    captured.push_back({ isError, text });
    return true;
}

std::string Bridge::Answer(const std::string &line) {
    Args args;
    std::string id = "null";
    std::string result, why;
    bool ok = false;
    captured.clear();
    // What answer-next asked for is for this request only, whatever it is.
    std::vector<std::string> nextAnswers = answersNext;
    answersNext.clear();
    if(!Split(line, &args)) {
        why = "a quote isn't closed";
    } else if(args.size() < 2) {
        why = "a request is <id> <verb> [arg ...]";
    } else {
        char *end;
        strtol(args[0].c_str(), &end, 10);
        if(*end == '\0') id = args[0];
        std::string verb = args[1];
        args.erase(args.begin(), args.begin() + 2);
        const Verb *found = NULL;
        for(const Verbs *part : parts) {
            for(size_t i = 0; i < part->n; i++) {
                if(verb == part->verb[i].name) found = &part->verb[i];
            }
        }
        if(id == "null") {
            why = "the id is a number";
        } else if(!found) {
            why = "there's no verb " + verb;
        } else if(found->headless && !headless) {
            why = verb + " is only for a SolveSpace with no window; the user saves this one";
        } else if(Platform::dialogsUp > 0 && verb != "ping" && verb != "state") {
            why = "a dialog is up, waiting for the user";
        } else if(found->changes && Dragging()) {
            why = "the user is dragging something";
        } else {
            answering = true;
            // A dialog that would wait for the user answered, as the request
            // before asked, if it was answer-next; or cancelled.
            Platform::dialogsForTool.active = true;
            Platform::dialogsForTool.answers = nextAnswers;
            Platform::dialogsForTool.said.clear();
            // What's waiting to be done, done, so that what's seen is up to date.
            SS.Refresh();
            ok = found->fn(args, &result, &why);
            if(found->changes) SS.Refresh();
            Platform::dialogsForTool.active = false;
            answering = false;
        }
    }
    std::vector<std::string> messages;
    for(const Captured &c : captured) {
        messages.push_back(Quote(c.text));
        if(c.isError && ok) {
            ok = false;
            why = c.text;
        }
    }
    for(const std::string &said : Platform::dialogsForTool.said) messages.push_back(Quote(said));
    Platform::dialogsForTool.said.clear();
    // And what answer-next asked for that no dialog took, said, as it may
    // mean what was done wasn't what was meant.
    for(const std::string &left : Platform::dialogsForTool.answers) {
        messages.push_back(Quote("answer-next: not taken: " + left));
    }
    Platform::dialogsForTool.answers.clear();
    captured.clear();
    Object o;
    o.Add("id", id).Add("ok", Boolean(ok));
    if(ok) {
        o.Add("result", result.empty() ? "null" : result);
    } else {
        o.Add("error", Quote(why));
    }
    o.Add("messages", Array(messages));
    return o.Done();
}

void Bridge::Poll() {
#if !defined(__EMSCRIPTEN__)
    // Not while answering, from a timer that's gone off inside it.
    if(listener == -1 || answering) return;
    int64_t now = GetMilliseconds();
    for(;;) {
        intptr_t s = LocalSocket::Accept(listener);
        if(s == -1) break;
        tools.push_back({ s, "", "", false });
        lastHeard = now;
    }
    bool changed = false;
    for(size_t i = 0; i < tools.size(); i++) {
        Tool &t = tools[i];
        bool alive = LocalSocket::Receive(t.socket, &t.got);
        size_t end;
        while(alive && (end = t.got.find('\n')) != std::string::npos) {
            std::string line = t.got.substr(0, end);
            t.got.erase(0, end + 1);
            if(!line.empty() && line.back() == '\r') line.pop_back();
            lastHeard = now;
            if(t.greeted) {
                std::string answer = Answer(line);
                // Answer may have stopped it, and the tools with it.
                if(listener == -1) return;
                tools[i].pending += answer + "\n";
                continue;
            }
            Args args;
            if(Split(line, &args) && args.size() == 2 && args[0] == "hello" &&
               args[1] == token) {
                t.greeted = true;
                t.pending += "{\"id\": 0, \"ok\": true, \"result\": " + Hello() +
                             ", \"messages\": []}\n";
                changed = true;
            } else {
                // Said, and then let go.
                std::string refused = "{\"id\": 0, \"ok\": false, \"error\": "
                    "\"say hello <token> first\", \"messages\": []}\n";
                send(t.socket, refused.data(), (int)refused.size(), LocalSocket::SEND_FLAGS);
                alive = false;
            }
        }
        Tool &u = tools[i];
        if(u.got.size() > MOST_LINE) alive = false;
        if(alive) alive = LocalSocket::Send(u.socket, &u.pending);
        if(!alive) {
            LocalSocket::Close(u.socket);
            u.socket = -1;
            changed = true;
        }
    }
    size_t was = tools.size();
    tools.erase(std::remove_if(tools.begin(), tools.end(),
                               [](const Tool &t) { return t.socket == -1; }),
                tools.end());
    // A batch is ended by its tool's going, whatever it was in the middle of.
    if(tools.size() != was && tools.empty()) EndBatch();
    if(changed && !headless) SS.ScheduleShowTW();
#endif
}

void Bridge::Wait(int milliseconds) {
#if !defined(__EMSCRIPTEN__)
    if(listener == -1) return;
    fd_set readable;
    FD_ZERO(&readable);
    intptr_t most = listener;
    FD_SET(listener, &readable);
    for(const Tool &t : tools) {
        FD_SET(t.socket, &readable);
        most = std::max(most, t.socket);
    }
    timeval in = {};
    in.tv_sec  = milliseconds / 1000;
    in.tv_usec = (milliseconds % 1000) * 1000;
    select((int)most + 1, &readable, NULL, NULL, &in);
#endif
}

}
