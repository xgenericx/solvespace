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
#   include <fcntl.h>
#   include <unistd.h>
#endif

#include "bridge.h"

namespace SolveSpace {

using namespace ForTool;

namespace {

const Verbs *parts[] = { &seeVerbs, &changeVerbs, &windowsVerbs, &mouseVerbs, &viewVerbs,
                         &menuVerbs, &watchVerbs, &timersVerbs, &actionsVerbs };

// An id as a tool may give it: digits, without a sign or a 0 before them,
// as few as JSON's numbers hold exactly, so that it's echoed as it's given.
bool IsId(const std::string &s) {
    return !s.empty() && s.size() <= 18 &&
           s.find_first_not_of("0123456789") == std::string::npos &&
           (s[0] != '0' || s.size() == 1);
}

// What may remember a step to undo, which Esc would undo instead of what's
// being drawn, or ends it without undoing it, the part drawn left, as home
// does; and, while a spline's drawn, which Esc doesn't undo, would come
// between its step and the rest of it: but not a command of the View menu, nor one that draws, which ends
// what's being drawn as it begins, nor Toggle Construction, which is of
// what's being drawn, nor Unselect All, which is Esc, nor Anywhere In 3d.
bool UndoneByEsc(const std::string &verb, const Args &args) {
    for(const char *v : { "set", "move", "act", "edit", "activate", "undo", "redo",
                          "batch-begin", "click", "type", "click-icon", "home" }) {
        if(verb == v) return true;
    }
    if(verb != "command" || args.size() != 1) return false;
    bool undone = true;
    GraphicsWindow::ForEachCommand([&](const char *menu, const char *label, Command id) {
        if(CommandName(label) != args[0]) return;
        switch(id) {
            case Command::DATUM_POINT: case Command::WORKPLANE: case Command::LINE_SEGMENT:
            case Command::CONSTR_SEGMENT: case Command::RECTANGLE: case Command::CIRCLE:
            case Command::ARC: case Command::CUBIC: case Command::TTF_TEXT:
            case Command::CONSTRUCTION: case Command::UNSELECT_ALL: case Command::FREE_IN_3D:
                undone = false;
                break;
            default:
                if(CommandName(menu) == "view") undone = false;
                break;
        }
    });
    return undone;
}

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
        if(listener != -1 || batchLeft) tick->RunAfter(NextPollMs());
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
    infoFor  = SS.saveFile.raw;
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
    info += "\n";
#if defined(WIN32)
    bool written = Platform::WriteFile(part, info);
    written = written && MoveFileExW(Platform::Widen(part.raw).c_str(),
                                     Platform::Widen(infoFile.raw).c_str(),
                                     MOVEFILE_REPLACE_EXISTING);
#else
    // Made anew, for this user only to read, as the token is theirs.
    unlink(part.raw.c_str());
    int fd = open(part.raw.c_str(), O_CREAT | O_EXCL | O_WRONLY, 0600);
    bool written = fd >= 0 && write(fd, info.data(), info.size()) == (ssize_t)info.size();
    if(fd >= 0) written = (close(fd) == 0) && written;
    written = written && rename(part.raw.c_str(), infoFile.raw.c_str()) == 0;
#endif
    if(!written) error = "couldn't write " + infoFile.raw;
}

void Bridge::Start() {
    Stop();
    generation++;
    error = "";
#if defined(__EMSCRIPTEN__)
    error = "not in a browser";
#else
    intptr_t s = LocalSocket::Listen(port, &listening, &error);
    // With a window, the port's only the one preferred: every SolveSpace
    // opened has the same settings, and the first has it. So any other, as a
    // tool finds the port where it's written, by WriteInfo; as the port given
    // to serve isn't.
    fellBackFrom = 0;
    if(s == -1 && !headless && port != 0) {
        s = LocalSocket::Listen(0, &listening, &error);
        if(s != -1) {
            error        = "";
            fellBackFrom = port;
        }
    }
    if(s == -1) return;
    listener = s;
    std::random_device random;
    token = "";
    for(int i = 0; i < 4; i++) token += ssprintf("%08x", (unsigned)random());
    WriteInfo();
    lastHeard = GetMilliseconds();
    busyAt = lastHeard;
    if(tick) tick->RunAfter(POLL_MS);
#endif
}

void Bridge::Stop() {
#if !defined(__EMSCRIPTEN__)
    for(Tool &t : tools) {
        if(t.socket != -1) LocalSocket::Close(t.socket);
    }
    for(auto &c : closing) LocalSocket::Close(c.first);
    if(listener != -1) LocalSocket::Close(listener);
#endif
    tools.clear();
    closing.clear();
    generation++;
    listener  = -1;
    listening = 0;
    // A batch is ended by its tool's going, as all of them do; and looked
    // at again till it is, if it's left.
    LeaveBatch();
    if(batchLeft && tick) tick->RunAfter(POLL_MS);
    if(!infoFile.IsEmpty()) {
        Platform::RemoveFile(infoFile);
        infoFile.Clear();
    }
}

void Bridge::Close() {
    Stop();
    batchLeft = false;
    tick = NULL;
}

void Bridge::LetGo(intptr_t s, int64_t now) {
#if !defined(__EMSCRIPTEN__)
    LocalSocket::ShutdownSending(s);
    closing.push_back({ s, now });
#endif
}

int Bridge::Tools() const {
    int n = 0;
    for(const Tool &t : tools) {
        if(t.greeted) n++;
    }
    return n;
}

void Bridge::LeaveBatch() {
    if(!batching) return;
    // Headless, nothing else will end what's being drawn: it's ended, as Esc
    // would end it, and then the batch.
    if(headless && BeingDrawn()) GraphicsWindow::MenuEdit(Command::UNSELECT_ALL);
    if(Dragging() || BeingDrawn()) {
        batchLeft = true;
    } else {
        EndBatch();
    }
}

int Bridge::EndBatch(bool *overflowed) {
    if(overflowed) *overflowed = false;
    batchLeft = false;
    if(!batching) return 0;
    NoteUndo();
    batching = false;
    // With nothing done in it, by the tool or the user, as if it hadn't
    // begun: no step to undo, and what could be redone before as it was.
    if(SS.undoSteps == batchSteps && SS.undo.cnt == batchUndo && batchLost == 0) {
        SS.UndoForget();
        SS.UndoClearStack(&SS.redo);
        std::swap(SS.redo, SS.redoAside);
        SS.UndoEnableMenus();
        return 0;
    }
    SS.UndoClearStack(&SS.redoAside);
    // Where the batch began, if the history still holds it; or as far back
    // as it does.
    int began = batchUndo - batchLost;
    if(overflowed) *overflowed = (began < 1);
    began = std::max(1, began);
    // Undone back past where it began, as by the user, nothing's folded, and
    // what can be redone is theirs.
    if(SS.undo.cnt < began) {
        SS.UndoEnableMenus();
        return 0;
    }
    int folded = SS.undo.cnt - began;
    while(SS.undo.cnt > began) SS.UndoForget();
    SS.UndoClearStack(&SS.redo);
    SS.UndoEnableMenus();
    return folded;
}

// What the undo history, full, has let go of since it was last seen: each
// step remembered then moves where it writes on, without there being more.
void Bridge::NoteUndo() {
    if(batching) {
        int moved = SS.undo.write - undoWrite, more = SS.undo.cnt - undoCnt;
        int n = SolveSpaceUI::MAX_UNDO;
        batchLost += ((moved - more) % n + n) % n;
    }
    undoCnt   = SS.undo.cnt;
    undoWrite = SS.undo.write;
}

bool Bridge::Capture(const std::string &text, bool isError, const std::string &code) {
    if(!answering) return false;
    captured.push_back({ isError, text, code.empty() ? MessageCode(Untranslated(text)) : code });
    return true;
}

std::string Bridge::Reply(const std::string &id, bool ok, const std::string &result,
                          std::string why) {
    // What's said, and each by a name that doesn't change with the language.
    // Not done, by the first error said, if any: its code, and, if the verb
    // didn't say why itself, what it said; and an error said makes what was
    // done not done.
    std::vector<std::string> messages, codes;
    std::string code;
    bool erred = false;
    for(const Captured &c : captured) {
        messages.push_back(Quote(c.text));
        codes.push_back(Quote(c.code));
        if(!c.isError || erred) continue;
        erred = true;
        code = c.code;
        if(ok || why.empty()) why = c.text;
        ok = false;
    }
    if(!ok && why.empty()) why = "it couldn't be done";
    auto &dialogs = Platform::dialogsForTool;
    for(size_t i = 0; i < dialogs.said.size(); i++) {
        messages.push_back(Quote(dialogs.said[i]));
        codes.push_back(Quote(i < dialogs.codes.size() ? dialogs.codes[i] : "dialog"));
    }
    dialogs.said.clear();
    dialogs.codes.clear();
    // And what answer-next asked for that no dialog took, said, as it may
    // mean what was done wasn't what was meant.
    for(const std::string &left : Platform::dialogsForTool.answers) {
        messages.push_back(Quote("answer-next: not taken: " + left));
        codes.push_back(Quote("answer-next-not-taken"));
    }
    Platform::dialogsForTool.answers.clear();
    captured.clear();
    Object o;
    o.Add("id", id).Add("ok", Boolean(ok));
    if(ok) {
        o.Add("result", result.empty() ? "null" : result);
    } else {
        o.Add("error", Quote(why));
        if(!code.empty()) o.Add("code", Quote(code));
    }
    o.Add("messages", Array(messages));
    o.Add("codes", Array(codes));
    return o.Done();
}

std::string Bridge::Answer(const std::string &line) {
    Args args;
    std::string id = "null";
    std::string result, why;
    bool ok = false;
    captured.clear();
    parking = false;
    // What answer-next asked for is for this request only, whatever it is.
    std::vector<std::string> nextAnswers = answersNext;
    answersNext.clear();
    bool asked = false;
    if(!Split(line, &args)) {
        why = "a quote isn't closed";
    } else if(args.size() < 2) {
        why = "a request is <id> <verb> [arg ...]";
    } else {
        if(IsId(args[0])) id = args[0];
        std::string verb = args[1];
        args.erase(args.begin(), args.begin() + 2);
        const Verb *found = NULL;
        for(const Verbs *part : parts) {
            for(size_t i = 0; i < part->n; i++) {
                if(verb == part->verb[i].name) found = &part->verb[i];
            }
        }
        if(id == "null") {
            why = "the id is a number, of digits, as 7 or 0, up to 18 of them";
        } else if(!found) {
            why = "there's no verb " + verb;
        } else if(found->headless && !headless) {
            why = verb + " is only for a SolveSpace with no window; the user saves this one";
        } else if(Platform::dialogsUp > 0 && verb != "ping" && verb != "state") {
            why = "a dialog is up, waiting for the user";
        } else if(SS.GW.context.active && verb != "ping" && verb != "state") {
            why = "a menu is open, waiting for the user";
        } else if(found->changes && Dragging()) {
            why = "the user is dragging something";
        } else if(found->changes && BeingDrawn() && UndoneByEsc(verb, args)) {
            why = "a line or curve is being drawn; finish it, or key esc, first";
        } else if(found->changes && batching && batchBy != asking) {
            why = "another tool's batch is open; till it ends, only that tool changes anything";
        } else {
            asked = true;
            answering = true;
            // A dialog that would wait for the user answered, as the request
            // before asked, if it was answer-next; or cancelled.
            Platform::dialogsForTool.active = true;
            Platform::dialogsForTool.answers = nextAnswers;
            Platform::dialogsForTool.said.clear();
            Platform::dialogsForTool.codes.clear();
            // Told to overwrite only by a file answer this request's dialog
            // takes, not one an earlier request's did.
            Platform::dialogsForTool.overwrite = false;
            bool wasBatching = batching;
            NoteUndo();
            // What's waiting to be done, done, so that what's seen is up to date.
            SS.Refresh();
            ok = found->fn(args, &result, &why);
            if(found->changes) SS.Refresh();
            if(batching && !wasBatching) {
                // Counted from where it began.
                batchLost = 0;
                undoCnt   = SS.undo.cnt;
                undoWrite = SS.undo.write;
            }
            NoteUndo();
            Platform::dialogsForTool.active = false;
            answering = false;
        }
    }
    // What answer-next asked for, said not to have been taken, if what it was
    // for wasn't done.
    if(!asked) Platform::dialogsForTool.answers = nextAnswers;
    // A wait, kept for Poll to answer when it's done; or, asked by other
    // than a tool, as by a test, answered at once, as if its time were up.
    if(parking && ok && fromTool) {
        parkedId = id;
        captured.clear();
        Platform::dialogsForTool.said.clear();
        Platform::dialogsForTool.codes.clear();
        // What answer-next asked for, which a wait doesn't take, said as its
        // answer is.
        parkedNotTaken = Platform::dialogsForTool.answers;
        Platform::dialogsForTool.answers.clear();
        return "";
    }
    if(parking && ok) result = WaitResult(0);
    parking = false;
    return Reply(id, ok, result, why);
}

std::string Bridge::Waited(const std::string &id, unsigned changed,
                           const std::vector<std::string> &notTaken) {
    captured.clear();
    answering = true;
    Platform::dialogsForTool.active = true;
    Platform::dialogsForTool.answers.clear();
    Platform::dialogsForTool.said.clear();
    Platform::dialogsForTool.codes.clear();
    Platform::dialogsForTool.overwrite = false;
    // As before any request, what's waiting to be done, done; but not while
    // a dialog or a menu waits for the user.
    if(Platform::dialogsUp == 0 && !SS.GW.context.active) SS.Refresh();
    std::string result = WaitResult(changed);
    Platform::dialogsForTool.active = false;
    Platform::dialogsForTool.answers = notTaken;
    answering = false;
    return Reply(id, true, result, "");
}

void Bridge::Poll() {
    // Not while answering, from a timer that's gone off inside it.
    if(answering) return;
    // A batch left, ended once the user's done dragging or drawing.
    if(batchLeft && !Dragging() && !BeingDrawn()) EndBatch();
#if !defined(__EMSCRIPTEN__)
    if(listener == -1) return;
    // Another file open, written, so that a tool choosing among several
    // SolveSpaces is told what each has open now.
    if(!infoFile.IsEmpty() && SS.saveFile.raw != infoFor) WriteInfo();
    int64_t now = GetMilliseconds();
    // Those refused, once what they've sent is read, or they've gone, or
    // after a while; so that what they were told isn't lost, as it is on
    // Windows, closed with what they've sent unread.
    for(size_t i = 0; i < closing.size();) {
        if(LocalSocket::Drain(closing[i].first) && now - closing[i].second < LINGER_MS) {
            i++;
            continue;
        }
        LocalSocket::Close(closing[i].first);
        closing.erase(closing.begin() + i);
    }
    for(;;) {
        intptr_t s = LocalSocket::Accept(listener);
        if(s == -1) break;
        if((int)tools.size() >= MOST_TOOLS) {
            // Said, and then let go.
            std::string refused = "{\"id\": 0, \"ok\": false, \"error\": "
                "\"as many tools are connected as may be\", \"messages\": []}\n";
            send(s, refused.data(), (int)refused.size(), LocalSocket::SEND_FLAGS);
            LetGo(s, now);
            continue;
        }
        Tool t = {};
        t.socket = s;
        t.serial = ++serials;
        if(t.serial == 0) t.serial = ++serials;
        t.since  = now;
        tools.push_back(t);
    }
    NoteUndo();
    // What the waits watch, as it is now, seen once for all of them.
    unsigned watching = 0;
    for(const Tool &t : tools) {
        if(t.waiting) watching |= t.wait.watched;
    }
    uint64_t seen[WATCHES] = {};
    if(watching) Watched(watching, seen);
    bool changed = false;
    // Answering may stop it, or start it again, and the tools with it; then
    // what was being gone through is gone.
    unsigned began = generation;
    for(size_t i = 0; i < tools.size(); i++) {
        // What it's sent, as much as is read at once; and whether it's said
        // all it will, though what it said before that is still answered.
        bool open = LocalSocket::Receive(tools[i].socket, &tools[i].got, MOST_READ);
        if(!open && tools[i].ended == 0) tools[i].ended = now;
        bool alive = true, letGo = false;
        // A wait that's done answered, and then what was asked after it.
        if(tools[i].waiting) {
            const Tool &t = tools[i];
            unsigned changes = 0;
            for(int k = 0; k < WATCHES; k++) {
                unsigned bit = 1u << k;
                if((t.wait.watched & bit) && seen[k] != t.wait.seen[k]) changes |= bit;
            }
            if(changes || now >= t.wait.until) {
                std::string answer = Waited(t.waitId, changes, t.notTaken);
                if(generation != began) return;
                tools[i].waiting = false;
                tools[i].pending += answer + "\n";
            }
        }
        size_t end;
        while(alive && !tools[i].waiting &&
              (end = tools[i].got.find('\n')) != std::string::npos) {
            Tool &t = tools[i];
            std::string line = t.got.substr(0, end);
            t.got.erase(0, end + 1);
            if(!line.empty() && line.back() == '\r') line.pop_back();
            if(t.greeted) {
                lastHeard = now;
                // As this tool asked; what's asked directly, as by a test,
                // kept as it is.
                std::vector<std::string> direct = answersNext;
                answersNext = t.answersNext;
                fromTool = true;
                asking   = t.serial;
                std::string answer = Answer(line);
                fromTool = false;
                asking   = 0;
                if(generation != began) {
                    answersNext = direct;
                    return;
                }
                tools[i].answersNext = answersNext;
                answersNext = direct;
                if(answer.empty()) {
                    tools[i].waiting  = true;
                    tools[i].waitId   = parkedId;
                    tools[i].wait     = parked;
                    tools[i].notTaken = parkedNotTaken;
                    parkedNotTaken.clear();
                    parking = false;
                    continue;
                }
                tools[i].pending += answer + "\n";
                continue;
            }
            Args args;
            if(Split(line, &args) && args.size() == 2 && args[0] == "hello" &&
               args[1] == token) {
                lastHeard = now;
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
                letGo = true;
            }
        }
        Tool &u = tools[i];
        // A tool that doesn't say hello soon is let go: after what it's sent
        // is read, which may be its hello, kept waiting by a long regenerate.
        if(alive && !u.greeted && now - u.since > HELLO_MS) alive = false;
        // A line too long; or, kept behind a wait, too much.
        if(u.got.size() > MOST_LINE) {
            size_t nl = u.got.rfind('\n');
            size_t partial = (nl == std::string::npos) ? u.got.size() : u.got.size() - nl - 1;
            if(partial > MOST_LINE || u.got.size() > 16 * MOST_LINE) alive = false;
        }
        if(alive) alive = LocalSocket::Send(u.socket, &u.pending);
        // Once it's said all it will, kept till what it asked is answered,
        // and sent, a wait's too; but not for long.
        if(alive && u.ended != 0) {
            bool more = u.waiting || u.got.find('\n') != std::string::npos || !u.pending.empty();
            if(!more || now - u.ended > ENDED_MS) alive = false;
        }
        if(!alive) {
            // And a wait it's asked for, with it; and a batch it began,
            // ended, whatever it was in the middle of.
            if(batching && batchBy == u.serial) LeaveBatch();
            if(letGo) {
                LetGo(u.socket, now);
            } else {
                LocalSocket::Close(u.socket);
            }
            u.socket = -1;
            changed = true;
        }
    }
    tools.erase(std::remove_if(tools.begin(), tools.end(),
                               [](const Tool &t) { return t.socket == -1; }),
                tools.end());
    if(!tools.empty() || !closing.empty()) busyAt = now;
    if(changed && !headless) SS.ScheduleShowTW();
#endif
}

int Bridge::NextPollMs() const {
    bool idle = tools.empty() && closing.empty() && !batchLeft &&
                GetMilliseconds() - busyAt > IDLE_AFTER_MS;
    return idle ? IDLE_POLL_MS : POLL_MS;
}

void Bridge::Wait(int milliseconds) {
#if !defined(__EMSCRIPTEN__)
    if(listener == -1) return;
    // Till what's sent arrives, or a tool can be sent more of what's waiting
    // for it.
    fd_set readable, writable;
    FD_ZERO(&readable);
    FD_ZERO(&writable);
    int inReadable = 0, inWritable = 0;
    intptr_t most = -1;
    // As many as a set holds: on Windows, so many of them; elsewhere, those
    // numbered below it.
    auto add = [&](intptr_t s, fd_set *set, int *n) {
#   if defined(WIN32)
        if(*n >= FD_SETSIZE) return;
#   else
        if(s < 0 || s >= FD_SETSIZE) return;
#   endif
        (*n)++;
        FD_SET(s, set);
        most = std::max(most, s);
    };
    add(listener, &readable, &inReadable);
    for(const Tool &t : tools) {
        // Not one that's said all it will: always readable, at its end, it
        // would wake this at once, again and again.
        if(t.ended == 0) add(t.socket, &readable, &inReadable);
        if(!t.pending.empty()) add(t.socket, &writable, &inWritable);
        // And no longer than till a wait's looked at again.
        if(t.waiting) milliseconds = std::min(milliseconds, (int)POLL_MS);
    }
    timeval in = {};
    in.tv_sec  = milliseconds / 1000;
    in.tv_usec = (milliseconds % 1000) * 1000;
    select((int)most + 1, &readable, inWritable ? &writable : NULL, NULL, &in);
#endif
}

}
