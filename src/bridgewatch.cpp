//-----------------------------------------------------------------------------
// The bridge: waiting for what changes. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"

namespace SolveSpace {
namespace ForTool {

const char *const WatchNames[Bridge::WATCHES] = { "selection", "sketch", "view", "screen" };
const unsigned WATCH_ANY = (1u << Bridge::WATCHES) - 1;

// A number that changes with what's added to it; 64 bits at a time, as it's
// worked out every tick while a wait's parked.
class Mix {
public:
    uint64_t h = 14695981039346656037ull;

    void Add(uint64_t v) {
        h ^= v;
        h *= 0x9E3779B97F4A7C15ull;
        h ^= h >> 29;
    }
    void Add(double v) {
        uint64_t bits;
        memcpy(&bits, &v, sizeof(bits));
        Add(bits);
    }
    void Add(Vector v) {
        Add(v.x);
        Add(v.y);
        Add(v.z);
    }
    void Add(const std::string &s) {
        Add((uint64_t)s.size());
        for(unsigned char ch : s) Add((uint64_t)ch);
    }
};

// What's selected, and what the mouse is over.
uint64_t SelectionSeen() {
    Mix m;
    m.Add((uint64_t)SS.GW.selection.n);
    for(const GraphicsWindow::Selection &s : SS.GW.selection) {
        m.Add((uint64_t)s.entity.v);
        m.Add((uint64_t)s.constraint.v);
    }
    m.Add((uint64_t)SS.GW.hover.entity.v);
    m.Add((uint64_t)SS.GW.hover.constraint.v);
    return m.h;
}

// The sketch: remembered for undo, undone or redone, as it is whenever the
// user changes it; and its numbers, as they're solved for, as it's dragged.
uint64_t SketchSeen() {
    Mix m;
    for(int n : { SS.undo.cnt, SS.undo.write, SS.redo.cnt, SS.redo.write, SK.group.n,
                  SK.request.n, SK.constraint.n, SK.entity.n, SK.param.n, SK.style.n }) {
        m.Add((uint64_t)n);
    }
    for(const Param &p : SK.param) {
        m.Add((uint64_t)p.h.v);
        m.Add(p.val);
    }
    m.Add(SS.saveFile.raw);
    return m.h;
}

// Where it's looked at from, and how close, and the window's size.
uint64_t ViewSeen() {
    Mix m;
    m.Add(SS.GW.offset);
    m.Add(SS.GW.projRight);
    m.Add(SS.GW.projUp);
    m.Add(SS.GW.scale);
    m.Add((uint64_t)SS.usePerspectiveProj);
    if(SS.GW.window) {
        double width, height;
        SS.GW.window->GetContentSize(&width, &height);
        m.Add(width);
        m.Add(height);
    }
    return m.h;
}

// What the Property Browser shows, and its edit box.
uint64_t ScreenSeen() {
    TextWindow &tw = SS.TW;
    Mix m;
    m.Add((uint64_t)tw.rows);
    for(int r = 0; r < tw.rows && r < TextGridWindow::MAX_ROWS; r++) {
        for(int c = 0; c + 1 < TextGridWindow::MAX_COLS; c += 2) {
            m.Add((uint64_t)tw.text[r][c] | ((uint64_t)tw.text[r][c + 1] << 32));
        }
    }
    m.Add((uint64_t)tw.editControl.shown);
    if(tw.editControl.shown) m.Add(tw.editControl.value);
    return m.h;
}

void Watched(unsigned watched, uint64_t *seen) {
    uint64_t (*of[Bridge::WATCHES])() = { SelectionSeen, SketchSeen, ViewSeen, ScreenSeen };
    for(int k = 0; k < Bridge::WATCHES; k++) {
        seen[k] = (watched & (1u << k)) ? of[k]() : 0;
    }
}

std::string WaitResult(unsigned changed) {
    std::vector<std::string> names;
    for(int k = 0; k < Bridge::WATCHES; k++) {
        if(changed & (1u << k)) names.push_back(Quote(WatchNames[k]));
    }
    std::string state, why;
    VerbState({}, &state, &why);
    return Object().Add("changed", Array(names)).Add("state", state).Done();
}

bool VerbWait(const Args &args, std::string *result, std::string *why) {
    const char *usage = "wait <ms> [selection] [sketch] [view] [screen] [any]";
    char *end = NULL;
    long ms = args.empty() ? -1 : strtol(args[0].c_str(), &end, 10);
    if(args.empty() || *end != '\0' || ms < 0) {
        *why = usage;
        return false;
    }
    unsigned watched = 0;
    for(size_t i = 1; i < args.size(); i++) {
        unsigned bit = (args[i] == "any") ? WATCH_ANY : 0;
        for(int k = 0; k < Bridge::WATCHES; k++) {
            if(args[i] == WatchNames[k]) bit = 1u << k;
        }
        if(!bit) {
            *why = "'" + args[i] + "' isn't selection, sketch, view, screen or any; " + usage;
            return false;
        }
        watched |= bit;
    }
    if(!watched) watched = WATCH_ANY;
    ms = std::min(ms, 600000L);
    if(ms == 0) {
        *result = WaitResult(0);
        return true;
    }
    // Kept, for Poll to answer once what's watched changes, or its time's up.
    Bridge::Watch &w = SS.bridge.parked;
    w.watched = watched;
    w.until   = GetMilliseconds() + ms;
    Watched(watched, w.seen);
    SS.bridge.parking = true;
    return true;
}

const Verb watchList[] = {
    { "wait",            false, false, VerbWait },
};
const Verbs watchVerbs = { watchList, sizeof(watchList) / sizeof(watchList[0]) };

}
}
