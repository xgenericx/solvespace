//-----------------------------------------------------------------------------
// The bridge: the mouse and the keys, over the sketch. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"

namespace SolveSpace {
namespace ForTool {

//-----------------------------------------------------------------------------
// The mouse and the keys, over the sketch
//-----------------------------------------------------------------------------

// Three numbers, each finite, and no further than a sketch could be.
bool ParsePoint(const Args &args, size_t i, Vector *p) {
    if(i + 2 >= args.size()) return false;
    double *xyz[3] = { &p->x, &p->y, &p->z };
    for(int k = 0; k < 3; k++) {
        if(sscanf(args[i + k].c_str(), "%lf", xyz[k]) != 1 || !std::isfinite(*xyz[k]) ||
           fabs(*xyz[k]) >= 1e12) {
            return false;
        }
    }
    return true;
}

// The mouse moved to where the point's drawn, as if the window had been
// painted since it last was; and then what that schedules done, as the
// refresh timer would.
// Without a button, from a pixel away first: a move to where the mouse is
// already, on the screen, as after the view's been panned, is no move.
void MouseTo(Vector p, bool leftDown, bool shift, bool ctrl) {
    Point2d at = SS.GW.ProjectPoint(p);
    if(!leftDown) {
        SS.GW.havePainted = true;
        SS.GW.MouseMoved(at.x + 1, at.y + 1, false, false, false, shift, ctrl);
    }
    SS.GW.havePainted = true;
    SS.GW.MouseMoved(at.x, at.y, leftDown, false, false, shift, ctrl);
    SS.Refresh();
}

// Where the user could put the mouse: in the window, and not over the
// toolbar, which takes the mouse there for its own.
bool Reachable(Vector p) {
    double width, height;
    SS.GW.window->GetContentSize(&width, &height);
    Point2d at = SS.GW.ProjectPoint(p);
    if(fabs(at.x) > width / 2 - 8 || fabs(at.y) > height / 2 - 8) return false;
    Command hit = Command::NONE;
    return !(SS.showToolbar &&
             SS.GW.ToolbarDrawOrHitTest((int)(at.x + width / 2), (int)(at.y + height / 2),
                                        NULL, &hit, NULL, NULL));
}

bool Minimized(std::string *why) {
    double width, height;
    SS.GW.window->GetContentSize(&width, &height);
    if(width >= 1 && height >= 1) return false;
    *why = "the sketch's window is minimized, so the mouse can't be over it";
    return true;
}

ViewKept::ViewKept() : offset(SS.GW.offset), scale(SS.GW.scale),
                       reachedOffset(offset), reachedScale(scale) {}

ViewKept::~ViewKept() {
    if(!SS.GW.offset.Equals(reachedOffset) || SS.GW.scale != reachedScale) return;
    if(SS.GW.offset.Equals(offset) && SS.GW.scale == scale) return;
    Set(offset, scale);
    SS.GW.Invalidate();
}

void ViewKept::Set(Vector o, double s) {
    Vector mouse = SS.GW.UnProjectPoint(SS.GW.orig.mouse),
           down  = SS.GW.UnProjectPoint(SS.GW.orig.mouseOnButtonDown);
    SS.GW.offset = o;
    SS.GW.scale  = s;
    SS.GW.orig.mouse             = SS.GW.ProjectPoint(mouse);
    SS.GW.orig.mouseOnButtonDown = SS.GW.ProjectPoint(down);
}

bool ViewKept::Reach(const std::vector<Vector> &points, Vector middle) {
    auto reachable = [&]() {
        for(const Vector &p : points) {
            if(!Reachable(p)) return false;
        }
        return true;
    };
    if(reachable()) return true;
    // Panned across the view, not into it, which in perspective would make
    // what's drawn bigger or smaller.
    Vector normal = SS.GW.projRight.Cross(SS.GW.projUp).WithMagnitude(1),
           across = middle.ScaledBy(-1).Minus(SS.GW.offset);
    across = across.Minus(normal.ScaledBy(across.Dot(normal)));
    Set(SS.GW.offset.Plus(across), SS.GW.scale);
    // And what's longer than the window shows, zoomed out till it's shown,
    // which picks what's nearest a point, as far as a few pixels go, from
    // further around it.
    for(int i = 0; i < 12 && !reachable(); i++) {
        Set(SS.GW.offset, SS.GW.scale / 2);
    }
    reachedOffset = SS.GW.offset;
    reachedScale  = SS.GW.scale;
    return reachable();
}

std::string MouseResult(const Vector *p) {
    std::vector<std::string> items;
    for(const GraphicsWindow::Selection &s : SS.GW.selection) {
        std::string item = Item(s);
        if(item != "null") items.push_back(item);
    }
    Object o;
    if(p) o.Add("pos", Point(*p));
    return o
        .Add("hover", Item(SS.GW.hover))
        .Add("pending", Number((int)SS.GW.pending.operation))
        .Add("editing", SketchEditing())
        .Add("selected", Array(items))
        .Done();
}

bool VerbMouse(const Args &args, std::string *result, std::string *why) {
    const char *usage = "mouse move|click|double-click <x> <y> <z>, or "
                        "mouse drag <x1> <y1> <z1> <x2> <y2> <z2> [steps <n>]; "
                        "then shift or ctrl, if they're held";
    Vector a, b;
    if(args.empty() || !ParsePoint(args, 1, &a)) {
        *why = usage;
        return false;
    }
    const std::string &action = args[0];
    bool drag = (action == "drag");
    if(drag && !ParsePoint(args, 4, &b)) {
        *why = usage;
        return false;
    }
    bool shift = false, ctrl = false;
    int steps = 20;
    for(size_t i = drag ? 7 : 4; i < args.size(); i++) {
        if(args[i] == "shift") {
            shift = true;
        } else if(args[i] == "ctrl") {
            ctrl = true;
        } else if(drag && args[i] == "steps" && i + 1 < args.size()) {
            steps = std::max(1, std::min(1000, atoi(args[++i].c_str())));
        } else {
            *why = usage;
            return false;
        }
    }

    if(action != "move" && action != "click" && action != "double-click" && !drag) {
        *why = usage;
        return false;
    }
    if(!SS.GW.window) {
        *why = "there's no window for the mouse to be over";
        return false;
    }
    if(Minimized(why)) return false;
    // Any edit box open closed first, as Esc would, rather than by the
    // press, which would do only that; not by a move, which only hovers.
    if(action != "move") CloseEditBoxes();
    // Where it goes, all of which must be where the user could put it: if
    // it isn't, then for as long as this takes, the view's panned so that it
    // is, about the middle of the window. What's picked is as it would be,
    // since a pan moves nothing nearer or further on the screen.
    std::vector<Vector> path = { a };
    for(int i = 1; drag && i <= steps; i++) path.push_back(a.Plus(b.Minus(a).ScaledBy((double)i / steps)));
    ViewKept view;
    if(!view.Reach(path, drag ? a.Plus(b).ScaledBy(0.5) : a)) {
        *why = "the drag can't be shown in the window, however far it's zoomed out";
        return false;
    }

    Point2d at = SS.GW.ProjectPoint(a);
    if(action == "move") {
        MouseTo(a, false, shift, ctrl);
    } else if(action == "click") {
        MouseTo(a, false, shift, ctrl);
        SS.GW.MouseLeftDown(at.x, at.y, shift, ctrl);
        SS.Refresh();
        SS.GW.MouseLeftUp(at.x, at.y, shift, ctrl);
        SS.Refresh();
    } else if(action == "double-click") {
        // As the window has it: pressed and let go, then pressed again, as a
        // double click, and let go.
        MouseTo(a, false, shift, ctrl);
        SS.GW.MouseLeftDown(at.x, at.y, shift, ctrl);
        SS.GW.MouseLeftUp(at.x, at.y, shift, ctrl);
        SS.GW.MouseLeftDoubleClick(at.x, at.y);
        SS.GW.MouseLeftUp(at.x, at.y, shift, ctrl);
        SS.Refresh();
    } else if(drag) {
        MouseTo(a, false, shift, ctrl);
        SS.GW.MouseLeftDown(at.x, at.y, shift, ctrl);
        SS.Refresh();
        // Each step done in full, however long it takes, as in the tests,
        // rather than as much as the user's mouse would wait for.
        int64_t prodBudget = SS.prodDrag.budget, pinBudget = SS.pinDrag.budget;
        SS.prodDrag.budget = 0;
        SS.pinDrag.budget  = 0;
        for(int i = 1; i <= steps; i++) {
            MouseTo(a.Plus(b.Minus(a).ScaledBy((double)i / steps)), true, shift, ctrl);
            SS.prodDrag.budget = 0;
            SS.pinDrag.budget  = 0;
        }
        Point2d to = SS.GW.ProjectPoint(b);
        SS.GW.MouseLeftUp(to.x, to.y, shift, ctrl);
        SS.Refresh();
        SS.prodDrag.budget = prodBudget;
        SS.pinDrag.budget  = pinBudget;
        a = b;
    }
    *result = MouseResult(&a);
    return true;
}

bool VerbKey(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1 || args[0].empty()) {
        *why = "key <key>: esc, del, enter, tab, backspace, space, f1 to f12, or a "
               "character; with ctrl+ or shift+ before it";
        return false;
    }
    Platform::KeyboardEvent event = {};
    event.type = Platform::KeyboardEvent::Type::PRESS;
    std::string key = args[0];
    for(;;) {
        if(key.compare(0, 5, "ctrl+") == 0 && key.size() > 5) {
            event.controlDown = true;
            key = key.substr(5);
        } else if(key.compare(0, 6, "shift+") == 0 && key.size() > 6) {
            event.shiftDown = true;
            key = key.substr(6);
        } else {
            break;
        }
    }
    const std::pair<const char *, char32_t> named[] = {
        { "esc", 0x1b }, { "escape", 0x1b }, { "del", 0x7f }, { "delete", 0x7f },
        { "enter", '\r' }, { "return", '\r' }, { "tab", '\t' }, { "backspace", '\b' },
        { "space", ' ' } };
    event.key = Platform::KeyboardEvent::Key::CHARACTER;
    event.chr = 0;
    for(const auto &n : named) {
        if(key == n.first) event.chr = n.second;
    }
    int fn = 0;
    if(event.chr == 0 && key.size() >= 2 && key[0] == 'f' && sscanf(key.c_str() + 1, "%d", &fn) == 1 &&
       fn >= 1 && fn <= 12) {
        event.key = Platform::KeyboardEvent::Key::FUNCTION;
        event.num = fn;
    } else if(event.chr == 0 && key.size() == 1) {
        // As the window gives it: in lower case, with shift said apart.
        event.chr = (char32_t)tolower((unsigned char)key[0]);
    } else if(event.chr == 0) {
        *why = "there's no key '" + args[0] + "'";
        return false;
    }
    // With the box on the sketch open, Esc closes it, as it would; and other
    // keys would be typed into it, which type sketch does.
    if(SketchEditing() != "null") {
        if(event.key != Platform::KeyboardEvent::Key::CHARACTER || event.chr != 0x1b) {
            *why = "an edit box is open on the sketch, for " + SketchEditing() +
                   "; type sketch <value> into it, or key esc to close it";
            return false;
        }
        SS.GW.window->HideEditor();
        SS.GW.Invalidate();
        *result = MouseResult(NULL);
        return true;
    }
    // Nor, by its key, a command that would wait for the user, or quit.
    std::string refused;
    GraphicsWindow::ForEachCommand([&](const char *, const char *label, Command id) {
        if(CommandRefused(id) && SS.GW.AcceleratorForCommand(id).Equals(event)) {
            refused = CommandName(label);
        }
    });
    if(!refused.empty()) {
        *why = args[0] + " is the key for " + refused +
               ", which would wait for the user, in a dialog, so it's left to them";
        return false;
    }
    if(SS.GW.AcceleratorForCommand(Command::UNDO).Equals(event) && !MayUndo(why)) return false;
    for(Command id : { Command::NEW, Command::OPEN }) {
        if(SS.GW.AcceleratorForCommand(id).Equals(event) && PutAwayRefused(id, why)) return false;
    }
    SS.GW.KeyboardEvent(event);
    SS.Refresh();
    *result = MouseResult(NULL);
    return true;
}


const Verb mouseList[] = {
    { "mouse",           true,  false, VerbMouse },
    { "key",             true,  false, VerbKey },
};
const Verbs mouseVerbs = { mouseList, sizeof(mouseList) / sizeof(mouseList[0]) };

}
}
