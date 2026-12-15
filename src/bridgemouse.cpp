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
        .Add("ghost", GhostHovered())
        .Add("pending", Number((int)SS.GW.pending.operation))
        .Add("editing", SketchEditing())
        .Add("selected", Array(items))
        .Done();
}

namespace {

const char *mouseUsage =
    "mouse move|click|double-click <x> <y> <z>; "
    "mouse drag|select-box <x1> <y1> <z1> <x2> <y2> <z2> [steps <n>]; "
    "mouse wheel <x> <y> <z> <clicks>; "
    "mouse path <x1> <y1> <z1> <x2> <y2> <z2> [<x> <y> <z> ...] [steps <n>]; "
    "mouse drag-label c:<constraint> <x> <y> <z> [steps <n>]; "
    "mouse brush <radius> <x1> <y1> <z1> [<x> <y> <z> ...] [steps <n>]; "
    "then shift or ctrl, if they're held";

// What's held, and in how many steps, as given after the points: false if
// there's anything else.
bool Held(const Args &args, size_t from, bool takesSteps, bool *shift, bool *ctrl,
          int *steps) {
    for(size_t i = from; i < args.size(); i++) {
        if(args[i] == "shift") {
            *shift = true;
        } else if(args[i] == "ctrl") {
            *ctrl = true;
        } else if(takesSteps && args[i] == "steps" && i + 1 < args.size()) {
            *steps = std::max(1, std::min(1000, atoi(args[++i].c_str())));
        } else {
            return false;
        }
    }
    return true;
}

// As many points as are given from there, three numbers each, up to 1000;
// and where what's after them begins.
size_t Points(const Args &args, size_t i, std::vector<Vector> *points) {
    Vector p;
    while(points->size() < 1000 && ParsePoint(args, i, &p)) {
        points->push_back(p);
        i += 3;
    }
    return i;
}

// A number, finite, and all of what's given.
bool NumberAt(const Args &args, size_t i, double *v) {
    if(i >= args.size()) return false;
    char *end;
    *v = strtod(args[i].c_str(), &end);
    return end != args[i].c_str() && *end == '\0' && std::isfinite(*v);
}

// Every point the mouse goes through, from the first, in so many steps from
// each to the next.
std::vector<Vector> Through(const std::vector<Vector> &points, int steps) {
    std::vector<Vector> path = { points[0] };
    for(size_t k = 1; k < points.size(); k++) {
        for(int i = 1; i <= steps; i++) {
            path.push_back(points[k - 1].Plus(
                points[k].Minus(points[k - 1]).ScaledBy((double)i / steps)));
        }
    }
    return path;
}

// The middle of them, as a box round them has it.
Vector Middle(const std::vector<Vector> &points) {
    Vector least = points[0], most = points[0];
    for(const Vector &p : points) {
        least = Vector::From(min(least.x, p.x), min(least.y, p.y), min(least.z, p.z));
        most  = Vector::From(max(most.x, p.x), max(most.y, p.y), max(most.z, p.z));
    }
    return least.Plus(most).ScaledBy(0.5);
}

// Pressed at the first, moved through each of the rest in turn, and let go
// at the last; with shift held all the while, or only as it's let go.
void Stroke(const std::vector<Vector> &path, bool shift, bool ctrl, bool onlyLettingGo) {
    bool held = shift && !onlyLettingGo;
    Point2d at = SS.GW.ProjectPoint(path[0]);
    MouseTo(path[0], false, held, ctrl);
    SS.GW.MouseLeftDown(at.x, at.y, held, ctrl);
    SS.Refresh();
    // Each step done in full, however long it takes, as in the tests,
    // rather than as much as the user's mouse would wait for.
    int64_t prodBudget = SS.prodDrag.budget, pinBudget = SS.pinDrag.budget;
    SS.prodDrag.budget = 0;
    SS.pinDrag.budget  = 0;
    // And at the last once more: the move that begins a drag, or a box,
    // moves nothing, and the user's mouse moves on from there, however
    // little; so that it's let go where it's dragged to.
    for(size_t i = 1; i < path.size() + (path.size() > 1 ? 1 : 0); i++) {
        MouseTo(path[min(i, path.size() - 1)], true, held, ctrl);
        SS.prodDrag.budget = 0;
        SS.pinDrag.budget  = 0;
    }
    Point2d to = SS.GW.ProjectPoint(path.back());
    SS.GW.MouseLeftUp(to.x, to.y, shift, ctrl);
    SS.Refresh();
    SS.prodDrag.budget = prodBudget;
    SS.pinDrag.budget  = pinBudget;
}

// What's said of it, with more added.
std::string With(std::string json, const char *key, const std::string &value) {
    json.pop_back();
    return json + ", " + Quote(key) + ": " + value + "}";
}

// Whether the push brush is waiting to push, or pushing.
bool BrushPending() {
    const GraphicsWindow &gw = SS.GW;
    return gw.pushBrush.circle.v ||
           (gw.pending.operation == GraphicsWindow::Pending::COMMAND &&
            gw.pending.command == Command::PUSH_BRUSH);
}

// What a press where the mouse is would take for its own, as the window
// decides as the mouse is dragged from there: a pin, an entity or a
// constraint, which if it has a label is dragged by it, by its handle; or ""
// for nothing, from which a drag draws a box.
std::string PressTakes() {
    GraphicsWindow &gw = SS.GW;
    if(gw.hoveredPin > 0) return ssprintf("the active group's pin %d", gw.hoveredPin);
    Entity *e = SK.entity.FindByIdNoOops(gw.ChooseFromHoverToDrag().entity);
    if(e && e->type != Entity::Type::WORKPLANE) return ssprintf("e:%x", e->h.v);
    if(gw.hover.constraint.v) return ssprintf("c:%x", gw.hover.constraint.v);
    return "";
}

}

bool VerbMouse(const Args &args, std::string *result, std::string *why) {
    const std::string action = args.empty() ? "" : args[0];
    std::vector<Vector> points;
    bool shift = false, ctrl = false;
    // How many steps a drag takes; a path or a brush, from each point to the
    // next.
    int steps = (action == "path" || action == "brush") ? 4 : 20;
    double clicks = 0, radius = 0;
    hConstraint label = {};
    bool ok = false;
    if(action == "move" || action == "click" || action == "double-click") {
        size_t rest = Points(args, 1, &points);
        ok = points.size() == 1 && Held(args, rest, false, &shift, &ctrl, &steps);
    } else if(action == "drag" || action == "select-box") {
        size_t rest = Points(args, 1, &points);
        ok = points.size() == 2 && Held(args, rest, true, &shift, &ctrl, &steps);
    } else if(action == "wheel") {
        Vector p;
        ok = ParsePoint(args, 1, &p) && NumberAt(args, 4, &clicks) && fabs(clicks) <= 100 &&
             Held(args, 5, false, &shift, &ctrl, &steps);
        points.push_back(p);
    } else if(action == "path") {
        size_t rest = Points(args, 1, &points);
        ok = points.size() >= 2 && Held(args, rest, true, &shift, &ctrl, &steps);
    } else if(action == "brush") {
        size_t rest = Points(args, 2, &points);
        ok = NumberAt(args, 1, &radius) && radius > 0 && !points.empty() &&
             Held(args, rest, true, &shift, &ctrl, &steps) && !ctrl;
    } else if(action == "drag-label") {
        char kind;
        uint32_t v;
        if(args.size() > 1 && ParseHandle(args[1], &kind, &v) && kind == 'c') {
            label.v = v;
            size_t rest = Points(args, 2, &points);
            ok = points.size() == 1 && Held(args, rest, true, &shift, &ctrl, &steps);
        }
    }
    if(!ok) {
        *why = mouseUsage;
        return false;
    }
    // A stroke, all of it, no more moves than a long drag takes ten of.
    if((action == "path" || action == "brush") &&
       (points.size() - 1) * (size_t)steps > 10000) {
        *why = "a stroke is 10000 moves at most, all of it, from each point to the next; give "
               "fewer points, or fewer steps";
        return false;
    }
    // A brush no bigger than a sketch could be, which pressed fails as the
    // obstacle it makes is let go of again; nor so small it's nothing.
    const char *brushSize = "the push brush's radius is from 1e-6 mm, and less than 1e10 mm";
    if(action == "brush" && !(radius >= LENGTH_EPS && radius < VERY_POSITIVE)) {
        *why = brushSize;
        return false;
    }
    if(!SS.GW.window) {
        *why = "there's no window for the mouse to be over";
        return false;
    }
    if(Minimized(why)) return false;

    GraphicsWindow &gw = SS.GW;
    Constraint *c = NULL;
    if(label.v) {
        // From where its label's drawn, as the view is.
        c = SK.constraint.FindByIdNoOops(label);
        if(!c) {
            *why = ssprintf("there's no c:%x", label.v);
            return false;
        }
        if(!c->HasLabel()) {
            *why = ssprintf("c:%x has no label to drag", label.v);
            return false;
        }
        points.insert(points.begin(), c->GetLabelPos(gw.GetCamera()));
    }
    if((action == "select-box" || action == "drag-label") &&
       gw.pending.operation != GraphicsWindow::Pending::NONE) {
        *why = ssprintf("the mouse is busy (pending %d), as with a tool from the menus, so a "
                        "press would be its; key esc first", (int)gw.pending.operation);
        return false;
    }
    // Begun, as its command begins it, once nothing's left to refuse it; and
    // refused as it would be, or if it's waiting with no moves to push, as
    // with a pose edited since, which its press would leave doing nothing.
    bool beginBrush = (action == "brush" && !BrushPending());
    Group *active = SK.group.FindByIdNoOops(gw.activeGroup);
    if(action == "brush" && !(active && active->PosesMove())) {
        *why = "the push brush pushes the moves between poses: in pose mode, with two "
               "poses or more, and none being edited";
        return false;
    }
    // Nor sized past that by the wheel, as it would size it, waiting.
    if(action == "wheel" && !ctrl && BrushPending() &&
       !(gw.pushBrush.radius * pow(1.2, shift ? clicks / 10 : clicks) < VERY_POSITIVE)) {
        *why = brushSize;
        return false;
    }

    // Where it goes, all of which must be where the user could put it: if
    // it isn't, then for as long as this takes, the view's panned so that it
    // is, about the middle of the window. What's picked is as it would be,
    // since a pan moves nothing nearer or further on the screen.
    bool stroke = (action == "drag" || action == "select-box" || action == "path" ||
                   action == "brush" || action == "drag-label");
    std::vector<Vector> path = stroke ? Through(points, steps) : points;
    // Put back before it's answered, so that what's answered is of the view
    // as it's left.
    std::unique_ptr<ViewKept> view(new ViewKept);
    if(!view->Reach(path, stroke ? Middle(points) : points[0])) {
        *why = "the drag can't be shown in the window, however far it's zoomed out";
        return false;
    }
    if(c) {
        // Where it's drawn, as it's reached, which zooming out may change.
        points[0] = c->GetLabelPos(gw.GetCamera());
        path = Through(points, steps);
    }
    Vector a = points[0];
    Point2d at = gw.ProjectPoint(a);
    if(action == "select-box" && at.DistanceTo(gw.ProjectPoint(points[1])) <= 10) {
        *why = "a box is more than 10 pixels from corner to corner, on the screen, or it's "
               "a click";
        return false;
    }
    // Any edit box open closed, as Esc would, rather than by the press, which
    // would do only that; not by a move, which only hovers. Not till what's
    // refused without seeing what's under the mouse is, so that it's left
    // open by that; what's under it isn't seen while it's open.
    if(action != "move") CloseEditBoxes();
    if(beginBrush) gw.StartPushBrush();
    if(action == "select-box" || action == "drag-label") {
        // What the press would take, from there, as it's hovered.
        MouseTo(a, false, shift, ctrl);
        std::string takes = PressTakes();
        if(action == "select-box" && !takes.empty()) {
            *why = "a drag from there would take " + takes + ", not draw a box; a box is "
                   "begun over nothing";
            return false;
        }
        if(action == "drag-label" &&
           (gw.hover.constraint != label || takes != ssprintf("c:%x", label.v))) {
            *why = ssprintf("a press where c:%x's label is drawn wouldn't drag it, but ",
                            label.v) +
                   (takes.empty() ? std::string("nothing, as it isn't where it's picked")
                                  : takes);
            return false;
        }
    }

    if(action == "move") {
        MouseTo(a, false, shift, ctrl);
    } else if(action == "click") {
        MouseTo(a, false, shift, ctrl);
        gw.MouseLeftDown(at.x, at.y, shift, ctrl);
        SS.Refresh();
        gw.MouseLeftUp(at.x, at.y, shift, ctrl);
        SS.Refresh();
    } else if(action == "double-click") {
        // As the window has it: pressed and let go, then pressed again, as a
        // double click, and let go.
        MouseTo(a, false, shift, ctrl);
        gw.MouseLeftDown(at.x, at.y, shift, ctrl);
        gw.MouseLeftUp(at.x, at.y, shift, ctrl);
        gw.MouseLeftDoubleClick(at.x, at.y);
        gw.MouseLeftUp(at.x, at.y, shift, ctrl);
        SS.Refresh();
    } else if(action == "wheel") {
        // So many clicks of the wheel there, as the window gives them, from
        // its corner: zoomed about there, or with the push brush, sized.
        MouseTo(a, false, shift, ctrl);
        double width, height;
        gw.window->GetContentSize(&width, &height);
        Platform::MouseEvent event = {};
        event.type        = Platform::MouseEvent::Type::SCROLL_VERT;
        event.x           = at.x + width / 2;
        event.y           = height / 2 - at.y;
        event.shiftDown   = shift;
        event.controlDown = ctrl;
        event.scrollDelta = clicks;
        gw.MouseEvent(event);
        SS.Refresh();
    } else {
        if(action == "brush") gw.pushBrush.radius = radius;
        // The push brush left as a post, with shift, as it's let go.
        Stroke(path, shift, ctrl, /*onlyLettingGo=*/action == "brush");
    }
    view.reset();
    *result = MouseResult(&points.back());
    if(action == "wheel") *result = With(*result, "view", View());
    if(action == "wheel" || action == "brush") {
        *result = With(*result, "brush", BrushPending() ? Number(gw.pushBrush.radius)
                                                       : std::string("null"));
    }
    // Looked up again, since the drag may have changed the list it's in.
    if(c) c = SK.constraint.FindByIdNoOops(label);
    if(c) *result = With(*result, "label", Point(c->GetLabelPos(gw.GetCamera())));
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
