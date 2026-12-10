//-----------------------------------------------------------------------------
// The bridge: the view. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"

namespace SolveSpace {
namespace ForTool {

// How the window that isn't there, headless, is made another size; set by
// solvespace-cli serve, and empty in the GUI.
std::function<void(int width, int height)> resizeWindow;

std::string View() {
    double width = 0, height = 0;
    if(SS.GW.window) SS.GW.window->GetContentSize(&width, &height);
    return Object()
        .Add("projRight", Point(SS.GW.projRight))
        .Add("projUp", Point(SS.GW.projUp))
        .Add("offset", Point(SS.GW.offset))
        .Add("scale", Number(SS.GW.scale))
        .Add("perspective", Boolean(SS.usePerspectiveProj))
        .Add("width", Number(width))
        .Add("height", Number(height))
        .Done();
}

// The view changed at once, without the animation the menus have; where the
// window remembers the mouse was kept where it was in the sketch, as the
// mouse's verbs keep it, since a point being drawn moves as far as the mouse
// does, from there; and then drawn again.
static void ChangeView(const std::function<void()> &change) {
    GraphicsWindow &gw = SS.GW;
    Vector mouse = gw.UnProjectPoint(gw.orig.mouse),
           down  = gw.UnProjectPoint(gw.orig.mouseOnButtonDown);
    change();
    gw.NormalizeProjectionVectors();
    gw.orig.mouse             = gw.ProjectPoint(mouse);
    gw.orig.mouseOnButtonDown = gw.ProjectPoint(down);
    if(SS.TW.shown.screen == TextWindow::Screen::EDIT_VIEW) SS.ScheduleShowTW();
    gw.Invalidate();
}

// Looking along one of the axes, or from a corner, as solvespace-cli
// thumbnail --view has them.
static bool Named(std::string name, Vector *right, Vector *up) {
    const struct { const char *name; Vector right, up; } named[] = {
        { "top",    {  1, 0,  0 }, {  0, 0, -1 } },
        { "bottom", {  1, 0,  0 }, {  0, 0,  1 } },
        { "left",   {  0, 0,  1 }, {  0, 1,  0 } },
        { "right",  {  0, 0, -1 }, {  0, 1,  0 } },
        { "front",  {  1, 0,  0 }, {  0, 1,  0 } },
        { "back",   { -1, 0,  0 }, {  0, 1,  0 } },
        { "iso",    {  1, 0, -1 }, { -1, 2, -1 } },
    };
    if(name == "isometric") name = "iso";
    for(const auto &n : named) {
        if(name != n.name) continue;
        *right = n.right.WithMagnitude(1);
        *up    = n.up.WithMagnitude(1);
        return true;
    }
    return false;
}

static bool Numbers(const Args &args, size_t i, size_t n, double *v) {
    if(i + n > args.size()) return false;
    for(size_t k = 0; k < n; k++) {
        char *end;
        v[k] = strtod(args[i + k].c_str(), &end);
        if(end == args[i + k].c_str() || *end != '\0' || !std::isfinite(v[k])) return false;
    }
    return true;
}

bool VerbView(const Args &args, std::string *result, std::string *why) {
    const char *usage = "view; view set [projRight <x> <y> <z>] [projUp <x> <y> <z>] "
                        "[offset <x> <y> <z>] [scale <s>] [perspective on|off]; view fit; "
                        "view top|bottom|left|right|front|back|iso; "
                        "view rotate <degrees about up> <degrees about right>; "
                        "view zoom <factor>; view center <x> <y> <z>; view full-scale";
    if(!SS.GW.window) {
        *why = "there's no window for a view";
        return false;
    }
    if(args.empty()) {
        *result = View();
        return true;
    }
    if(Dragging()) {
        *why = "the user is dragging something";
        return false;
    }
    GraphicsWindow &gw = SS.GW;
    const std::string &how = args[0];
    Vector right, up;
    double v[3];
    if(how == "set") {
        if(args.size() < 2) {
            *why = usage;
            return false;
        }
        Vector setRight = gw.projRight, setUp = gw.projUp, setOffset = gw.offset;
        double setScale = gw.scale;
        bool perspective = SS.usePerspectiveProj;
        for(size_t i = 1; i < args.size();) {
            const std::string &key = args[i];
            size_t n = (key == "scale" || key == "perspective") ? 1 : 3;
            if(key == "perspective" && i + 1 < args.size() &&
               (args[i + 1] == "on" || args[i + 1] == "off")) {
                perspective = (args[i + 1] == "on");
            } else if(key != "perspective" && Numbers(args, i + 1, n, v)) {
                Vector p = Vector::From(v[0], v[1], v[2]);
                if(key == "projRight") {
                    setRight = p;
                } else if(key == "projUp") {
                    setUp = p;
                } else if(key == "offset") {
                    setOffset = p;
                } else if(key == "scale" && v[0] > 0) {
                    setScale = v[0];
                } else {
                    *why = usage;
                    return false;
                }
            } else {
                *why = usage;
                return false;
            }
            i += 1 + n;
        }
        if(setRight.Magnitude() < LENGTH_EPS || setUp.Magnitude() < LENGTH_EPS ||
           setRight.Cross(setUp).Magnitude() < LENGTH_EPS * setRight.Magnitude() * setUp.Magnitude()) {
            *why = "projRight and projUp must be along two different directions";
            return false;
        }
        ChangeView([&]() {
            gw.projRight = setRight;
            gw.projUp    = setUp;
            gw.offset    = setOffset;
            gw.scale     = setScale;
            if(SS.usePerspectiveProj != perspective) {
                SS.usePerspectiveProj = perspective;
                gw.EnsureValidActives();
            }
        });
    } else if(how == "full-scale" && args.size() == 1) {
        // As the view's page does it: a mm on the screen a mm, as the window
        // says its pixels are.
        ChangeView([]() { TextWindow::ScreenChangeViewToFullScale(0, 0); });
    } else if(how == "fit" && args.size() == 1) {
        ChangeView([]() { GraphicsWindow::MenuView(Command::ZOOM_TO_FIT); });
    } else if(args.size() == 1 && Named(how, &right, &up)) {
        // The sketch's middle put in the middle, as Zoom to Fit would, but
        // with the scale kept.
        ChangeView([&]() {
            gw.projRight = right;
            gw.projUp    = up;
            gw.ZoomToFit(gw.GetCamera(), /*includingInvisibles=*/false, /*useSelection=*/false);
        });
    } else if(how == "rotate" && args.size() == 3 && Numbers(args, 1, 2, v)) {
        // As the middle button turns it: projRight about projUp, and projUp
        // about projRight, or with turntable navigation about Z, so that Z
        // stays up; a drag to the left, or up, is positive.
        double aboutUp = v[0] * PI / 180, aboutRight = v[1] * PI / 180;
        ChangeView([&]() {
            Vector wasRight = gw.projRight, wasUp = gw.projUp;
            gw.projRight = wasRight.RotatedAbout(SS.turntableNav ? Vector::From(0, 0, 1) : wasUp,
                                                 aboutUp);
            gw.projUp    = wasUp.RotatedAbout(wasRight, aboutRight);
        });
    } else if(how == "zoom" && args.size() == 2 && Numbers(args, 1, 1, v) && v[0] > 0) {
        ChangeView([&]() { gw.scale *= v[0]; });
    } else if(how == "center" && args.size() == 4 && ParsePoint(args, 1, &right)) {
        ChangeView([&]() { gw.offset = right.ScaledBy(-1); });
    } else {
        *why = usage;
        return false;
    }
    *result = View();
    return true;
}

bool VerbResize(const Args &args, std::string *result, std::string *why) {
    int width, height;
    char x;
    if(args.size() != 1 || sscanf(args[0].c_str(), "%d%c%d", &width, &x, &height) != 3 ||
       x != 'x' || width < 1 || height < 1 || width > 16384 || height > 16384) {
        *why = "resize <width>x<height>, in pixels, as 800x600";
        return false;
    }
    if(!resizeWindow || !SS.GW.window) {
        *why = "there's no window that isn't there to be resized";
        return false;
    }
    ChangeView([&]() { resizeWindow(width, height); });
    *result = View();
    return true;
}

const Verb viewList[] = {
    // Refused while the user drags, but for seeing it, by itself.
    { "view",            false, false, VerbView },
    { "resize",          true,  true,  VerbResize },
};
const Verbs viewVerbs = { viewList, sizeof(viewList) / sizeof(viewList[0]) };

}
}
