//-----------------------------------------------------------------------------
// Saving the whole session into a folder, and restoring it into a fresh
// instance of the program, so that it can be reloaded in place: the model, as
// a sketch file, and beside it a text file of what that doesn't carry, as
// key=value lines. Not the selection, what's pending, or the undo stack.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

static const char *SESSION_MODEL   = "session.slvs";
static const char *SESSION_SIDECAR = "session.txt";

typedef std::map<std::string, std::string> SessionValues;

// Lines of key=value; any other line, and any key that isn't wanted, is
// ignored, since the program that reads this may not be the one that wrote it.
static SessionValues ReadSessionValues(const Platform::Path &file) {
    SessionValues values;
    std::string data;
    if(!Platform::ReadFile(file, &data)) return values;

    size_t at = 0;
    while(at < data.size()) {
        size_t end = data.find('\n', at);
        if(end == std::string::npos) end = data.size();
        std::string line = data.substr(at, end - at);
        at = end + 1;

        if(!line.empty() && line.back() == '\r') line.pop_back();
        size_t eq = line.find('=');
        if(line.empty() || line[0] == '#' || eq == std::string::npos || eq == 0) continue;
        values[line.substr(0, eq)] = line.substr(eq + 1);
    }
    return values;
}

static bool SessionInt(const SessionValues &values, const char *key, long *v,
                       long min, long max) {
    auto it = values.find(key);
    if(it == values.end() || it->second.empty()) return false;
    char *end = NULL;
    long n = strtol(it->second.c_str(), &end, 10);
    if(*end != '\0' || n < min || n > max) return false;
    *v = n;
    return true;
}

static bool SessionHex(const SessionValues &values, const char *key, uint32_t *v) {
    auto it = values.find(key);
    if(it == values.end() || it->second.empty()) return false;
    char *end = NULL;
    unsigned long n = strtoul(it->second.c_str(), &end, 16);
    if(*end != '\0' || n > 0xffffffffUL) return false;
    *v = (uint32_t)n;
    return true;
}

// n numbers, separated by spaces, all of them finite.
static bool SessionDoubles(const SessionValues &values, const char *key, int n, double *v) {
    auto it = values.find(key);
    if(it == values.end()) return false;
    const char *s = it->second.c_str();
    for(int i = 0; i < n; i++) {
        char *end = NULL;
        v[i] = strtod(s, &end);
        if(end == s || !std::isfinite(v[i])) return false;
        s = end;
    }
    while(*s == ' ') s++;
    return *s == '\0';
}

static void AddSessionValue(std::string *out, const char *key, const std::string &value) {
    *out += key;
    *out += '=';
    *out += value;
    *out += '\n';
}

static void AddSessionDoubles(std::string *out, const char *key, const double *v, int n) {
    *out += key;
    *out += '=';
    for(int i = 0; i < n; i++) {
        if(i > 0) *out += ' ';
        AppendFixed(out, v[i], 20);
    }
    *out += '\n';
}

// The switches, on the graphics window and in the program, that are the
// user's choices for the session and are kept nowhere else until it ends.
struct SessionSwitch {
    const char *key;
    bool       *flag;
};

static std::vector<SessionSwitch> SessionSwitches() {
    GraphicsWindow &gw = SS.GW;
    return {
        { "gw.showWorkplanes",      &gw.showWorkplanes      },
        { "gw.showNormals",         &gw.showNormals         },
        { "gw.showPoints",          &gw.showPoints          },
        { "gw.showConstruction",    &gw.showConstruction    },
        { "gw.showTextWindow",      &gw.showTextWindow      },
        { "gw.showMotionWindow",    &gw.showMotionWindow    },
        { "gw.showShaded",          &gw.showShaded          },
        { "gw.showEdges",           &gw.showEdges           },
        { "gw.showOutlines",        &gw.showOutlines        },
        { "gw.showFaces",           &gw.showFaces           },
        { "gw.showFacesDrawing",    &gw.showFacesDrawing    },
        { "gw.showFacesNonDrawing", &gw.showFacesNonDrawing },
        { "gw.showMesh",            &gw.showMesh            },
        { "gw.showSnapGrid",        &gw.showSnapGrid        },
        { "gw.dimSolidModel",       &gw.dimSolidModel       },
        { "ss.usePerspectiveProj",  &SS.usePerspectiveProj  },
        { "ss.explode",             &SS.explode             },
        { "ss.showToolbar",         &SS.showToolbar         },
        { "ss.showIndependentGroups", &SS.showIndependentGroups },
        { "ss.snapToImage",         &SS.snapToImage         },
    };
}

// What's written relative to the model is only found again if the folder it's
// in is the one the sketch is read from, which it is; but not on another
// volume than what's linked, where there's no relative path.
static bool SessionPathsFit(const Platform::Path &model) {
    Platform::Path from = model.Expand(/*fromCurrentDirectory=*/true).Parent();
    auto fits = [&](const Platform::Path &path) {
        return path.IsEmpty() ||
               !path.Expand(/*fromCurrentDirectory=*/true).RelativeTo(from).IsEmpty();
    };
    for(Group &g : SK.group)      if(!fits(g.linkFile)) return false;
    for(Request &r : SK.request)  if(!fits(r.file))     return false;
    for(Entity &e : SK.entity)    if(!fits(e.file))     return false;
    return true;
}

bool SolveSpaceUI::SaveSession(const Platform::Path &dir) {
    Platform::Path base = dir.Expand(/*fromCurrentDirectory=*/true);
    if(base.IsEmpty() || !Platform::MakeDirectory(base)) return false;
    Platform::Path model = base.Join(SESSION_MODEL);

    // Written as for a file saved there, so what's linked and the images are
    // relative to it, and loaded from there they're made whole again by joining
    // them to its folder: the same files, wherever the sketch is really saved.
    // Not through SaveToFile, which writes to what it's given only; and
    // saveFile, the recent list, unsaved, and the autosave are not touched.
    if(!SessionPathsFit(model)) return false;
    std::string text;
    if(!SaveToText(model, /*autosave=*/false, &text)) return false;
    if(!Platform::WriteFile(model, text)) return false;

    std::string out;
    AddSessionValue(&out, "version", "1");
    AddSessionValue(&out, "saveFile", saveFile.raw);
    AddSessionValue(&out, "unsaved", unsaved ? "1" : "0");

    double v[3];
    v[0] = GW.offset.x; v[1] = GW.offset.y; v[2] = GW.offset.z;
    AddSessionDoubles(&out, "camera.offset", v, 3);
    v[0] = GW.projRight.x; v[1] = GW.projRight.y; v[2] = GW.projRight.z;
    AddSessionDoubles(&out, "camera.projRight", v, 3);
    v[0] = GW.projUp.x; v[1] = GW.projUp.y; v[2] = GW.projUp.z;
    AddSessionDoubles(&out, "camera.projUp", v, 3);
    AddSessionDoubles(&out, "camera.scale", &GW.scale, 1);

    AddSessionValue(&out, "activeGroup", ssprintf("%08x", GW.activeGroup.v));
    hEntity workplane = GW.ActiveWorkplane();
    AddSessionValue(&out, "inWorkplane", workplane != Entity::FREE_IN_3D ? "1" : "0");
    AddSessionValue(&out, "activeWorkplane", ssprintf("%08x", workplane.v));

    for(const SessionSwitch &s : SessionSwitches()) {
        AddSessionValue(&out, s.key, *s.flag ? "1" : "0");
    }
    AddSessionValue(&out, "gw.showConstraints", ssprintf("%d", (int)GW.showConstraints));
    AddSessionValue(&out, "gw.drawOccludedAs", ssprintf("%d", (int)GW.drawOccludedAs));
    AddSessionValue(&out, "ss.viewUnits", ssprintf("%d", (int)viewUnits));

    AddSessionValue(&out, "tw.screen", ssprintf("%d", (int)TW.shown.screen));
    AddSessionValue(&out, "tw.group", ssprintf("%08x", TW.shown.group.v));
    AddSessionValue(&out, "tw.style", ssprintf("%08x", TW.shown.style.v));
    AddSessionValue(&out, "tw.pose", ssprintf("%08x", TW.shown.pose));
    AddSessionValue(&out, "mw.tab", ssprintf("%d", MW.tab));

    return Platform::WriteFile(base.Join(SESSION_SIDECAR), out);
}

bool SolveSpaceUI::RestoreSession(const Platform::Path &dir) {
    Platform::Path base = dir.Expand(/*fromCurrentDirectory=*/true);
    if(base.IsEmpty()) return false;
    Platform::Path model = base.Join(SESSION_MODEL);
    SessionValues kv = ReadSessionValues(base.Join(SESSION_SIDECAR));

    // Through the usual loader, which finds the sketch's own folder as that of
    // the file it's reading, and so the linked files and images where they
    // were; and which asks for any that have since gone.
    if(!LoadFromFile(model, /*canCancel=*/false)) {
        saveFile.Clear();
        NewFile();
        AfterNewFile();
        return false;
    }

    auto it = kv.find("saveFile");
    saveFile = (it == kv.end()) ? Platform::Path::From("") : Platform::Path::From(it->second);
    // Resets the view, the switches and the windows' screens, as for any file.
    AfterNewFile();

    long n;
    // Put back last: activating the group and its workplane, below, marks the sketch changed.
    bool wasUnsaved = SessionInt(kv, "unsaved", &n, 0, 1) && n == 1;

    for(const SessionSwitch &s : SessionSwitches()) {
        if(SessionInt(kv, s.key, &n, 0, 1)) *s.flag = (n == 1);
    }

    // The active group, whose own workplane is already as it was saved with
    // the sketch; but said again, as it's what the sidecar was written with.
    uint32_t h;
    if(SessionHex(kv, "activeGroup", &h)) {
        Group *g = SK.group.FindByIdNoOops(hGroup{ h });
        if(g && g->h != Group::HGROUP_REFERENCES) {
            GW.activeGroup = g->h;
            g->Activate();
            // Which sets showFaces, as the group's kind has it.
            if(SessionInt(kv, "gw.showFaces", &n, 0, 1)) GW.showFaces = (n == 1);
            uint32_t w;
            if(SessionInt(kv, "inWorkplane", &n, 0, 1) && SessionHex(kv, "activeWorkplane", &w)) {
                hEntity he = { w };
                if(n == 1 && SK.entity.FindByIdNoOops(he)) {
                    g->activeWorkplane = he;
                } else {
                    g->activeWorkplane = Entity::FREE_IN_3D;
                }
            }
        }
    }

    if(SessionInt(kv, "gw.showConstraints", &n, 0, 2)) {
        GW.showConstraints = (GraphicsWindow::ShowConstraintMode)n;
    }
    if(SessionInt(kv, "gw.drawOccludedAs", &n, 0, 2)) {
        GW.drawOccludedAs = (GraphicsWindow::DrawOccludedAs)n;
    }
    if(SessionInt(kv, "ss.viewUnits", &n, 0, 1000)) viewUnits = (Unit)n;

    // After AfterNewFile, which zoomed to fit the sketch.
    double offset[3], right[3], up[3], scale;
    if(SessionDoubles(kv, "camera.offset", 3, offset) &&
       SessionDoubles(kv, "camera.projRight", 3, right) &&
       SessionDoubles(kv, "camera.projUp", 3, up) &&
       SessionDoubles(kv, "camera.scale", 1, &scale) && scale > 0) {
        Vector r = { right[0], right[1], right[2] }, u = { up[0], up[1], up[2] };
        if(r.Magnitude() > LENGTH_EPS && u.Magnitude() > LENGTH_EPS) {
            GW.offset    = { offset[0], offset[1], offset[2] };
            GW.projRight = r;
            GW.projUp    = u;
            GW.scale     = scale;
            GW.NormalizeProjectionVectors();
            GW.orig.projRight = GW.projRight;
            GW.orig.projUp    = GW.projUp;
        }
    }

    // As switching them on does: they aren't made while they're hidden.
    GW.EnsureValidActives();
    Group *active = SK.group.FindByIdNoOops(GW.activeGroup);
    if(active && (GW.showEdges || GW.showOutlines) && active->displayOutlines.l.IsEmpty()) {
        GenerateAll(Generate::UNTIL_ACTIVE);
    }

    // The screens of the property browser that need nothing more than a group,
    // a style or a pose to show.
    long screen;
    if(SessionInt(kv, "tw.screen", &screen, 0, 1000)) {
        typedef TextWindow::Screen Screen;
        uint32_t hg = 0, hs = 0, pose = 0;
        SessionHex(kv, "tw.group", &hg);
        SessionHex(kv, "tw.style", &hs);
        SessionHex(kv, "tw.pose", &pose);
        Group *g = SK.group.FindByIdNoOops(hGroup{ hg });
        bool restore = false;
        switch((Screen)screen) {
            case Screen::LIST_OF_GROUPS:
            case Screen::CONFIGURATION:
            case Screen::LIST_OF_STYLES:
            case Screen::EDIT_VIEW:
                restore = true;
                break;
            case Screen::GROUP_INFO:
            case Screen::GROUP_SOLVE_INFO:
                restore = (g != NULL);
                break;
            case Screen::STYLE_INFO:
                restore = SK.style.FindByIdNoOops(hStyle{ hs }) != NULL;
                break;
            case Screen::POSE_INFO: {
                Group *pg = SK.group.FindByIdNoOops(TextWindow::PoseLinkGroup(pose));
                restore = pg && TextWindow::PoseLinkIndex(pose) < pg->PoseCount();
                break;
            }
            default:
                break;
        }
        if(restore) {
            TW.shown.screen = (Screen)screen;
            TW.shown.group  = hGroup{ hg };
            TW.shown.style  = hStyle{ hs };
            TW.shown.pose   = pose;
        }
    }
    if(SessionInt(kv, "mw.tab", &n, MotionWindow::TAB_TIMING, MotionWindow::TAB_UNCERTAINTY)) {
        MW.tab = (int)n;
    }

    unsaved = wasUnsaved;
    UpdateWindowTitles();
    GW.Invalidate(/*clearPersistent=*/true);
    ScheduleShowTW();
    ScheduleShowMW();
    return true;
}

// Whether a reload now would cut short something of the user's, or of a tool's, that isn't in the
// session. What's only shown, and found again when asked, as a pose being played, a sweep of a
// design variable, the paths walked, or a dimension stepped, is let go of rather than waited for.
bool SolveSpaceUI::ReadyToReload() {
    if(Platform::dialogsUp > 0 || Platform::dialogsForTool.active) return false;

    // The mouse held down, or a drawing or a drag begun by it: a tool picked and not yet used
    // isn't, and is left to be picked again.
    if(GW.orig.mouseDown || GW.orig.middleOrRightDown || MW.scrubbing || TW.nudgeHeld.down) {
        return false;
    }
    if(GW.pending.operation != GraphicsWindow::Pending::NONE &&
       GW.pending.operation != GraphicsWindow::Pending::COMMAND) {
        return false;
    }

    // Something typed, and not yet entered.
    if(GW.window && GW.window->IsEditorVisible()) return false;
    if(TW.window && TW.window->IsEditorVisible()) return false;
    if(MW.window && MW.window->IsEditorVisible()) return false;

    // A tool's request being answered, or what it's begun and not ended.
    if(bridge.Answering() || bridge.batching || bridge.batchLeft) return false;

    if(autosaving) return false;
    return true;
}

} // namespace SolveSpace
