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

namespace SolveSpace {

namespace {

//-----------------------------------------------------------------------------
// JSON, as it's written
//-----------------------------------------------------------------------------

std::string Quote(const std::string &s) {
    std::string out = "\"";
    for(unsigned char ch : s) {
        switch(ch) {
            case '"':  out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n";  break;
            case '\r': out += "\\r";  break;
            case '\t': out += "\\t";  break;
            default:
                if(ch < 0x20) {
                    out += ssprintf("\\u%04x", ch);
                } else {
                    out += (char)ch;
                }
        }
    }
    return out + "\"";
}

// JSON has no number that isn't finite.
std::string Number(double v) {
    return std::isfinite(v) ? ssprintf("%.12g", v) : "null";
}

std::string Boolean(bool b) { return b ? "true" : "false"; }

std::string Point(Vector v) {
    return "[" + Number(v.x) + ", " + Number(v.y) + ", " + Number(v.z) + "]";
}

// An object, its members added in order, each already written as JSON.
class Object {
public:
    Object &Add(const char *key, const std::string &json) {
        if(text.size() > 1) text += ", ";
        text += Quote(key) + ": " + json;
        return *this;
    }
    std::string Done() const { return text + "}"; }
private:
    std::string text = "{";
};

std::string Array(const std::vector<std::string> &items) {
    std::string out = "[";
    for(size_t i = 0; i < items.size(); i++) {
        if(i > 0) out += ", ";
        out += items[i];
    }
    return out + "]";
}

void AppendUtf8(std::string *out, uint32_t c) {
    if(c < 0x80) {
        *out += (char)c;
    } else if(c < 0x800) {
        *out += (char)(0xC0 | (c >> 6));
        *out += (char)(0x80 | (c & 0x3F));
    } else if(c < 0x10000) {
        *out += (char)(0xE0 | (c >> 12));
        *out += (char)(0x80 | ((c >> 6) & 0x3F));
        *out += (char)(0x80 | (c & 0x3F));
    } else {
        *out += (char)(0xF0 | (c >> 18));
        *out += (char)(0x80 | ((c >> 12) & 0x3F));
        *out += (char)(0x80 | ((c >> 6) & 0x3F));
        *out += (char)(0x80 | (c & 0x3F));
    }
}

//-----------------------------------------------------------------------------
// Requests, as they're read
//-----------------------------------------------------------------------------

// Separated by spaces; in double quotes, with \" and \\ inside them for a
// quote and a backslash, with spaces of its own. False if a quote isn't closed.
bool Split(const std::string &line, std::vector<std::string> *args) {
    args->clear();
    size_t i = 0;
    while(i < line.size()) {
        while(i < line.size() && isspace((unsigned char)line[i])) i++;
        if(i >= line.size()) break;
        std::string arg;
        if(line[i] == '"') {
            i++;
            bool closed = false;
            while(i < line.size()) {
                char ch = line[i++];
                if(ch == '"') {
                    closed = true;
                    break;
                }
                // Any other backslash is itself, as in a path.
                if(ch == '\\' && i < line.size() && (line[i] == '"' || line[i] == '\\')) {
                    ch = line[i++];
                }
                arg += ch;
            }
            if(!closed) return false;
        } else {
            while(i < line.size() && !isspace((unsigned char)line[i])) arg += line[i++];
        }
        args->push_back(arg);
    }
    return true;
}

// The handles, by their kind and number in hex, as e:30004.
std::string Handle(char kind, uint32_t v) { return Quote(ssprintf("%c:%x", kind, v)); }
std::string Handle(hEntity h)     { return Handle('e', h.v); }
std::string Handle(hConstraint h) { return Handle('c', h.v); }
std::string Handle(hGroup h)      { return Handle('g', h.v); }
std::string Handle(hRequest h)    { return Handle('r', h.v); }
std::string Handle(hParam h)      { return Handle('p', h.v); }

bool ParseHandle(const std::string &s, char *kind, uint32_t *v) {
    if(s.size() < 3 || s[1] != ':') return false;
    *kind = s[0];
    if(strchr("ecgrp", *kind) == NULL) return false;
    char *end;
    unsigned long n = strtoul(s.c_str() + 2, &end, 16);
    if(*end != '\0' || n == 0 || n > 0xFFFFFFFFul) return false;
    *v = (uint32_t)n;
    return true;
}

//-----------------------------------------------------------------------------
// What things are called
//-----------------------------------------------------------------------------

struct Name {
    uint32_t    type;
    const char *name;
};

const char *NameOf(const Name *names, uint32_t type) {
    for(int i = 0; names[i].name; i++) {
        if(names[i].type == type) return names[i].name;
    }
    return "other";
}

const Name EntityNames[] = {
    { 2000, "point-in-3d" },          { 2001, "point-in-2d" },
    { 2010, "point-n-trans" },        { 2011, "point-n-rot-trans" },
    { 2012, "point-n-copy" },         { 2013, "point-n-rot-aa" },
    { 2014, "point-n-rot-axis-trans" },
    { 3000, "normal-in-3d" },         { 3001, "normal-in-2d" },
    { 3010, "normal-n-copy" },        { 3011, "normal-n-rot" },
    { 3012, "normal-n-rot-aa" },
    { 4000, "distance" },             { 4001, "distance-n-copy" },
    { 5000, "face-normal-pt" },       { 5001, "face-xprod" },
    { 5002, "face-n-rot-trans" },     { 5003, "face-n-trans" },
    { 5004, "face-n-rot-aa" },        { 5005, "face-rot-normal-pt" },
    { 5006, "face-n-rot-axis-trans" },
    { 10000, "workplane" },           { 11000, "line-segment" },
    { 12000, "cubic" },               { 12001, "cubic-periodic" },
    { 13000, "circle" },              { 14000, "arc-of-circle" },
    { 15000, "ttf-text" },            { 16000, "image" },
    { 0, NULL }
};

const Name RequestNames[] = {
    { 100, "workplane" },   { 101, "datum-point" },    { 200, "line-segment" },
    { 300, "cubic" },       { 301, "cubic-periodic" }, { 400, "circle" },
    { 500, "arc-of-circle" }, { 600, "ttf-text" },     { 700, "image" },
    { 0, NULL }
};

const Name GroupNames[] = {
    { 5000, "drawing-3d" }, { 5001, "drawing-workplane" }, { 5100, "extrude" },
    { 5101, "lathe" },      { 5102, "revolve" },           { 5103, "helix" },
    { 5200, "rotate" },     { 5201, "translate" },         { 5300, "linked" },
    { 0, NULL }
};

const Name ConstraintNames[] = {
    { 20, "points-coincident" },    { 30, "pt-pt-distance" },
    { 31, "pt-plane-distance" },    { 32, "pt-line-distance" },
    { 33, "pt-face-distance" },     { 34, "proj-pt-distance" },
    { 41, "pt-in-plane" },          { 42, "pt-on-line" },
    { 43, "pt-on-face" },           { 50, "equal-length-lines" },
    { 51, "length-ratio" },         { 52, "eq-len-pt-line-d" },
    { 53, "eq-pt-ln-distances" },   { 54, "equal-angle" },
    { 55, "equal-line-arc-len" },   { 56, "length-difference" },
    { 60, "symmetric" },            { 61, "symmetric-horiz" },
    { 62, "symmetric-vert" },       { 63, "symmetric-line" },
    { 70, "at-midpoint" },          { 80, "horizontal" },
    { 81, "vertical" },             { 90, "diameter" },
    { 100, "pt-on-circle" },        { 110, "same-orientation" },
    { 120, "angle" },               { 121, "parallel" },
    { 122, "perpendicular" },       { 123, "arc-line-tangent" },
    { 124, "cubic-line-tangent" },  { 125, "curve-curve-tangent" },
    { 130, "equal-radius" },        { 200, "where-dragged" },
    { 210, "arc-arc-len-ratio" },   { 211, "arc-line-len-ratio" },
    { 212, "arc-arc-difference" },  { 213, "arc-line-difference" },
    { 220, "pt-on-cubic" },         { 221, "cubic-line-tangent-at" },
    { 222, "cubic-line-normal" },   { 223, "cubic-circle-tangent" },
    { 224, "cubic-cubic-tangent" }, { 230, "clearance" },
    { 240, "rigid" },               { 250, "overlap-inside" },
    { 251, "overlap-overlaps" },    { 252, "overlap-apart" },
    { 253, "overlap-not-inside" },  { 1000, "comment" },
    { 0, NULL }
};

const char *SolveName(SolveResult how) {
    switch(how) {
        case SolveResult::OKAY:                     return "okay";
        case SolveResult::DIDNT_CONVERGE:           return "didnt-converge";
        case SolveResult::REDUNDANT_OKAY:           return "redundant-okay";
        case SolveResult::REDUNDANT_DIDNT_CONVERGE: return "redundant-didnt-converge";
        case SolveResult::TOO_MANY_UNKNOWNS:        return "too-many-unknowns";
    }
    return "other";
}

// A menu command's name, from its label: "Distance / Diameter" is
// distance-diameter.
std::string CommandName(const char *label) {
    std::string name;
    bool dash = false;
    for(const char *c = label; *c; c++) {
        unsigned char ch = (unsigned char)*c;
        if(ch == '&') continue;
        if(isalnum(ch)) {
            if(dash && !name.empty()) name += '-';
            dash = false;
            name += (char)tolower(ch);
        } else if(ch < 0x80) {
            dash = true;
        }
    }
    return name;
}

// Those that would wait for the user in a file dialog, or quit.
bool CommandRefused(Command id) {
    switch(id) {
        case Command::NEW:
        case Command::OPEN:
        case Command::OPEN_RECENT:
        case Command::SAVE:
        case Command::SAVE_AS:
        case Command::EXPORT_IMAGE:
        case Command::EXPORT_VIEW:
        case Command::EXPORT_SECTION:
        case Command::EXPORT_WIREFRAME:
        case Command::EXPORT_MESH:
        case Command::EXPORT_SURFACES:
        case Command::IMPORT:
        case Command::EXIT:
        case Command::GROUP_LINK:
        case Command::GROUP_RECENT:
        case Command::STOP_TRACING:
            return true;
        default:
            return false;
    }
}

//-----------------------------------------------------------------------------
// What things are, in short and in full
//-----------------------------------------------------------------------------

std::string Item(Entity *e) {
    return Object()
        .Add("h", Handle(e->h))
        .Add("kind", Quote("entity"))
        .Add("type", Quote(NameOf(EntityNames, (uint32_t)e->type)))
        .Add("desc", Quote(e->DescriptionString()))
        .Add("group", Handle(e->group))
        .Done();
}

std::string Item(Constraint *c) {
    return Object()
        .Add("h", Handle(c->h))
        .Add("kind", Quote("constraint"))
        .Add("type", Quote(NameOf(ConstraintNames, (uint32_t)c->type)))
        .Add("desc", Quote(c->DescriptionString()))
        .Add("group", Handle(c->group))
        .Done();
}

std::string Item(Request *r) {
    return Object()
        .Add("h", Handle(r->h))
        .Add("kind", Quote("request"))
        .Add("type", Quote(NameOf(RequestNames, (uint32_t)r->type)))
        .Add("desc", Quote(r->DescriptionString()))
        .Add("group", Handle(r->group))
        .Done();
}

std::string Item(const GraphicsWindow::Selection &s) {
    if(s.entity.v) {
        Entity *e = SK.entity.FindByIdNoOops(s.entity);
        if(e) return Item(e);
    }
    if(s.constraint.v) {
        Constraint *c = SK.constraint.FindByIdNoOops(s.constraint);
        if(c) return Item(c);
    }
    return "null";
}

std::string Workplane(hEntity wrkpl) {
    return (wrkpl == Entity::FREE_IN_3D) ? "null" : Handle(wrkpl);
}

std::string Describe(Entity *e) {
    Object o;
    o.Add("h", Handle(e->h))
     .Add("kind", Quote("entity"))
     .Add("type", Quote(NameOf(EntityNames, (uint32_t)e->type)))
     .Add("desc", Quote(e->DescriptionString()))
     .Add("group", Handle(e->group))
     .Add("workplane", Workplane(e->workplane))
     .Add("construction", Boolean(e->construction));
    if(e->h.isFromRequest()) o.Add("request", Handle(e->h.request()));
    if(e->IsPoint()) o.Add("pos", Point(e->PointGetNum()));
    std::vector<std::string> points;
    for(int i = 0; i < MAX_POINTS_IN_ENTITY; i++) {
        if(!e->point[i].v) continue;
        Entity *p = SK.entity.FindByIdNoOops(e->point[i]);
        if(!p) continue;
        points.push_back(Object()
            .Add("h", Handle(p->h))
            .Add("pos", Point(p->PointGetNum()))
            .Done());
    }
    if(!points.empty()) o.Add("points", Array(points));
    if(e->normal.v) o.Add("normal", Handle(e->normal));
    if(e->distance.v) o.Add("distance", Handle(e->distance));
    if(e->IsDistance()) o.Add("value", Number(e->DistanceGetNum()));
    if(e->IsCircle()) o.Add("radius", Number(e->CircleGetRadiusNum()));
    if(!e->str.empty()) o.Add("text", Quote(e->str));
    std::vector<std::string> params;
    for(int i = 0; i < 8; i++) {
        if(!e->param[i].v) continue;
        Param *p = SK.param.FindByIdNoOops(e->param[i]);
        params.push_back(Object()
            .Add("h", Handle(e->param[i]))
            .Add("value", p ? Number(p->val) : "null")
            .Done());
    }
    if(!params.empty()) o.Add("params", Array(params));
    return o.Done();
}

std::string Describe(Constraint *c) {
    Object o;
    o.Add("h", Handle(c->h))
     .Add("kind", Quote("constraint"))
     .Add("type", Quote(NameOf(ConstraintNames, (uint32_t)c->type)))
     .Add("desc", Quote(c->DescriptionString()))
     .Add("group", Handle(c->group))
     .Add("workplane", Workplane(c->workplane));
    const std::pair<const char *, hEntity> ends[] = {
        { "ptA", c->ptA }, { "ptB", c->ptB },
        { "entityA", c->entityA }, { "entityB", c->entityB },
        { "entityC", c->entityC }, { "entityD", c->entityD } };
    for(const auto &end : ends) {
        if(end.second.v) o.Add(end.first, Handle(end.second));
    }
    if(c->HasLabel() && c->type != Constraint::Type::COMMENT) {
        o.Add("value", Number(DimensionStream::ShownValue(*c)))
         .Add("units", Quote(c->ValueIsDistance() ? SS.UnitName() : "degrees"))
         .Add("valA", Number(c->valA));
    }
    o.Add("reference", Boolean(c->reference))
     .Add("alias", Quote(c->alias));
    if(!c->comment.empty()) o.Add("comment", Quote(c->comment));
    return o.Done();
}

std::string Describe(Group *g) {
    int order = 0;
    for(hGroup hg : SK.groupOrder) {
        if(hg == g->h) break;
        order++;
    }
    return Object()
        .Add("h", Handle(g->h))
        .Add("kind", Quote("group"))
        .Add("type", Quote(NameOf(GroupNames, (uint32_t)g->type)))
        .Add("name", Quote(g->name))
        .Add("desc", Quote(g->DescriptionString()))
        .Add("order", Number(order))
        .Add("active", Boolean(SS.GW.activeGroup == g->h))
        .Add("visible", Boolean(g->visible))
        .Add("suppress", Boolean(g->suppress))
        .Add("solve", Quote(SolveName(g->solved.how)))
        .Add("dof", Number(g->solved.dof))
        .Done();
}

std::string Describe(Request *r) {
    std::vector<std::string> entities;
    for(Entity &e : SK.entity) {
        if(e.h.isFromRequest() && e.h.request() == r->h) entities.push_back(Handle(e.h));
    }
    return Object()
        .Add("h", Handle(r->h))
        .Add("kind", Quote("request"))
        .Add("type", Quote(NameOf(RequestNames, (uint32_t)r->type)))
        .Add("desc", Quote(r->DescriptionString()))
        .Add("group", Handle(r->group))
        .Add("workplane", Workplane(r->workplane))
        .Add("construction", Boolean(r->construction))
        .Add("entities", Array(entities))
        .Done();
}

// The thing named, in full; or false, with why not.
bool Describe(const std::string &name, std::string *json, std::string *why) {
    char kind;
    uint32_t v;
    if(!ParseHandle(name, &kind, &v)) {
        *why = "'" + name + "' isn't a handle, like e:30004 or c:1f";
        return false;
    }
    switch(kind) {
        case 'e': {
            Entity *e = SK.entity.FindByIdNoOops(hEntity{ v });
            if(e) *json = Describe(e);
            break;
        }
        case 'c': {
            Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
            if(c) *json = Describe(c);
            break;
        }
        case 'g': {
            Group *g = SK.group.FindByIdNoOops(hGroup{ v });
            if(g) *json = Describe(g);
            break;
        }
        case 'r': {
            Request *r = SK.request.FindByIdNoOops(hRequest{ v });
            if(r) *json = Describe(r);
            break;
        }
        case 'p': {
            Param *p = SK.param.FindByIdNoOops(hParam{ v });
            if(p) {
                *json = Object()
                    .Add("h", Handle(p->h))
                    .Add("kind", Quote("param"))
                    .Add("value", Number(p->val))
                    .Done();
            }
            break;
        }
    }
    if(json->empty()) {
        *why = "there's no " + name;
        return false;
    }
    return true;
}

//-----------------------------------------------------------------------------
// What's drawn, and what's saved
//-----------------------------------------------------------------------------

// The view as it is, drawn by software, as an analysis's pictures are; or
// zoomed to fit it all, for the picture only.
bool Screenshot(const Platform::Path &path, int width, int height, bool fit) {
    Camera camera = SS.GW.GetCamera();
    if(width > 0 && height > 0) {
        camera.width  = width;
        camera.height = height;
    }
    camera.pixelRatio = 1;
    camera.gridFit    = true;
    double scale  = SS.GW.scale;
    Vector offset = SS.GW.offset;
    if(fit) {
        // On the window too, for what's drawn where it projects to, as
        // solvespace-cli thumbnail has it; and put back after.
        SS.GW.scale   = SS.GW.ZoomToFit(camera);
        camera.scale  = SS.GW.scale;
        camera.offset = SS.GW.offset;
    }

    CairoPixmapRenderer canvas;
    canvas.antialias = true;
    canvas.SetLighting(SS.GW.GetLighting());
    canvas.SetCamera(camera);
    canvas.Init();
    canvas.StartFrame();
    bool offscreen = SS.GW.drawingOffscreen;
    SS.GW.drawingOffscreen = true;
    SS.GW.Draw(&canvas);
    SS.GW.drawingOffscreen = offscreen;
    canvas.FlushFrame();
    canvas.FinishFrame();
    bool written = canvas.ReadFrame()->WritePng(path, /*flip=*/true);
    canvas.Clear();
    SS.GW.scale  = scale;
    SS.GW.offset = offset;
    return written;
}

int ProcessId() {
#if defined(WIN32)
    return _getpid();
#else
    return (int)getpid();
#endif
}

// Where each SolveSpace that's listening says so; made if it isn't there.
Platform::Path InfoDirectory() {
    Platform::Path dir;
#if defined(WIN32)
    const wchar_t *local = _wgetenv(L"LOCALAPPDATA");
    if(local) {
        dir = Platform::Path::From(Platform::Narrow(local)).Join("SolveSpace");
        Platform::MakeDirectory(dir);
        dir = dir.Join("bridge");
    }
#else
    if(const char *runtime = getenv("XDG_RUNTIME_DIR")) {
        dir = Platform::Path::From(runtime).Join("solvespace-bridge");
    } else if(const char *home = getenv("HOME")) {
        dir = Platform::Path::From(home).Join(".solvespace-bridge");
    }
#endif
    if(!dir.IsEmpty()) Platform::MakeDirectory(dir);
    return dir;
}

// Of the sketch as it would be saved, where any SolveSpace saves it to work
// it out, so that a link to another file is written the same way by each.
bool Fingerprint(std::string *hash) {
    Platform::Path dir = InfoDirectory();
    if(dir.IsEmpty()) return false;
    Platform::Path file = dir.Join(ssprintf("fingerprint-%d.slvs", ProcessId()));
    std::string data;
    bool saved = SS.SaveToFile(file, /*autosave=*/true) && Platform::ReadFile(file, &data);
    Platform::RemoveFile(file);
    if(!saved) return false;
    // Its numbers to within 1e-9, so that the same sketch, made by clicks in
    // views zoomed differently, is the same: a radius of 4 there is
    // 3.99999999999999778 here.
    std::string rounded;
    size_t at = 0;
    while(at < data.size()) {
        size_t end = data.find('\n', at);
        if(end == std::string::npos) end = data.size();
        std::string line = data.substr(at, end - at);
        at = end + 1;
        // Nor where a dimension's label is, which is placed by how far the
        // view's zoomed as it's made, and is only how it's shown.
        if(line.compare(0, 16, "Constraint.disp.") == 0) continue;
        size_t eq = line.find('=');
        if(eq != std::string::npos && line.find('.', eq) != std::string::npos) {
            const char *value = line.c_str() + eq + 1;
            char *parsed;
            double v = strtod(value, &parsed);
            if(parsed != value && *parsed == '\0' && std::isfinite(v)) {
                v = std::round(v * 1e9) / 1e9;
                line = line.substr(0, eq + 1) + ssprintf("%.12g", (v == 0) ? 0.0 : v);
            }
        }
        rounded += line + "\n";
    }
    // FNV-1a, 64 bits.
    uint64_t h = 14695981039346656037ull;
    for(unsigned char ch : rounded) {
        h ^= ch;
        h *= 1099511628211ull;
    }
    *hash = ssprintf("%016llx", (unsigned long long)h);
    return true;
}

// The dimension whose value is being typed into the box on the sketch, as one
// that's just been made is; or null.
std::string SketchEditing() {
    if(!SS.GW.window || !SS.GW.window->IsEditorVisible()) return "null";
    return Handle(SS.GW.constraintBeingEdited);
}

// The user's pressing a button, as when dragging something; or pressed it in
// one of the windows and hasn't let go.
bool Dragging() {
    return SS.GW.orig.mouseDown;
}

//-----------------------------------------------------------------------------
// The verbs
//-----------------------------------------------------------------------------

typedef std::vector<std::string> Args;

struct Verb {
    const char *name;
    // Changes the sketch, or what's selected; refused while it mustn't be.
    bool        changes;
    // Headless only.
    bool        headless;
    bool      (*fn)(const Args &args, std::string *result, std::string *why);
};

bool VerbPing(const Args &, std::string *result, std::string *) {
    *result = Quote("pong");
    return true;
}

bool VerbState(const Args &, std::string *result, std::string *) {
    Group *g = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    hEntity wrkpl = g ? SS.GW.ActiveWorkplane() : Entity::FREE_IN_3D;
    Object o;
    o.Add("file", SS.saveFile.IsEmpty() ? "null" : Quote(SS.saveFile.raw))
     .Add("unsaved", Boolean(SS.unsaved))
     .Add("headless", Boolean(SS.bridge.headless))
     .Add("activeGroup", g ? Handle(g->h) : "null")
     .Add("activeGroupName", g ? Quote(g->name) : "null")
     .Add("activeWorkplane", Workplane(wrkpl))
     .Add("pending", Number((int)SS.GW.pending.operation))
     .Add("dragging", Boolean(Dragging()))
     .Add("editing", SketchEditing())
     .Add("dialog", Boolean(Platform::dialogsUp > 0))
     .Add("batching", Boolean(SS.bridge.batching))
     .Add("groups", Number(SK.group.n))
     .Add("entities", Number(SK.entity.n))
     .Add("constraints", Number(SK.constraint.n))
     .Add("requests", Number(SK.request.n))
     .Add("selected", Number(SS.GW.selection.n))
     .Add("undo", Number(SS.undo.cnt))
     .Add("redo", Number(SS.redo.cnt))
     .Add("units", Quote(SS.UnitName()));
    if(g) {
        o.Add("solve", Quote(SolveName(g->solved.how)))
         .Add("dof", Number(g->solved.dof));
    }
    *result = o.Done();
    return true;
}

bool VerbSelection(const Args &, std::string *result, std::string *) {
    std::vector<std::string> items;
    for(const GraphicsWindow::Selection &s : SS.GW.selection) {
        std::string item = Item(s);
        if(item != "null") items.push_back(item);
    }
    *result = Object()
        .Add("selected", Array(items))
        .Add("hover", Item(SS.GW.hover))
        .Done();
    return true;
}

bool VerbDescribe(const Args &args, std::string *result, std::string *why) {
    if(args.empty()) {
        *why = "describe what? Give handles, like e:30004";
        return false;
    }
    std::vector<std::string> items;
    for(const std::string &arg : args) {
        std::string json;
        if(!Describe(arg, &json, why)) return false;
        items.push_back(json);
    }
    *result = Array(items);
    return true;
}

bool VerbGroups(const Args &, std::string *result, std::string *) {
    std::vector<std::string> items;
    for(hGroup hg : SK.groupOrder) {
        Group *g = SK.group.FindByIdNoOops(hg);
        if(g) items.push_back(Describe(g));
    }
    *result = Array(items);
    return true;
}

bool VerbList(const Args &args, std::string *result, std::string *why) {
    if(args.empty()) {
        *why = "list entities, constraints or requests";
        return false;
    }
    hGroup only = {};
    size_t most = 1000;
    for(size_t i = 1; i < args.size(); i++) {
        char kind;
        uint32_t v;
        if(args[i] == "limit" && i + 1 < args.size()) {
            most = (size_t)std::max(0, atoi(args[++i].c_str()));
        } else if(ParseHandle(args[i], &kind, &v) && kind == 'g') {
            only.v = v;
        } else {
            *why = "'" + args[i] + "' isn't a group, like g:2, or limit <n>";
            return false;
        }
    }
    std::vector<std::string> items;
    auto in = [&](hGroup hg) { return items.size() < most && (!only.v || hg == only); };
    if(args[0] == "entities") {
        for(Entity &e : SK.entity) {
            if(in(e.group)) items.push_back(Item(&e));
        }
    } else if(args[0] == "constraints") {
        for(Constraint &c : SK.constraint) {
            if(in(c.group)) items.push_back(Item(&c));
        }
    } else if(args[0] == "requests") {
        for(Request &r : SK.request) {
            if(in(r.group)) items.push_back(Item(&r));
        }
    } else {
        *why = "list entities, constraints or requests, not " + args[0];
        return false;
    }
    *result = Array(items);
    return true;
}

// The edit boxes that are open, in the windows and on the sketch, closed.
void CloseEditBoxes() {
    if(SS.TW.editControl.shown) SS.TW.HideEditControl();
    if(SS.MW.editControl.shown) SS.MW.HideEditControl();
    if(SS.GW.window && SS.GW.window->IsEditorVisible()) {
        SS.GW.window->HideEditor();
        SS.GW.Invalidate();
    }
}

// The Property Browser, or the motion window, by the name a tool gives it.
TextGridWindow *WindowNamed(const std::string &name) {
    if(name == "property") return &SS.TW;
    if(name == "motion")   return &SS.MW;
    return NULL;
}

// What's on a row, from a column to another, as it's read: its boxes and
// buttons as they'd be typed.
std::string TextOf(TextGridWindow *w, int r, int c0, int c1) {
    std::string text;
    for(int c = c0; c < c1; c++) {
        uint32_t ch = w->text[r][c];
        switch(ch) {
            case 0xE000: text += "[ ]"; break;
            case 0xE001: text += "[x]"; break;
            case 0xE002: text += "( )"; break;
            case 0xE003: text += "(o)"; break;
            default:     AppendUtf8(&text, (ch < ' ') ? ' ' : ch);
        }
    }
    return text;
}

std::string Trimmed(const std::string &s) {
    size_t a = s.find_first_not_of(' '), b = s.find_last_not_of(' ');
    return (a == std::string::npos) ? "" : s.substr(a, b - a + 1);
}

// A link, as it's shown: a run of the cells of a row that do the same.
struct Link {
    int         row, col, end, n;
    std::string text;
};

std::vector<Link> LinksOf(TextGridWindow *w) {
    std::vector<Link> links;
    std::map<std::string, int> seen;
    for(int r = 0; r < w->rows && r < TextGridWindow::MAX_ROWS; r++) {
        int c = 0;
        while(c < TextGridWindow::MAX_COLS) {
            const auto &m = w->meta[r][c];
            if(!m.link || !m.f) {
                c++;
                continue;
            }
            int end = c + 1;
            while(end < TextGridWindow::MAX_COLS && w->meta[r][end].link == m.link &&
                  w->meta[r][end].f == m.f && w->meta[r][end].data == m.data) {
                end++;
            }
            std::string text = Trimmed(TextOf(w, r, c, end));
            if(!text.empty()) links.push_back({ r, c, end, ++seen[text], text });
            c = end;
        }
    }
    return links;
}

std::string Window(const std::string &name) {
    TextGridWindow *w = WindowNamed(name);
    std::vector<std::string> rows;
    for(int r = 0; r < w->rows && r < TextGridWindow::MAX_ROWS; r++) {
        std::string row = TextOf(w, r, 0, TextGridWindow::MAX_COLS);
        while(!row.empty() && row.back() == ' ') row.pop_back();
        rows.push_back(Quote(row));
    }
    while(!rows.empty() && rows.back() == "\"\"") rows.pop_back();
    std::vector<std::string> links;
    for(const Link &l : LinksOf(w)) {
        links.push_back(Object()
            .Add("row", Number(l.row)).Add("col", Number(l.col))
            .Add("text", Quote(l.text)).Add("n", Number(l.n))
            .Done());
    }
    std::string edit = "null";
    if(w->editControl.shown) {
        edit = Object()
            .Add("row", Number(w->editControl.halfRow / 2))
            .Add("col", Number(w->editControl.col))
            .Add("value", Quote(w->editControl.value))
            .Done();
    }
    return Object()
        .Add("window", Quote(name))
        .Add("rows", Array(rows))
        .Add("links", Array(links))
        .Add("edit", edit)
        .Done();
}

bool WindowArg(const Args &args, size_t i, std::string *name, std::string *why) {
    *name = (i < args.size()) ? args[i] : "property";
    if(WindowNamed(*name)) return true;
    *why = "the window is property or motion, not '" + *name + "'";
    return false;
}

// Shown again, as after the user's click in it.
void ShowAgain(TextGridWindow *w) {
    if(w == &SS.TW) {
        SS.TW.Show();
    } else {
        SS.MW.Show();
    }
    SS.GW.Invalidate();
    SS.Refresh();
}

bool VerbTextWindow(const Args &args, std::string *result, std::string *why) {
    std::string name;
    if(!WindowArg(args, 0, &name, why)) return false;
    *result = Window(name);
    return true;
}

bool VerbClick(const Args &args, std::string *result, std::string *why) {
    std::string name;
    if(args.size() < 2 || !WindowArg(args, 0, &name, why)) {
        if(why->empty()) *why = "click <window> <text> [<n>], or click <window> @<row>:<col>";
        return false;
    }
    TextGridWindow *w = WindowNamed(name);
    std::vector<Link> links = LinksOf(w);
    const Link *found = NULL;
    int row, col;
    if(sscanf(args[1].c_str(), "@%d:%d", &row, &col) == 2) {
        for(const Link &l : links) {
            if(l.row == row && col >= l.col && col < l.end) found = &l;
        }
        if(!found) {
            *why = ssprintf("there's no link at row %d, column %d", row, col);
            return false;
        }
    } else {
        int n = (args.size() > 2) ? atoi(args[2].c_str()) : 1;
        int count = 0;
        for(const Link &l : links) {
            if(l.text != args[1]) continue;
            count++;
            if(l.n == n) found = &l;
        }
        if(!found) {
            *why = (count == 0)
                ? "there's no link '" + args[1] + "' in the " + name + " window; see textwindow"
                : ssprintf("there are %d links '%s', not %d", count, args[1].c_str(), n);
            return false;
        }
    }
    Link clicked = *found;
    // Any edit box open closed first, as Esc would, rather than by this
    // click, as a click would; and the mouse over the link, where an edit
    // box it opens is put.
    CloseEditBoxes();
    w->hoveredRow = clicked.row;
    w->hoveredCol = clicked.col;
    const auto &m = w->meta[clicked.row][clicked.col];
    TextGridWindow::LinkFunction *f = m.f;
    int link = m.link;
    uint32_t data = m.data;
    f(link, data);
    ShowAgain(w);
    *result = Object()
        .Add("clicked", Object()
            .Add("text", Quote(clicked.text)).Add("n", Number(clicked.n))
            .Add("row", Number(clicked.row)).Add("col", Number(clicked.col))
            .Done())
        .Add("textwindow", Window(name))
        .Done();
    return true;
}

bool VerbType(const Args &args, std::string *result, std::string *why) {
    // The box on the sketch, for a dimension's value.
    if(args.size() == 2 && args[0] == "sketch") {
        if(SketchEditing() == "null") {
            *why = "there's no edit box open on the sketch; one opens for a dimension "
                   "that's just been made, or that's double-clicked";
            return false;
        }
        hConstraint hc = SS.GW.constraintBeingEdited;
        SS.GW.EditControlDone(args[1]);
        SS.Refresh();
        std::string json;
        if(Constraint *c = SK.constraint.FindByIdNoOops(hc)) json = Describe(c);
        *result = Object()
            .Add("editing", SketchEditing())
            .Add("constraint", json.empty() ? "null" : json)
            .Done();
        return true;
    }
    std::string name;
    if(args.size() != 2 || !WindowArg(args, 0, &name, why)) {
        if(why->empty()) *why = "type <window> <text>";
        return false;
    }
    TextGridWindow *w = WindowNamed(name);
    if(!w->editControl.shown) {
        *why = "there's no edit box open in the " + name + " window; click a link that opens one";
        return false;
    }
    // As when Enter is pressed in it.
    if(w == &SS.TW) {
        SS.TW.EditControlDone(args[1]);
    } else {
        SS.MW.EditControlDone(args[1]);
    }
    ShowAgain(w);
    *result = Window(name);
    return true;
}

bool VerbHome(const Args &, std::string *result, std::string *) {
    SS.GW.ClearSuper();
    SS.TW.HideEditControl();
    SS.MW.HideEditControl();
    SS.TW.ClearSuper();
    SS.MW.tab = MotionWindow::TAB_TIMING;
    SS.ScheduleShowTW();
    SS.MW.Show();
    SS.GW.Invalidate();
    SS.Refresh();
    *result = Window("property");
    return true;
}

// What's answered to the dialogs of the request after this one.
std::string answerNext;

bool VerbAnswerNext(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1 ||
       (args[0] != "yes" && args[0] != "no" && args[0] != "ok" && args[0] != "cancel")) {
        *why = "answer-next yes, no, ok or cancel";
        return false;
    }
    answerNext = args[0];
    *result = Quote(args[0]);
    return true;
}
bool VerbCommands(const Args &, std::string *result, std::string *) {
    std::vector<std::string> items;
    GraphicsWindow::ForEachCommand([&](const char *menu, const char *label, Command id) {
        if(CommandRefused(id)) return;
        items.push_back(Object()
            .Add("name", Quote(CommandName(label)))
            .Add("label", Quote(label))
            .Add("menu", Quote(CommandName(menu)))
            .Done());
    });
    *result = Array(items);
    return true;
}

Platform::Path AbsolutePath(const std::string &path) {
    return Platform::Path::From(path).Expand(/*fromCurrentDirectory=*/true);
}

// As it's usually written, without the \\?\ that Windows takes long paths with.
std::string Plain(const Platform::Path &path) {
    const std::string prefix = "\\\\?\\";
    if(path.raw.compare(0, prefix.size(), prefix) == 0) return path.raw.substr(prefix.size());
    return path.raw;
}

bool VerbScreenshot(const Args &args, std::string *result, std::string *why) {
    if(args.empty()) {
        *why = "screenshot to where? Give a path to a .png";
        return false;
    }
    int width = 0, height = 0;
    bool fit = false;
    for(size_t i = 1; i < args.size(); i++) {
        if(args[i] == "fit") {
            fit = true;
        } else if(sscanf(args[i].c_str(), "%dx%d", &width, &height) != 2 ||
                  width < 16 || height < 16 || width > 8192 || height > 8192) {
            *why = "screenshot <path> [<width>x<height>] [fit], the size as 800x600";
            return false;
        }
    }
    Platform::Path path = AbsolutePath(args[0]);
    if(!Screenshot(path, width, height, fit)) {
        *why = "couldn't write " + path.raw;
        return false;
    }
    *result = Object().Add("path", Quote(Plain(path))).Done();
    return true;
}

bool VerbFingerprint(const Args &, std::string *result, std::string *why) {
    std::string hash;
    if(!Fingerprint(&hash)) {
        *why = "couldn't save the sketch to work it out";
        return false;
    }
    *result = Object().Add("hash", Quote(hash)).Done();
    return true;
}

// The handles to select: of entities and constraints that are there.
bool Selectable(const Args &args, std::vector<GraphicsWindow::Selection> *list,
                std::string *why) {
    for(const std::string &arg : args) {
        char kind;
        uint32_t v;
        GraphicsWindow::Selection s = {};
        if(ParseHandle(arg, &kind, &v) && kind == 'e') {
            s.entity.v = v;
            if(!SK.entity.FindByIdNoOops(s.entity)) {
                *why = "there's no " + arg;
                return false;
            }
        } else if(ParseHandle(arg, &kind, &v) && kind == 'c') {
            s.constraint.v = v;
            if(!SK.constraint.FindByIdNoOops(s.constraint)) {
                *why = "there's no " + arg;
                return false;
            }
        } else {
            *why = "only entities and constraints can be selected, not '" + arg + "'";
            return false;
        }
        list->push_back(s);
    }
    return true;
}

void SelectionChanged() {
    SS.GW.Invalidate();
    SS.ScheduleShowTW();
}

bool Select(const Args &args, std::string *result, std::string *why, bool only, bool add) {
    std::vector<GraphicsWindow::Selection> list;
    if(!Selectable(args, &list, why)) return false;
    if(only) SS.GW.ClearSelection();
    for(GraphicsWindow::Selection &s : list) {
        if(add) {
            if(!SS.GW.IsSelected(&s)) SS.GW.MakeSelected(&s);
        } else {
            SS.GW.MakeUnselected(&s, /*coincidentPointTrick=*/false);
        }
    }
    SelectionChanged();
    return VerbSelection({}, result, why);
}

bool VerbSelect(const Args &args, std::string *result, std::string *why) {
    return Select(args, result, why, /*only=*/true, /*add=*/true);
}
bool VerbSelectAdd(const Args &args, std::string *result, std::string *why) {
    return Select(args, result, why, /*only=*/false, /*add=*/true);
}
bool VerbUnselect(const Args &args, std::string *result, std::string *why) {
    return Select(args, result, why, /*only=*/false, /*add=*/false);
}
bool VerbClearSelection(const Args &, std::string *result, std::string *why) {
    return Select({}, result, why, /*only=*/true, /*add=*/true);
}

bool VerbCommand(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) {
        *why = "command <name>; see commands for the names";
        return false;
    }
    Command found = Command::NONE;
    bool refused = false;
    GraphicsWindow::ForEachCommand([&](const char *, const char *label, Command id) {
        if(found != Command::NONE || CommandName(label) != args[0]) return;
        found = id;
        refused = CommandRefused(id);
    });
    if(found == Command::NONE) {
        *why = "there's no command " + args[0] + "; see commands for the names";
        return false;
    }
    if(refused) {
        *why = args[0] + " would wait for the user, in a dialog, so it's left to them";
        return false;
    }
    SS.GW.ActivateCommand(found);
    SS.Refresh();
    // And if it's made a dimension, its value's box may be open, on the
    // sketch, as it would be for the user.
    *result = Object()
        .Add("command", Quote(args[0]))
        .Add("pending", Number((int)SS.GW.pending.operation))
        .Add("editing", SketchEditing())
        .Done();
    return true;
}

bool VerbSet(const Args &args, std::string *result, std::string *why) {
    char kind;
    uint32_t v;
    if(args.size() != 2 || !ParseHandle(args[0], &kind, &v) || kind != 'c') {
        *why = "set <c:handle> <value>";
        return false;
    }
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) {
        *why = "there's no " + args[0];
        return false;
    }
    // As the user types it, into the dimension's box.
    if(c->type == Constraint::Type::COMMENT) {
        SS.UndoRemember();
        c->comment = args[1];
    } else if(!c->HasLabel()) {
        *why = args[0] + " has no value to set";
        return false;
    } else {
        hConstraint hc = c->h;
        if(!c->ApplyEditedValue(args[1])) {
            *why = "the value wasn't taken";
            return false;
        }
        SS.PushProdsAfterEdit(hc);
    }
    SS.Refresh();
    std::string json;
    Describe(args[0], &json, why);
    *result = json;
    return true;
}

bool VerbMove(const Args &args, std::string *result, std::string *why) {
    char kind;
    uint32_t v;
    Vector to;
    if(args.size() != 4 || !ParseHandle(args[0], &kind, &v) || kind != 'e' ||
       sscanf(args[1].c_str(), "%lf", &to.x) != 1 || sscanf(args[2].c_str(), "%lf", &to.y) != 1 ||
       sscanf(args[3].c_str(), "%lf", &to.z) != 1) {
        *why = "move <e:point> <x> <y> <z>, in mm";
        return false;
    }
    hEntity he = { v };
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(!e || !e->IsPoint()) {
        *why = args[0] + " isn't a point";
        return false;
    }
    SS.UndoRemember();
    // A little at a time, as by the mouse, and then where it's let go.
    Vector from = e->PointGetNum();
    SS.GW.pending.point = he;
    for(int i = 1; i <= 30; i++) {
        double t = std::min(1.0, i / 20.0);
        SK.GetEntity(he)->PointForceTo(from.Plus(to.Minus(from).ScaledBy(t)));
        SS.MarkGroupDirtyByEntity(he);
        SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    }
    SS.GW.pending.point = {};
    SS.MarkGroupDirtyByEntity(he);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    SS.ScheduleShowTW();
    SS.Refresh();
    Vector at = SK.GetEntity(he)->PointGetNum();
    *result = Object()
        .Add("h", Handle(he))
        .Add("pos", Point(at))
        .Add("off", Number(at.Minus(to).Magnitude()))
        .Done();
    return true;
}

bool VerbActivate(const Args &args, std::string *result, std::string *why) {
    char kind;
    uint32_t v;
    if(args.size() != 1 || !ParseHandle(args[0], &kind, &v) || kind != 'g') {
        *why = "activate <g:handle>";
        return false;
    }
    Group *g = SK.group.FindByIdNoOops(hGroup{ v });
    if(!g) {
        *why = "there's no " + args[0];
        return false;
    }
    // As the Property Browser does.
    SS.GW.activeGroup = g->h;
    g->Activate();
    SS.GW.ClearSuper();
    SS.Refresh();
    *result = Describe(SK.GetGroup(hGroup{ v }));
    return true;
}

bool VerbUndo(const Args &, std::string *result, std::string *why) {
    if(SS.bridge.batching) {
        *why = "not between batch-begin and batch-end";
        return false;
    }
    SS.UndoUndo();
    SS.Refresh();
    return VerbState({}, result, why);
}

bool VerbRedo(const Args &, std::string *result, std::string *why) {
    if(SS.bridge.batching) {
        *why = "not between batch-begin and batch-end";
        return false;
    }
    SS.UndoRedo();
    SS.Refresh();
    return VerbState({}, result, why);
}

bool VerbBatchBegin(const Args &, std::string *result, std::string *why) {
    if(SS.bridge.batching) {
        *why = "a batch has begun already";
        return false;
    }
    SS.UndoRemember();
    SS.bridge.batching  = true;
    SS.bridge.batchUndo = SS.undo.cnt;
    *result = Quote("batching");
    return true;
}

bool VerbBatchEnd(const Args &, std::string *result, std::string *) {
    SS.bridge.EndBatch();
    *result = Quote("done");
    return true;
}

bool VerbSnapshot(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) {
        *why = "snapshot <path>";
        return false;
    }
    Platform::Path path = AbsolutePath(args[0]);
    // As an autosave is: what's open, and whether it's saved, are left be.
    if(!SS.SaveToFile(path, /*autosave=*/true)) {
        *why = "couldn't save to " + path.raw;
        return false;
    }
    std::string hash;
    if(!Fingerprint(&hash)) {
        *why = "couldn't save the sketch to work out its fingerprint";
        return false;
    }
    *result = Object().Add("path", Quote(Plain(path))).Add("hash", Quote(hash)).Done();
    return true;
}

bool VerbSave(const Args &, std::string *result, std::string *why) {
    if(SS.saveFile.IsEmpty() || !SS.SaveToFile(SS.saveFile)) {
        *why = "couldn't save";
        return false;
    }
    SS.unsaved = false;
    *result = Object().Add("path", Quote(SS.saveFile.raw)).Done();
    return true;
}

bool VerbQuit(const Args &, std::string *result, std::string *) {
    SS.bridge.quit = true;
    *result = Quote("bye");
    return true;
}

//-----------------------------------------------------------------------------
// The mouse and the keys, over the sketch
//-----------------------------------------------------------------------------

bool ParsePoint(const Args &args, size_t i, Vector *p) {
    return i + 2 < args.size() &&
           sscanf(args[i].c_str(), "%lf", &p->x) == 1 &&
           sscanf(args[i + 1].c_str(), "%lf", &p->y) == 1 &&
           sscanf(args[i + 2].c_str(), "%lf", &p->z) == 1;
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
    // Any edit box open closed first, as Esc would, rather than by the
    // press, which would do only that.
    CloseEditBoxes();
    // Where it goes, all of which must be where the user could put it: if
    // it isn't, then for as long as this takes, the view's panned so that it
    // is, about the middle of the window. What's picked is as it would be,
    // since a pan moves nothing nearer or further on the screen.
    std::vector<Vector> path = { a };
    for(int i = 1; drag && i <= steps; i++) path.push_back(a.Plus(b.Minus(a).ScaledBy((double)i / steps)));
    auto reachable = [&]() {
        for(const Vector &p : path) {
            if(!Reachable(p)) return false;
        }
        return true;
    };
    // Where the mouse was, as the window remembers it, kept where it was in
    // the sketch as the view's changed, and changed back: a point being drawn
    // moves as far as the mouse does, on the screen, from there.
    struct View {
        Vector offset = SS.GW.offset;
        double scale  = SS.GW.scale;
        void Set(Vector o, double s) {
            Vector mouse = SS.GW.UnProjectPoint(SS.GW.orig.mouse),
                   down  = SS.GW.UnProjectPoint(SS.GW.orig.mouseOnButtonDown);
            SS.GW.offset = o;
            SS.GW.scale  = s;
            SS.GW.orig.mouse             = SS.GW.ProjectPoint(mouse);
            SS.GW.orig.mouseOnButtonDown = SS.GW.ProjectPoint(down);
        }
        ~View() {
            if(SS.GW.offset.Equals(offset) && SS.GW.scale == scale) return;
            Set(offset, scale);
            SS.GW.Invalidate();
        }
    } view;
    if(!reachable()) {
        Vector middle = drag ? a.Plus(b).ScaledBy(0.5) : a;
        view.Set(middle.ScaledBy(-1), SS.GW.scale);
        // And a drag longer than the window shows, zoomed out till it's
        // shown, which picks what's nearest the point, as far as a few
        // pixels go, from further around it.
        for(int i = 0; i < 12 && !reachable(); i++) {
            view.Set(SS.GW.offset, SS.GW.scale / 2);
        }
        if(!reachable()) {
            *why = "the drag can't be shown in the window, however far it's zoomed out";
            return false;
        }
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
    SS.GW.KeyboardEvent(event);
    SS.Refresh();
    *result = MouseResult(NULL);
    return true;
}

const Verb Verbs[] = {
    { "ping",            false, false, VerbPing },
    { "state",           false, false, VerbState },
    { "selection",       false, false, VerbSelection },
    { "describe",        false, false, VerbDescribe },
    { "groups",          false, false, VerbGroups },
    { "list",            false, false, VerbList },
    { "textwindow",      false, false, VerbTextWindow },
    { "commands",        false, false, VerbCommands },
    { "screenshot",      false, false, VerbScreenshot },
    { "fingerprint",     false, false, VerbFingerprint },
    { "snapshot",        false, false, VerbSnapshot },
    { "select",          true,  false, VerbSelect },
    { "select-add",      true,  false, VerbSelectAdd },
    { "unselect",        true,  false, VerbUnselect },
    { "clear-selection", true,  false, VerbClearSelection },
    { "command",         true,  false, VerbCommand },
    { "set",             true,  false, VerbSet },
    { "move",            true,  false, VerbMove },
    { "activate",        true,  false, VerbActivate },
    { "undo",            true,  false, VerbUndo },
    { "redo",            true,  false, VerbRedo },
    { "batch-begin",     true,  false, VerbBatchBegin },
    { "batch-end",       false, false, VerbBatchEnd },
    { "click",           true,  false, VerbClick },
    { "type",            true,  false, VerbType },
    { "home",            true,  false, VerbHome },
    { "answer-next",     false, false, VerbAnswerNext },
    { "mouse",           true,  false, VerbMouse },
    { "key",             true,  false, VerbKey },
    { "save",            true,  true,  VerbSave },
    { "quit",            false, true,  VerbQuit },
};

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
    std::string nextAnswer = answerNext;
    answerNext = "";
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
        for(const Verb &v : Verbs) {
            if(verb == v.name) found = &v;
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
            Platform::dialogsForTool.answer = nextAnswer;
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
