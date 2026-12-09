//-----------------------------------------------------------------------------
// The bridge: what things are, and how they are written. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"
#if defined(WIN32)
#   include <process.h>
#else
#   include <unistd.h>
#endif

namespace SolveSpace {
namespace ForTool {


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


std::string Point(Vector v) {
    return "[" + Number(v.x) + ", " + Number(v.y) + ", " + Number(v.z) + "]";
}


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

// Those left to the user: quitting, and putting away what's open.
bool CommandRefused(Command id) {
    switch(id) {
        // What would put away what the user has open, whatever's asked: left
        // to them, but in a SolveSpace with no window.
        case Command::NEW:
        case Command::OPEN:
        case Command::OPEN_RECENT:
            return !SS.bridge.headless;
        case Command::EXIT:
            return true;
        // Those that ask for a file are given one, if answer-next has said
        // which; and otherwise cancelled.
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


}
}
