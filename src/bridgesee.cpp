//-----------------------------------------------------------------------------
// The bridge: seeing what is open. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"
#include "actions.h"

namespace SolveSpace {
namespace ForTool {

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
     .Add("sweeping", Boolean(SS.designSweep.running))
     .Add("walkingPaths", SS.groupPaths.walking.v ? Handle(SS.groupPaths.walking)
                                                  : std::string("null"))
     .Add("groups", Number(SK.group.n))
     .Add("entities", Number(SK.entity.n))
     .Add("constraints", Number(SK.constraint.n))
     .Add("requests", Number(SK.request.n))
     .Add("selected", Number(SS.GW.selection.n))
     .Add("undo", Number(SS.undo.cnt))
     .Add("redo", Number(SS.redo.cnt))
     .Add("steps", Number((double)SS.undoSteps))
     .Add("units", Quote(SS.UnitName()));
    if(g) {
        o.Add("solve", Quote(SolveName(g->solved.how)))
         .Add("dof", Number(g->solved.dof));
    }
    // All that's set, not only what the strip has room for.
    std::vector<std::string> status;
    for(const SolveSpaceUI::StatusLine &line : SS.status) {
        status.push_back(Object().Add("key", Quote(line.key)).Add("text", Quote(line.text)).Done());
    }
    o.Add("status", Array(status));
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
        .Add("ghost", GhostHovered())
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
    size_t most = 1000, skip = 0;
    for(size_t i = 1; i < args.size(); i++) {
        char kind;
        uint32_t v;
        if(args[i] == "limit" && i + 1 < args.size()) {
            most = (size_t)std::max(0, atoi(args[++i].c_str()));
        } else if(args[i] == "offset" && i + 1 < args.size()) {
            skip = (size_t)std::max(0, atoi(args[++i].c_str()));
        } else if(ParseHandle(args[i], &kind, &v) && kind == 'g') {
            only.v = v;
        } else {
            *why = "'" + args[i] + "' isn't a group, like g:2, limit <n> or offset <n>";
            return false;
        }
    }
    std::vector<std::string> items;
    // Of the group, if one's given, from the offset on; and no further than
    // the limit.
    size_t seen = 0;
    auto in = [&](hGroup hg) { return (!only.v || hg == only) && seen++ >= skip; };
    if(args[0] == "entities") {
        for(Entity &e : SK.entity) {
            if(items.size() >= most) break;
            if(in(e.group)) items.push_back(Item(&e));
        }
    } else if(args[0] == "constraints") {
        for(Constraint &c : SK.constraint) {
            if(items.size() >= most) break;
            if(in(c.group)) items.push_back(Item(&c));
        }
    } else if(args[0] == "requests") {
        for(Request &r : SK.request) {
            if(items.size() >= most) break;
            if(in(r.group)) items.push_back(Item(&r));
        }
    } else {
        *why = "list entities, constraints or requests, not " + args[0];
        return false;
    }
    *result = Array(items);
    return true;
}

// How many of the list are of the group; or all of them, if none's given.
template<class T, class H> int CountOf(IdList<T, H> *list, hGroup only) {
    if(!only.v) return list->n;
    int n = 0;
    for(const T &t : *list) n += (t.group == only);
    return n;
}

bool VerbCount(const Args &args, std::string *result, std::string *why) {
    hGroup only = {};
    char kind;
    uint32_t v;
    if(args.size() == 2 && ParseHandle(args[1], &kind, &v) && kind == 'g') {
        only.v = v;
    } else if(args.size() != 1) {
        *why = "count entities, constraints or requests [g:<h>]";
        return false;
    }
    int n = 0;
    if(args[0] == "entities") {
        n = CountOf(&SK.entity, only);
    } else if(args[0] == "constraints") {
        n = CountOf(&SK.constraint, only);
    } else if(args[0] == "requests") {
        n = CountOf(&SK.request, only);
    } else {
        *why = "count entities, constraints or requests, not " + args[0];
        return false;
    }
    *result = Object().Add("n", Number(n)).Done();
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

// Whether two paths are of the same file, in full, as Windows has them in any
// case; never that of none.
static bool SameFile(const Platform::Path &a, const Platform::Path &b) {
    if(a.IsEmpty() || b.IsEmpty()) return false;
    auto full = [](Platform::Path path) {
#if defined(WIN32)
        std::replace(path.raw.begin(), path.raw.end(), '/', '\\');
#endif
        return Platform::Path::From(Plain(path.Expand(/*fromCurrentDirectory=*/true)));
    };
    return full(a).Equals(full(b));
}

// What a linked sketch links and shows, in full, from its file: and what
// those link, and so on, each once.
static void LinkedBy(const Platform::Path &file, std::vector<Platform::Path> *files,
                     std::vector<std::string> *read) {
    std::string at = file.Expand(/*fromCurrentDirectory=*/true).raw;
    if(file.HasExtension("stl") || file.HasExtension("emn") || read->size() >= 256 ||
       std::find(read->begin(), read->end(), at) != read->end()) {
        return;
    }
    read->push_back(at);
    std::string data;
    if(!Platform::ReadFile(file, &data)) return;
    const char *const keys[] = { "Group.impFileRel=", "Request.file=", "Entity.file=" };
    size_t line = 0;
    while(line < data.size()) {
        size_t end = data.find('\n', line);
        if(end == std::string::npos) end = data.size();
        std::string text = data.substr(line, end - line);
        line = end + 1;
        if(!text.empty() && text.back() == '\r') text.pop_back();
        for(int k = 0; k < 3; k++) {
            size_t n = strlen(keys[k]);
            if(text.compare(0, n, keys[k]) != 0) continue;
            Platform::Path path = Platform::Path::FromPortable(text.substr(n));
            if(path.IsEmpty()) continue;
            Platform::Path linked = file.Parent().Join(path).Expand();
            files->push_back(linked);
            if(k == 0) LinkedBy(linked, files, read);
        }
    }
}

// The sketch's own file, and what it links or shows, and what those link or
// show.
static std::vector<Platform::Path> FilesOfTheSketch() {
    std::vector<Platform::Path> files = { SS.saveFile };
    for(Group &g : SK.group) {
        files.push_back(g.linkFile);
        for(Entity &e : g.impEntity) {
            if(!e.file.IsEmpty()) files.push_back(e.file);
        }
    }
    for(Request &r : SK.request) {
        if(!r.file.IsEmpty()) files.push_back(r.file);
    }
    for(Entity &e : SK.entity) {
        if(!e.file.IsEmpty()) files.push_back(e.file);
    }
    std::vector<std::string> read;
    for(Group &g : SK.group) {
        if(!g.linkFile.IsEmpty()) LinkedBy(g.linkFile, &files, &read);
    }
    files.erase(std::remove_if(files.begin(), files.end(),
                               [](const Platform::Path &p) { return p.IsEmpty(); }),
                files.end());
    return files;
}

std::vector<Platform::Path> protectedFiles;

// What the sketch links or shows, as it was loaded, protected for as long as
// it's served: a link dropped since doesn't make the user's part writable.
void ProtectWhatItLinks() {
    for(const Platform::Path &file : FilesOfTheSketch()) {
        if(!SameFile(file, SS.saveFile)) protectedFiles.push_back(file);
    }
}

bool MayWrite(const Platform::Path &path, bool overwrite, std::string *why, bool saveAs) {
    std::string plain = Plain(path);
#if defined(WIN32)
    // Not a stream of a file, as arm.slvs::$DATA is its own; nor a name that
    // ends in a dot or a space, which Windows mostly takes for one without.
    if(plain.find(':', 2) != std::string::npos || plain.compare(0, 4, "\\\\.\\") == 0) {
        *why = "won't write " + plain + ": a ':' past the drive names a stream of a file, "
               "or a device, not a file";
        return false;
    }
    size_t start = 0;
    while(start <= plain.size()) {
        size_t end = plain.find('\\', start);
        if(end == std::string::npos) end = plain.size();
        std::string part = plain.substr(start, end - start);
        if(!part.empty() && part != "." && part != ".." &&
           (part.back() == '.' || part.back() == ' ')) {
            *why = "won't write " + plain + ": a name that ends in a dot or a space is, "
                   "to Windows, mostly the one without it";
            return false;
        }
        start = end + 1;
    }
#endif
    // Not over the sketch, nor over what it links or shows, which would be
    // left with only what an autosave has: as it's named, or as the same file
    // there's named otherwise, by a short name, a link, another drive's.
    std::vector<Platform::Path> files = FilesOfTheSketch();
    // Save As may write over the sketch's own file, as the user's may; but
    // over nothing else of it.
    Platform::Path own;
    if(saveAs && !SS.saveFile.IsEmpty()) {
        own = SS.saveFile;
        files.erase(files.begin());
    }
    bool over = false, isOwn = !own.IsEmpty() && SameFile(path, own), kept = false;
    for(const Platform::Path &file : files) over = over || SameFile(path, file);
    for(const Platform::Path &file : protectedFiles) kept = kept || SameFile(path, file);
    bool there = Platform::PathExists(path);
    uint64_t volume, index;
    if(!over && !kept && there) {
        if(!Platform::FileIdentity(path, &volume, &index)) {
            *why = "won't write over " + plain + ": can't tell whether it's the sketch, "
                   "or what it links or shows";
            return false;
        }
        for(const Platform::Path &file : files) {
            uint64_t v, i;
            over = over || (Platform::FileIdentity(file, &v, &i) && v == volume && i == index);
        }
        for(const Platform::Path &file : protectedFiles) {
            uint64_t v, i;
            kept = kept || (Platform::FileIdentity(file, &v, &i) && v == volume && i == index);
        }
        uint64_t v, i;
        isOwn = isOwn || (!own.IsEmpty() && Platform::FileIdentity(own, &v, &i) &&
                          v == volume && i == index);
    }
    if(over) {
        *why = "won't write over " + plain + ", which is the sketch, or what it links or shows";
        return false;
    }
    // Nor over what serve was told to protect, even by Save As.
    if(kept) {
        *why = "won't write over " + plain + ", which serve was told to protect";
        return false;
    }
    if(there && !overwrite && !isOwn) {
        *why = "won't write over " + plain + ", which is there already, unless told to "
               "overwrite it";
        return false;
    }
    return true;
}

bool VerbScreenshot(const Args &args, std::string *result, std::string *why) {
    if(args.empty()) {
        *why = "screenshot to where? Give a path to a .png";
        return false;
    }
    int width = 0, height = 0;
    bool fit = false;
    bool overwrite = args.size() > 1 && args.back() == "overwrite";
    for(size_t i = 1; i < args.size() - (overwrite ? 1 : 0); i++) {
        if(args[i] == "fit") {
            fit = true;
        } else if(sscanf(args[i].c_str(), "%dx%d", &width, &height) != 2 ||
                  width < 16 || height < 16 || width > 8192 || height > 8192) {
            *why = "screenshot <path> [<width>x<height>] [fit] [overwrite], the size as 800x600";
            return false;
        }
    }
    Platform::Path path = AbsolutePath(args[0]);
    // A picture, and only where a tool may have a file written.
    std::string refused;
    if(!path.HasExtension("png")) {
        *why = "no screenshot: " + Plain(path) + " isn't a .png";
        return false;
    }
    if(!MayWrite(path, overwrite, &refused)) {
        *why = "no screenshot: " + refused;
        return false;
    }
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

bool VerbSnapshot(const Args &args, std::string *result, std::string *why) {
    bool overwrite = args.size() == 2 && args[1] == "overwrite";
    if(args.size() != 1 && !overwrite) {
        *why = "snapshot <path> [overwrite]";
        return false;
    }
    Platform::Path path = AbsolutePath(args[0]);
    std::string refused;
    if(!MayWrite(path, overwrite, &refused)) {
        *why = "no snapshot: " + refused;
        return false;
    }
    // As an autosave is: what's open, and whether it's saved, are left be.
    if(!SS.SaveToFile(path, /*autosave=*/true)) {
        *why = "couldn't save to " + path.raw;
        return false;
    }
    // Of what's been saved, rather than saved again to work it out.
    std::string hash;
    if(!FingerprintSaved(path, &hash) && !Fingerprint(&hash)) {
        *why = "couldn't save the sketch to work out its fingerprint";
        return false;
    }
    *result = Object().Add("path", Quote(Plain(path))).Add("hash", Quote(hash)).Done();
    return true;
}

//-----------------------------------------------------------------------------
// The settings that change what a request does, or how what's typed is read
// and what's shown is written: each by a name that stays as it is, lengths
// in mm. Set, on a SolveSpace with no window only, as the configuration
// screen would.
//-----------------------------------------------------------------------------

namespace {

struct Setting {
    const char *name;
    // 'b' on or off, 'n' a number, 't' text.
    char        kind;
    std::function<std::string()> get;
    std::function<bool(const std::string &, double, bool, std::string *)> set;
};

bool Within(double v, double least, double most, bool whole, const char *name,
            std::string *why) {
    if(v >= least && v <= most && (!whole || v == floor(v))) return true;
    *why = ssprintf("%s is %s from %g to %g", name, whole ? "a whole number" : "a number",
                    least, most);
    return false;
}

const std::vector<Setting> &Settings() {
    auto flag = [](const char *name, bool *on, std::function<void()> then) {
        return Setting{ name, 'b', [on]() { return Boolean(*on); },
            [on, then](const std::string &, double, bool b, std::string *) {
                *on = b;
                if(then) then();
                return true;
            } };
    };
    auto shown = []() { SS.GW.Invalidate(); SS.ScheduleShowTW(); };
    // One of the configuration's choices that's on or off, as its link does
    // it; but the view turned at once, without the animation the link has,
    // as the view verb turns it, where the window remembers the mouse was
    // kept where it was in the sketch.
    auto option = [](const char *name, bool *on, Act::ConfigOption o) {
        return Setting{ name, 'b', [on]() { return Boolean(*on); },
            [o](const std::string &, double, bool b, std::string *) {
                GraphicsWindow &gw = SS.GW;
                Vector mouse = gw.UnProjectPoint(gw.orig.mouse),
                       down  = gw.UnProjectPoint(gw.orig.mouseOnButtonDown);
                bool done = Act::SetConfigOption(o, b, /*animate=*/false);
                gw.orig.mouse             = gw.ProjectPoint(mouse);
                gw.orig.mouseOnButtonDown = gw.ProjectPoint(down);
                return done;
            } };
    };
    using Act::ConfigOption;
    static const std::vector<Setting> settings = {
        { "units", 't', []() { return Quote(SS.viewUnits == Unit::FEET_INCHES ? "ft-in"
                                            : SS.UnitName()); },
          [](const std::string &s, double, bool, std::string *why) {
              const std::pair<const char *, Unit> units[] = {
                  { "mm", Unit::MM }, { "m", Unit::METERS }, { "in", Unit::INCHES },
                  { "ft-in", Unit::FEET_INCHES } };
              for(const auto &u : units) {
                  if(s != u.first) continue;
                  SS.viewUnits = u.second;
                  SS.ScheduleShowTW();
                  SS.GW.EnsureValidActives();
                  SS.GW.Invalidate();
                  return true;
              }
              *why = "units are mm, m, in or ft-in";
              return false;
          } },
        { "digits-mm", 'n', []() { return Number(SS.afterDecimalMm); },
          [](const std::string &, double v, bool, std::string *why) {
              if(!Within(v, 0, 8, true, "digits-mm", why)) return false;
              SS.afterDecimalMm = (int)v;
              return true;
          } },
        { "digits-inch", 'n', []() { return Number(SS.afterDecimalInch); },
          [](const std::string &, double v, bool, std::string *why) {
              if(!Within(v, 0, 8, true, "digits-inch", why)) return false;
              SS.afterDecimalInch = (int)v;
              return true;
          } },
        { "digits-degree", 'n', []() { return Number(SS.afterDecimalDegree); },
          [](const std::string &, double v, bool, std::string *why) {
              if(!Within(v, 0, 4, true, "digits-degree", why)) return false;
              SS.afterDecimalDegree = (int)v;
              return true;
          } },
        flag("si-prefixes", &SS.useSIPrefixes, shown),
        flag("edit-new-dimensions", &SS.immediatelyEditDimension, nullptr),
        flag("automatic-line-constraints", &SS.automaticLineConstraints, nullptr),
        flag("arc-dimension-diameter", &SS.arcDimDefaultDiameter, nullptr),
        flag("check-closed-contour", &SS.checkClosedContour, []() { SS.GenerateAll(); }),
        flag("snap-grid", &SS.GW.showSnapGrid, shown),
        { "grid-spacing", 'n', []() { return Number(SS.gridSpacing); },
          [](const std::string &, double v, bool, std::string *why) {
              if(!Within(v, 1e-3, 1e4, false, "grid-spacing", why)) return false;
              SS.gridSpacing = v;
              SS.GW.Invalidate();
              return true;
          } },
        flag("snap-to-image", &SS.snapToImage, nullptr),
        flag("fit-image-rotates", &SS.fitImageRotates, nullptr),
        { "chord-tolerance", 'n', []() { return Number(SS.chordTol); },
          [](const std::string &, double v, bool, std::string *why) {
              if(!Within(v, 0, 1e6, false, "chord-tolerance", why)) return false;
              return Act::SetChordTolerance(v, /*forExport=*/false);
          } },
        { "max-segments", 'n', []() { return Number(SS.maxSegments); },
          [](const std::string &, double v, bool, std::string *why) {
              if(!Within(v, 7, 1000, true, "max-segments", why)) return false;
              return Act::SetMaxSegments((int)v, /*forExport=*/false);
          } },
        { "redundant-timeout", 'n', []() { return Number(SS.timeoutRedundantConstr); },
          [](const std::string &, double v, bool, std::string *why) {
              if(!Within(v, 1, 1e9, true, "redundant-timeout", why)) return false;
              SS.timeoutRedundantConstr = (int)v;
              return true;
          } },
        { "obstacle-clearance", 'n', []() { return Number(SS.obstacleClearance); },
          [](const std::string &, double v, bool, std::string *) {
              return Act::SetDefaultClearance(v);
          } },
        { "nudge-angle", 'n', []() { return Number(SS.nudgeAngle); },
          [](const std::string &, double v, bool, std::string *why) {
              if(!Within(v, 1e-9, 1e9, false, "nudge-angle", why)) return false;
              SS.nudgeAngle = v;
              return true;
          } },
        { "nudge-length", 'n', []() { return Number(SS.nudgeLength); },
          [](const std::string &, double v, bool, std::string *why) {
              if(!Within(v, 1e-9, 1e9, false, "nudge-length", why)) return false;
              SS.nudgeLength = v;
              return true;
          } },
        flag("perspective", &SS.usePerspectiveProj, shown),
        { "perspective-factor", 'n', []() { return Number(SS.cameraTangent * 1000); },
          [](const std::string &, double v, bool, std::string *why) {
              if(!Within(v, 0, 2, false, "perspective-factor", why)) return false;
              SS.cameraTangent = v / 1000;
              SS.GW.Invalidate();
              return true;
          } },
        flag("explode", &SS.explode, []() {
              SS.MarkGroupDirty(SS.GW.activeGroup, true);
              SS.GW.Invalidate();
          }),
        { "explode-distance", 'n', []() { return Number(SS.explodeDistance); },
          [](const std::string &, double v, bool, std::string *why) {
              if(!Within(v, -1e4, 1e4, false, "explode-distance", why)) return false;
              SS.explodeDistance = v;
              SS.MarkGroupDirty(SS.GW.activeGroup, true);
              return true;
          } },
        flag("camera-navigation", &SS.cameraNav, nullptr),
        option("turntable-navigation", &SS.turntableNav, ConfigOption::TURNTABLE_NAV),
        flag("toolbar", &SS.showToolbar, shown),
        option("show-full-file-path", &SS.showFullFilePath, ConfigOption::SHOW_FULL_FILE_PATH),
        option("back-faces", &SS.drawBackFaces, ConfigOption::BACK_FACES),
        option("show-contour-areas", &SS.showContourAreas, ConfigOption::SHOW_CONTOUR_AREAS),
        option("export-shaded-triangles", &SS.exportShadedTriangles,
               ConfigOption::EXPORT_SHADED_TRIANGLES),
        option("export-pwl-curves", &SS.exportPwlCurves, ConfigOption::EXPORT_PWL_CURVES),
        option("fix-export-colors", &SS.fixExportColors, ConfigOption::FIX_EXPORT_COLORS),
        option("export-background-color", &SS.exportBackgroundColor,
               ConfigOption::EXPORT_BACKGROUND_COLOR),
        option("canvas-size-auto", &SS.exportCanvasSizeAuto, ConfigOption::CANVAS_SIZE_AUTO),
        { "animation-speed", 'n', []() { return Number(SS.animationSpeed); },
          [](const std::string &, double v, bool, std::string *why) {
              if(!Within(v, 0, 1e6, true, "animation-speed", why)) return false;
              SS.animationSpeed = (int)v;
              return true;
          } },
        { "near-singular-below", 'n', []() { return Number(SS.poseWalk.singularBelow); },
          [](const std::string &s, double, bool, std::string *) {
              return Act::SetNearSingularBelow(s == "0" ? "never" : s);
          } },
        { "export-every", 'n', []() { return Number(SS.exportEvery); },
          [](const std::string &s, double, bool, std::string *) {
              return Act::SetExportEvery(s);
          } },
    };
    return settings;
}

std::string Config() {
    Object o;
    for(const Setting &s : Settings()) o.Add(s.name, s.get());
    return o.Done();
}

}

bool IsSetting(const std::string &name) {
    for(const Setting &s : Settings()) {
        if(name == s.name) return true;
    }
    return false;
}

// Whether a tool may change the user's settings, as units: kept with them,
// and on unless they've turned it off.
static int toolsMaySetConfig = -1;

bool ToolsMaySetConfig() {
    if(toolsMaySetConfig < 0) {
        toolsMaySetConfig = Platform::GetSettings()->ThawBool("BridgeConfig", true) ? 1 : 0;
    }
    return toolsMaySetConfig == 1;
}

void SetToolsMaySetConfig(bool may) {
    toolsMaySetConfig = may ? 1 : 0;
    Platform::GetSettings()->FreezeBool("BridgeConfig", may);
    SS.ScheduleShowTW();
}

bool VerbConfig(const Args &args, std::string *result, std::string *why) {
    if(args.empty()) {
        *result = Config();
        return true;
    }
    if(args.size() != 3 || args[0] != "set") {
        *why = "config, or config set <name> <value>";
        return false;
    }
    // The user's settings are theirs, unless they've let tools change them.
    if(!SS.bridge.headless && !ToolsMaySetConfig()) {
        *why = "the user's settings are left to them: Configuration, \"and change these "
               "settings\", is off";
        return false;
    }
    if(SS.bridge.batching && SS.bridge.batchBy != SS.bridge.Asking()) {
        *why = "another tool's batch is open; till it ends, only that tool changes anything";
        return false;
    }
    const std::string &value = args[2];
    for(const Setting &s : Settings()) {
        if(args[1] != s.name) continue;
        double v = 0;
        bool on = false;
        if(s.kind == 'b') {
            if(value == "on" || value == "true" || value == "1") {
                on = true;
            } else if(value != "off" && value != "false" && value != "0") {
                *why = std::string(s.name) + " is on or off";
                return false;
            }
        } else if(s.kind == 'n' &&
                  !(value == "never" && std::string(s.name) == "near-singular-below")) {
            char *end = NULL;
            v = strtod(value.c_str(), &end);
            if(value.empty() || *end != '\0' || !std::isfinite(v)) {
                *why = std::string(s.name) + " is a number, not '" + value + "'";
                return false;
            }
        }
        if(!s.set(value, v, on, why)) return false;
        SS.Refresh();
        *result = Config();
        return true;
    }
    *why = "there's no setting " + args[1] + "; config lists them";
    return false;
}

//-----------------------------------------------------------------------------
// What's kept only while SolveSpace is open, of the sketch, that what's done
// next acts on: the poses ticked, and the branch flips found. Not saved, so a
// sandbox, its copy opened, has none; given the live one's, by `session set`
// with its state, so that what's replayed acts on the same in both.
//-----------------------------------------------------------------------------

namespace {

// As numbers, joined by dots: the groups with poses ticked, each with how
// many and which; whether a flip is made in every pose; whether flips are
// found, and if so, of which group, what's held, and each flip, its line,
// witness, side, the points it moves, and those it's within; and what more
// was found of them.
std::string SessionState() {
    std::vector<int64_t> n = { 1 };
    std::vector<int64_t> ticked;
    int groups = 0;
    for(const Group &g : SK.group) {
        std::vector<int> poses = g.TickedPoses();
        if(poses.empty()) continue;
        groups++;
        ticked.push_back(g.h.v);
        ticked.push_back((int64_t)poses.size());
        ticked.insert(ticked.end(), poses.begin(), poses.end());
    }
    n.push_back(groups);
    n.insert(n.end(), ticked.begin(), ticked.end());
    const auto &bf = SS.branchFlips;
    n.push_back(bf.everyPose ? 1 : 0);
    n.push_back(bf.found ? 1 : 0);
    if(bf.found) {
        n.push_back(bf.group.v);
        n.push_back((int64_t)bf.selection.size());
        for(hEntity he : bf.selection) n.push_back(he.v);
        n.push_back((int64_t)bf.flips.size());
        for(const SolveSpaceUI::BranchFlip &f : bf.flips) {
            n.push_back(f.a.v);
            n.push_back(f.b.v);
            n.push_back(f.witness.v);
            n.push_back(f.side);
            n.push_back((int64_t)f.points.size());
            for(hEntity he : f.points) n.push_back(he.v);
            n.push_back((int64_t)f.within.size());
            n.insert(n.end(), f.within.begin(), f.within.end());
        }
        n.push_back(bf.mirrored);
        n.push_back(bf.free);
        n.push_back(bf.failed);
        n.push_back(bf.stopped ? 1 : 0);
    }
    std::string s;
    for(size_t i = 0; i < n.size(); i++) s += (i ? "." : "") + std::to_string(n[i]);
    return s;
}

std::string Session() {
    Object ticked;
    for(const Group &g : SK.group) {
        std::vector<int> poses = g.TickedPoses();
        if(poses.empty()) continue;
        std::vector<std::string> names;
        for(int i : poses) names.push_back(Quote(std::string(1, Group::PoseName(i))));
        ticked.Add(ssprintf("g:%x", g.h.v).c_str(), Array(names));
    }
    const auto &bf = SS.branchFlips;
    Object flips;
    flips.Add("found", Boolean(bf.found))
         .Add("everyPose", Boolean(bf.everyPose));
    if(bf.found) {
        std::vector<std::string> held;
        for(hEntity he : bf.selection) held.push_back(Handle(he));
        flips.Add("group", Handle(bf.group))
             .Add("held", Array(held))
             .Add("flips", Number((double)bf.flips.size()));
    }
    return Object()
        .Add("ticked", ticked.Done())
        .Add("branchFlips", flips.Done())
        .Add("state", Quote(SessionState()))
        .Done();
}

// The state, as SessionState gives it, made this session's; or why not, and
// nothing changed.
bool SetSessionState(const std::string &text, std::string *why) {
    std::vector<int64_t> n;
    for(size_t at = 0; at <= text.size();) {
        size_t end = text.find('.', at);
        if(end == std::string::npos) end = text.size();
        std::string one = text.substr(at, end - at);
        char *stop;
        long long v = strtoll(one.c_str(), &stop, 10);
        if(one.empty() || *stop != '\0') {
            *why = "that isn't a state that session gives";
            return false;
        }
        n.push_back(v);
        at = end + 1;
    }
    size_t i = 0;
    bool bad = false;
    auto next = [&]() -> int64_t {
        if(i >= n.size()) {
            bad = true;
            return 0;
        }
        return n[i++];
    };
    // A count, of no more than are left.
    auto count = [&]() -> size_t {
        int64_t c = next();
        if(c < 0 || (size_t)c > n.size() - i) {
            bad = true;
            return 0;
        }
        return (size_t)c;
    };
    if(next() != 1) bad = true;
    std::vector<std::pair<hGroup, std::vector<int>>> ticked;
    for(size_t k = 0, groups = count(); k < groups && !bad; k++) {
        hGroup hg = { (uint32_t)next() };
        std::vector<int> poses(count());
        for(int &p : poses) p = (int)next();
        Group *g = SK.group.FindByIdNoOops(hg);
        if(!g) {
            *why = ssprintf("there's no g:%x here to tick poses of", hg.v);
            return false;
        }
        for(int p : poses) bad = bad || p < 0 || p >= g->PoseCount();
        ticked.push_back({ hg, poses });
    }
    auto flips = SS.branchFlips;
    flips = {};
    flips.everyPose = next() != 0;
    flips.found = next() != 0;
    if(flips.found && !bad) {
        flips.group = { (uint32_t)next() };
        flips.selection.resize(count());
        for(hEntity &he : flips.selection) he.v = (uint32_t)next();
        flips.flips.resize(count());
        for(SolveSpaceUI::BranchFlip &f : flips.flips) {
            f.a.v = (uint32_t)next();
            f.b.v = (uint32_t)next();
            f.witness.v = (uint32_t)next();
            f.side = (int)next();
            f.points.resize(count());
            for(hEntity &he : f.points) he.v = (uint32_t)next();
            f.within.resize(count());
            for(int &w : f.within) w = (int)next();
        }
        flips.mirrored = (int)next();
        flips.free = (int)next();
        flips.failed = (int)next();
        flips.stopped = next() != 0;
        if(!bad && !SK.group.FindByIdNoOops(flips.group)) {
            *why = ssprintf("there's no g:%x here, whose branch flips were found",
                            flips.group.v);
            return false;
        }
    }
    if(bad || i != n.size()) {
        *why = "that isn't a state that session gives";
        return false;
    }
    for(Group &g : SK.group) g.poseTicked.clear();
    for(const auto &t : ticked) {
        Group *g = SK.GetGroup(t.first);
        for(int p : t.second) g->TickPose(p, true);
    }
    SS.branchFlips = flips;
    if(flips.found) SS.KeyBranchFlips();
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
    SS.GW.Invalidate();
    return true;
}

}

bool VerbSession(const Args &args, std::string *result, std::string *why) {
    if(args.empty()) {
        *result = Session();
        return true;
    }
    if(args.size() != 2 || args[0] != "set") {
        *why = "session, or session set <state>, as session gives it";
        return false;
    }
    // Given only a sandbox, of the live one's; the user's own are theirs.
    if(!SS.bridge.headless) {
        *why = "session set is for a headless SolveSpace, given another's; the poses ticked "
               "and the branch flips found here are the user's";
        return false;
    }
    if(SS.bridge.batching && SS.bridge.batchBy != SS.bridge.Asking()) {
        *why = "another tool's batch is open; till it ends, only that tool changes anything";
        return false;
    }
    if(!SetSessionState(args[1], why)) return false;
    *result = Session();
    return true;
}

const Verb seeList[] = {
    { "ping",            false, false, VerbPing },
    { "state",           false, false, VerbState },
    { "selection",       false, false, VerbSelection },
    { "describe",        false, false, VerbDescribe },
    { "groups",          false, false, VerbGroups },
    { "list",            false, false, VerbList },
    { "count",           false, false, VerbCount },
    { "commands",        false, false, VerbCommands },
    { "screenshot",      false, false, VerbScreenshot },
    { "fingerprint",     false, false, VerbFingerprint },
    { "snapshot",        false, false, VerbSnapshot },
    { "config",          false, false, VerbConfig },
    { "session",         false, false, VerbSession },
};
const Verbs seeVerbs = { seeList, sizeof(seeList) / sizeof(seeList[0]) };

}

namespace Platform {

bool MayChooseToSave(const Path &path, bool sketch, bool overwrite, std::string *why) {
    return ForTool::MayWrite(path, overwrite, why, /*saveAs=*/sketch);
}

bool MayWriteBeside(const Path &path, std::string *why) {
    if(!dialogsForTool.active) return true;
    return ForTool::MayWrite(path, dialogsForTool.overwrite, why);
}

}
}
