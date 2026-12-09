//-----------------------------------------------------------------------------
// The bridge: seeing what is open. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"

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


const Verb seeList[] = {
    { "ping",            false, false, VerbPing },
    { "state",           false, false, VerbState },
    { "selection",       false, false, VerbSelection },
    { "describe",        false, false, VerbDescribe },
    { "groups",          false, false, VerbGroups },
    { "list",            false, false, VerbList },
    { "commands",        false, false, VerbCommands },
    { "screenshot",      false, false, VerbScreenshot },
    { "fingerprint",     false, false, VerbFingerprint },
    { "snapshot",        false, false, VerbSnapshot },
};
const Verbs seeVerbs = { seeList, sizeof(seeList) / sizeof(seeList[0]) };

}
}
