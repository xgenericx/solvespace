//-----------------------------------------------------------------------------
// The bridge: what the Property Browser's and the motion window's links do,
// named. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"

namespace SolveSpace {
namespace ForTool {

// Each link function declared in TextWindow and MotionWindow, and its name,
// as cmake/GenerateLinkNames.cmake makes them from ui.h as it's built.
struct LinkNamed {
    TextGridWindow::LinkFunction *f;
    const char                   *name;
};
static const LinkNamed linkNames[] = {
#include "linknames.inc"
};

static const char *NameOf(TextGridWindow::LinkFunction *f) {
    static std::map<TextGridWindow::LinkFunction *, const char *> named;
    if(named.empty()) {
        for(const LinkNamed &l : linkNames) named[l.f] = l.name;
    }
    auto it = named.find(f);
    return (it == named.end()) ? NULL : it->second;
}

// The function's name; then the character the function's told, which says
// which of what it does is meant, but for l, which most are told, or its
// number if it's a digit, a space, what an id's split by, or not ASCII; then
// what it's done to, in hex. A function with no name is link, its character
// always given.
std::string LinkId(int link, uint32_t data, TextGridWindow::LinkFunction *f) {
    const char *name = NameOf(f);
    std::string id = name ? name : "link";
    bool shown = link > ' ' && link < 127 && !(link >= '0' && link <= '9') &&
                 !strchr(".:#\"\\", link);
    if(!shown) {
        id += ssprintf(".%d", link);
    } else if(link != 'l' || !name) {
        id += ssprintf(".%c", link);
    }
    return id + ssprintf(":%x", data);
}

std::vector<std::string> LinkNames() {
    std::vector<std::string> names;
    for(const LinkNamed &l : linkNames) names.push_back(l.name);
    return names;
}

}
}
