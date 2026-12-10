//-----------------------------------------------------------------------------
// The bridge: the menu the right button opens. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"

namespace SolveSpace {
namespace ForTool {

typedef Platform::DialogsForTool::MenuItemShown MenuItemShown;

// The items kept from the menu, from the ith on, as deep as it is; i left
// after them. A submenu's are in it, as its items.
static std::string Items(const std::vector<MenuItemShown> &menu, size_t *i, int depth) {
    std::vector<std::string> items;
    while(*i < menu.size() && menu[*i].depth == depth) {
        const MenuItemShown &m = menu[(*i)++];
        Object o;
        if(m.separator) {
            items.push_back(o.Add("label", "null").Done());
            continue;
        }
        o.Add("label", Quote(m.label))
         .Add("enabled", Boolean(m.enabled))
         .Add("checked", Boolean(m.checked));
        if(m.submenu) o.Add("items", Items(menu, i, depth + 1));
        items.push_back(o.Done());
    }
    return Array(items);
}

bool VerbContextMenu(const Args &args, std::string *result, std::string *why) {
    Vector p;
    if(!ParsePoint(args, 0, &p) ||
       !(args.size() == 3 || (args.size() == 5 && args[3] == "choose" && !args[4].empty()))) {
        *why = "context-menu <x> <y> <z> [choose <label>]";
        return false;
    }
    if(!SS.GW.window) {
        *why = "there's no window for the mouse to be over";
        return false;
    }
    if(Minimized(why)) return false;
    std::string choose = (args.size() == 5) ? args[4] : "";
    // Any edit box open closed first, as Esc would; and the point put where
    // the user could put the mouse, as the mouse's are.
    CloseEditBoxes();
    ViewKept view;
    if(!view.Reach({ p }, p)) {
        *why = "the point can't be shown in the window, however far it's zoomed out";
        return false;
    }
    Platform::DialogsForTool &d = Platform::dialogsForTool;
    d.menuShown = false;
    d.menu.clear();
    d.choose = choose;
    d.chosen = false;
    Point2d at = SS.GW.ProjectPoint(p);
    MouseTo(p, false, false, false);
    SS.GW.MouseMiddleOrRightDown(at.x, at.y);
    SS.GW.MouseRightUp(at.x, at.y);
    d.choose.clear();
    SS.Refresh();

    if(!choose.empty() && !d.chosen) {
        std::vector<std::string> labels;
        const MenuItemShown *found = NULL;
        for(const MenuItemShown &m : d.menu) {
            if(m.separator || m.submenu) continue;
            labels.push_back(m.label);
            if(!found && m.label == choose) found = &m;
        }
        if(!d.menuShown) {
            *why = "the right button opened no menu there";
        } else if(found) {
            *why = "'" + choose + "' is greyed, so it can't be chosen";
        } else {
            std::string listed;
            for(const std::string &l : labels) listed += (listed.empty() ? "" : ", ") + l;
            *why = "there's no item '" + choose + "' on the menu; it has: " + listed;
        }
        return false;
    }
    size_t i = 0;
    *result = Object()
        .Add("items", Items(d.menu, &i, 0))
        .Add("chosen", d.chosen ? Quote(choose) : "null")
        .Done();
    return true;
}

const Verb menuList[] = {
    { "context-menu",    true,  false, VerbContextMenu },
};
const Verbs menuVerbs = { menuList, sizeof(menuList) / sizeof(menuList[0]) };

}
}
