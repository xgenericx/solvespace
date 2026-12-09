//-----------------------------------------------------------------------------
// The bridge: actions, by name. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"
#include "actions.h"

namespace SolveSpace {
namespace ForTool {

const Actions *actionParts[] = { &propertyActions, &motionActions };

const Action *ActionNamed(const std::string &name) {
    for(const Actions *part : actionParts) {
        for(size_t i = 0; i < part->n; i++) {
            if(name == part->action[i].name) return &part->action[i];
        }
    }
    return NULL;
}

bool VerbActions(const Args &, std::string *result, std::string *) {
    std::vector<std::string> items;
    for(const Actions *part : actionParts) {
        for(size_t i = 0; i < part->n; i++) {
            const Action &a = part->action[i];
            items.push_back(Object()
                .Add("name", Quote(a.name))
                .Add("params", Quote(a.params))
                .Add("about", Quote(a.about))
                .Done());
        }
    }
    *result = Array(items);
    return true;
}

bool VerbAct(const Args &args, std::string *result, std::string *why) {
    if(args.empty()) {
        *why = "act <name> <arg> ...; see actions for the names";
        return false;
    }
    const Action *a = ActionNamed(args[0]);
    if(!a) {
        *why = "there's no action " + args[0] + "; see actions for the names";
        return false;
    }
    Args rest(args.begin() + 1, args.end());
    return a->fn(rest, result, why);
}

bool VerbEdit(const Args &args, std::string *result, std::string *why) {
    *why = "edit isn't there yet";
    return false;
}

const Verb actionsList[] = {
    { "actions",         false, false, VerbActions },
    { "act",             true,  false, VerbAct },
    { "edit",            true,  false, VerbEdit },
};
const Verbs actionsVerbs = { actionsList, sizeof(actionsList) / sizeof(actionsList[0]) };

}
}
