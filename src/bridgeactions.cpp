//-----------------------------------------------------------------------------
// The bridge: actions, by name. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"
#include "actions.h"

namespace SolveSpace {
namespace ForTool {

const Actions *actionParts[] = { &propertyActions, &motionActions, &sketchActions,
                                 &styleActions, &poseActions };

const Action *ActionNamed(const std::string &name) {
    for(const Actions *part : actionParts) {
        for(size_t i = 0; i < part->n; i++) {
            if(name == part->action[i].name) return &part->action[i];
        }
    }
    return NULL;
}

// The edit boxes' meanings, each by its name in TextWindow::Edit, written
// lower-case with dashes, as ttf-text; what it's opened for, as needs says:
// g a group, c a constraint, r a request, s a style, e an entity (the motion
// window's point, or obstacle), i which, as the box has it, and p which pose,
// or set, of the group, as the links number them; and whether the motion
// window takes it, not the Property Browser.
struct Meaning {
    TextWindow::Edit  meaning;
    const char       *enumerator;
    const char       *needs;
    bool              motion;
};
#define MEANING(e, needs, motion) { TextWindow::Edit::e, #e, needs, motion }
const Meaning meanings[] = {
    MEANING(TIMES_REPEATED,              "g",   false),
    MEANING(GROUP_NAME,                  "g",   false),
    MEANING(GROUP_SCALE,                 "g",   false),
    MEANING(GROUP_COLOR,                 "g",   false),
    MEANING(GROUP_OPACITY,               "g",   false),
    MEANING(GROUP_DUPLICATE,             "g",   false),
    MEANING(LIGHT_DIRECTION,             "i",   false),
    MEANING(LIGHT_INTENSITY,             "i",   false),
    MEANING(COLOR,                       "i",   false),
    MEANING(CHORD_TOLERANCE,             "i",   false),
    MEANING(MAX_SEGMENTS,                "i",   false),
    MEANING(CAMERA_TANGENT,              "",    false),
    MEANING(GRID_SPACING,                "",    false),
    MEANING(DIGITS_AFTER_DECIMAL,        "",    false),
    MEANING(DIGITS_AFTER_DECIMAL_DEGREE, "",    false),
    MEANING(EXPORT_SCALE,                "",    false),
    MEANING(EXPORT_OFFSET,               "",    false),
    MEANING(CANVAS_SIZE,                 "i",   false),
    MEANING(G_CODE_DEPTH,                "",    false),
    MEANING(G_CODE_SAFE_HEIGHT,          "",    false),
    MEANING(G_CODE_PASSES,               "",    false),
    MEANING(G_CODE_FEED,                 "",    false),
    MEANING(G_CODE_PLUNGE_FEED,          "",    false),
    MEANING(AUTOSAVE_INTERVAL,           "",    false),
    MEANING(LIGHT_AMBIENT,               "",    false),
    MEANING(FIND_CONSTRAINT_TIMEOUT,     "",    false),
    MEANING(EXPLODE_DISTANCE,            "",    false),
    MEANING(ANIMATION_SPEED,             "",    false),
    MEANING(STREAM_PORT,                 "",    false),
    MEANING(BRIDGE_PORT,                 "",    false),
    MEANING(TTF_TEXT,                    "r",   false),
    MEANING(STEP_DIM_FINISH,             "",    false),
    MEANING(STEP_DIM_STEPS,              "",    false),
    MEANING(STYLE_WIDTH,                 "s",   false),
    MEANING(STYLE_TEXT_HEIGHT,           "s",   false),
    MEANING(STYLE_TEXT_ANGLE,            "s",   false),
    MEANING(STYLE_COLOR,                 "s",   false),
    MEANING(STYLE_FILL_COLOR,            "s",   false),
    MEANING(STYLE_NAME,                  "s",   false),
    MEANING(BACKGROUND_COLOR,            "",    false),
    MEANING(STYLE_STIPPLE_PERIOD,        "s",   false),
    MEANING(PASTE_TIMES_REPEATED,        "",    false),
    MEANING(PASTE_ANGLE,                 "",    false),
    MEANING(PASTE_SCALE,                 "",    false),
    MEANING(VIEW_SCALE,                  "",    false),
    MEANING(VIEW_ORIGIN,                 "",    false),
    MEANING(VIEW_PROJ_RIGHT,             "",    false),
    MEANING(VIEW_PROJ_UP,                "",    false),
    MEANING(TANGENT_ARC_RADIUS,          "",    false),
    MEANING(HELIX_PITCH,                 "g",   false),
    MEANING(CONSTRAINT_VALUE,            "c",   false),
    MEANING(POSE_S,                      "g",   false),
    MEANING(POSE_STEPS,                  "g",   false),
    MEANING(NUDGE_ANGLE,                 "",    false),
    MEANING(NUDGE_LENGTH,                "",    false),
    MEANING(POSE_TIME,                   "gi",  false),
    MEANING(POSE_PLAY_SPEED,             "",    false),
    MEANING(DIM_MAX_SPEED,               "c",   true),
    MEANING(DIM_MAX_ACCEL,               "c",   true),
    MEANING(DIM_PEAK_SPEED,              "cgi", true),
    MEANING(DIM_PEAK_ACCEL,              "cgi", true),
    MEANING(POSE_RAMP,                   "gi",  true),
    MEANING(POSE_AT_TIME,                "g",   true),
    MEANING(POINT_MAX_SPEED,             "ge",  true),
    MEANING(POINT_MAX_ACCEL,             "ge",  true),
    MEANING(POINT_PEAK_SPEED,            "gei", true),
    MEANING(POINT_PEAK_ACCEL,            "gei", true),
    MEANING(POSE_BLEND,                  "gi",  true),
    MEANING(POSE_JERK,                   "gi",  true),
    MEANING(CONSTRAINT_ALIAS,            "c",   false),
    MEANING(CONSTRAINT_LIMIT_MIN,        "c",   false),
    MEANING(CONSTRAINT_LIMIT_MAX,        "c",   false),
    MEANING(POSE_ALIAS,                  "gp",  false),
    MEANING(POSE_LINK,                   "gp",  false),
    MEANING(MOTION_SET_NAME,             "gp",  false),
    MEANING(OBSTACLE_CLEARANCE,          "r",   false),
    MEANING(OBSTACLE_DEFAULT,            "",    false),
    MEANING(DRIVE_SET_NAME,              "gp",  false),
    MEANING(CONSTRAINT_UNC_REPEAT,       "c",   false),
    MEANING(CONSTRAINT_UNC_FIXED,        "c",   false),
    MEANING(DESIGN_VALUE,                "c",   true),
    MEANING(SWEEP_FROM,                  "c",   true),
    MEANING(SWEEP_TO,                    "c",   true),
    MEANING(SWEEP_COUNT,                 "",    true),
    MEANING(SINGULAR_BELOW,              "",    true),
    MEANING(EXPORT_EVERY,                "",    true),
    MEANING(CLEARANCE_GOAL,              "e",   true),
    MEANING(CLEARANCE_OF,                "e",   true),
    MEANING(OBSTACLE_GOAL,               "r",   false),
};
#undef MEANING

// A style that's there, or one of those every sketch has, which is made when
// it's first wanted.
bool StyleThere(hStyle hs) {
    if(SK.style.FindByIdNoOops(hs)) return true;
    for(const Style::Default *d = &Style::Defaults[0]; d->h.v; d++) {
        if(d->h.v == hs.v) return true;
    }
    return false;
}

// Whether the edit box would be opened for those, as what opens it checks;
// and why not, if it wouldn't. i is which, as it's given.
static bool Opens(TextWindow::Edit meaning, hGroup hg, hConstraint hc, hRequest hr,
                  hStyle hs, hEntity he, int i, std::string *why) {
    using Edit = TextWindow::Edit;
    Group *g = SK.group.FindByIdNoOops(hg);
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    Request *r = SK.request.FindByIdNoOops(hr);
    Entity *e = SK.entity.FindByIdNoOops(he);
    switch(meaning) {
        case Edit::TIMES_REPEATED:
        case Edit::GROUP_NAME:
        case Edit::GROUP_SCALE:
        case Edit::GROUP_COLOR:
        case Edit::GROUP_OPACITY:
        case Edit::GROUP_DUPLICATE:
        case Edit::HELIX_PITCH:
            if(hg.v == Group::HGROUP_REFERENCES.v) {
                *why = "the references group's page offers nothing to edit";
            } else if(meaning == Edit::TIMES_REPEATED &&
                      g->type != Group::Type::ROTATE && g->type != Group::Type::TRANSLATE) {
                *why = ssprintf("g:%x isn't a step and repeat, so has no times repeated", hg.v);
            } else if(meaning == Edit::GROUP_SCALE && g->type != Group::Type::LINKED) {
                *why = ssprintf("g:%x isn't a linked file, which is what's scaled", hg.v);
            } else if(meaning == Edit::HELIX_PITCH &&
                      (g->type != Group::Type::HELIX || g->valB == 0)) {
                *why = ssprintf("g:%x isn't a helix with its pitch fixed", hg.v);
            }
            break;
        case Edit::CONSTRAINT_VALUE:
            if(!c->HasLabel() || c->type == Constraint::Type::COMMENT) {
                *why = ssprintf("c:%x has no value to edit", hc.v);
            } else if(c->ActsAsReference() && !c->JogsDrivers() && !SS.AppliesAtTickedPoses(c)) {
                *why = ssprintf("c:%x is a reference: it's measured, not set", hc.v);
            }
            break;
        case Edit::TTF_TEXT:
            if(r->type != Request::Type::TTF_TEXT) *why = ssprintf("r:%x isn't text", hr.v);
            break;
        case Edit::STYLE_NAME:
        case Edit::STYLE_FILL_COLOR:
            if(hs.v < Style::FIRST_CUSTOM) {
                *why = ssprintf("s:%x is one every sketch has, whose page offers neither its "
                                "name nor a fill colour to change", hs.v);
            }
            break;
        case Edit::POINT_MAX_SPEED:
        case Edit::POINT_MAX_ACCEL:
        case Edit::POINT_PEAK_SPEED:
        case Edit::POINT_PEAK_ACCEL:
            if(!e->IsPoint()) *why = ssprintf("e:%x isn't a point", he.v);
            break;
        case Edit::DRIVE_SET_NAME:
            if(i < 1 || i > (int)g->driveSets.size()) {
                *why = ssprintf("g:%x's drive sets are numbered from 1 to %d", hg.v,
                                (int)g->driveSets.size());
            }
            break;
        default:
            break;
    }
    return why->empty();
}

static std::string MeaningName(const Meaning &m) {
    std::string name = m.enumerator;
    for(char &ch : name) ch = (ch == '_') ? '-' : (char)tolower((unsigned char)ch);
    return name;
}

bool IsMeaning(const std::string &name) {
    for(const Meaning &m : meanings) {
        if(name == MeaningName(m)) return true;
    }
    return false;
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
    for(const Meaning &m : meanings) {
        std::string name = MeaningName(m);
        items.push_back(Object()
            .Add("name", Quote("edit:" + name))
            .Add("params", Quote("[handles] [i <n>] <value>"))
            .Add("about", Quote("as the edit box for " + name + " takes it" +
                                (m.motion ? ", in the motion window" : "")))
            .Done());
    }
    *result = Array(items);
    return true;
}

// The user's own settings, kept with them and not undone: refused, in the
// user's SolveSpace, as config set is, while they've said tools mayn't
// change them. The edit boxes the configuration page opens for them, and
// the actions that set them.
bool UsersSetting(TextWindow::Edit meaning) {
    using Edit = TextWindow::Edit;
    switch(meaning) {
        case Edit::LIGHT_DIRECTION:
        case Edit::LIGHT_INTENSITY:
        case Edit::LIGHT_AMBIENT:
        case Edit::COLOR:
        case Edit::CHORD_TOLERANCE:
        case Edit::MAX_SEGMENTS:
        case Edit::CAMERA_TANGENT:
        case Edit::GRID_SPACING:
        case Edit::DIGITS_AFTER_DECIMAL:
        case Edit::DIGITS_AFTER_DECIMAL_DEGREE:
        case Edit::EXPORT_SCALE:
        case Edit::EXPORT_OFFSET:
        case Edit::CANVAS_SIZE:
        case Edit::G_CODE_DEPTH:
        case Edit::G_CODE_SAFE_HEIGHT:
        case Edit::G_CODE_PASSES:
        case Edit::G_CODE_FEED:
        case Edit::G_CODE_PLUNGE_FEED:
        case Edit::AUTOSAVE_INTERVAL:
        case Edit::FIND_CONSTRAINT_TIMEOUT:
        case Edit::EXPLODE_DISTANCE:
        case Edit::ANIMATION_SPEED:
        case Edit::BACKGROUND_COLOR:
        case Edit::NUDGE_ANGLE:
        case Edit::NUDGE_LENGTH:
        case Edit::OBSTACLE_DEFAULT:
            return true;
        default:
            return false;
    }
}

static bool UsersSetting(const std::string &action) {
    for(const char *name : { "set-chord-tolerance", "set-max-segments", "set-default-clearance",
                             "analysis-video" }) {
        if(action == name) return true;
    }
    return false;
}

bool SettingsLeftToUser(std::string *why) {
    if(SS.bridge.headless || ToolsMaySetConfig()) return false;
    *why = "the user's settings are left to them: Configuration, \"and change these "
           "settings\", is off";
    return true;
}

// Whether the link changes the user's settings, as the operations have it:
// by config set, by the box for one, or by an action that sets one.
bool ChangesUsersSettings(const std::string &linkId) {
    std::string name = linkId.substr(0, linkId.find(':'));
    char which = 'l';
    size_t dot = name.find('.');
    if(dot != std::string::npos) {
        if(dot + 2 == name.size()) which = name[dot + 1];
        name = name.substr(0, dot);
    }
    for(size_t i = 0; i < operationCount; i++) {
        const Operation &o = operations[i];
        if(name != o.link || (o.which[0] != '\0' && !strchr(o.which, which))) continue;
        std::string how = o.how;
        for(size_t at = 0; at <= how.size();) {
            size_t end = how.find("; ", at);
            if(end == std::string::npos) end = how.size();
            std::string one = how.substr(at, end - at),
                        arg = one.substr(one.find(' ') + 1);
            at = end + 2;
            if(one.compare(0, 7, "config ") == 0) return true;
            if(one.compare(0, 4, "act ") == 0 && UsersSetting(arg)) return true;
            if(one.compare(0, 5, "edit ") == 0) {
                for(const Meaning &m : meanings) {
                    if(arg == MeaningName(m) && UsersSetting(m.meaning)) return true;
                }
            }
        }
    }
    return false;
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
    if(UsersSetting(args[0]) && SettingsLeftToUser(why)) return false;
    // Any edit box that's open closed first, as Esc would, so that what the
    // user then types isn't taken for what's moved since it was opened.
    CloseEditBoxes();
    Args rest(args.begin() + 1, args.end());
    bool done = a->fn(rest, result, why);
    // What it's done to described as it is once it's solved again, as the
    // user sees it after the edit box's Enter; what's described by its
    // handle, described again.
    SS.Refresh();
    const std::string described = "{\"h\": \"";
    if(done && result->compare(0, described.size(), described) == 0) {
        size_t end = result->find('"', described.size());
        std::string json, unknown;
        if(end != std::string::npos &&
           Describe(result->substr(described.size(), end - described.size()), &json, &unknown) &&
           !json.empty()) {
            *result = json;
        }
    }
    // Shown again, as after the edit box's Enter.
    SS.GW.Invalidate();
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
    return done;
}

// Which of those it's given may be what i says, as the box has it.
static bool IndexAllowed(TextWindow::Edit meaning, int i) {
    using Edit = TextWindow::Edit;
    switch(meaning) {
        case Edit::LIGHT_DIRECTION:
        case Edit::LIGHT_INTENSITY:
        case Edit::CHORD_TOLERANCE:
        case Edit::MAX_SEGMENTS:
            return i == 0 || i == 1;
        case Edit::COLOR:
            return i >= 0 && i < SolveSpaceUI::MODEL_COLORS;
        case Edit::CANVAS_SIZE:
            return (i >= 0 && i <= 3) || (i >= 10 && i <= 13);
        default:
            return i >= 0 && i < 32;
    }
}

bool VerbEdit(const Args &args, std::string *result, std::string *why) {
    const char *usage = "edit <meaning> [<handle> ...] [i <n>] <value>; see actions for the "
                        "meanings, as edit:<meaning>";
    if(args.size() < 2) {
        *why = usage;
        return false;
    }
    const Meaning *m = NULL;
    for(const Meaning &each : meanings) {
        if(args[0] == MeaningName(each)) m = &each;
    }
    if(!m) {
        *why = "there's no meaning " + args[0] + "; see actions for the meanings, as "
               "edit:<meaning>";
        return false;
    }
    if(m->meaning == TextWindow::Edit::BRIDGE_PORT) {
        *why = "the bridge's own port is left to the user";
        return false;
    }
    if(m->meaning == TextWindow::Edit::STREAM_PORT) {
        *why = "where the dimensions are streamed, on the network, is left to the user";
        return false;
    }
    if(UsersSetting(m->meaning) && SettingsLeftToUser(why)) return false;
    // What it's opened for, and the value, which is last.
    hGroup group = {};
    hConstraint constraint = {};
    hRequest request = {};
    hStyle style = {};
    hEntity entity = {};
    bool hasIndex = false;
    int index = 0;
    std::string given;
    for(size_t a = 1; a + 1 < args.size(); a++) {
        const std::string &arg = args[a];
        char kind;
        uint32_t v;
        char *end;
        if(arg == "i" && a + 2 < args.size()) {
            long n = strtol(args[a + 1].c_str(), &end, 10);
            if(*end != '\0' || end == args[a + 1].c_str() || n < 0 || n > 1000000) {
                *why = "i is a number, from 0";
                return false;
            }
            hasIndex = true;
            index = (int)n;
            given += 'i';
            a++;
            continue;
        }
        // A style's as s:<hex>, as its name on the screen begins.
        unsigned long n = 0;
        if(arg.size() > 2 && arg[0] == 's' && arg[1] == ':' &&
           (n = strtoul(arg.c_str() + 2, &end, 16)) != 0 && *end == '\0' && n <= 0xFFFFFFFFul) {
            kind = 's';
            v = (uint32_t)n;
        } else if(!ParseHandle(arg, &kind, &v)) {
            *why = "'" + arg + "' isn't a handle, nor i <n>; " + usage;
            return false;
        }
        bool there = true;
        switch(kind) {
            case 'g': group.v = v;      there = SK.group.FindByIdNoOops(group) != NULL; break;
            case 'c': constraint.v = v; there = SK.constraint.FindByIdNoOops(constraint) != NULL; break;
            case 'r': request.v = v;    there = SK.request.FindByIdNoOops(request) != NULL; break;
            case 'e': entity.v = v;     there = SK.entity.FindByIdNoOops(entity) != NULL; break;
            case 's':
                style.v = v;
                there = StyleThere(style);
                break;
            default:
                *why = arg + " isn't what an edit box is opened for";
                return false;
        }
        if(!there) {
            *why = "there's no " + arg;
            return false;
        }
        given += kind;
    }
    // Exactly what it needs, each once; p, the pose or set, as i.
    std::string needs = m->needs;
    for(char &ch : needs) if(ch == 'p') ch = 'i';
    std::string a = given, b = needs;
    std::sort(a.begin(), a.end());
    std::sort(b.begin(), b.end());
    if(a != b) {
        std::string list;
        for(char ch : std::string(m->needs)) {
            const char *what = (ch == 'g') ? "g:<group>" : (ch == 'c') ? "c:<constraint>" :
                               (ch == 'r') ? "r:<request>" : (ch == 's') ? "s:<style>" :
                               (ch == 'e') ? "e:<entity>" : (ch == 'p') ? "i <pose or set>" :
                                             "i <n>";
            list += std::string(list.empty() ? "" : " ") + what;
        }
        *why = "edit " + args[0] + " takes " + (list.empty() ? std::string("no handles") : list) +
               ", then the value";
        return false;
    }
    if(hasIndex && strchr(m->needs, 'p') == NULL && !IndexAllowed(m->meaning, index)) {
        *why = ssprintf("i %d isn't one that edit %s has", index, args[0].c_str());
        return false;
    }
    if(!Opens(m->meaning, group, constraint, request, style, entity, index, why)) return false;
    if(strchr(m->needs, 'p') != NULL) {
        if(index >= 32) {
            *why = "a pose, or set, is from 0 to 31";
            return false;
        }
        index = (int)TextWindow::PoseLink(group, index);
    }

    // As the box, opened for those, would take it when Enter's pressed; any
    // box that's open closed first, as Esc would.
    CloseEditBoxes();
    const std::string &value = args.back();
    std::string name = m->motion ? "motion" : "property";
    try {
        if(m->motion) {
            SS.MW.edit.meaning    = m->meaning;
            SS.MW.edit.group      = group;
            SS.MW.edit.i          = index;
            SS.MW.edit.constraint = constraint;
            SS.MW.edit.point      = entity;
            SS.MW.EditControlDone(value);
        } else {
            SS.TW.edit.meaning    = m->meaning;
            SS.TW.edit.group      = group;
            SS.TW.edit.i          = index;
            SS.TW.edit.constraint = constraint;
            SS.TW.edit.request    = request;
            SS.TW.edit.style      = style;
            SS.TW.EditControlDone(value);
            // And a box it's opened after, as the view's up after its right,
            // closed, since no box was opened for the tool.
            if(SS.TW.edit.showAgain) {
                SS.TW.edit.showAgain = false;
                SS.TW.HideEditControl();
                SS.TW.edit.meaning = TextWindow::Edit::NOTHING;
            }
        }
    } catch(const std::exception &) {
        // As std::stod throws, for what isn't a number.
        SS.TW.HideEditControl();
        SS.TW.edit.meaning = TextWindow::Edit::NOTHING;
        *why = "'" + value + "' isn't a number";
        return false;
    }
    ShowAgain(WindowNamed(name));
    *result = WindowIfShown(name);
    return true;
}

const Verb actionsList[] = {
    { "actions",         false, false, VerbActions },
    { "act",             true,  false, VerbAct },
    { "edit",            true,  false, VerbEdit },
    { "operations",      false, false, VerbOperations },
};
const Verbs actionsVerbs = { actionsList, sizeof(actionsList) / sizeof(actionsList[0]) };

}
}
