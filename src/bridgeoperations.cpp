//-----------------------------------------------------------------------------
// The bridge: every link in the Property Browser and the motion window, and
// how a tool does what it does, by name. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"

namespace SolveSpace {
namespace ForTool {

// Each link, by the name its id begins with; which of what it does, by the
// character it's told, or all of it for ""; and how a tool does that: a verb
// and what it's given first, as `act teach-pose`, `edit pose-s`, `config
// grid-spacing`, `command unselect-all`, `select`; several, with "; "
// between. `click` is for what only changes what's shown, done by clicking
// the link by its id; `user` for what's left to the user, with why. Every
// link has one, as the tests check, and each names what's there.
const Operation operations[] = {
    // The home screen, and groups.
    { "home",                         "",      "home", "" },
    { "select-group",                 "",      "click", "shows the group's page" },
    { "activate-group",               "",      "activate", "" },
    { "toggle-group-shown",           "",      "act set-group-option", "visible on|off" },
    { "group-paths",                  "t",     "act set-group-paths", "g:<group> set|none" },
    { "group-paths",                  "noa",   "act set-group-paths", "g:<group> none|set|sets" },
    { "how-group-solved",             "",      "activate; click", "shown only as ERR: the group "
                                                                  "made active, and why it "
                                                                  "failed to solve shown" },
    { "shake-freedoms",               "",      "act shake-freedoms", "g:<group>" },
    { "show-groups-special",          "s",     "act show-groups", "all" },
    { "show-groups-special",          "c",     "act show-groups", "unconstrained" },
    { "show-groups-special",          "h",     "act show-groups", "none" },
    { "delete-group",                 "",      "act delete-group", "" },
    { "hover-group-workplane",        "",      "hover", "" },
    { "change-group-name",            "",      "act rename-group", "" },
    { "duplicate-group",              "",      "act duplicate-group", "" },
    { "change-expr-a",                "",      "act set-repeat", "" },
    { "change-group-scale",           "",      "act set-group-scale", "" },
    { "change-helix-pitch",           "",      "act set-helix-pitch", "" },
    { "change-pitch-option",          "",      "act set-helix-pitch-fixed", "" },
    { "color",                        "",      "act set-group-color", "" },
    { "opacity",                      "",      "act set-group-opacity", "" },
    { "change-group-option",          "",      "act set-group-option; act set-group-combine", "" },
    { "change-group-show",            "",      "act set-group-show", "" },
    { "allow-redundant",              "",      "act set-group-option", "allow-redundant on" },

    // What's in the sketch: requests, entities and constraints.
    { "hover-request",                "",      "hover", "" },
    { "hover-entity",                 "",      "hover", "" },
    { "hover-constraint",             "",      "hover", "" },
    { "select-request",               "",      "select", "r:<request>" },
    { "select-entity",                "",      "select", "e:<entity>" },
    { "select-constraint",            "",      "select", "c:<constraint>" },
    { "unselect-all",                 "",      "command unselect-all", "" },
    { "edit-ttf-text",                "",      "act set-text", "" },
    { "toggle-ttf-kerning",           "",      "act set-text-kerning", "" },
    { "set-ttf-font",                 "",      "act set-text-font", "" },
    { "edit-constraint-value",        "",      "set", "c:<constraint> <value>" },
    { "toggle-constraint-reference",  "",      "act set-reference", "" },
    { "constraint-toggle-reference",  "",      "act set-reference", "" },
    { "constraint-toggle-watched",    "",      "act set-watched", "" },
    { "constraint-toggle-design-var", "",      "act set-design-variable", "" },
    { "constraint-signed",            "",      "act set-signed", "" },
    { "constraint-show-as-radius",    "",      "act set-show-as-radius", "" },
    { "constraint-flip-joint",        "",      "act flip-joint", "" },
    { "change-constraint-alias",      "",      "act set-alias", "" },
    { "change-constraint-limit",      "",      "act set-limit", "" },
    { "change-constraint-unc",        "",      "act set-uncertainty", "" },
    { "delete-constraint",            "",      "act delete-constraint", "" },
    { "toggle-following",             "",      "act set-following", "" },
    { "nudge-constraint",             "",      "act nudge", "c:<constraint> +|-" },
    { "select-rigid-body",            "",      "act select-rigid-body", "" },
    { "step-dim-finish",              "",      "edit step-dim-finish", "" },
    { "step-dim-steps",               "",      "edit step-dim-steps", "" },
    { "step-dim-go",                  "",      "act step-dimension", "" },
    { "change-paste-transformed",     "trs",   "edit paste-times-repeated; edit paste-angle; "
                                               "edit paste-scale; act paste-transformed", "" },
    { "change-paste-transformed",     "f",     "act paste-transformed", "mirror on|off" },
    { "paste-transformed",            "",      "act paste-transformed", "" },
    { "change-tangent-arc",           "",      "edit tangent-arc-radius", "" },
    { "image-fit",                    "",      "act image-fit", "" },

    // Styles.
    { "show-list-of-styles",          "",      "click", "shows the list of styles" },
    { "show-style-info",              "",      "click", "shows the style's page" },
    { "delete-style",                 "",      "act delete-style", "" },
    { "change-style-pattern-type",    "",      "act set-style-stipple", "" },
    { "change-style-yes-no",          "wWgG",  "act set-style-units", "" },
    { "change-style-yes-no",          "evf",   "act set-style-option", "" },
    { "change-style-yes-no",          "LHRBVT", "act set-style-text-origin", "" },
    { "create-custom-style",          "",      "act new-style", "" },
    { "load-factory-default-styles",  "",      "act factory-default-styles", "" },
    { "assign-selection-to-style",    "",      "act assign-style", "" },
    { "change-style-name",            "",      "act rename-style", "" },
    { "change-style-metric",          "",      "act set-style-size", "" },
    { "change-style-text-angle",      "",      "edit style-text-angle", "" },
    { "change-style-color",           "",      "act set-style-color", "" },
    { "change-background-color",      "",      "edit background-color", "" },

    // The configuration, and the view.
    { "show-configuration",           "",      "click", "shows the configuration page" },
    { "show-edit-view",               "",      "click", "shows the view's page" },
    { "go-to-website",                "",      "user", "it opens the web browser" },
    { "change-light-direction",       "",      "edit light-direction", "" },
    { "change-light-intensity",       "",      "edit light-intensity", "" },
    { "change-light-ambient",         "",      "edit light-ambient", "" },
    { "change-color",                 "",      "edit color", "" },
    { "change-chord-tolerance",       "",      "act set-chord-tolerance", "" },
    { "change-export-chord-tolerance", "",     "act set-chord-tolerance", "<percent> export" },
    { "change-max-segments",          "",      "act set-max-segments", "" },
    { "change-export-max-segments",   "",      "act set-max-segments", "<segments> export" },
    { "change-camera-tangent",        "",      "config perspective-factor", "" },
    { "change-grid-spacing",          "",      "config grid-spacing", "" },
    { "change-explode-distance",      "",      "config explode-distance", "" },
    { "change-digits-after-decimal",  "",      "config digits-mm; config digits-inch", "" },
    { "change-digits-after-decimal-degree", "", "config digits-degree", "" },
    { "change-use-si-prefixes",       "",      "config si-prefixes", "" },
    { "change-export-scale",          "",      "edit export-scale", "" },
    { "change-export-offset",         "",      "edit export-offset", "" },
    { "change-canvas-size",           "",      "edit canvas-size", "" },
    { "change-canvas-size-auto",      "",      "config canvas-size-auto", "" },
    { "change-g-code-parameter",      "",      "edit g-code-depth; edit g-code-safe-height; "
                                               "edit g-code-passes; edit g-code-feed; "
                                               "edit g-code-plunge-feed", "" },
    { "change-autosave-interval",     "",      "edit autosave-interval", "" },
    { "change-find-constraint-timeout", "",    "config redundant-timeout", "" },
    { "change-animation-speed",       "",      "config animation-speed", "" },
    { "change-arc-dim-default",       "",      "config arc-dimension-diameter", "" },
    { "change-show-full-file-path",   "",      "config show-full-file-path", "" },
    { "change-fix-export-colors",     "",      "config fix-export-colors", "" },
    { "change-export-background-color", "",    "config export-background-color", "" },
    { "change-back-faces",            "",      "config back-faces", "" },
    { "change-show-contour-areas",    "",      "config show-contour-areas", "" },
    { "change-check-closed-contour",  "",      "config check-closed-contour", "" },
    { "change-camera-nav",            "",      "config camera-navigation", "" },
    { "change-turntable-nav",         "",      "config turntable-navigation", "" },
    { "change-immediately-edit-dimension", "", "config edit-new-dimensions", "" },
    { "change-automatic-line-constraints", "", "config automatic-line-constraints", "" },
    { "change-pwl-curves",            "",      "config export-pwl-curves", "" },
    { "change-shaded-triangles",      "",      "config export-shaded-triangles", "" },
    { "change-nudge",                 "",      "config nudge-angle; config nudge-length", "" },
    { "change-stream-dimensions",     "",      "user", "it listens on the network, as the "
                                                       "bridge does" },
    { "change-stream-port",           "",      "user", "it's where the network listens" },
    { "change-bridge",                "",      "user", "the bridge's own setting" },
    { "change-bridge-port",           "",      "user", "the bridge's own port" },
    { "change-bridge-config",         "",      "user", "whether tools may change the settings "
                                                       "is the user's to say" },
    { "change-view-scale",            "",      "view", "set scale <s>" },
    { "change-view-origin",           "",      "view", "set offset <x> <y> <z>" },
    { "change-view-projection",       "",      "view", "set projRight ... projUp ..." },
    { "change-view-to-full-scale",    "",      "view", "full-scale" },

    // Poses, and what the moves do.
    { "pose-mode",                    "",      "act set-pose-mode", "" },
    { "pose-teach",                   "",      "act teach-pose", "" },
    { "pose-next",                    "t",     "act teach-pose", "g:<group> next" },
    { "pose-next",                    "s",     "act edit-pose", "g:<group> done" },
    { "pose-go",                      "",      "act go-to-pose", "" },
    { "pose-edit",                    "",      "act edit-pose", "" },
    { "pose-info",                    "",      "click", "shows the pose's page" },
    { "pose-add-drivers",             "",      "act add-pose-drivers", "" },
    { "pose-alias",                   "",      "act set-pose-alias", "" },
    { "pose-linking",                 "",      "act link-pose; act unlink-pose", "" },
    { "pose-step",                    "",      "act step-pose", "" },
    { "pose-play",                    "",      "act play", "" },
    { "pose-loop",                    "",      "act play-loop", "" },
    { "pose-change-s",                "",      "edit pose-s", "" },
    { "pose-change-steps",            "",      "act set-pose-steps", "" },
    { "pose-preview",                 "",      "act preview-paths", "" },
    { "pose-select-moving",           "",      "act select-moving", "" },
    { "pose-insert",                  "",      "act insert-pose", "" },
    { "pose-delete",                  "",      "act delete-pose", "" },
    { "pose-lock",                    "",      "act lock-pose", "" },
    { "pose-tick",                    "",      "act tick-pose", "" },
    { "pose-untick-all",              "",      "act untick-poses", "" },
    { "pose-copy-ticked",             "a",     "act copy-pose-to-ticked", "g:<group> all" },
    { "pose-copy-ticked",             "w",     "act copy-pose-to-ticked", "g:<group> e:<point> [e:<line>]" },
    { "pose-unpin",                   "",      "act unpin-pose", "g:<group> <pose> e:<entity>" },
    { "pose-state",                   "",      "act set-pose-state", "" },
    { "pose-defines",                 "",      "act set-pose-defines", "" },
    { "pose-soft",                    "",      "act set-pose-soft", "" },
    { "toggle-pose-locked",           "",      "act lock-against-shaping", "" },
    { "pose-envelope",                "l",     "act envelope", "" },
    { "pose-envelope",                "b",     "act envelope-per-body", "" },
    { "pose-change-time",             "",      "act move-time", "" },
    { "pose-change-speed",            "",      "act play-speed", "" },
    { "pose-hide-others",             "",      "act set-pose-hide-others", "" },
    { "hide-unaliased",               "",      "act set-hide-unaliased", "" },
    { "follow-point",                 "",      "act follow-point", "e:<point> on|off" },
    { "show-motion",                  "",      "click", "shows the motion window" },
    { "motion-set",                   "s",     "act switch-motion-set", "" },
    { "motion-set",                   "nc",    "act new-motion-set", "" },
    { "motion-set",                   "x",     "act delete-motion-set", "" },
    { "motion-set",                   "o",     "act other-motion-sets", "" },
    { "motion-set",                   "t",     "act set-motion-set-test", "" },
    { "motion-set",                   "r",     "act rename-motion-set", "" },
    { "drive-set",                    "s",     "act switch-drive-set", "" },
    { "drive-set",                    "n",     "act new-drive-set", "" },
    { "drive-set",                    "m",     "act set-drive-set-dimensions", "" },
    { "drive-set",                    "r",     "act rename-drive-set", "" },
    { "drive-set",                    "x",     "act delete-drive-set", "" },
    { "drive-set",                    "f",     "act shake-freedoms", "g:<group> <set>" },
    { "overlap-side",                 "",      "act set-overlap-side", "c:<rule> first|second part|curve|body" },
    { "overlap-reshapes",             "",      "act set-overlap-reshapes", "" },
    { "overlap-push-clear",           "",      "act push-prod-clear", "" },
    { "body-command",                 "r",     "command make-selected-rigid", "" },
    { "body-command",                 "u",     "command unrigid-selected", "" },
    { "body-command",                 "d",     "command fully-dimension-selected", "" },
    { "branch-flips",                 "f",     "command find-branch-flips-of-selected", "" },
    { "branch-flips",                 "np",    "act branch-arrangement", "next|previous" },
    { "branch-flips",                 "x",     "act make-branch-flip", "<n>, from 1" },
    { "branch-flips",                 "e",     "act branch-flips-every-pose", "" },
    { "obstacle-kind",                "",      "act set-obstacle-kind", "" },
    { "change-obstacle-clearance",    "",      "act set-obstacle-clearance", "" },
    { "change-obstacle-goal",         "",      "act set-obstacle-goal", "" },
    { "change-default-clearance",     "",      "act set-default-clearance", "" },

    // The motion window.
    { "tab",                          "",      "click", "shows the tab" },
    { "guide",                        "",      "user", "it opens the web browser" },
    { "change-speed",                 "",      "act play-speed", "" },
    { "change-time-now",              "",      "act go-to-time", "" },
    { "change-move-time",             "",      "act move-time", "" },
    { "change-ramp",                  "",      "act move-ramp", "" },
    { "change-blend",                 "",      "act blend", "" },
    { "change-jerk",                  "",      "act move-shape", "" },
    { "change-limit",                 "",      "act dimension-limit", "" },
    { "change-peak",                  "",      "act dimension-peak", "" },
    { "change-point-limit",           "",      "act point-limit", "" },
    { "change-point-peak",            "",      "act point-peak", "" },
    { "export",                       "",      "act export-trajectory", "" },
    { "export-as",                    "",      "act export-trajectory-as", "" },
    { "export-analysis",              "",      "act export-analysis", "" },
    { "analysis-set",                 "",      "act set-motion-set-test", "" },
    { "analysis-video",               "",      "act analysis-video", "" },
    { "change-singular-below",        "",      "act near-singular-below", "" },
    { "paths-as-splines",             "",      "act paths-as-splines", "" },
    { "change-export-every",          "",      "act export-every", "" },
    { "unc-track",                    "",      "act track-uncertainty", "" },
    { "unc-untrack",                  "",      "act untrack-uncertainty", "" },
    { "unc-hide",                     "",      "act uncertainty-shown", "" },
    { "mark-selected",                "",      "act set-design-variable", "c:<dimension> on" },
    { "unmark",                       "",      "act set-design-variable", "c:<dimension> off" },
    { "change-design-value",          "",      "act design-value", "" },
    { "sweep-other",                  "",      "act sweep", "" },
    { "sweep-from",                   "",      "edit sweep-from", "" },
    { "sweep-to",                     "",      "edit sweep-to", "" },
    { "sweep-count",                  "",      "edit sweep-count", "" },
    { "sweep-run",                    "",      "act sweep; act stop-sweep", "" },
    { "sweep-apply",                  "",      "act apply-sweep", "" },
    { "sweep-clear",                  "",      "act clear-sweep", "" },
    { "sweep-every-set",              "",      "act sweep-every-set", "" },
    { "sweep-gap-other",              "",      "act sweep-gap-against", "" },
    { "sweep-gap-find",               "",      "act find-sweep-gap", "" },
    { "sweep-gap-mouse",              "",      "act sweep-gap-under-mouse", "" },
    { "sweep-gap-clear",              "",      "act clear-sweep-gap", "" },
    { "sweep-gap-every-set",          "",      "act sweep-gap-every-set", "" },
    { "watch-selected",               "",      "act set-watched", "c:<dimension> on" },
    { "unwatch",                      "",      "act set-watched", "c:<dimension> off" },
    { "clearance-selected",           "",      "act watch-clearance", "" },
    { "show-overlay",                 "",      "act overlay", "" },
    { "remove-overlay",               "",      "act remove-overlay", "" },
    { "hover-obstacle",               "",      "hover", "" },
    { "select-obstacle",              "",      "select", "e:<entity>" },
    { "hover-clearance-body",         "",      "hover", "" },
    { "select-clearance-body",        "",      "act select-clearance-body", "" },
    { "clearance-go",                 "",      "act go-to-least-clearance", "" },
    { "clearance-open",               "",      "click", "shows, or hides, what's under it" },
    { "clearance-shown",              "",      "act clearances-shown", "" },
    { "push-to-goals",                "",      "act push-to-goals", "" },
    { "motion-change-obstacle-goal",  "",      "edit clearance-goal", "" },
    { "change-obstacle-clearance-here", "",    "edit clearance-of", "" },
};
const size_t operationCount = sizeof(operations) / sizeof(operations[0]);

// What's done over the sketch, with the mouse and the keys, by name.
const Gesture gestures[] = {
    { "mouse move",         "hovers what's there" },
    { "mouse click",        "selects what's there, or puts a point there with a tool" },
    { "mouse double-click", "edits the dimension there" },
    { "mouse drag",         "drags what's there, as the user would" },
    { "mouse wheel",        "the wheel turned there: zooms about there, or sizes the push brush" },
    { "mouse path",         "pressed at the first point, dragged through each in turn, let go at "
                            "the last: a stroke" },
    { "mouse select-box",   "a drag from over nothing, selecting what's in the box" },
    { "mouse drag-label",   "a dimension's label dragged from where it's drawn to there" },
    { "mouse brush",        "the push brush, of that radius, stroked through the points" },
    { "key",                "a key pressed in the sketch's window" },
    { "context-menu",       "the menu the right button opens, and what's chosen from it" },
    { "view",               "the view: turned, panned, zoomed, fitted" },
};
const size_t gestureCount = sizeof(gestures) / sizeof(gestures[0]);

bool VerbOperations(const Args &args, std::string *result, std::string *why) {
    if(args.size() > 1) {
        *why = "operations, or operations <link id>, as textwindow's links have them";
        return false;
    }
    // Of one link, as `pose-teach:20001` or `show-groups-special.c:0`: the
    // name, and which of what it does, as its id has them.
    std::string name, which;
    if(args.size() == 1) {
        name = args[0].substr(0, args[0].find(':'));
        size_t dot = name.find('.');
        if(dot != std::string::npos) {
            which = name.substr(dot + 1);
            name  = name.substr(0, dot);
        }
    }
    std::vector<std::string> items;
    for(const Operation &o : operations) {
        if(!name.empty() && name != o.link) continue;
        if(!which.empty() && o.which[0] != '\0' && which.size() == 1 &&
           !strchr(o.which, which[0])) {
            continue;
        }
        items.push_back(Object()
            .Add("link", Quote(o.link))
            .Add("which", Quote(o.which))
            .Add("how", Quote(o.how))
            .Add("note", Quote(o.note))
            .Done());
    }
    if(!name.empty() && items.empty()) {
        *why = "there's no link named " + name + "; operations lists them";
        return false;
    }
    if(!name.empty()) {
        *result = Array(items);
        return true;
    }
    std::vector<std::string> mouse;
    for(const Gesture &g : gestures) {
        mouse.push_back(Object()
            .Add("name", Quote(g.name))
            .Add("about", Quote(g.about))
            .Done());
    }
    *result = Object()
        .Add("links", Array(items))
        .Add("commands", Quote("every menu command, by `command <name>`; `commands` lists them"))
        .Add("mouse", Array(mouse))
        .Done();
    return true;
}

}
}
