//-----------------------------------------------------------------------------
// The bridge: actions on styles. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"
#include "actions.h"

namespace SolveSpace {
namespace ForTool {

namespace {

//-----------------------------------------------------------------------------
// What an action's given, and what it answers
//-----------------------------------------------------------------------------

// How an action's used, said, if what's wrong isn't said already.
bool Usage(const char *name, std::string *why) {
    if(!why->empty()) return false;
    for(size_t i = 0; i < styleActions.n; i++) {
        const Action &a = styleActions.action[i];
        if(strcmp(a.name, name) == 0) *why = std::string("act ") + a.name + " " + a.params;
    }
    return false;
}

// A style, as s:<hex>, as its name on the screen begins: one that's there,
// or one of those every sketch has, which is made when it's first wanted.
bool StyleAt(const Args &args, size_t i, hStyle *hs, std::string *why) {
    if(i >= args.size()) return false;
    const std::string &s = args[i];
    if(s.size() < 3 || s[0] != 's' || s[1] != ':') return false;
    char *end;
    unsigned long n = strtoul(s.c_str() + 2, &end, 16);
    if(*end != '\0' || n == 0 || n > 0xFFFFFFFFul) return false;
    hs->v = (uint32_t)n;
    if(!StyleThere(*hs)) {
        *why = "there's no " + s;
        return false;
    }
    return true;
}

// Refused for one every sketch has, whose page doesn't offer it.
bool OfferedForStyle(hStyle hs, const char *what, std::string *why) {
    if(hs.v >= Style::FIRST_CUSTOM) return true;
    *why = ssprintf("s:%x is one every sketch has, whose page doesn't offer %s", hs.v, what);
    return false;
}

bool OnOff(const Args &args, size_t i, bool *on) {
    if(i >= args.size() || (args[i] != "on" && args[i] != "off")) return false;
    *on = (args[i] == "on");
    return true;
}

// What's left, from there, as one text, with a space between each.
std::string Rest(const Args &args, size_t from) {
    std::string text;
    for(size_t i = from; i < args.size(); i++) text += (i > from ? " " : "") + args[i];
    return text;
}

// The stipple patterns, as StipplePattern has them, lower-case with dashes.
const char *stipples[] = {
    "continuous", "short-dash", "dash", "long-dash", "dash-dot", "dash-dot-dot", "dot",
    "freehand", "zigzag",
};
static_assert(sizeof(stipples) / sizeof(stipples[0]) == (size_t)StipplePattern::LAST + 1,
              "a name for each stipple pattern");

std::string Colour(RgbaColor rgb) {
    return Quote(ssprintf("#%02x%02x%02x", rgb.red, rgb.green, rgb.blue));
}

// As the Property Browser's actions on styles answer it; and what the page's
// choices that these take are, as they take them.
std::string Described(hStyle hs) {
    Style *s = Style::Get(hs);
    bool px = (s->widthAs == Style::UnitsAs::PIXELS),
         textPx = (s->textHeightAs == Style::UnitsAs::PIXELS);
    uint32_t o = (uint32_t)s->textOrigin;
    const char *across = (o & (uint32_t)Style::TextOrigin::LEFT)  ? "left" :
                         (o & (uint32_t)Style::TextOrigin::RIGHT) ? "right" : "center",
               *up     = (o & (uint32_t)Style::TextOrigin::BOT)   ? "bottom" :
                         (o & (uint32_t)Style::TextOrigin::TOP)   ? "top" : "middle";
    uint32_t stipple = (uint32_t)s->stippleType;
    return Object()
        .Add("h", Quote(ssprintf("s:%x", hs.v)))
        .Add("kind", Quote("style"))
        .Add("name", Quote(s->name))
        .Add("desc", Quote(s->DescriptionString()))
        .Add("width", Number(s->width))
        .Add("widthUnits", Quote(px ? "pixels" : "mm"))
        .Add("textHeight", Number(s->textHeight))
        .Add("textHeightUnits", Quote(textPx ? "pixels" : "mm"))
        .Add("stipplePeriod", Number(s->stippleScale))
        .Add("color", Colour(s->color))
        .Add("fillColor", Colour(s->fillColor))
        .Add("stipple", Quote(stipple <= (uint32_t)StipplePattern::LAST ? stipples[stipple]
                                                                         : "continuous"))
        .Add("exportable", Boolean(s->exportable))
        .Add("visible", Boolean(s->visible))
        .Add("filled", Boolean(s->filled))
        .Add("textOrigin", Array({ Quote(across), Quote(up) }))
        .Done();
}

bool Done(hStyle hs, std::string *result) {
    *result = Described(hs);
    return true;
}

//-----------------------------------------------------------------------------
// Styles
//-----------------------------------------------------------------------------

bool DeleteStyle(const Args &args, std::string *result, std::string *why) {
    hStyle hs;
    if(args.size() != 1 || !StyleAt(args, 0, &hs, why)) return Usage("delete-style", why);
    if(!OfferedForStyle(hs, "deleting it", why)) return false;
    if(!Act::DeleteStyle(hs)) return false;
    *result = Object()
        .Add("h", Quote(ssprintf("s:%x", hs.v)))
        .Add("kind", Quote("style"))
        .Add("deleted", Boolean(true))
        .Done();
    return true;
}

bool SetStyleStipple(const Args &args, std::string *result, std::string *why) {
    hStyle hs;
    if(args.size() != 2 || !StyleAt(args, 0, &hs, why)) return Usage("set-style-stipple", why);
    for(uint32_t i = 0; i <= (uint32_t)StipplePattern::LAST; i++) {
        if(args[1] != stipples[i]) continue;
        if(!Act::SetStyleStipple(hs, (StipplePattern)i)) return false;
        return Done(hs, result);
    }
    return Usage("set-style-stipple", why);
}

bool SetStyleOption(const Args &args, std::string *result, std::string *why) {
    using Act::StyleOption;
    hStyle hs;
    bool on;
    if(args.size() != 3 || !StyleAt(args, 0, &hs, why) || !OnOff(args, 2, &on)) {
        return Usage("set-style-option", why);
    }
    StyleOption option;
    if(args[1] == "exportable") {
        option = StyleOption::EXPORTABLE;
    } else if(args[1] == "visible") {
        option = StyleOption::VISIBLE;
    } else if(args[1] == "filled") {
        option = StyleOption::FILLED;
    } else {
        return Usage("set-style-option", why);
    }
    // Whether it's exported, for every style; the others, as its page
    // offers them, only for a custom one.
    if(option == StyleOption::VISIBLE && !OfferedForStyle(hs, "whether it's shown", why)) {
        return false;
    }
    if(option == StyleOption::FILLED && !OfferedForStyle(hs, "filling its contours", why)) {
        return false;
    }
    if(!Act::SetStyleOption(hs, option, on)) return false;
    return Done(hs, result);
}

// At the view's zoom, or that given; which it's answered with, as a sandbox's
// journal records it, so that it's done the same at any zoom.
bool SetStyleUnits(const Args &args, std::string *result, std::string *why) {
    hStyle hs;
    if((args.size() != 3 && args.size() != 4) || !StyleAt(args, 0, &hs, why) ||
       (args[1] != "width" && args[1] != "text-height") ||
       (args[2] != "mm" && args[2] != "pixels")) {
        return Usage("set-style-units", why);
    }
    double scale = SS.GW.scale;
    if(args.size() == 4) {
        char *end;
        scale = strtod(args[3].c_str(), &end);
        if(args[3].empty() || *end != '\0' || !std::isfinite(scale) || scale <= 0) {
            *why = "the zoom, '" + args[3] + "', is a number of pixels to the mm, more than 0";
            return false;
        }
    }
    if(!OfferedForStyle(hs, "its units", why)) return false;
    Style::UnitsAs units = (args[2] == "mm") ? Style::UnitsAs::MM : Style::UnitsAs::PIXELS;
    if(!Act::SetStyleUnits(hs, args[1] == "text-height", units, scale)) return false;
    // The style, as the others answer it, and the zoom.
    *result = Described(hs);
    result->insert(result->size() - 1, ", \"scale\": " + ssprintf("%.17g", scale));
    return true;
}

bool SetStyleTextOrigin(const Args &args, std::string *result, std::string *why) {
    using Act::TextAlign;
    static const struct {
        const char *name;
        TextAlign   align;
    } aligns[] = {
        { "left",   TextAlign::LEFT },   { "center", TextAlign::CENTER },
        { "right",  TextAlign::RIGHT },  { "bottom", TextAlign::BOTTOM },
        { "middle", TextAlign::MIDDLE }, { "top",    TextAlign::TOP },
    };
    hStyle hs;
    if(args.size() != 2 || !StyleAt(args, 0, &hs, why)) {
        return Usage("set-style-text-origin", why);
    }
    for(const auto &a : aligns) {
        if(args[1] != a.name) continue;
        if(!OfferedForStyle(hs, "where its text is put from", why)) return false;
        if(!Act::SetStyleTextOrigin(hs, a.align)) return false;
        return Done(hs, result);
    }
    return Usage("set-style-text-origin", why);
}

bool NewStyle(const Args &args, std::string *result, std::string *why) {
    hStyle made = {};
    if(!Act::NewStyle(Rest(args, 0), &made)) return false;
    return Done(made, result);
}

bool FactoryDefaultStyles(const Args &args, std::string *result, std::string *why) {
    if(!args.empty()) return Usage("factory-default-styles", why);
    // The background, which they make black, is the user's setting, as
    // config's are; left as it is, unless it's black already.
    if(!SS.backgroundColor.Equals(RGBi(0, 0, 0)) && !SS.bridge.headless &&
       !ToolsMaySetConfig()) {
        *why = "the user's settings are left to them, the background's colour too, which the "
               "factory defaults make black: Configuration, \"and change these settings\", is "
               "off";
        return false;
    }
    if(!Act::LoadFactoryDefaultStyles()) return false;
    std::vector<std::string> styles;
    for(const Style::Default *d = &Style::Defaults[0]; d->h.v; d++) {
        styles.push_back(Described(d->h));
    }
    *result = Array(styles);
    return true;
}

bool AssignStyle(const Args &args, std::string *result, std::string *why) {
    hStyle hs = {};
    if(args.empty()) return Usage("assign-style", why);
    if(args[0] != "none") {
        if(!StyleAt(args, 0, &hs, why)) return Usage("assign-style", why);
        // As the menu the right button opens has them: a custom style, or none.
        if(!OfferedForStyle(hs, "giving it to what's drawn", why)) return false;
    }
    std::vector<GraphicsWindow::Selection> list;
    if(!Selectable(Args(args.begin() + 1, args.end()), &list, why)) return false;
    GraphicsWindow &gw = SS.GW;
    // Those given, selected in place of what is, as the user would select
    // them first; but put back if none of them can be given a style.
    std::vector<GraphicsWindow::Selection> was;
    for(const GraphicsWindow::Selection &s : gw.selection) was.push_back(s);
    if(!list.empty()) {
        gw.ClearSelection();
        for(GraphicsWindow::Selection &s : list) {
            if(!gw.IsSelected(&s)) gw.MakeSelected(&s);
        }
    }
    gw.GroupSelection();
    std::vector<std::string> items;
    bool derived = false;
    for(int i = 0; i < gw.gs.entities; i++) {
        Entity *e = SK.GetEntity(gw.gs.entity[i]);
        if(!e->IsStylable()) continue;
        // Not what's derived from another, which can't be given it, but
        // what's linked in, which can.
        Group *g = SK.group.FindByIdNoOops(e->group);
        if(e->h.isFromRequest() || (g && g->type == Group::Type::LINKED)) {
            items.push_back(Item(e));
        } else {
            derived = true;
        }
    }
    for(int i = 0; i < gw.gs.constraints; i++) {
        Constraint *c = SK.GetConstraint(gw.gs.constraint[i]);
        if(c->IsStylable()) items.push_back(Item(c));
    }
    // Refused if any of it's derived, rather than given to the rest, as the
    // menu does, and failed by the error it says for what's derived.
    if(gw.gs.stylables == 0 || derived) {
        if(!list.empty()) {
            gw.ClearSelection();
            for(GraphicsWindow::Selection &s : was) gw.MakeSelected(&s);
        }
        SelectionChanged();
        *why = derived      ? "what's derived from another can't be given a style: give it "
                              "to what it's derived from"
             : list.empty() ? "nothing that's selected can be given a style: lines, curves "
                              "and comments can, as the menu the right button opens has it"
                            : "none of those can be given a style: lines, curves and "
                              "comments can";
        return false;
    }
    if(!Act::AssignStyle(hs)) return false;
    *result = Object()
        .Add("style", hs.v ? Described(hs) : std::string("null"))
        .Add("given", Array(items))
        .Done();
    return true;
}

const Action styleList[] = {
    { "delete-style",           "s:<style>",
      "deletes a custom style; what's drawn in it is drawn as it would be without it",
      DeleteStyle },
    { "set-style-stipple",      "s:<style> continuous|short-dash|dash|long-dash|dash-dot|"
                                "dash-dot-dot|dot|freehand|zigzag",
      "a style's stipple pattern", SetStyleStipple },
    { "set-style-option",       "s:<style> exportable|visible|filled on|off",
      "whether what's in a style is exported, shown on the screen, or its contours filled; "
      "but for exportable, only of a custom style", SetStyleOption },
    { "set-style-units",        "s:<style> width|text-height mm|pixels [<pixels per mm>]",
      "whether a custom style's line width and stipple period, or its text height, are in mm "
      "or pixels, kept the size they're drawn at the view's zoom, or the zoom given; answered "
      "with the zoom", SetStyleUnits },
    { "set-style-text-origin",  "s:<style> left|center|right|bottom|middle|top",
      "where a custom style's text is put from, across or up", SetStyleTextOrigin },
    { "new-style",              "[<name>]",
      "a new custom style, named new-custom-style if no name's given; answers it", NewStyle },
    { "factory-default-styles", "",
      "the styles every sketch has, as they're first given, and the background black; "
      "answers them", FactoryDefaultStyles },
    { "assign-style",           "s:<style>|none [<handle> ...]",
      "what's selected, or with handles those, given a custom style, or none, as the menu the "
      "right button opens does it; answers the style and what was given it", AssignStyle },
};

}

const Actions styleActions = { styleList, sizeof(styleList) / sizeof(styleList[0]) };

}
}
