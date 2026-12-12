//-----------------------------------------------------------------------------
// The bridge: the Property Browser's actions. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"
#include "actions.h"

namespace SolveSpace {
namespace ForTool {

//-----------------------------------------------------------------------------
// What an action's given
//-----------------------------------------------------------------------------

// How an action's used, said, if what's wrong isn't said already.
static bool Usage(const char *name, std::string *why) {
    if(!why->empty()) return false;
    for(size_t i = 0; i < propertyActions.n; i++) {
        const Action &a = propertyActions.action[i];
        if(strcmp(a.name, name) == 0) *why = std::string("act ") + a.name + " " + a.params;
    }
    return false;
}

static bool HandleAt(const Args &args, size_t i, char kind, uint32_t *v) {
    char k;
    return i < args.size() && ParseHandle(args[i], &k, v) && k == kind;
}

static bool GroupAt(const Args &args, size_t i, Group **g, std::string *why) {
    uint32_t v;
    if(!HandleAt(args, i, 'g', &v)) return false;
    *g = SK.group.FindByIdNoOops(hGroup{ v });
    if(!*g) *why = "there's no " + args[i];
    return *g != NULL;
}

static bool ConstraintAt(const Args &args, size_t i, Constraint **c, std::string *why) {
    uint32_t v;
    if(!HandleAt(args, i, 'c', &v)) return false;
    *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!*c) *why = "there's no " + args[i];
    return *c != NULL;
}

static bool RequestAt(const Args &args, size_t i, Request **r, std::string *why) {
    uint32_t v;
    if(!HandleAt(args, i, 'r', &v)) return false;
    *r = SK.request.FindByIdNoOops(hRequest{ v });
    if(!*r) *why = "there's no " + args[i];
    return *r != NULL;
}

// A style, as s:<hex>, as its name on the screen begins: one that's there,
// or one of those every sketch has, which is made when it's first wanted.
static bool StyleAt(const Args &args, size_t i, hStyle *hs, std::string *why) {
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
static bool OfferedForStyle(hStyle hs, const char *what, std::string *why) {
    if(hs.v >= Style::FIRST_CUSTOM) return true;
    *why = ssprintf("s:%x is one every sketch has, whose page doesn't offer %s", hs.v, what);
    return false;
}

static bool OnOff(const Args &args, size_t i, bool *on) {
    if(i >= args.size() || (args[i] != "on" && args[i] != "off")) return false;
    *on = (args[i] == "on");
    return true;
}

// What's left, from there, as one text, with a space between each.
static std::string Rest(const Args &args, size_t from) {
    std::string text;
    for(size_t i = from; i < args.size(); i++) text += (i > from ? " " : "") + args[i];
    return text;
}

// The pose of a group named there, by its letter, as B, or its alias.
static bool PoseAt(const Args &args, size_t i, Group *g, int *pose, std::string *why) {
    if(i >= args.size()) return false;
    *pose = SS.FindPose(g->h, args[i]);
    if(*pose < 0) {
        *why = ssprintf("there's no pose %s of g:%x; a pose is named by its letter, as B, "
                        "or its alias", args[i].c_str(), g->h.v);
    }
    return *pose >= 0;
}

// A colour as #rrggbb, or three numbers from 0 to 255; or as the edit box
// takes it, three from 0 to 1, with commas.
static bool ColourAt(const Args &args, size_t from, Vector *rgb, std::string *why) {
    std::string typed = Rest(args, from);
    unsigned r, g, b;
    char rest;
    double x[3];
    if(typed.size() == 7 && typed[0] == '#' &&
       sscanf(typed.c_str() + 1, "%2x%2x%2x%c", &r, &g, &b, &rest) == 3) {
        *rgb = Vector::From(r / 255.0, g / 255.0, b / 255.0);
    } else if(typed.find(',') != std::string::npos &&
              sscanf(typed.c_str(), "%lf, %lf, %lf %c", &x[0], &x[1], &x[2], &rest) == 3) {
        *rgb = Vector::From(x[0], x[1], x[2]);
    } else if(typed.find(',') == std::string::npos &&
              sscanf(typed.c_str(), "%lf %lf %lf %c", &x[0], &x[1], &x[2], &rest) == 3 &&
              x[0] >= 0 && x[0] <= 255 && x[1] >= 0 && x[1] <= 255 && x[2] >= 0 && x[2] <= 255) {
        *rgb = Vector::From(x[0] / 255, x[1] / 255, x[2] / 255);
    } else {
        *why = "a colour is #rrggbb, or r g b, each from 0 to 255, or \"r, g, b\", each "
               "from 0 to 1";
        return false;
    }
    return true;
}

// Refused, if the group's page doesn't offer it.
static bool Offered(Group *g, bool offered, const char *what, std::string *why) {
    if(!offered) *why = ssprintf("g:%x's page doesn't offer %s, for a group of its kind",
                                 g->h.v, what);
    return offered;
}

static bool HasType(Group *g, std::initializer_list<Group::Type> types) {
    return std::find(types.begin(), types.end(), g->type) != types.end();
}

//-----------------------------------------------------------------------------
// What they answer
//-----------------------------------------------------------------------------

static std::string Colour(RgbaColor rgb) {
    return Quote(ssprintf("#%02x%02x%02x", rgb.red, rgb.green, rgb.blue));
}

static bool Done(Group *g, std::string *result) {
    *result = Describe(SK.GetGroup(g->h));
    return true;
}

static bool Done(hConstraint hc, std::string *result) {
    *result = Describe(SK.GetConstraint(hc));
    return true;
}

static std::string Described(hStyle hs) {
    Style *s = Style::Get(hs);
    bool px = (s->widthAs == Style::UnitsAs::PIXELS),
         textPx = (s->textHeightAs == Style::UnitsAs::PIXELS);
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
        .Done();
}

// The settings that change how the sketch is made.
static bool Settings(std::string *result) {
    *result = Object()
        .Add("kind", Quote("configuration"))
        .Add("chordTolerance", Number(SS.chordTol))
        .Add("maxSegments", Number(SS.maxSegments))
        .Add("exportChordTolerance", Number(SS.exportChordTol))
        .Add("exportMaxSegments", Number(SS.exportMaxSegments))
        .Add("obstacleClearance", Number(SS.obstacleClearance))
        .Done();
    return true;
}

//-----------------------------------------------------------------------------
// Groups
//-----------------------------------------------------------------------------

static bool NotReferences(Group *g, std::string *why) {
    if(g->h == Group::HGROUP_REFERENCES) *why = "the references can't be changed so";
    return g->h != Group::HGROUP_REFERENCES;
}

static bool RenameGroup(const Args &args, std::string *result, std::string *why) {
    Group *g;
    if(args.size() < 2 || !GroupAt(args, 0, &g, why)) return Usage("rename-group", why);
    if(!NotReferences(g, why)) return false;
    if(!Act::RenameGroup(g->h, Rest(args, 1))) return false;
    return Done(g, result);
}

static bool DuplicateGroup(const Args &args, std::string *result, std::string *why) {
    Group *g;
    if(args.empty() || args.size() > 2 || !GroupAt(args, 0, &g, why)) {
        return Usage("duplicate-group", why);
    }
    if(!NotReferences(g, why)) return false;
    std::string suffix = (args.size() > 1) ? args[1] : SS.DuplicateSuffix(g->h);
    hGroup made = SS.DuplicateGroup(g->h, suffix);
    if(!made.v) return false;
    *result = Describe(SK.GetGroup(made));
    return true;
}

static bool SetRepeat(const Args &args, std::string *result, std::string *why) {
    Group *g;
    if(args.size() != 2 || !GroupAt(args, 0, &g, why)) return Usage("set-repeat", why);
    if(!Offered(g, HasType(g, { Group::Type::ROTATE, Group::Type::TRANSLATE }),
                "repeating", why)) {
        return false;
    }
    Expr *e = Expr::From(args[1], /*popUpError=*/true);
    if(!e || !Act::SetGroupRepeat(g->h, e->Eval())) return false;
    return Done(g, result);
}

static bool SetGroupScale(const Args &args, std::string *result, std::string *why) {
    Group *g;
    if(args.size() != 2 || !GroupAt(args, 0, &g, why)) return Usage("set-group-scale", why);
    if(!Offered(g, g->type == Group::Type::LINKED, "a scale", why)) return false;
    Expr *e = Expr::From(args[1], /*popUpError=*/true);
    if(!e || !Act::SetGroupScale(g->h, e->Eval())) return false;
    return Done(g, result);
}

static bool SetHelixPitch(const Args &args, std::string *result, std::string *why) {
    Group *g;
    if(args.size() != 2 || !GroupAt(args, 0, &g, why)) return Usage("set-helix-pitch", why);
    if(!Offered(g, g->type == Group::Type::HELIX, "a pitch", why)) return false;
    Expr *e = Expr::From(args[1], /*popUpError=*/true);
    if(!e || !Act::SetHelixPitch(g->h, SS.ExprToMm(e))) return false;
    return Done(g, result);
}

static bool Coloured(Group *g) {
    return HasType(g, { Group::Type::EXTRUDE, Group::Type::LATHE, Group::Type::REVOLVE,
                        Group::Type::HELIX });
}

static bool SetGroupColor(const Args &args, std::string *result, std::string *why) {
    Group *g;
    Vector rgb;
    if(args.size() < 2 || !GroupAt(args, 0, &g, why) || !ColourAt(args, 1, &rgb, why)) {
        return Usage("set-group-color", why);
    }
    if(!Offered(g, Coloured(g), "a colour", why)) return false;
    if(!Act::SetGroupColor(g->h, rgb)) return false;
    return Done(g, result);
}

static bool SetGroupOpacity(const Args &args, std::string *result, std::string *why) {
    Group *g;
    if(args.size() != 2 || !GroupAt(args, 0, &g, why)) return Usage("set-group-opacity", why);
    if(!Offered(g, Coloured(g), "an opacity", why)) return false;
    Expr *e = Expr::From(args[1], /*popUpError=*/true);
    if(!e || !Act::SetGroupOpacity(g->h, e->Eval())) return false;
    return Done(g, result);
}

static bool SetGroupOption(const Args &args, std::string *result, std::string *why) {
    using Act::GroupOption;
    static const struct {
        const char  *name;
        GroupOption  option;
    } options[] = {
        { "two-sided",         GroupOption::TWO_SIDED },
        { "skewed",            GroupOption::SKEWED },
        { "skip-first",        GroupOption::SKIP_FIRST },
        { "suppress-solid",    GroupOption::SUPPRESS_SOLID },
        { "visible",           GroupOption::VISIBLE },
        { "force-to-mesh",     GroupOption::FORCE_TO_MESH },
        { "relax-constraints", GroupOption::RELAX },
        { "allow-redundant",   GroupOption::ALLOW_REDUNDANT },
        { "suppress-dof",      GroupOption::SUPPRESS_DOF },
        { "all-reference",     GroupOption::ALL_REFERENCE },
    };
    Group *g;
    bool on;
    if(args.size() != 3 || !GroupAt(args, 0, &g, why) || !OnOff(args, 2, &on)) {
        return Usage("set-group-option", why);
    }
    const char *name = NULL;
    GroupOption option = GroupOption::VISIBLE;
    for(const auto &o : options) {
        if(args[1] == o.name) {
            name = o.name;
            option = o.option;
        }
    }
    if(!name) return Usage("set-group-option", why);
    if(!NotReferences(g, why)) return false;
    // As the group's page offers each.
    bool offered = true;
    switch(option) {
        case GroupOption::TWO_SIDED:
            offered = HasType(g, { Group::Type::EXTRUDE, Group::Type::ROTATE,
                                   Group::Type::TRANSLATE, Group::Type::REVOLVE,
                                   Group::Type::HELIX });
            break;
        case GroupOption::SKEWED:
            offered = (g->type == Group::Type::EXTRUDE);
            break;
        case GroupOption::SKIP_FIRST:
            offered = HasType(g, { Group::Type::ROTATE, Group::Type::TRANSLATE }) &&
                      g->subtype == Group::Subtype::ONE_SIDED;
            break;
        case GroupOption::SUPPRESS_SOLID:
            offered = Coloured(g) || g->type == Group::Type::LINKED;
            break;
        case GroupOption::FORCE_TO_MESH:
            offered = !g->IsForcedToMeshBySource() && !g->IsTriangleMeshAssembly();
            break;
        default:
            break;
    }
    if(!Offered(g, offered, name, why)) return false;
    if(!Act::SetGroupOption(g->h, option, on)) return false;
    return Done(g, result);
}

static bool SetGroupCombine(const Args &args, std::string *result, std::string *why) {
    static const struct {
        const char       *name;
        Group::CombineAs  how;
    } ways[] = {
        { "union",        Group::CombineAs::UNION },
        { "assemble",     Group::CombineAs::ASSEMBLE },
        { "difference",   Group::CombineAs::DIFFERENCE },
        { "intersection", Group::CombineAs::INTERSECTION },
    };
    Group *g;
    if(args.size() != 2 || !GroupAt(args, 0, &g, why)) return Usage("set-group-combine", why);
    int found = -1;
    for(int i = 0; i < 4; i++) if(args[1] == ways[i].name) found = i;
    if(found < 0) return Usage("set-group-combine", why);
    if(!Offered(g, Coloured(g) || g->type == Group::Type::LINKED, "a solid model", why)) {
        return false;
    }
    if(!Act::SetGroupCombine(g->h, ways[found].how)) return false;
    return Done(g, result);
}

static bool SetGroupShow(const Args &args, std::string *result, std::string *why) {
    static const char *whats[] = { "points", "normals", "construction", "workplanes" };
    static const char *hows[] = { "toolbar", "always", "never" };
    Group *g;
    if(args.size() != 3 || !GroupAt(args, 0, &g, why)) return Usage("set-group-show", why);
    int what = -1, how = -1;
    for(int i = 0; i < 4; i++) if(args[1] == whats[i]) what = i;
    for(int i = 0; i < 3; i++) if(args[2] == hows[i]) how = i;
    if(what < 0 || how < 0) return Usage("set-group-show", why);
    if(!NotReferences(g, why)) return false;
    // Its workplanes only if it has one of its own, as its first entity.
    Entity *wp = SK.entity.FindByIdNoOops(g->h.entity(0));
    if(what == 3 && !Offered(g, wp && wp->IsWorkplane(), "its workplanes", why)) return false;
    int ways[] = { Group::SHOW_AS_TOOLBAR, Group::SHOW_ALWAYS, Group::SHOW_NEVER };
    if(!Act::SetGroupShow(g->h, what, ways[how])) return false;
    return Done(g, result);
}

//-----------------------------------------------------------------------------
// Constraints
//-----------------------------------------------------------------------------

static bool Can(Constraint *c, bool can, const char *what, std::string *why) {
    if(!can) *why = ssprintf("c:%x can't %s", c->h.v, what);
    return can;
}

static bool SetAlias(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    if(args.empty() || !ConstraintAt(args, 0, &c, why)) return Usage("set-alias", why);
    if(!Can(c, c->type != Constraint::Type::COMMENT, "have an alias", why)) return false;
    hConstraint hc = c->h;
    if(!SS.SetConstraintAlias(hc, Rest(args, 1))) {
        if(why->empty()) *why = "the alias wasn't set";
        return false;
    }
    return Done(hc, result);
}

static bool SetLimit(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    if(args.size() < 3 || !ConstraintAt(args, 0, &c, why) ||
       (args[1] != "least" && args[1] != "most")) {
        return Usage("set-limit", why);
    }
    if(!Can(c, c->CanBeLimited(), "have limits", why)) return false;
    std::string typed = Rest(args, 2);
    if(typed == "none") typed = "";
    hConstraint hc = c->h;
    int which = (args[1] == "least") ? Constraint::LIMIT_MIN : Constraint::LIMIT_MAX;
    if(!SS.SetConstraintLimit(hc, which, typed)) return false;
    return Done(hc, result);
}

static bool SetReference(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    bool on;
    if(args.size() != 2 || !ConstraintAt(args, 0, &c, why) || !OnOff(args, 1, &on)) {
        return Usage("set-reference", why);
    }
    if(!Can(c, c->HasLabel() && c->type != Constraint::Type::COMMENT, "be a reference",
            why)) {
        return false;
    }
    hConstraint hc = c->h;
    if(c->reference != on && !Act::SetReference(hc, on)) {
        // Which drive sets say, and that's been said.
        if(why->empty()) *why = "which drive set drives decides whether it does";
        return false;
    }
    return Done(hc, result);
}

static bool SetWatched(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    bool on;
    if(args.size() != 2 || !ConstraintAt(args, 0, &c, why) || !OnOff(args, 1, &on)) {
        return Usage("set-watched", why);
    }
    if(!Can(c, c->CanBeWatched(), "be watched", why)) return false;
    hConstraint hc = c->h;
    if(!Act::SetWatched(hc, on)) return false;
    return Done(hc, result);
}

static bool SetDesignVariable(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    bool on;
    if(args.size() != 2 || !ConstraintAt(args, 0, &c, why) || !OnOff(args, 1, &on)) {
        return Usage("set-design-variable", why);
    }
    if(!Can(c, c->designVar || c->CanBeDesignVariable(), "be a design variable", why)) {
        return false;
    }
    hConstraint hc = c->h;
    if(!Act::SetDesignVariable(hc, on)) return false;
    return Done(hc, result);
}

static bool SetUncertainty(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    if(args.size() < 3 || !ConstraintAt(args, 0, &c, why) ||
       (args[1] != "repeat" && args[1] != "fixed")) {
        return Usage("set-uncertainty", why);
    }
    if(!Can(c, c->CanHaveUncertainty(), "have a ±", why)) return false;
    std::string typed = Rest(args, 2);
    if(typed == "none") typed = "";
    hConstraint hc = c->h;
    if(!SS.SetConstraintUncertainty(hc, args[1] == "fixed", typed)) return false;
    return Done(hc, result);
}

static bool SetActuated(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    bool on;
    if(args.size() != 2 || !ConstraintAt(args, 0, &c, why) || !OnOff(args, 1, &on)) {
        return Usage("set-actuated", why);
    }
    if(!Can(c, c->CanHaveUncertainty(), "be an axis the robot drives", why)) return false;
    hConstraint hc = c->h;
    if(c->IsActuated() != on) SS.ToggleConstraintActuated(hc);
    return Done(hc, result);
}

static bool SetSigned(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    bool on;
    if(args.size() != 2 || !ConstraintAt(args, 0, &c, why) || !OnOff(args, 1, &on)) {
        return Usage("set-signed", why);
    }
    if(!Can(c, c->IsSignedDistance(), "be signed", why)) return false;
    hConstraint hc = c->h;
    if(!Act::SetSigned(hc, on)) return false;
    return Done(hc, result);
}

static bool FlipJoint(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    if(args.size() != 1 || !ConstraintAt(args, 0, &c, why)) return Usage("flip-joint", why);
    if(!Can(c, c->IsJointAngle(), "be flipped, not being a joint angle", why)) return false;
    hConstraint hc = c->h;
    if(!SS.FlipJointDirection(hc)) return false;
    return Done(hc, result);
}

static bool SetPoseState(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    if(args.size() != 2 || !ConstraintAt(args, 0, &c, why)) return Usage("set-pose-state", why);
    int state = (args[1] == "drives") ? Constraint::POSE_DRIVES :
                (args[1] == "held")   ? Constraint::POSE_HELD :
                (args[1] == "free")   ? Constraint::POSE_FREE : -1;
    if(state < 0) return Usage("set-pose-state", why);
    if(!Can(c, c->CanChoosePoseDriver() || state != Constraint::POSE_DRIVES,
            "drive the move, not being one of the dimensions the poses are taught by", why)) {
        return false;
    }
    hConstraint hc = c->h;
    if(!Act::SetPoseState(hc, state)) {
        if(why->empty()) *why = "which drive set drives decides whether it does";
        return false;
    }
    return Done(hc, result);
}

// Of a dimension the poses are taught by, at one of its group's poses.
static bool PoseOfDimension(const Args &args, const char *name, Constraint **c, int *pose,
                            bool *on, std::string *why) {
    if(args.size() != 3 || !ConstraintAt(args, 0, c, why) || !OnOff(args, 2, on)) {
        return Usage(name, why);
    }
    if(!Can(*c, (*c)->CanChoosePoseDriver(),
            "do that, not being one of the dimensions the poses are taught by", why)) {
        return false;
    }
    return PoseAt(args, 1, SK.GetGroup((*c)->group), pose, why);
}

static bool SetPoseDefines(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    int pose;
    bool on;
    if(!PoseOfDimension(args, "set-pose-defines", &c, &pose, &on, why)) return false;
    hConstraint hc = c->h;
    if(!Act::SetPoseDefines(hc, pose, on)) return false;
    // Which, if it's left as it was, isn't done: as for a design variable.
    if(SK.GetConstraint(hc)->DefinesPose(pose) != on) {
        *why = ssprintf("c:%x can't be made %s pose %s", hc.v, on ? "to define" : "not to define",
                        args[1].c_str());
        return false;
    }
    return Done(hc, result);
}

static bool SetPoseSoft(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    int pose;
    bool on;
    if(!PoseOfDimension(args, "set-pose-soft", &c, &pose, &on, why)) return false;
    hConstraint hc = c->h;
    if(!Act::SetPoseSoft(hc, pose, on)) return false;
    // Which, if it's left as it was, isn't done: as at a pose that's locked,
    // or for a dimension locked against drags, as what's said says.
    if(SK.GetConstraint(hc)->SoftAtPose(pose) != on) {
        *why = ssprintf("c:%x can't be made %s at pose %s", hc.v, on ? "soft" : "hard",
                        args[1].c_str());
        return false;
    }
    return Done(hc, result);
}

static bool LockAgainstShaping(const Args &args, std::string *result, std::string *why) {
    Constraint *c;
    bool on;
    if(args.size() != 2 || !ConstraintAt(args, 0, &c, why) || !OnOff(args, 1, &on)) {
        return Usage("lock-against-shaping", why);
    }
    hConstraint hc = c->h;
    if(c->poseLocked != on && !SS.LockAgainstShaping({ hc }, on)) {
        if(why->empty()) *why = ssprintf("c:%x can't be locked against a drag", hc.v);
        return false;
    }
    return Done(hc, result);
}

//-----------------------------------------------------------------------------
// Poses
//-----------------------------------------------------------------------------

static bool SetPoseMode(const Args &args, std::string *result, std::string *why) {
    Group *g;
    bool on;
    if(args.size() != 2 || !GroupAt(args, 0, &g, why) || !OnOff(args, 1, &on)) {
        return Usage("set-pose-mode", why);
    }
    if(!NotReferences(g, why)) return false;
    if(!Act::SetPoseMode(g->h, on)) return false;
    return Done(g, result);
}

static bool TeachPose(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int pose;
    if(args.size() != 2 || !GroupAt(args, 0, &g, why)) return Usage("teach-pose", why);
    if(!NotReferences(g, why)) return false;
    if(args[1] == "next") {
        pose = g->PoseCount();
    } else if(!PoseAt(args, 1, g, &pose, why)) {
        return false;
    }
    SS.TeachPose(g->h, pose);
    return Done(g, result);
}

// Of a group in pose mode, with poses.
static bool PoseOfGroup(const Args &args, size_t n, const char *name, Group **g, int *pose,
                        std::string *why) {
    if(args.size() != n || !GroupAt(args, 0, g, why)) return Usage(name, why);
    return PoseAt(args, 1, *g, pose, why);
}

static bool InPoseMode(Group *g, std::string *why) {
    if(!g->PoseModeActive()) {
        *why = ssprintf("g:%x isn't in pose mode, as the active group, with poses", g->h.v);
    }
    return g->PoseModeActive();
}

static bool GoToPose(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int pose;
    if(!PoseOfGroup(args, 2, "go-to-pose", &g, &pose, why) || !InPoseMode(g, why)) return false;
    if(!Act::GoToPose(g->h, pose)) {
        *why = "it couldn't be moved there";
        return false;
    }
    return Done(g, result);
}

static bool EditPose(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int pose;
    if(args.size() == 2 && args[1] == "done" && GroupAt(args, 0, &g, why)) {
        SS.StopPoseEdit(g->h);
        return Done(g, result);
    }
    if(!PoseOfGroup(args, 2, "edit-pose", &g, &pose, why)) return false;
    if(!g->poseMode) {
        *why = ssprintf("g:%x isn't in pose mode", g->h.v);
        return false;
    }
    SS.EditPose(g->h, pose);
    return Done(g, result);
}

static bool InsertPose(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int pose;
    if(!PoseOfGroup(args, 2, "insert-pose", &g, &pose, why)) return false;
    SS.InsertPose(g->h, pose);
    return Done(g, result);
}

static bool DeletePose(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int pose;
    if(!PoseOfGroup(args, 2, "delete-pose", &g, &pose, why)) return false;
    SS.DeletePose(g->h, pose);
    return Done(g, result);
}

static bool LockPose(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int pose;
    bool on;
    if(!OnOff(args, 2, &on)) return Usage("lock-pose", why);
    if(!PoseOfGroup(args, 3, "lock-pose", &g, &pose, why)) return false;
    SS.SetPoseLocked(g->h, pose, on);
    return Done(g, result);
}

static bool SetPoseAlias(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int pose;
    if(args.size() < 2 || !GroupAt(args, 0, &g, why)) return Usage("set-pose-alias", why);
    if(!PoseAt(args, 1, g, &pose, why)) return false;
    if(!SS.SetPoseAlias(g->h, pose, Rest(args, 2))) {
        if(why->empty()) *why = "the alias wasn't set";
        return false;
    }
    return Done(g, result);
}

static bool LinkPose(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int pose, target;
    if(!PoseOfGroup(args, 3, "link-pose", &g, &pose, why) ||
       !PoseAt(args, 2, g, &target, why)) {
        return false;
    }
    if(!SS.LinkPose(g->h, pose, target)) {
        if(why->empty()) *why = "it wasn't linked";
        return false;
    }
    return Done(g, result);
}

static bool UnlinkPose(const Args &args, std::string *result, std::string *why) {
    Group *g;
    int pose;
    if(!PoseOfGroup(args, 2, "unlink-pose", &g, &pose, why)) return false;
    SS.UnlinkPose(g->h, pose);
    return Done(g, result);
}

static bool SetPoseSteps(const Args &args, std::string *result, std::string *why) {
    Group *g;
    if(args.size() != 2 || !GroupAt(args, 0, &g, why)) return Usage("set-pose-steps", why);
    Expr *e = Expr::From(args[1], /*popUpError=*/true);
    if(!e || !Act::SetPoseSteps(g->h, (int)(e->Eval() + 0.5))) return false;
    return Done(g, result);
}

//-----------------------------------------------------------------------------
// Obstacles
//-----------------------------------------------------------------------------

// By an entity of it, or its request; as its first entity, as its page has it.
static bool ObstacleAt(const Args &args, size_t i, hEntity *he, std::string *why) {
    uint32_t v;
    hRequest hr = {};
    if(HandleAt(args, i, 'e', &v)) {
        hEntity e = { v };
        if(!SK.entity.FindByIdNoOops(e)) {
            *why = "there's no " + args[i];
            return false;
        }
        if(e.isFromRequest()) hr = e.request();
    } else if(HandleAt(args, i, 'r', &v)) {
        hr.v = v;
    } else {
        return false;
    }
    Request *r = SK.request.FindByIdNoOops(hr);
    if(!r || !r->obstacle) {
        *why = args[i] + " isn't of an obstacle, or a work area";
        return false;
    }
    *he = hr.entity(0);
    return true;
}

static bool Done(hEntity he, std::string *result) {
    *result = Describe(SK.GetEntity(he));
    return true;
}

static bool SetObstacleClearance(const Args &args, std::string *result, std::string *why) {
    hEntity he;
    if(args.size() != 2 || !ObstacleAt(args, 0, &he, why)) {
        return Usage("set-obstacle-clearance", why);
    }
    Expr *e = Expr::From(args[1], /*popUpError=*/true);
    if(!e || !Act::SetObstacleClearance(he, SS.ExprToMm(e))) return false;
    return Done(he, result);
}

static bool SetObstacleGoal(const Args &args, std::string *result, std::string *why) {
    hEntity he;
    if(args.size() != 2 || !ObstacleAt(args, 0, &he, why)) {
        return Usage("set-obstacle-goal", why);
    }
    double goal = 0;
    if(args[1] != "none") {
        Expr *e = Expr::From(args[1], /*popUpError=*/true);
        if(!e) return false;
        goal = SS.ExprToMm(e);
    }
    if(!Act::SetObstacleGoal(he, goal)) return false;
    return Done(he, result);
}

static bool SetObstacleKind(const Args &args, std::string *result, std::string *why) {
    uint32_t v;
    if(args.size() != 2 || !HandleAt(args, 0, 'e', &v)) return Usage("set-obstacle-kind", why);
    int kind = (args[1] == "obstacle")  ? Request::OBSTACLE :
               (args[1] == "work-area") ? Request::WORK_AREA :
               (args[1] == "none")      ? 0 : -1;
    if(kind < 0) return Usage("set-obstacle-kind", why);
    hEntity he = { v };
    if(!SK.entity.FindByIdNoOops(he)) {
        *why = "there's no " + args[0];
        return false;
    }
    // As its page has it, by its request's first entity, for a point of it
    // too; and one that isn't either yet made one as the menu command makes
    // it, which the page's choices, being only for what is, don't.
    if(he.isFromRequest()) he = he.request().entity(0);
    Entity *e = SK.entity.FindByIdNoOops(he);
    bool done = false;
    if(e && !e->obstacle) {
        done = (kind == 0) || SS.ToggleObstacles({ he }, kind);
        if(done && kind != 0) SS.GenerateAll();
    } else if(e) {
        done = Act::SetObstacleKind(he, kind);
    }
    if(!done) {
        *why = args[0] + " can't be an obstacle, or a work area";
        return false;
    }
    return Done(he, result);
}

static bool SetDefaultClearance(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("set-default-clearance", why);
    Expr *e = Expr::From(args[0], /*popUpError=*/true);
    if(!e || !Act::SetDefaultClearance(SS.ExprToMm(e))) return false;
    return Settings(result);
}

//-----------------------------------------------------------------------------
// Text, styles, and the configuration
//-----------------------------------------------------------------------------

static bool SetText(const Args &args, std::string *result, std::string *why) {
    Request *r;
    if(args.size() < 2 || !RequestAt(args, 0, &r, why)) return Usage("set-text", why);
    if(r->type != Request::Type::TTF_TEXT) {
        *why = args[0] + " isn't text";
        return false;
    }
    hRequest hr = r->h;
    if(!Act::SetText(hr, Rest(args, 1))) return false;
    *result = Describe(SK.GetRequest(hr));
    return true;
}

static bool RenameStyle(const Args &args, std::string *result, std::string *why) {
    hStyle hs;
    if(args.size() < 2 || !StyleAt(args, 0, &hs, why)) return Usage("rename-style", why);
    if(!OfferedForStyle(hs, "renaming it", why)) return false;
    if(!Act::RenameStyle(hs, Rest(args, 1))) return false;
    *result = Described(hs);
    return true;
}

static bool SetStyleSize(const Args &args, std::string *result, std::string *why) {
    hStyle hs;
    if(args.size() != 3 || !StyleAt(args, 0, &hs, why)) return Usage("set-style-size", why);
    Act::StyleSize what = Act::StyleSize::WIDTH;
    if(args[1] == "text-height") {
        what = Act::StyleSize::TEXT_HEIGHT;
    } else if(args[1] == "stipple-period") {
        what = Act::StyleSize::STIPPLE_PERIOD;
    } else if(args[1] != "width") {
        return Usage("set-style-size", why);
    }
    // In its own units, as the edit box takes it.
    char *end;
    double size = strtod(args[2].c_str(), &end);
    if(*end != '\0' || end == args[2].c_str()) {
        *why = "a size is a number, in the style's own units, mm or pixels";
        return false;
    }
    Style *s = Style::Get(hs);
    Style::UnitsAs units = (what == Act::StyleSize::TEXT_HEIGHT) ? s->textHeightAs : s->widthAs;
    if(units == Style::UnitsAs::MM) size *= SS.MmPerUnit();
    if(!Act::SetStyleSize(hs, what, size)) return false;
    *result = Described(hs);
    return true;
}

static bool SetStyleColor(const Args &args, std::string *result, std::string *why) {
    hStyle hs;
    Vector rgb;
    if(args.size() < 3 || !StyleAt(args, 0, &hs, why) ||
       (args[1] != "line" && args[1] != "fill") || !ColourAt(args, 2, &rgb, why)) {
        return Usage("set-style-color", why);
    }
    if(args[1] == "fill" && !OfferedForStyle(hs, "a fill colour", why)) return false;
    if(!Act::SetStyleColor(hs, rgb, args[1] == "fill")) return false;
    *result = Described(hs);
    return true;
}

static bool ForExport(const Args &args, const char *name, bool *forExport, std::string *why) {
    if(args.empty() || args.size() > 2 || (args.size() == 2 && args[1] != "export")) {
        return Usage(name, why);
    }
    *forExport = (args.size() == 2);
    return true;
}

static bool SetChordTolerance(const Args &args, std::string *result, std::string *why) {
    bool forExport;
    if(!ForExport(args, "set-chord-tolerance", &forExport, why)) return false;
    char *end;
    double percent = strtod(args[0].c_str(), &end);
    if(*end != '\0' || end == args[0].c_str()) return Usage("set-chord-tolerance", why);
    Act::SetChordTolerance(percent, forExport);
    return Settings(result);
}

static bool SetMaxSegments(const Args &args, std::string *result, std::string *why) {
    bool forExport;
    if(!ForExport(args, "set-max-segments", &forExport, why)) return false;
    char *end;
    long n = strtol(args[0].c_str(), &end, 10);
    if(*end != '\0' || end == args[0].c_str()) return Usage("set-max-segments", why);
    Act::SetMaxSegments((int)max(-1000000L, min(1000000L, n)), forExport);
    return Settings(result);
}

const Action propertyList[] = {
    { "rename-group",           "g:<group> <name>",
      "renames a group", RenameGroup },
    { "duplicate-group",        "g:<group> [<suffix>]",
      "duplicates a group, with the suffix (_2 and so on, if not given) on its name and its "
      "aliases; answers the duplicate", DuplicateGroup },
    { "set-repeat",             "g:<group> <times>",
      "how many times a step and repeat, translating or rotating, repeats", SetRepeat },
    { "set-group-scale",        "g:<group> <scale>",
      "the scale of what a linked group links in", SetGroupScale },
    { "set-helix-pitch",        "g:<group> <length>",
      "a helix's length per turn, fixed at that", SetHelixPitch },
    { "set-group-color",        "g:<group> <colour>",
      "the colour of a group's solid, as #rrggbb, r g b from 0 to 255, or \"r, g, b\" from 0 "
      "to 1", SetGroupColor },
    { "set-group-opacity",      "g:<group> <opacity>",
      "how opaque a group's solid is, from 0 to 1", SetGroupOpacity },
    { "set-group-option",       "g:<group> two-sided|skewed|skip-first|suppress-solid|visible|"
                                "force-to-mesh|relax-constraints|allow-redundant|suppress-dof|"
                                "all-reference on|off",
      "one of the choices on a group's page that are on or off", SetGroupOption },
    { "set-group-combine",      "g:<group> union|assemble|difference|intersection",
      "how a group's solid is combined with those before it", SetGroupCombine },
    { "set-group-show",         "g:<group> points|normals|construction|workplanes "
                                "toolbar|always|never",
      "whether a group's own points, normals, construction or workplanes are shown as the "
      "toolbar has them, always or never", SetGroupShow },
    { "set-alias",              "c:<constraint> [<alias>]",
      "a constraint's alias, or with none given, none; one another has is moved, if "
      "answer-next says yes", SetAlias },
    { "set-limit",              "c:<constraint> least|most <value>|none",
      "the least or the most a dimension may be, or none", SetLimit },
    { "set-reference",          "c:<constraint> on|off",
      "a dimension made a reference, which only measures, or not", SetReference },
    { "set-watched",            "c:<constraint> on|off",
      "a dimension watched through the moves, in the motion window, or not", SetWatched },
    { "set-design-variable",    "c:<constraint> on|off",
      "a dimension made a design variable, for the motion tools to vary, or not",
      SetDesignVariable },
    { "set-uncertainty",        "c:<constraint> repeat|fixed <value>|none",
      "how far a dimension may be from its value, a ±, repeating on every move or fixed, or "
      "none", SetUncertainty },
    { "set-actuated",           "c:<constraint> on|off",
      "a dimension made an axis the robot drives, which holds the pose as the robot makes it, "
      "or not", SetActuated },
    { "set-signed",             "c:<constraint> on|off",
      "a signed distance shown and typed with its sign, through zero, or not", SetSigned },
    { "flip-joint",             "c:<constraint>",
      "which way a joint angle is positive turned round, the sketch staying where it is",
      FlipJoint },
    { "set-pose-state",         "c:<constraint> drives|held|free",
      "what a dimension does in the move whose drivers are chosen", SetPoseState },
    { "set-pose-defines",       "c:<constraint> <pose> on|off",
      "whether a dimension's value at a pose is part of what the pose is", SetPoseDefines },
    { "set-pose-soft",          "c:<constraint> <pose> on|off",
      "whether a prod may change a dimension's value at a pose", SetPoseSoft },
    { "lock-against-shaping",   "c:<constraint> on|off",
      "a dimension locked against a drag that shapes a pose, or not", LockAgainstShaping },
    { "set-pose-mode",          "g:<group> on|off",
      "a group in pose mode, moving between its poses, or not", SetPoseMode },
    { "teach-pose",             "g:<group> <pose>|next",
      "a pose taught where the group is now; next, a new one after the last", TeachPose },
    { "go-to-pose",             "g:<group> <pose>",
      "the group moved to a pose, along the moves, in pose mode", GoToPose },
    { "edit-pose",              "g:<group> <pose>|done",
      "a pose to be shaped, by dragging, or done with", EditPose },
    { "insert-pose",            "g:<group> <pose>",
      "a new pose put after that one", InsertPose },
    { "delete-pose",            "g:<group> <pose>",
      "a pose deleted", DeletePose },
    { "lock-pose",              "g:<group> <pose> on|off",
      "whether a prod may change anything at a pose", LockPose },
    { "set-pose-alias",         "g:<group> <pose> [<alias>]",
      "a pose's alias, or with none given, none", SetPoseAlias },
    { "link-pose",              "g:<group> <pose> <to pose>",
      "a pose made the same position as another, used again", LinkPose },
    { "unlink-pose",            "g:<group> <pose>",
      "a pose linked to others unlinked, keeping its values", UnlinkPose },
    { "set-pose-steps",         "g:<group> <steps>",
      "how many steps the moves between a group's poses are walked in, 1 to 1000",
      SetPoseSteps },
    { "set-obstacle-clearance", "e:<entity> <distance>",
      "an obstacle's, or a work area's, clearance, by an entity of it; the poses pushed, if "
      "that breaks it", SetObstacleClearance },
    { "set-obstacle-goal",      "e:<entity> <distance>|none",
      "the clearance an obstacle's pushed to, by its [push to its goal]", SetObstacleGoal },
    { "set-obstacle-kind",      "e:<entity> obstacle|work-area|none",
      "what's drawn made an obstacle, a work area, or neither, all of its loop",
      SetObstacleKind },
    { "set-default-clearance",  "<distance>",
      "the clearance new obstacles are given", SetDefaultClearance },
    { "set-text",               "r:<request> <text>",
      "the text a text request draws", SetText },
    { "rename-style",           "s:<style> <name>",
      "renames a style", RenameStyle },
    { "set-style-size",         "s:<style> width|text-height|stipple-period <size>",
      "a style's line width, text height or stipple period, in its own units, mm or pixels",
      SetStyleSize },
    { "set-style-color",        "s:<style> line|fill <colour>",
      "a style's colour, or its fill colour, as #rrggbb, r g b from 0 to 255, or "
      "\"r, g, b\" from 0 to 1", SetStyleColor },
    { "set-chord-tolerance",    "<percent> [export]",
      "how finely curves are made into lines, as a percentage of the model's size, on the "
      "screen or for export", SetChordTolerance },
    { "set-max-segments",       "<segments> [export]",
      "at most how many lines a curve is made of, from 7 to 1000, on the screen or for export",
      SetMaxSegments },
};
const Actions propertyActions = { propertyList, sizeof(propertyList) / sizeof(propertyList[0]) };

}
}
