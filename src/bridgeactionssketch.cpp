//-----------------------------------------------------------------------------
// The bridge: actions on groups, requests and constraints. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"
#include "actions.h"

namespace SolveSpace {
namespace ForTool {

namespace {

//-----------------------------------------------------------------------------
// What an action's given
//-----------------------------------------------------------------------------

// How an action is asked for, as it's listed, if what's wrong isn't said
// already.
bool Usage(const char *name, std::string *why) {
    if(!why->empty()) return false;
    for(size_t i = 0; i < sketchActions.n; i++) {
        const Action &a = sketchActions.action[i];
        if(strcmp(a.name, name) == 0) *why = std::string("act ") + a.name + " " + a.params;
    }
    return false;
}

// The rest of the arguments, from the ith, as typed, with spaces between.
std::string Rest(const Args &args, size_t i) {
    std::string s;
    for(; i < args.size(); i++) s += (s.empty() ? "" : " ") + args[i];
    return s;
}

bool HandleOf(const std::string &arg, char want, uint32_t *v, std::string *why) {
    char kind;
    if(!ParseHandle(arg, &kind, v) || kind != want) {
        const char *like = (want == 'g') ? "a group's, like g:2" :
                           (want == 'c') ? "a constraint's, like c:1f" :
                           (want == 'r') ? "a request's, like r:4" : "an entity's, like e:30004";
        *why = "'" + arg + "' isn't " + like;
        return false;
    }
    return true;
}

Group *GroupArg(const std::string &arg, std::string *why) {
    uint32_t v;
    if(!HandleOf(arg, 'g', &v, why)) return NULL;
    Group *g = SK.group.FindByIdNoOops(hGroup{ v });
    if(!g) *why = "there's no " + arg;
    return g;
}

Constraint *ConstraintArg(const std::string &arg, std::string *why) {
    uint32_t v;
    if(!HandleOf(arg, 'c', &v, why)) return NULL;
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) *why = "there's no " + arg;
    return c;
}

Entity *PointArg(const std::string &arg, std::string *why) {
    uint32_t v;
    if(!HandleOf(arg, 'e', &v, why)) return NULL;
    Entity *e = SK.entity.FindByIdNoOops(hEntity{ v });
    if(!e) {
        *why = "there's no " + arg;
    } else if(!e->IsPoint()) {
        *why = arg + " isn't a point";
        e = NULL;
    }
    return e;
}

// A text request, as the text's page has it.
Request *TextArg(const std::string &arg, std::string *why) {
    uint32_t v;
    if(!HandleOf(arg, 'r', &v, why)) return NULL;
    Request *r = SK.request.FindByIdNoOops(hRequest{ v });
    if(!r) {
        *why = "there's no " + arg;
    } else if(r->type != Request::Type::TTF_TEXT) {
        *why = arg + " isn't text";
        r = NULL;
    }
    return r;
}

bool OnOff(const std::string &arg, bool *on, std::string *why) {
    if(arg == "on" || arg == "off") {
        *on = (arg == "on");
        return true;
    }
    *why = "'" + arg + "' is on or off";
    return false;
}

// A count from 1, up to so many.
bool CountArg(const std::string &arg, int most, int *n, std::string *why) {
    char *end;
    long v = strtol(arg.c_str(), &end, 10);
    if(*end != '\0' || end == arg.c_str() || v < 1 || v > most) {
        *why = ssprintf("'%s' isn't a count from 1 to %d", arg.c_str(), most);
        return false;
    }
    *n = (int)v;
    return true;
}

bool NotReferences(Group *g, const char *what, std::string *why) {
    if(g->h == Group::HGROUP_REFERENCES) *why = std::string("the references ") + what;
    return g->h != Group::HGROUP_REFERENCES;
}

bool Can(Constraint *c, bool can, const char *what, std::string *why) {
    if(!can) *why = ssprintf("c:%x can't %s", c->h.v, what);
    return can;
}

//-----------------------------------------------------------------------------
// Groups
//-----------------------------------------------------------------------------

// A drive set by its name, or its number from 1, as the motion window's
// actions take it; as its place, from 0.
bool DriveSetArg(Group *g, const std::string &arg, int *i, std::string *why) {
    int count = (int)g->driveSets.size();
    for(int k = 0; k < count; k++) {
        if(arg == g->DriveSetName(k)) {
            *i = k;
            return true;
        }
    }
    char *end;
    long n = strtol(arg.c_str(), &end, 10);
    if(*end == '\0' && end != arg.c_str() && n >= 1 && n <= count) {
        *i = (int)n - 1;
        return true;
    }
    *why = (count == 0) ? ssprintf("g:%x has no drive sets", g->h.v)
                        : ssprintf("g:%x has no drive set %s; a drive set is named by its "
                                   "name, or its number, from 1 to %d", g->h.v, arg.c_str(),
                                   count);
    return false;
}

bool ShakeFreedoms(const Args &args, std::string *result, std::string *why) {
    if(args.empty() || args.size() > 2) return Usage("shake-freedoms", why);
    Group *g = GroupArg(args[0], why);
    if(!g) return Usage("shake-freedoms", why);
    if(!NotReferences(g, "have no freedoms", why)) return false;
    int set = -1;
    if(args.size() == 2 && !DriveSetArg(g, args[1], &set, why)) return false;
    // As the shake's shown only for the active group, and stops as another's
    // made active.
    if(g->h != SS.GW.activeGroup) {
        *why = ssprintf("g:%x isn't the active group; its freedoms are shaken only while it "
                        "is: activate it first", g->h.v);
        return false;
    }
    if(set < 0 && g->IsSolvedOkay() && g->solved.dof == 0) {
        *why = ssprintf("nothing of g:%x is free: it's fully determined", g->h.v);
        return false;
    }
    hGroup hg = g->h;
    // Solved as it's shown first, so that what was left to solve doesn't stop
    // the shake as it begins.
    SS.Refresh();
    if(!Act::ShakeFreedoms(hg, set)) return false;
    std::vector<std::string> freedoms;
    for(const SolveSpaceUI::FreedomShown &f : SS.freedomShake.freedoms) {
        freedoms.push_back(Quote(f.moves));
    }
    *result = Object()
        .Add("kind", Quote("freedoms"))
        .Add("group", Handle(hg))
        .Add("driveSet", (set < 0) ? std::string("null") : Number(set + 1))
        .Add("freedoms", Array(freedoms))
        .Add("seconds", Number(freedoms.size() * (SolveSpaceUI::SHAKE_FOR +
                                                  SolveSpaceUI::SHAKE_GAP)))
        .Done();
    return true;
}

bool ShowGroups(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("show-groups", why);
    Act::GroupsShown which;
    if(args[0] == "all") {
        which = Act::GroupsShown::ALL;
    } else if(args[0] == "unconstrained") {
        which = Act::GroupsShown::UNCONSTRAINED;
    } else if(args[0] == "none") {
        which = Act::GroupsShown::NONE;
    } else {
        return Usage("show-groups", why);
    }
    if(!Act::ShowGroups(which)) return false;
    std::vector<std::string> shown, hidden;
    for(hGroup hg : SK.groupOrder) {
        (SK.GetGroup(hg)->visible ? shown : hidden).push_back(Handle(hg));
    }
    *result = Object()
        .Add("kind", Quote("groups"))
        .Add("shown", Array(shown))
        .Add("hidden", Array(hidden))
        .Done();
    return true;
}

// And which of those after the active group are shown, as they aren't built
// on it, and why the rest aren't.
bool ShowIndependentGroups(const Args &args, std::string *result, std::string *why) {
    bool on;
    if(args.size() != 1 || !OnOff(args[0], &on, why)) {
        return Usage("show-independent-groups", why);
    }
    if(!Act::ShowIndependentGroups(on)) return false;
    SS.GenerateAll();
    Group *active = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    std::vector<std::string> shown, hidden;
    for(hGroup hg : SK.groupOrder) {
        if(!active || SK.GetGroup(hg)->order <= active->order) continue;
        if(SS.LaterGroupShown(hg)) {
            shown.push_back(Handle(hg));
        } else {
            hidden.push_back(Object()
                .Add("group", Handle(hg))
                .Add("why", Quote(SS.WhyLaterGroupHidden(hg)))
                .Done());
        }
    }
    *result = Object()
        .Add("kind", Quote("later-groups"))
        .Add("on", Boolean(SS.showIndependentGroups))
        .Add("shown", Array(shown))
        .Add("hidden", Array(hidden))
        .Done();
    return true;
}

bool DeleteGroup(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("delete-group", why);
    Group *g = GroupArg(args[0], why);
    if(!g) return Usage("delete-group", why);
    if(!NotReferences(g, "can't be deleted", why)) return false;
    hGroup hg = g->h;
    if(!Act::DeleteGroup(hg)) return false;
    *result = Object()
        .Add("deleted", Handle(hg))
        .Add("active", Handle(SS.GW.activeGroup))
        .Done();
    return true;
}

bool SetHelixPitchFixed(const Args &args, std::string *result, std::string *why) {
    bool on;
    if(args.size() != 2 || !OnOff(args[1], &on, why)) return Usage("set-helix-pitch-fixed", why);
    Group *g = GroupArg(args[0], why);
    if(!g) return Usage("set-helix-pitch-fixed", why);
    if(g->type != Group::Type::HELIX) {
        *why = ssprintf("g:%x's page doesn't offer a fixed pitch, for a group of its kind",
                        g->h.v);
        return false;
    }
    hGroup hg = g->h;
    if(!Act::SetHelixPitchFixed(hg, on)) return false;
    *result = Describe(SK.GetGroup(hg));
    return true;
}

//-----------------------------------------------------------------------------
// Text
//-----------------------------------------------------------------------------

bool SetTextKerning(const Args &args, std::string *result, std::string *why) {
    bool on;
    if(args.size() != 2 || !OnOff(args[1], &on, why)) return Usage("set-text-kerning", why);
    Request *r = TextArg(args[0], why);
    if(!r) return false;
    hRequest hr = r->h;
    if(!Act::SetTextKerning(hr, on)) return false;
    *result = Describe(SK.GetRequest(hr));
    return true;
}

// By its file's name, as the sketch saves it, or by its name, as its page
// lists it.
bool SetTextFont(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 2) return Usage("set-text-font", why);
    Request *r = TextArg(args[0], why);
    if(!r) return false;
    hRequest hr = r->h;
    std::string name = Rest(args, 1), file;
    SS.fonts.LoadAll();
    for(const TtfFont &tf : SS.fonts.l) {
        if(tf.FontFileBaseName() == name) file = name;
    }
    for(const TtfFont &tf : SS.fonts.l) {
        if(file.empty() && tf.name == name) file = tf.FontFileBaseName();
    }
    if(file.empty()) {
        std::string list;
        for(const TtfFont &tf : SS.fonts.l) {
            list += (list.empty() ? "" : ", ") + tf.FontFileBaseName();
        }
        *why = "there's no font " + name + "; a font is named by its file's name, or as its "
               "page lists it; the fonts are " + list;
        return false;
    }
    // Its own, which its page doesn't offer, left as it is.
    if(SK.GetRequest(hr)->font != file && !Act::SetTextFont(hr, file)) return false;
    *result = Describe(SK.GetRequest(hr));
    return true;
}

//-----------------------------------------------------------------------------
// Constraints
//-----------------------------------------------------------------------------

bool Done(hConstraint hc, std::string *result) {
    *result = Describe(SK.GetConstraint(hc));
    return true;
}

bool SetShowAsRadius(const Args &args, std::string *result, std::string *why) {
    bool on;
    if(args.size() != 2 || !OnOff(args[1], &on, why)) return Usage("set-show-as-radius", why);
    Constraint *c = ConstraintArg(args[0], why);
    if(!c) return Usage("set-show-as-radius", why);
    if(!Can(c, c->type == Constraint::Type::DIAMETER, "be shown as a radius, not being a "
            "diameter", why)) {
        return false;
    }
    hConstraint hc = c->h;
    if(!Act::SetShowAsRadius(hc, on)) return false;
    return Done(hc, result);
}

bool DeleteConstraint(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("delete-constraint", why);
    Constraint *c = ConstraintArg(args[0], why);
    if(!c) return Usage("delete-constraint", why);
    hConstraint hc = c->h;
    if(!Act::DeleteConstraint(hc)) return false;
    *result = Object().Add("deleted", Handle(hc)).Done();
    return true;
}

bool SetFollowing(const Args &args, std::string *result, std::string *why) {
    bool on;
    if(args.size() != 2 || !OnOff(args[1], &on, why)) return Usage("set-following", why);
    Constraint *c = ConstraintArg(args[0], why);
    if(!c) return Usage("set-following", why);
    if(!Can(c, c->jointLeader.v != 0, "follow, or be paused, following no joint angle", why)) {
        return false;
    }
    hConstraint hc = c->h;
    if(!Act::SetFollowing(hc, on)) return false;
    return Done(hc, result);
}

// Each step its own, to undo, as each click of the spinner is; stopped where
// it can go no further, as a spinner held down is.
bool Nudge(const Args &args, std::string *result, std::string *why) {
    if(args.size() < 2 || args.size() > 3 || (args[1] != "+" && args[1] != "-")) {
        return Usage("nudge", why);
    }
    Constraint *c = ConstraintArg(args[0], why);
    if(!c) return Usage("nudge", why);
    int times = 1;
    if(args.size() == 3 && !CountArg(args[2], 1000, &times, why)) return false;
    if(!Can(c, c->CanNudge(), "be stepped now; its spinners aren't offered for it", why)) {
        return false;
    }
    hConstraint hc = c->h;
    int direction = (args[1] == "+") ? 1 : -1, done = 0;
    // Stopped short of zero, for what can't be, not refused there, which its
    // spinner says.
    auto further = [&]() {
        Constraint *at = SK.constraint.FindByIdNoOops(hc);
        return at && (SS.AppliesAtTickedPoses(at) || !at->NudgedText(direction).empty());
    };
    while(done < times && further() && Act::Nudge(hc, direction)) {
        done++;
        if(SS.jogStalled) break;
    }
    if(done == 0) {
        if(why->empty()) {
            *why = ssprintf("c:%x can't be stepped %s from where it is", hc.v,
                            (direction > 0) ? "up" : "down");
        }
        return false;
    }
    return Done(hc, result);
}

bool SelectRigidBody(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) return Usage("select-rigid-body", why);
    Constraint *c = ConstraintArg(args[0], why);
    if(!c) return Usage("select-rigid-body", why);
    if(!Can(c, c->type == Constraint::Type::RIGID, "select a rigid body, not being one", why)) {
        return false;
    }
    if(!Act::SelectRigidBody(c->h)) {
        *why = ssprintf("c:%x holds nothing to select", c->h.v);
        return false;
    }
    return VerbSelection({}, result, why);
}

bool StepDimension(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 3) return Usage("step-dimension", why);
    Constraint *c = ConstraintArg(args[0], why);
    if(!c) return Usage("step-dimension", why);
    if(!Can(c, c->HasLabel() && c->type != Constraint::Type::COMMENT, "be stepped, having no "
            "value", why)) {
        return false;
    }
    int steps;
    if(!CountArg(args[2], 300, &steps, why)) return false;
    Expr *e = Expr::From(args[1], /*popUpError=*/true);
    if(!e) return false;
    // As typed into the dimension's box.
    double finish;
    if(!c->ValueTyped(e, &finish)) return false;
    if(!std::isfinite(finish)) {
        *why = "'" + args[1] + "' isn't a number";
        return false;
    }
    hConstraint hc = c->h;
    double start = c->valA;
    if(!Act::StepDimension(hc, finish, steps)) return false;
    // In a batch, as apply replays what a sandbox recorded, every step done
    // now, as its timer would, so that what's done after it in the batch,
    // and the batch's end, find it as they did after the sandbox's settle;
    // stopped where one can't be solved, as there.
    auto &stepping = SS.TW.stepDim;
    for(int was = 0; SS.bridge.batching && stepping.timer && stepping.step <= stepping.steps &&
                     stepping.step != was;) {
        was = stepping.step;
        std::function<void()> step = stepping.timer->onTimeout;
        step();
    }
    *result = Object()
        .Add("kind", Quote("stepping"))
        .Add("constraint", Handle(hc))
        .Add("fromValA", Number(start))
        .Add("toValA", Number(finish))
        .Add("steps", Number(steps))
        .Done();
    return true;
}

//-----------------------------------------------------------------------------
// The clipboard, and an image fitted
//-----------------------------------------------------------------------------

// As the paste-transformed page starts: once, not turned, about the active
// workplane's origin, not moved, as it is; changed by what's given.
bool PasteTransformed(const Args &args, std::string *result, std::string *why) {
    if(!SS.GW.LockedInWorkplane()) {
        Error(_("Cut, paste, and copy work only in a workplane.\n\n"
                "Activate one with Sketch -> In Workplane."));
        return false;
    }
    Entity *wrkpl = SK.GetEntity(SS.GW.ActiveWorkplane());
    int times = 1;
    double theta = 0, scale = 1;
    bool mirror = false;
    Vector origin = SK.GetEntity(wrkpl->point[0])->PointGetNum(), trans = {};
    for(size_t i = 0; i < args.size(); i++) {
        const std::string &key = args[i];
        size_t left = args.size() - i - 1;
        if(key == "translate" && left >= 2) {
            Entity *from = PointArg(args[i + 1], why), *to = from ? PointArg(args[i + 2], why)
                                                                 : NULL;
            if(!to) return false;
            trans = to->PointGetNum().Minus(from->PointGetNum());
            i += 2;
            continue;
        }
        if(left < 1) return Usage("paste-transformed", why);
        const std::string &value = args[++i];
        if(key == "origin") {
            Entity *p = PointArg(value, why);
            if(!p) return false;
            origin = p->PointGetNum();
        } else if(key == "mirror") {
            if(!OnOff(value, &mirror, why)) return false;
        } else if(key == "times" || key == "angle" || key == "scale") {
            // As each of its edit boxes takes it.
            Expr *e = Expr::From(value, /*popUpError=*/true);
            if(!e) return false;
            double v = e->Eval();
            if(!std::isfinite(v)) {
                *why = "'" + value + "' isn't a number";
                return false;
            }
            if(key == "times") {
                if(v < 1) {
                    *why = "Number of copies to paste must be at least one.";
                    return false;
                }
                // However many, too many past what an int holds.
                times = (int)min(v, 1e6);
            } else if(key == "angle") {
                // Of any size, as many turns as it is.
                theta = WRAP_SYMMETRIC(fmod(v, 360)*PI/180, 2*PI);
            } else {
                if(fabs(v) <= 1e-6) {
                    *why = "Scale cannot be zero.";
                    return false;
                }
                scale = fabs(v);
            }
        } else {
            return Usage("paste-transformed", why);
        }
    }
    if(mirror) scale = -scale;
    uint32_t before = 0;
    for(const Request &r : SK.request) before = max(before, r.h.v);
    if(!Act::PasteTransformed(times, theta, origin, trans, scale)) return false;
    std::vector<std::string> pasted;
    for(const Request &r : SK.request) {
        if(r.h.v > before) pasted.push_back(Handle(r.h));
    }
    *result = Object().Add("pasted", Array(pasted)).Done();
    return true;
}

Entity *FittedImage(std::string *why) {
    Entity *e = SK.entity.FindByIdNoOops(SS.imageFit.image);
    if(!e || e->type != Entity::Type::IMAGE) {
        *why = "no image has been fitted to the sketch: fit one first, as by `command "
               "fit-image-to-sketch`";
        return NULL;
    }
    return e;
}

// The fit, as its page shows it.
std::string Fit(Entity *image) {
    const auto &fit = SS.imageFit;
    const ImageFitResult &r = fit.result;
    bool picking = (SS.GW.pending.operation == GraphicsWindow::Pending::COMMAND &&
                    SS.GW.pending.command == Command::IMAGE_FIT_PICK);
    Object o;
    o.Add("kind", Quote("image-fit"))
     .Add("image", Handle(image->h))
     .Add("fitted", Boolean(r.ok));
    if(r.ok) {
        o.Add("matched", Number(r.matched))
         .Add("typical", Number(r.typical))
         .Add("worst", Number(r.worst))
         .Add("unsure", Boolean(r.unsure));
    } else {
        o.Add("why", Quote(r.why));
    }
    return o.Add("freed", Number(fit.freed))
            .Add("locked", Boolean(SS.FittedImageLocked()))
            .Add("rotates", Boolean(SS.fitImageRotates))
            .Add("picking", Boolean(picking))
            .Done();
}

bool ImageFit(const Args &args, std::string *result, std::string *why) {
    bool rotates = false;
    if(args.empty() || args.size() > 2 ||
       (args[0] == "rotates") != (args.size() == 2) ||
       (args[0] == "rotates" && !OnOff(args[1], &rotates, why))) {
        return Usage("image-fit", why);
    }
    const std::string &what = args[0];
    if(what != "lock" && what != "unlock" && what != "again" && what != "pick" &&
       what != "rotates") {
        return Usage("image-fit", why);
    }
    Entity *image = FittedImage(why);
    if(!image) return false;
    // Whether a fit turns it is the user's setting, as config's
    // fit-image-rotates is.
    if(what == "rotates" && !SS.bridge.headless && !ToolsMaySetConfig()) {
        *why = "the user's settings are left to them: Configuration, \"and change these "
               "settings\", is off";
        return false;
    }
    hEntity he = image->h;
    bool loaded = SS.images.find(image->file) != SS.images.end();
    bool done = (what == "lock")    ? Act::LockFittedImage(true) :
                (what == "unlock")  ? Act::LockFittedImage(false) :
                (what == "again")   ? Act::FitImageAgain() :
                (what == "pick")    ? Act::PickImageFitPoints() :
                                      Act::SetFitImageRotates(rotates);
    if(!done) {
        // That its file isn't loaded is said; that the fit couldn't be made,
        // why, as its page says.
        if(loaded && (what == "again" || what == "rotates")) {
            *why = "couldn't fit the image: " + SS.imageFit.result.why;
        }
        return false;
    }
    *result = Fit(SK.GetEntity(he));
    return true;
}

const Action sketchList[] = {
    { "shake-freedoms",        "g:<group> [<drive set>]",
      "the active group's freedoms shaken, one at a time, to see what each moves: as it's "
      "solved, or as a drive set, by its name or number from 1, would leave it; on a timer, "
      "which settle runs", ShakeFreedoms },
    { "show-groups",           "all|unconstrained|none",
      "every group shown, only those with freedoms left, or none", ShowGroups },
    { "show-independent-groups", "on|off",
      "the groups after the active one that aren't built on it shown, and solved, while it's "
      "active, or hidden as the rest after it are; and which are, and why not; a setting, not "
      "saved", ShowIndependentGroups },
    { "delete-group",          "g:<group>",
      "a group deleted, with all that's in it", DeleteGroup },
    { "set-helix-pitch-fixed", "g:<group> on|off",
      "a helix's pitch fixed at what it is now, or not", SetHelixPitchFixed },
    { "set-text-kerning",      "r:<request> on|off",
      "a text request's kerning applied, or not", SetTextKerning },
    { "set-text-font",         "r:<request> <font>",
      "a text request's font, by its file's name, as BitstreamVeraSans-Roman-builtin.ttf, or "
      "its name, as its page lists it", SetTextFont },
    { "set-show-as-radius",    "c:<constraint> on|off",
      "a diameter shown, and typed, as a radius, or not", SetShowAsRadius },
    { "delete-constraint",     "c:<constraint>",
      "a constraint deleted", DeleteConstraint },
    { "set-following",         "c:<constraint> on|off",
      "a dimension that follows a joint angle following it, or paused, holding its value",
      SetFollowing },
    { "nudge",                 "c:<constraint> +|- [<times>]",
      "a dimension stepped up or down by its spinners, once or so many times, each its own "
      "step to undo", Nudge },
    { "select-rigid-body",     "c:<constraint>",
      "all that a rigid body holds, selected", SelectRigidBody },
    { "step-dimension",        "c:<constraint> <finish> <steps>",
      "a dimension stepped to its finish, as typed, in so many steps, from 1 to 300, solving "
      "at each; on a timer, which settle runs, or in a batch, at once", StepDimension },
    { "paste-transformed",     "[times <n>] [angle <degrees>] [scale <s>] [mirror on|off] "
                               "[origin e:<point>] [translate e:<from> e:<to>]",
      "what's on the clipboard pasted so many times, each turned about the point, the active "
      "workplane's origin if none, moved from one point to the other and scaled; answers what "
      "was pasted", PasteTransformed },
    { "image-fit",             "lock|unlock|again|pick|rotates on|off",
      "the image last fitted to the sketch locked where it is, unlocked, fitted again, placed "
      "by two pairs of points picked with the mouse, or turned to match, or not, as it's "
      "fitted again", ImageFit },
};

}

const Actions sketchActions = { sketchList, sizeof(sketchList) / sizeof(sketchList[0]) };

}
}
