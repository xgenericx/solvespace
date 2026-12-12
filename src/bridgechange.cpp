//-----------------------------------------------------------------------------
// The bridge: changing what is open. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "bridge.h"

namespace SolveSpace {
namespace ForTool {

// The handles to select: of entities and constraints that are there.
bool Selectable(const Args &args, std::vector<GraphicsWindow::Selection> *list,
                std::string *why) {
    for(const std::string &arg : args) {
        char kind;
        uint32_t v;
        GraphicsWindow::Selection s = {};
        if(ParseHandle(arg, &kind, &v) && kind == 'e') {
            s.entity.v = v;
            if(!SK.entity.FindByIdNoOops(s.entity)) {
                *why = "there's no " + arg;
                return false;
            }
        } else if(ParseHandle(arg, &kind, &v) && kind == 'c') {
            s.constraint.v = v;
            if(!SK.constraint.FindByIdNoOops(s.constraint)) {
                *why = "there's no " + arg;
                return false;
            }
        } else {
            *why = "only entities and constraints can be selected, not '" + arg + "'";
            return false;
        }
        list->push_back(s);
    }
    return true;
}

void SelectionChanged() {
    SS.GW.Invalidate();
    SS.ScheduleShowTW();
}

bool Select(const Args &args, std::string *result, std::string *why, bool only, bool add) {
    std::vector<GraphicsWindow::Selection> list;
    if(!Selectable(args, &list, why)) return false;
    if(only) SS.GW.ClearSelection();
    for(GraphicsWindow::Selection &s : list) {
        if(add) {
            if(!SS.GW.IsSelected(&s)) SS.GW.MakeSelected(&s);
        } else {
            SS.GW.MakeUnselected(&s, /*coincidentPointTrick=*/false);
        }
    }
    SelectionChanged();
    return VerbSelection({}, result, why);
}

bool VerbSelect(const Args &args, std::string *result, std::string *why) {
    return Select(args, result, why, /*only=*/true, /*add=*/true);
}
bool VerbSelectAdd(const Args &args, std::string *result, std::string *why) {
    return Select(args, result, why, /*only=*/false, /*add=*/true);
}
bool VerbUnselect(const Args &args, std::string *result, std::string *why) {
    return Select(args, result, why, /*only=*/false, /*add=*/false);
}
bool VerbClearSelection(const Args &, std::string *result, std::string *why) {
    return Select({}, result, why, /*only=*/true, /*add=*/true);
}

bool VerbCommand(const Args &args, std::string *result, std::string *why) {
    if(args.size() != 1) {
        *why = "command <name>; see commands for the names";
        return false;
    }
    Command found = Command::NONE;
    bool refused = false;
    GraphicsWindow::ForEachCommand([&](const char *, const char *label, Command id) {
        if(found != Command::NONE || CommandName(label) != args[0]) return;
        found = id;
        refused = CommandRefused(id);
    });
    if(found == Command::NONE) {
        *why = "there's no command " + args[0] + "; see commands for the names";
        return false;
    }
    if(refused) {
        *why = args[0] + " would wait for the user, in a dialog, so it's left to them";
        return false;
    }
    if(found == Command::UNDO && !MayUndo(why)) return false;
    if(PutAwayRefused(found, why)) return false;
    SS.GW.ActivateCommand(found);
    SS.Refresh();
    // And if it's made a dimension, its value's box may be open, on the
    // sketch, as it would be for the user.
    *result = Object()
        .Add("command", Quote(args[0]))
        .Add("pending", Number((int)SS.GW.pending.operation))
        .Add("editing", SketchEditing())
        .Done();
    return true;
}

bool VerbSet(const Args &args, std::string *result, std::string *why) {
    char kind;
    uint32_t v;
    if(args.size() != 2 || !ParseHandle(args[0], &kind, &v) || kind != 'c') {
        *why = "set <c:handle> <value>";
        return false;
    }
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) {
        *why = "there's no " + args[0];
        return false;
    }
    // As the user types it, into the dimension's box.
    if(c->type == Constraint::Type::COMMENT) {
        SS.UndoRemember();
        c->comment = args[1];
    } else if(!c->HasLabel()) {
        *why = args[0] + " has no value to set";
        return false;
    } else if(!c->CanBeTyped()) {
        // Nor one that's measured, as its box isn't opened for it.
        *why = args[0] + " is a reference: it's measured, not set";
        return false;
    } else {
        hConstraint hc = c->h;
        // Why not, as it's said.
        if(!c->ApplyEditedValue(args[1])) return false;
        SS.PushProdsAfterEdit(hc);
    }
    SS.Refresh();
    std::string json;
    Describe(args[0], &json, why);
    *result = json;
    return true;
}

bool VerbMove(const Args &args, std::string *result, std::string *why) {
    char kind;
    uint32_t v;
    Vector to;
    if(args.size() != 4 || !ParseHandle(args[0], &kind, &v) || kind != 'e' ||
       !ParsePoint(args, 1, &to)) {
        *why = "move <e:point> <x> <y> <z>, in mm";
        return false;
    }
    hEntity he = { v };
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(!e || !e->IsPoint()) {
        *why = args[0] + " isn't a point";
        return false;
    }
    SS.UndoRemember();
    // A little at a time, as by the mouse, and then where it's let go; with
    // only it dragged, and what the user's in the middle of, as the line
    // they're drawing, put back after.
    auto &pending = SS.GW.pending;
    hEntity point = pending.point, circle = pending.circle, normal = pending.normal;
    List<hEntity> points = pending.points;
    pending.points = {};
    pending.circle = {};
    pending.normal = {};
    Vector from = e->PointGetNum();
    pending.point = he;
    for(int i = 1; i <= 30; i++) {
        double t = std::min(1.0, i / 20.0);
        SK.GetEntity(he)->PointForceTo(from.Plus(to.Minus(from).ScaledBy(t)));
        SS.MarkGroupDirtyByEntity(he);
        SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    }
    pending.point  = point;
    pending.points = points;
    pending.circle = circle;
    pending.normal = normal;
    SS.MarkGroupDirtyByEntity(he);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    SS.ScheduleShowTW();
    SS.Refresh();
    Vector at = SK.GetEntity(he)->PointGetNum();
    *result = Object()
        .Add("h", Handle(he))
        .Add("pos", Point(at))
        .Add("off", Number(at.Minus(to).Magnitude()))
        .Done();
    return true;
}

bool VerbActivate(const Args &args, std::string *result, std::string *why) {
    char kind;
    uint32_t v;
    if(args.size() != 1 || !ParseHandle(args[0], &kind, &v) || kind != 'g') {
        *why = "activate <g:handle>";
        return false;
    }
    Group *g = SK.group.FindByIdNoOops(hGroup{ v });
    if(!g) {
        *why = "there's no " + args[0];
        return false;
    }
    // As the Property Browser does.
    SS.GW.activeGroup = g->h;
    g->Activate();
    SS.GW.ClearSuper();
    SS.Refresh();
    *result = Describe(SK.GetGroup(hGroup{ v }));
    return true;
}

// In a batch, back as far as where it began, and no further, since the step
// remembered as it began is what the batch is undone to, after; as in a
// sandbox, where what's done again in a batch was done without one. However
// it's asked for, by undo, the command or its key.
bool MayUndo(std::string *why) {
    if(SS.bridge.batching &&
       SS.undo.cnt <= std::max(1, SS.bridge.batchUndo - SS.bridge.batchLost)) {
        *why = "not back past where the batch began";
        return false;
    }
    return true;
}

bool VerbUndo(const Args &, std::string *result, std::string *why) {
    if(!MayUndo(why)) return false;
    SS.UndoUndo();
    SS.Refresh();
    return VerbState({}, result, why);
}

// In a batch, what's redone is only what was undone in it: beginning one
// sets aside what could be redone before, which needs no limit, however
// it's asked for.
bool VerbRedo(const Args &, std::string *result, std::string *why) {
    SS.UndoRedo();
    SS.Refresh();
    return VerbState({}, result, why);
}

bool VerbBatchBegin(const Args &, std::string *result, std::string *why) {
    if(SS.bridge.batching) {
        *why = "a batch has begun already";
        return false;
    }
    // What could be redone set aside, for if nothing's done in it.
    SS.UndoClearStack(&SS.redoAside);
    std::swap(SS.redo, SS.redoAside);
    // Not counted a step, nor the sketch unsaved by it, as it changes
    // nothing; what's done in it is.
    bool wasUnsaved = SS.unsaved;
    SS.UndoRemember();
    SS.undoSteps--;
    SS.unsaved = wasUnsaved;
    SS.bridge.batching   = true;
    SS.bridge.batchUndo  = SS.undo.cnt;
    SS.bridge.batchBy    = SS.bridge.Asking();
    SS.bridge.batchSteps = SS.undoSteps;
    *result = Quote("batching");
    return true;
}

bool VerbBatchEnd(const Args &, std::string *result, std::string *why) {
    if(SS.bridge.batching && SS.bridge.batchBy != SS.bridge.Asking()) {
        *why = "another tool's batch is open; only that tool ends it";
        return false;
    }
    // Not with the user's drag folded into it, half done.
    if(SS.bridge.batching && Dragging()) {
        *why = "the user is dragging something; end the batch once they've let go";
        return false;
    }
    // Nor with the step a line being drawn was begun with, which Esc would
    // then undo, and the batch with it; nor a spline's, folded in half drawn.
    if(SS.bridge.batching && BeingDrawn()) {
        *why = "a line or curve is being drawn; finish it, or key esc, first";
        return false;
    }
    bool overflowed;
    int folded = SS.bridge.EndBatch(&overflowed);
    if(overflowed) {
        SS.bridge.Capture(ssprintf("the undo history holds %d steps, fewer than the batch "
                                   "remembered: undone, it goes back only part of the way, "
                                   "not to before it began", (int)SolveSpaceUI::MAX_UNDO),
                          /*isError=*/false);
    }
    *result = Object().Add("folded", Number(folded)).Done();
    return true;
}

bool VerbSave(const Args &, std::string *result, std::string *why) {
    if(SS.saveFile.IsEmpty()) {
        *why = "couldn't save: the sketch has no file yet";
        return false;
    }
    // Why not, as it's said.
    if(!SS.SaveToFile(SS.saveFile)) return false;
    SS.unsaved = false;
    *result = Object().Add("path", Quote(SS.saveFile.raw)).Done();
    return true;
}

bool VerbQuit(const Args &, std::string *result, std::string *) {
    SS.bridge.quit = true;
    *result = Quote("bye");
    return true;
}


const Verb changeList[] = {
    { "select",          true,  false, VerbSelect },
    { "select-add",      true,  false, VerbSelectAdd },
    { "unselect",        true,  false, VerbUnselect },
    { "clear-selection", true,  false, VerbClearSelection },
    { "command",         true,  false, VerbCommand },
    { "set",             true,  false, VerbSet },
    { "move",            true,  false, VerbMove },
    { "activate",        true,  false, VerbActivate },
    { "undo",            true,  false, VerbUndo },
    { "redo",            true,  false, VerbRedo },
    { "batch-begin",     true,  false, VerbBatchBegin },
    { "batch-end",       false, false, VerbBatchEnd },
    { "save",            true,  true,  VerbSave },
    { "quit",            false, true,  VerbQuit },
};
const Verbs changeVerbs = { changeList, sizeof(changeList) / sizeof(changeList[0]) };

}
}
