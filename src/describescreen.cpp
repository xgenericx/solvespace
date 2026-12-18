//-----------------------------------------------------------------------------
// The screens when an entity is selected, that show some description of it--
// endpoints of the lines, diameter of the circle, etc.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"

namespace SolveSpace {

void TextWindow::ScreenUnselectAll(int link, uint32_t v) {
    GraphicsWindow::MenuEdit(Command::UNSELECT_ALL);
}

bool Act::SetText(hRequest hr, const std::string &text) {
    SS.UndoRemember();
    Request *r = SK.request.FindByIdNoOops(hr);
    if(!r) return false;
    r->str = text;
    SS.MarkGroupDirty(r->group);
    return true;
}

void TextWindow::ScreenEditTtfText(int link, uint32_t v) {
    hRequest hr = { v };
    Request *r = SK.GetRequest(hr);

    SS.TW.ShowEditControl(10, r->str);
    SS.TW.edit.meaning = Edit::TTF_TEXT;
    SS.TW.edit.request = hr;
}

bool Act::SetTextKerning(hRequest hr, bool on) {
    Request *r = SK.request.FindByIdNoOops(hr);
    if(!r || r->type != Request::Type::TTF_TEXT) return false;
    if((r->extraPoints != 0) == on) return true;

    SS.UndoRemember();
    r = SK.GetRequest(hr);
    r->extraPoints = on ? 1 : 0;

    SS.MarkGroupDirty(r->group);
    SS.ScheduleShowTW();
    return true;
}

void TextWindow::ScreenToggleTtfKerning(int link, uint32_t v) {
    Request *r = SK.request.FindByIdNoOops(hRequest{ v });
    if(r) Act::SetTextKerning(r->h, r->extraPoints == 0);
}

bool Act::SetTextFont(hRequest hr, const std::string &font) {
    Request *r = SK.request.FindByIdNoOops(hr);
    if(!r || r->type != Request::Type::TTF_TEXT) return false;

    SS.UndoRemember();
    r = SK.GetRequest(hr);
    r->font = font;
    SS.MarkGroupDirty(r->group);
    SS.ScheduleShowTW();
    return true;
}

void TextWindow::ScreenSetTtfFont(int link, uint32_t v) {
    int i = (int)v;
    if(i < 0) return;
    if(i >= SS.fonts.l.n) return;

    SS.GW.GroupSelection();
    auto const &gs = SS.GW.gs;
    if(gs.entities != 1 || gs.n != 1) return;

    Entity *e = SK.entity.FindByIdNoOops(gs.entity[0]);
    if(!e || e->type != Entity::Type::TTF_TEXT || !e->h.isFromRequest()) return;

    Act::SetTextFont(e->h.request(), SS.fonts.l[i].FontFileBaseName());
}

void TextWindow::ScreenConstraintToggleReference(int link, uint32_t v) {
    hConstraint hc = { v };
    Constraint *c = SK.GetConstraint(hc);
    Act::SetReference(hc, !c->reference);
}

// Where the goal starts on an obstacle's line, after its clearance and the
// link to change that: for its tip, and for where it's edited.
static int ObstacleGoalCol(const std::string &clearance) {
    return 3 + 10 + (int)clearance.size() + 1 + 8 + 3;
}

// Watched through the moves, or not; which walks them again, to measure it.
bool Act::SetWatched(hConstraint hc, bool on) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return false;
    SS.UndoRemember();
    c = SK.GetConstraint(hc);
    c->watched = on ? 1 : 0;
    SS.MarkGroupDirty(c->group);
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
    return true;
}
void TextWindow::ScreenConstraintToggleWatched(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) return;
    Act::SetWatched(c->h, !c->watched);
}

// A design variable, for the motion tools to vary, or not; which changes
// nothing in the sketch.
bool Act::SetDesignVariable(hConstraint hc, bool on) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || (on && !c->designVar && !c->CanBeDesignVariable())) return false;
    SS.UndoRemember();
    c = SK.GetConstraint(hc);
    c->designVar = on ? 1 : 0;
    SS.ScheduleShowTW();
    return true;
}
void TextWindow::ScreenConstraintToggleDesignVar(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c) return;
    Act::SetDesignVariable(c->h, !c->designVar);
}

// The prod pushed clear, by the poses' soft values, the other rules kept no
// worse; and if that can't be, whether a branch flip would let it be; and if
// it can, whether a blend at a pose still breaks one, which isn't pushed.
bool Act::PushProdClear(hConstraint hc) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->IsOverlapRule()) return false;
    hGroup hg = c->group;
    Group *g = SK.GetGroup(hg);
    if(hg != SS.GW.activeGroup || !g->PosesMove()) {
        Error(_("Prods push the poses of the active group, in pose mode, moving between its "
                "poses: activate the group, and leave any pose being edited."));
        return false;
    }
    std::vector<hConstraint> focus = { hc };
    bool pushed = SS.PushProdsClear(hg, &focus);
    if(pushed) {
        std::vector<int> at = SS.BlendsBreakingProds(hg);
        if(!at.empty()) {
            std::string poses;
            for(int i : at) poses += (poses.empty() ? "" : ", ") + SK.GetGroup(hg)->PoseTitle(i);
            Message(_("The prod is pushed clear along the moves; but where the moves are "
                      "blended, at %s, a prod is still broken. Blends aren't pushed: make the "
                      "blend shorter, or push the prod further."), poses.c_str());
        }
    } else {
        int flip = SS.FlipThatLetsProdsClear(hg, &focus);
        if(flip >= 0) {
            const SolveSpaceUI::BranchFlip &f = SS.branchFlips.flips[flip];
            Message(_("The prod can't be pushed clear by the poses' soft values. Arranged "
                      "otherwise, by the branch flip about %s and %s, made in every pose, it "
                      "could be: select what's fixed, then Motion > Find Branch Flips of "
                      "Selected."),
                    SS.PosePointName(f.a, {}).c_str(), SS.PosePointName(f.b, {}).c_str());
        } else {
            Message(_("The prod can't be pushed clear by the poses' soft values, keeping the "
                      "other rules no worse: unlock the poses either side of where it's broken, "
                      "as the first and last are locked by default, or make more of their "
                      "values soft, or move the prod."));
        }
    }
    SS.ScheduleShowTW();
    return pushed;
}
void TextWindow::ScreenOverlapPushClear(int link, uint32_t v) {
    Act::PushProdClear(hConstraint{ v });
}

// Make an overlap rule a prod, or not.
bool Act::SetReshapesPoses(hConstraint hc, bool reshapes) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->IsOverlapRule()) return false;
    SS.SetReshapesPoses(hc, reshapes);
    return true;
}
void TextWindow::ScreenOverlapReshapes(int link, uint32_t v) {
    hConstraint hc = { v };
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->IsOverlapRule()) return;
    Act::SetReshapesPoses(hc, !c->reshapesPoses);
}

// Of an overlap rule's first or second: what it's part of, just that curve,
// or the whole body it moves with; and inside the second, or not, only of
// what's closed, or nothing's changed, nor remembered for undo.
bool Act::SetOverlapSide(hConstraint hc, bool second, OverlapSide side) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->IsOverlapRule()) return false;
    bool curve = (side == OverlapSide::CURVE);
    int body = (side == OverlapSide::BODY) ? 1 : 0;
    if((second ? c->other2 : c->other) == curve &&
       ((second ? c->wholeBody2 : c->wholeBody) != 0) == (body != 0)) {
        return true;
    }
    SS.UndoRemember();
    c = SK.GetConstraint(hc);
    bool &curveOnly = second ? c->other2 : c->other;
    int &wholeBody = second ? c->wholeBody2 : c->wholeBody;
    bool curveWas = curveOnly;
    int bodyWas = wholeBody;
    curveOnly = curve;
    wholeBody = body;
    // Which body that is, as the moves have it now.
    SS.FindPoseBodiesFor(*c);
    if(second && SolveSpaceUI::OverlapNeedsRegion(c->type) &&
       !SS.OverlapSideIsRegion(*c, true)) {
        curveOnly = curveWas;
        wholeBody = bodyWas;
        SS.UndoUnremember();
        Error(_("For the first to be inside the second, or not, the second must be closed, "
                "to fill."));
        return false;
    }
    SS.ForgetOverlapRule(hc);
    SS.MarkGroupDirty(c->group);
    SS.ScheduleShowTW();
    SS.GW.Invalidate();
    return true;
}
// Of an overlap rule, a for its first, b for its second: just that curve, or
// what it's part of; or c for its first, d for its second: the whole body it
// moves with, or what it's part of. Not both: either, turned on, turns the
// other off.
void TextWindow::ScreenOverlapSide(int link, uint32_t v) {
    hConstraint hc = { v };
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->IsOverlapRule()) return;
    bool second = (link == 'b' || link == 'd');
    bool curve = second ? c->other2 : c->other;
    bool body = (second ? c->wholeBody2 : c->wholeBody) != 0;
    Act::OverlapSide side;
    if(link == 'c' || link == 'd') {
        side = body ? Act::OverlapSide::PART : Act::OverlapSide::BODY;
    } else {
        side = curve ? Act::OverlapSide::PART : Act::OverlapSide::CURVE;
    }
    // Both on, as a sketch may have them, the one not clicked is left on.
    if(side == Act::OverlapSide::PART && curve && body) {
        side = (link == 'c' || link == 'd') ? Act::OverlapSide::CURVE : Act::OverlapSide::BODY;
    }
    Act::SetOverlapSide(hc, second, side);
}

// s to show its sign, or not; m to make how far apart two points are a signed
// distance along the line one of them is on.
void TextWindow::ScreenConstraintSigned(int link, uint32_t v) {
    hConstraint hc = { v };
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return;
    if(link == 'm') {
        SS.MakeDistanceSigned(hc);
        return;
    }
    Act::SetSigned(hc, !c->signedValue);
}
bool Act::SetSigned(hConstraint hc, bool on) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->IsSignedDistance()) return false;
    SS.UndoRemember();
    c = SK.GetConstraint(hc);
    c->signedValue = on ? 1 : 0;
    SS.GW.Invalidate();
    SS.ScheduleShowTW();
    return true;
}

void TextWindow::ScreenConstraintFlipJoint(int link, uint32_t v) {
    SS.FlipJointDirection(hConstraint{ v });
}

// Of an obstacle, or a work area, as a line or curve of it, or a point, is
// selected: what it keeps out, or in, and how far; and in each group in pose
// mode that keeps it, whether the moves do, and if not, where, and by what.
void TextWindow::ShowObstacleInfo(hEntity of) {
    hEntity he = of.request().entity(0);
    Request *r = SK.request.FindByIdNoOops(of.request());
    if(!r || !r->obstacle) return;
    bool area = (r->obstacle == Request::WORK_AREA);
    Printf(true, "%Ft%s%E", area ? "WORK AREA" : "OBSTACLE");
    AddTip(0, MAX_COLS, area ? "everything that moves kept inside it" :
                                "everything that moves kept out of it");
    std::string goal = (r->obstacleGoal > 0) ? SS.MmToString(r->obstacleGoal, true)
                                             : std::string("none");
    std::string clearance = SS.MmToString(r->obstacleClearance, true);
    Printf(false, "   %Ftclearance%E %s %Fl%Ll%D%f[change]%E   %Ftgoal%E %s %Fl%Ll%D%f[change]%E",
           clearance.c_str(),
           he.v, &ScreenChangeObstacleClearance, goal.c_str(), he.v, &ScreenChangeObstacleGoal);
    int goalCol = ObstacleGoalCol(clearance);
    AddTip(3, goalCol - 3, "the least gap kept; dragged, or its place or clearance typed, it "
                           "pushes the active group's poses, in pose mode, by their soft values");
    AddTip(goalCol, MAX_COLS, "the gap that push to its goal takes the poses to, past its "
                              "clearance; none: no goal");
    std::vector<hConstraint> rules = SS.ObstacleRulesOf(he);
    if(rules.empty()) {
        Printf(false, "   %Fgno group in pose mode keeps it%E");
        AddTip(0, MAX_COLS, "none is in pose mode, drawn in or after its group");
    }
    for(hConstraint hc : rules) {
        Constraint *c = SK.constraint.FindByIdNoOops(hc);
        Group *g = c ? SK.group.FindByIdNoOops(c->group) : NULL;
        if(!g) continue;
        std::string why, state;
        if(!SS.ObstacleRuleCounts(*c, &why)) {
            state = "not kept: " + why;
        } else {
            // Of the moves, as last walked, if they're of this group; which
            // break it, and by which bodies.
            const auto &walk = SS.poseWalk;
            std::string moves, by;
            if(walk.group == g->h) {
                for(size_t m = 0; m < walk.pastLimits.size(); m++) {
                    const std::vector<hConstraint> &past = walk.pastLimits[m];
                    if(std::find(past.begin(), past.end(), hc) == past.end()) continue;
                    moves += (moves.empty() ? "" : ", ") + g->PoseMoveName((int)m);
                    if(m >= walk.brokenParts.size()) continue;
                    for(const auto &rp : walk.brokenParts[m]) {
                        if(rp.first != hc) continue;
                        Entity *e = SK.entity.FindByIdNoOops(SS.ObstaclePartStandIn(*c, rp.second));
                        std::string name = e ? e->DescriptionString() : "";
                        if(!name.empty() && by.find(name) == std::string::npos) {
                            by += (by.empty() ? "" : ", ") + name;
                        }
                    }
                }
            }
            if(c->overlapBroken) {
                state = "broken where it is now";
            } else if(!moves.empty()) {
                state = "broken in " + moves;
                if(!by.empty()) state += ", by the body with " + by;
            } else if(walk.group == g->h) {
                state = "kept, all along the moves";
            } else {
                state = "kept where it is now";
            }
        }
        Printf(false, "   %Fd%s%E: %s", g->DescriptionString().c_str(), state.c_str());
    }
    // And of the active group, how near each body comes to it.
    const auto &all = SS.ObstacleClearances();
    std::vector<hEntity> shape = SS.ObstacleShapeOf(he);
    for(size_t i = 0; i < all.size() && !shape.empty(); i++) {
        const SolveSpaceUI::ObstacleClearance &oc = all[i];
        if(oc.obstacle != shape[0] || !oc.counts) continue;
        Printf(true, "   %Ftnearest along the moves%E   %Fl%Ll%D%f[push to its goal]%E",
               oc.obstacle.v, &MotionWindow::ScreenPushToGoals);
        AddTip(0, MAX_COLS, "click a body's name to select it; least is how near it comes along "
                            "the moves, go to see it there; push to its goal changes the "
                            "poses' soft values, the least, to keep it that clear");
        for(size_t j = 0; j < oc.bodies.size(); j++) {
            const SolveSpaceUI::BodyClearance &b = oc.bodies[j];
            std::string body = SS.ClearanceBodyName(b),
                        least = SS.ClearanceText(b.least, b.leastBound, oc.area),
                        now = SS.ClearanceText(b.now, b.nowBound, oc.area);
            uint32_t link = MotionWindow::ClearanceLink(i, j);
            bool close = std::isfinite(b.least) && b.least < oc.clearance - 1e2 * LENGTH_EPS;
            Printf(false, "%Bp     %Fl%Ll%D%f%h%s%E  %Fp%s%E %Fl%Ll%D%f%h[go]%E  now %s", (j & 1) ? 'd' : 'a',
                   link, &MotionWindow::ScreenSelectClearanceBody,
                   &MotionWindow::ScreenHoverClearanceBody, body.c_str(), close ? 'x' : 'd',
                   least.c_str(), link, &MotionWindow::ScreenClearanceGo,
                   &MotionWindow::ScreenHoverClearanceBody, now.c_str());
        }
        // What a push to its goal did is said along the foot of the sketch,
        // as PushToGoals() has it, not here, above the links below.
    }
    if(area) {
        Printf(false, "   %Fl%Lo%D%f[make it an obstacle]%E  %Fl%Ln%D%f[not a work area]%E",
               he.v, &ScreenObstacleKind, he.v, &ScreenObstacleKind);
    } else {
        Printf(false, "   %Fl%Lw%D%f[make it a work area]%E  %Fl%Ln%D%f[not an obstacle]%E",
               he.v, &ScreenObstacleKind, he.v, &ScreenObstacleKind);
    }
}

bool Act::SelectRigidBody(hConstraint hc) {
    return SS.SelectRigidBodyOf(hc);
}

void TextWindow::ScreenSelectRigidBody(int link, uint32_t v) {
    Act::SelectRigidBody(hConstraint{ v });
}

void TextWindow::ScreenChangeObstacleGoal(int link, uint32_t v) {
    hEntity he = { v };
    if(!he.isFromRequest()) return;
    Request *r = SK.request.FindByIdNoOops(he.request());
    if(!r || !r->obstacle) return;
    SS.TW.edit.meaning = Edit::OBSTACLE_GOAL;
    SS.TW.edit.request = r->h;
    // After "goal ", as the line has it.
    int col = ObstacleGoalCol(SS.MmToString(r->obstacleClearance, true)) + 5;
    SS.TW.ShowEditControl(col, (r->obstacleGoal > 0) ? SS.MmToString(r->obstacleGoal, true)
                                                    : std::string("none"));
}

void TextWindow::ScreenChangeObstacleClearance(int link, uint32_t v) {
    hEntity he = { v };
    if(!he.isFromRequest()) return;
    Request *r = SK.request.FindByIdNoOops(he.request());
    if(!r || !r->obstacle) return;
    SS.TW.edit.meaning = Edit::OBSTACLE_CLEARANCE;
    SS.TW.edit.request = r->h;
    SS.TW.ShowEditControl(17, SS.MmToString(r->obstacleClearance, true));
}
// Made an obstacle, a work area, or not one, as the link says: all of its
// loop, if it's of one.
bool Act::SetObstacleKind(hEntity he, int kind) {
    std::vector<hEntity> shape = SS.ObstacleShapeOf(he);
    if(shape.empty()) return false;
    int now = SK.GetEntity(he)->obstacle;
    if(kind == now) return true;
    SS.ToggleObstacles(shape, kind ? kind : now);
    SS.GenerateAll();
    return true;
}
void TextWindow::ScreenObstacleKind(int link, uint32_t v) {
    Act::SetObstacleKind(hEntity{ v }, (link == 'w') ? Request::WORK_AREA :
                                       (link == 'o') ? Request::OBSTACLE : 0);
}
// Its clearance, which pushes the poses, if they then break it; the clearance
// they're pushed to; and the clearance new ones are given.
bool Act::SetObstacleClearance(hEntity he, double clearance) {
    if(!(clearance >= 0) || !std::isfinite(clearance)) {
        Error(_("A clearance can't be less than none."));
        return false;
    }
    if(!SS.SetObstacleClearance(he, clearance)) return false;
    SS.GenerateAll();
    SS.PushObstacleAfterEdit(he);
    return true;
}
bool Act::SetObstacleGoal(hEntity he, double goal) {
    if(!(goal >= 0) || !std::isfinite(goal)) {
        Error(_("A clearance can't be less than none."));
        return false;
    }
    return SS.SetObstacleGoal(he, goal);
}
bool Act::SetDefaultClearance(double clearance) {
    if(!(clearance >= 0) || !std::isfinite(clearance)) {
        Error(_("A clearance can't be less than none."));
        return false;
    }
    SS.obstacleClearance = clearance;
    return true;
}
void TextWindow::ScreenChangeDefaultClearance(int link, uint32_t v) {
    SS.TW.edit.meaning = Edit::OBSTACLE_DEFAULT;
    SS.TW.ShowEditControl(3, SS.MmToString(SS.obstacleClearance, true));
}

void TextWindow::ScreenChangeConstraintAlias(int link, uint32_t v) {
    hConstraint hc = { v };
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return;
    if(link == 'x') {
        SS.SetConstraintAlias(hc, "");
        return;
    }
    SS.TW.edit.meaning = Edit::CONSTRAINT_ALIAS;
    SS.TW.edit.constraint = hc;
    SS.TW.ShowEditControl(10, c->alias);
}

static bool SameAlias(const std::string &a, const std::string &b) {
    if(a.size() != b.size()) return false;
    for(size_t i = 0; i < a.size(); i++) {
        if(tolower((unsigned char)a[i]) != tolower((unsigned char)b[i])) return false;
    }
    return true;
}

bool SolveSpaceUI::SetConstraintAlias(hConstraint hc, const std::string &typed) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return false;
    size_t first = typed.find_first_not_of(" \t"), last = typed.find_last_not_of(" \t");
    std::string alias = (first == std::string::npos) ? "" : typed.substr(first, last - first + 1);
    if(!alias.empty()) {
        std::string why;
        if(!Constraint::IsValidAlias(alias, &why)) {
            Error("%s", why.c_str());
            return false;
        }
    }
    if(alias == c->alias) return true;

    // Each alias names one constraint; JT1 and jt1 are taken as the same.
    hConstraint other = {};
    for(const Constraint &o : SK.constraint) {
        if(o.h != hc && !o.alias.empty() && SameAlias(o.alias, alias)) other = o.h;
    }
    if(other.v != 0) {
        bool move = false;
        if(moveAliasAnswer) {
            move = moveAliasAnswer(other, hc);
        } else if(Platform::MessageDialogRef dialog = CreateMessageDialog(GW.window)) {
            using Platform::MessageDialog;
            dialog->SetType(MessageDialog::Type::QUESTION);
            dialog->SetTitle(C_("title", "Alias Already Used"));
            dialog->SetMessage(ssprintf(_("“%s” is already the alias of %s."),
                alias.c_str(), SK.GetConstraint(other)->HandleDescription().c_str()));
            dialog->SetDescription(ssprintf(
                _("Use it for %s instead, and clear it from %s?"),
                c->HandleDescription().c_str(),
                SK.GetConstraint(other)->HandleDescription().c_str()));
            // Yes and no: on Windows, a message box has only certain sets of
            // buttons, with their own names, and not yes and cancel.
            dialog->AddButton(C_("button", "&Yes"), MessageDialog::Response::YES,
                              /*isDefault=*/true);
            dialog->AddButton(C_("button", "&No"), MessageDialog::Response::NO);
            move = (dialog->RunModal() == MessageDialog::Response::YES);
        }
        if(!move) return false;
    }

    UndoRemember();
    if(other.v != 0) SK.GetConstraint(other)->alias.clear();
    SK.GetConstraint(hc)->alias = alias;
    // Nothing's solved differently; it's only named differently, wherever
    // it's named. But what drives the moves is listed with those with aliases
    // first, by them, so that's found again.
    const auto &dims = poseTiming.dims;
    if(std::find(dims.begin(), dims.end(), hc) != dims.end() ||
       (other.v != 0 && std::find(dims.begin(), dims.end(), other) != dims.end())) {
        poseWalk.dirty = true;
        UpdatePoseWalkAfterDrawing();
    }
    ScheduleShowTW();
    ScheduleShowMW();
    GW.Invalidate();
    return true;
}

std::string Constraint::LimitValueString(double value) const {
    double v = AsLimited(value);
    if(ValueIsDistance()) return SS.MmToString(v) + " " + SS.UnitName();
    if(type == Type::ANGLE) return SS.DegreeToString(v) + "°";
    return ssprintf("%.3f", v);
}

std::string Constraint::LimitsString() const {
    bool least = (limits & LIMIT_MIN), most = (limits & LIMIT_MAX);
    if(least && most) {
        return ssprintf("from %s to %s", LimitValueString(limitMin).c_str(),
                        LimitValueString(limitMax).c_str());
    }
    if(least) return "at least " + LimitValueString(limitMin);
    if(most) return "at most " + LimitValueString(limitMax);
    return "none";
}

// Set or cleared: a for the least, b to clear it; c for the most, d to clear
// that.
void TextWindow::ScreenChangeConstraintLimit(int link, uint32_t v) {
    hConstraint hc = { v };
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return;
    int which = (link == 'a' || link == 'b') ? Constraint::LIMIT_MIN : Constraint::LIMIT_MAX;
    if(link == 'b' || link == 'd') {
        SS.SetConstraintLimit(hc, which, "");
        return;
    }
    SS.TW.edit.meaning = (which == Constraint::LIMIT_MIN) ? Edit::CONSTRAINT_LIMIT_MIN
                                                           : Edit::CONSTRAINT_LIMIT_MAX;
    SS.TW.edit.constraint = hc;
    double now = (which == Constraint::LIMIT_MIN) ? c->limitMin : c->limitMax;
    std::string shown;
    if(c->limits & which) {
        shown = c->ValueIsDistance() ? SS.MmToString(now, /*editable=*/true)
                                     : ssprintf("%.6g", now);
    }
    SS.TW.ShowEditControl(10, shown);
}

// Its ±: r to type what repeats, f what's fixed; R and F to clear them; u for
// how it's spread, and a for whether it's an axis the robot drives.
void TextWindow::ScreenChangeConstraintUnc(int link, uint32_t v) {
    hConstraint hc = { v };
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return;
    switch(link) {
        case 'R': SS.SetConstraintUncertainty(hc, /*fixed=*/false, ""); return;
        case 'F': SS.SetConstraintUncertainty(hc, /*fixed=*/true, ""); return;
        case 'u': SS.ToggleConstraintUncUniform(hc); return;
        case 'a': SS.ToggleConstraintActuated(hc); return;
        default: break;
    }
    bool fixed = (link == 'f');
    SS.TW.edit.meaning = fixed ? Edit::CONSTRAINT_UNC_FIXED : Edit::CONSTRAINT_UNC_REPEAT;
    SS.TW.edit.constraint = hc;
    double now = fixed ? c->uncFixed : c->uncRepeat;
    std::string shown;
    if(now > 0) {
        shown = c->ValueIsDistance() ? SS.MmToString(now, /*editable=*/true)
                                     : ssprintf("%.6g", now);
    }
    SS.TW.ShowEditControl(10, shown);
}

bool SolveSpaceUI::SetConstraintLimit(hConstraint hc, int which, const std::string &typed) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanBeLimited()) return false;
    if(typed.find_first_not_of(" \t") == std::string::npos) {
        if(!(c->limits & which)) return true;
        UndoRemember();
        SK.GetConstraint(hc)->limits &= ~which;
    } else {
        Expr *e = Expr::From(typed, /*popUpError=*/true);
        if(!e) return false;
        double value = c->ValueIsDistance() ? ExprToMm(e) : e->Eval();
        Constraint with = *c;
        with.limits |= which;
        if(which == Constraint::LIMIT_MIN) with.limitMin = value; else with.limitMax = value;

        bool signedValue = (c->AsLimited(-1) == -1);
        if(!signedValue && value < 0) {
            Error(_("What %s measures can't be negative, so neither can its limits."),
                  c->DescriptionString().c_str());
            return false;
        }
        if((with.limits & Constraint::LIMIT_MIN) && (with.limits & Constraint::LIMIT_MAX) &&
           with.limitMin > with.limitMax) {
            Error(_("The least that %s may be can't be more than the most, %s."),
                  c->DescriptionString().c_str(), with.LimitsString().c_str());
            return false;
        }
        // Not to make it jump to them: what it is now must be within them. A
        // clearance only measures, so can't jump; its limits only show when
        // it's past them, which it may be now.
        double now = c->MeasuredValue();
        if(c->type != Constraint::Type::CLEARANCE && !with.LimitsAllow(now)) {
            Error(_("%s is %s now, which is outside %s; move it within them first."),
                  c->DescriptionString().c_str(), c->LimitValueString(now).c_str(),
                  with.LimitsString().c_str());
            return false;
        }
        UndoRemember();
        Constraint *nc = SK.GetConstraint(hc);
        nc->limits = with.limits;
        nc->limitMin = with.limitMin;
        nc->limitMax = with.limitMax;
    }
    // Nothing moves, since what it is now is within them; but what the moves
    // do past them is found again, to show.
    if(SK.GetConstraint(hc)->group == poseWalk.group) {
        poseWalk.dirty = true;
        UpdatePoseWalkAfterDrawing();
    }
    ScheduleShowTW();
    ScheduleShowMW();
    GW.Invalidate();
    return true;
}

// Only for a diameter is other whether it's shown as a radius.
bool Act::SetShowAsRadius(hConstraint hc, bool on) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || c->type != Constraint::Type::DIAMETER) return false;
    if(c->other == on) return true;

    SS.UndoRemember();
    c = SK.GetConstraint(hc);
    c->other = on;

    SS.ScheduleShowTW();
    return true;
}

void TextWindow::ScreenConstraintShowAsRadius(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(c) Act::SetShowAsRadius(c->h, !c->other);
}

void TextWindow::DescribeSelection() {
    Printf(false, "");

#define COSTR_NO_LINK(p) \
    SS.MmToString((p).x).c_str(), \
    SS.MmToString((p).y).c_str(), \
    SS.MmToString((p).z).c_str()
#define PT_AS_STR_NO_LINK "(%Fi%s%Fd, %Fi%s%Fd, %Fi%s%Fd)"
#define PT_AS_NUM "(%Fi%3%Fd, %Fi%3%Fd, %Fi%3%Fd)"
#define COSTR(e, p) \
    e->h, (&TextWindow::ScreenSelectEntity), (&TextWindow::ScreenHoverEntity), \
        COSTR_NO_LINK(p)
#define PT_AS_STR "%Ll%D%f%h" PT_AS_STR_NO_LINK "%E"
#define CO_LINK(e, p) e->h, (&TextWindow::ScreenSelectEntity), (&TextWindow::ScreenHoverEntity), CO(p)
#define PT_AS_NUM_LINK "%Ll%D%f%h" PT_AS_NUM "%E"

    auto const &gs = SS.GW.gs;

    auto ListFaces = [&]() {
        char abc = 'A';
        for(auto &fc : gs.face) {
            Vector n = SK.GetEntity(fc)->FaceGetNormalNum();
            Printf(true, " plane%c normal = " PT_AS_NUM, abc, CO(n));
            Vector p = SK.GetEntity(fc)->FaceGetPointNum();
            Printf(false, "   plane%c thru = " PT_AS_STR, abc, COSTR(SK.GetEntity(fc), p));
            ++abc;
        }
    };

    if(gs.n == 1 && (gs.points == 1 || gs.entities == 1)) {
        Entity *e = SK.GetEntity(gs.points == 1 ? gs.point[0] : gs.entity[0]);
        Vector p;

        switch(e->type) {
            case Entity::Type::POINT_IN_3D:
            case Entity::Type::POINT_IN_2D:
            case Entity::Type::POINT_N_TRANS:
            case Entity::Type::POINT_N_ROT_TRANS:
            case Entity::Type::POINT_N_COPY:
            case Entity::Type::POINT_N_ROT_AA:
            case Entity::Type::POINT_N_ROT_AXIS_TRANS:
                p = e->PointGetNum();
                Printf(false, "%FtPOINT%E at " PT_AS_STR, COSTR(e, p));
                break;

            case Entity::Type::NORMAL_IN_3D:
            case Entity::Type::NORMAL_IN_2D:
            case Entity::Type::NORMAL_N_COPY:
            case Entity::Type::NORMAL_N_ROT:
            case Entity::Type::NORMAL_N_ROT_AA: {
                Quaternion q = e->NormalGetNum();
                p = q.RotationN();
                Printf(false, "%FtNORMAL / COORDINATE SYSTEM%E");
                Printf(true,  "  basis n = " PT_AS_NUM, CO(p));
                p = q.RotationU();
                Printf(false, "        u = " PT_AS_NUM, CO(p));
                p = q.RotationV();
                Printf(false, "        v = " PT_AS_NUM, CO(p));
                break;
            }
            case Entity::Type::WORKPLANE: {
                p = SK.GetEntity(e->point[0])->PointGetNum();
                Printf(false, "%FtWORKPLANE%E");
                Printf(true, "   origin = " PT_AS_STR, COSTR(SK.GetEntity(e->point[0]), p));
                Quaternion q = e->Normal()->NormalGetNum();
                p = q.RotationN();
                Printf(true, "   normal = " PT_AS_NUM_LINK, CO_LINK(e->Normal(), p));
                break;
            }
            case Entity::Type::LINE_SEGMENT: {
                Vector p0 = SK.GetEntity(e->point[0])->PointGetNum();
                p = p0;
                Printf(false, "%FtLINE SEGMENT%E");
                Printf(true,  "   thru " PT_AS_STR, COSTR(SK.GetEntity(e->point[0]), p));
                Vector p1 = SK.GetEntity(e->point[1])->PointGetNum();
                p = p1;
                Printf(false, "        " PT_AS_STR, COSTR(SK.GetEntity(e->point[1]), p));
                Printf(true,  "   len = %Fi%s%E",
                    SS.MmToString((p1.Minus(p0).Magnitude())).c_str());
                break;
            }
            case Entity::Type::CUBIC_PERIODIC:
            case Entity::Type::CUBIC:
                int pts;
                if(e->type == Entity::Type::CUBIC_PERIODIC) {
                    Printf(false, "%FtPERIODIC C2 CUBIC SPLINE%E");
                    pts = (3 + e->extraPoints);
                } else if(e->extraPoints > 0) {
                    Printf(false, "%FtINTERPOLATING C2 CUBIC SPLINE%E");
                    pts = (4 + e->extraPoints);
                } else {
                    Printf(false, "%FtCUBIC BEZIER CURVE%E");
                    pts = 4;
                }
                for(int i = 0; i < pts; i++) {
                    p = SK.GetEntity(e->point[i])->PointGetNum();
                    Printf((i==0), "   p%d = " PT_AS_STR, i, COSTR(SK.GetEntity(e->point[i]), p));
                }
                break;

            case Entity::Type::ARC_OF_CIRCLE: {
                Printf(false, "%FtARC OF A CIRCLE%E");
                p = SK.GetEntity(e->point[0])->PointGetNum();
                Printf(true,  "     center = " PT_AS_STR, COSTR(SK.GetEntity(e->point[0]), p));
                p = SK.GetEntity(e->point[1])->PointGetNum();
                Printf(true,  "  endpoints = " PT_AS_STR, COSTR(SK.GetEntity(e->point[1]), p));
                p = SK.GetEntity(e->point[2])->PointGetNum();
                Printf(false, "              " PT_AS_STR, COSTR(SK.GetEntity(e->point[2]), p));
                double r = e->CircleGetRadiusNum();
                Printf(true, "   diameter =  %Fi%s", SS.MmToString(r*2).c_str());
                Printf(false, "     radius =  %Fi%s", SS.MmToString(r).c_str());
                double thetas, thetaf, dtheta;
                e->ArcGetAngles(&thetas, &thetaf, &dtheta);
                Printf(false, "    arc len =  %Fi%s", SS.MmToString(dtheta*r).c_str());
                break;
            }
            case Entity::Type::CIRCLE: {
                Printf(false, "%FtCIRCLE%E");
                p = SK.GetEntity(e->point[0])->PointGetNum();
                Printf(true,  "        center = " PT_AS_STR, COSTR(SK.GetEntity(e->point[0]), p));
                double r = e->CircleGetRadiusNum();
                Printf(true,  "      diameter =  %Fi%s", SS.MmToString(r*2).c_str());
                Printf(false, "        radius =  %Fi%s", SS.MmToString(r).c_str());
                Printf(false, " circumference =  %Fi%s", SS.MmToString(2*M_PI*r).c_str());
                break;
            }
            case Entity::Type::FACE_NORMAL_PT:
            case Entity::Type::FACE_XPROD:
            case Entity::Type::FACE_N_ROT_TRANS:
            case Entity::Type::FACE_N_ROT_AA:
            case Entity::Type::FACE_N_TRANS:
            case Entity::Type::FACE_ROT_NORMAL_PT:
            case Entity::Type::FACE_N_ROT_AXIS_TRANS:
                  Printf(false, "%FtPLANE FACE%E");
                p = e->FaceGetNormalNum();
                Printf(true,  "   normal = " PT_AS_NUM, CO(p));
                p = e->FaceGetPointNum();
                Printf(false, "     thru = " PT_AS_STR, COSTR(e, p));
                break;

            case Entity::Type::TTF_TEXT: {
                Printf(false, "%FtTRUETYPE FONT TEXT%E");
                Printf(true, "  font = '%Fi%s%E'", e->font.c_str());
                if(e->h.isFromRequest()) {
                    Printf(true, "  text = '%Fi%s%E' %Fl%Ll%f%D[change]%E",
                        e->str.c_str(), &ScreenEditTtfText, e->h.request().v);
                    Printf(true, "  %Fd%f%D%Ll%s  apply kerning",
                           &ScreenToggleTtfKerning, e->h.request().v,
                           e->extraPoints ? CHECK_TRUE : CHECK_FALSE);
                    Printf(true, "  select new font");
                    SS.fonts.LoadAll();
                    // Not using range-for here because we use i inside the output.
                    for(int i = 0; i < SS.fonts.l.n; i++) {
                        TtfFont *tf = &(SS.fonts.l[i]);
                        if(e->font == tf->FontFileBaseName()) {
                            Printf(false, "%Bp    %s",
                                (i & 1) ? 'd' : 'a',
                                tf->name.c_str());
                        } else {
                            Printf(false, "%Bp    %f%D%Fl%Ll%s%E%Bp",
                                (i & 1) ? 'd' : 'a',
                                &ScreenSetTtfFont, i,
                                tf->name.c_str(),
                                (i & 1) ? 'd' : 'a');
                        }
                    }
                } else {
                    Printf(false, "  text = '%Fi%s%E'", e->str.c_str());
                }
                break;
            }
            case Entity::Type::IMAGE: {
                Printf(false, "%FtIMAGE%E");
                Platform::Path relativePath = e->file.RelativeTo(SS.saveFile.Parent());
                if(relativePath.IsEmpty()) {
                    Printf(true, "  file = '%Fi%s%E'", e->file.raw.c_str());
                } else {
                    Printf(true, "  file = '%Fi%s%E'", relativePath.raw.c_str());
                }
                break;
            }

            default:
                Printf(true, "%Ft?? ENTITY%E");
                break;
        }

        Printf(false, "");
        if(e->h.isFromRequest()) {
            Request *r = SK.GetRequest(e->h.request());
            if(e->h == r->h.entity(0)) {
                Printf(false, "%FtFROM REQUEST%E  %s",
                    r->DescriptionString().c_str());
            } else {
                Printf(false, "%FtFROM REQUEST%E  %Fl%Ll%D%f%h%s%E",
                    r->h.v, (&TextWindow::ScreenSelectRequest), &(TextWindow::ScreenHoverRequest),
                    r->DescriptionString().c_str());
            }
        }
        Group *g = SK.GetGroup(e->group);
        Printf(false, "%FtIN GROUP%E      %Fl%Ll%D%f%s%E",
            g->h.v, (&TextWindow::ScreenSelectGroup),
            g->DescriptionString().c_str());
        if(e->workplane == Entity::FREE_IN_3D) {
            Printf(false, "%FtNOT LOCKED IN WORKPLANE%E");
        } else {
            Entity *w = SK.GetEntity(e->workplane);
            if(w->h.isFromRequest()) {
                Printf(false, "%FtIN WORKPLANE%E  %Fl%Ll%D%f%h%s%E",
                    w->h.request().v,
                    (&TextWindow::ScreenSelectRequest), &(TextWindow::ScreenHoverRequest),
                    w->DescriptionString().c_str());
            } else {
                Printf(false, "%FtIN WORKPLANE%E  %Fl%Ll%D%f%h%s%E",
                    w->h.group().v,
                    (&TextWindow::ScreenSelectGroup), (&TextWindow::ScreenHoverGroupWorkplane),
                    w->DescriptionString().c_str());
            }
        }
        if(e->IsStylable()) {
            if(e->style.v) {
                Style *s = Style::Get(e->style);
                Printf(false, "%FtIN STYLE%E      %Fl%Ll%D%f%s%E",
                    s->h.v, (&TextWindow::ScreenShowStyleInfo),
                    s->DescriptionString().c_str());
            } else {
                Printf(false, "%FtIN STYLE%E      none");
            }
        }
        if(e->construction) {
            Printf(false, "%FtCONSTRUCTION");
        }
        if(e->obstacle && e->h.isFromRequest()) ShowObstacleInfo(e->h);

        std::vector<hConstraint> lhc = {};
        auto FindConstraints = [&](hEntity he) {
            for(const Constraint &c : SK.constraint) {
                if(c.IsObstacleRule()) continue;
                if(!(c.ptA == he || c.ptB == he ||
                     c.entityA == he || c.entityB == he || c.entityC == he || c.entityD == he))
                    continue;
                lhc.push_back(c.h);
            }
        };
        FindConstraints(e->h);
        if(!e->IsPoint()) {
            for(int i = 0; i < MAX_POINTS_IN_ENTITY; i++) {
                if(e->point[i].v == 0) break;
                FindConstraints(e->point[i]);
            }
        }

        std::sort(lhc.begin(), lhc.end());
        lhc.erase(std::unique(lhc.begin(), lhc.end()), lhc.end());

        auto ListConstraints = [&](bool reference) {
            bool first = true;
            int a = 0;
            for(hConstraint hc : lhc) {
                Constraint *c = SK.GetConstraint(hc);
                if(c->reference != reference) continue;
                if(first) {
                    first = false;
                    if(reference) {
                        Printf(true, "%FtMEASURED BY:%E");
                    } else {
                        Printf(true, "%FtCONSTRAINED BY:%E");
                    }
                }
                Printf(false, "%Bp   %Fl%Ll%D%f%h%s%E",
                    (a & 1) ? 'd' : 'a',
                    c->h.v, (&TextWindow::ScreenSelectConstraint),
                    (&TextWindow::ScreenHoverConstraint),
                    c->DescriptionString().c_str());
                a++;
            }
        };
        ListConstraints(/*reference=*/false);
        ListConstraints(/*reference=*/true);
    } else if(gs.n == 2 && gs.points == 2) {
        Printf(false, "%FtTWO POINTS");
        Vector p0 = SK.GetEntity(gs.point[0])->PointGetNum();
        Printf(true,  "   at " PT_AS_STR, COSTR(SK.GetEntity(gs.point[0]), p0));
        Vector p1 = SK.GetEntity(gs.point[1])->PointGetNum();
        Printf(false, "      " PT_AS_STR, COSTR(SK.GetEntity(gs.point[1]), p1));
        Vector dv = p1.Minus(p0);
        Printf(true, "  d = %Fi%s", SS.MmToString(dv.Magnitude()).c_str());
        Printf(false, "  d(x, y, z) = " PT_AS_STR_NO_LINK, COSTR_NO_LINK(dv));
    } else if(gs.n == 2 && gs.points == 1 && gs.circlesOrArcs == 1) {
        Entity *ec = SK.GetEntity(gs.entity[0]);
        if(ec->type == Entity::Type::CIRCLE) {
            Printf(false, "%FtPOINT AND A CIRCLE");
        } else if(ec->type == Entity::Type::ARC_OF_CIRCLE) {
            Printf(false, "%FtPOINT AND AN ARC");
        } else ssassert(false, "Unexpected entity type");
        Vector p = SK.GetEntity(gs.point[0])->PointGetNum();
        Printf(true,  "        pt at " PT_AS_STR, COSTR(SK.GetEntity(gs.point[0]), p));
        Vector c = SK.GetEntity(ec->point[0])->PointGetNum();
        Printf(true,  "     center = " PT_AS_STR, COSTR(SK.GetEntity(ec->point[0]), c));
        double r = ec->CircleGetRadiusNum();
        Printf(false, "   diameter =  %Fi%s", SS.MmToString(r*2).c_str());
        Printf(false, "     radius =  %Fi%s", SS.MmToString(r).c_str());
        double d = (p.Minus(c)).Magnitude() - r;
        Printf(true,  "   distance = %Fi%s", SS.MmToString(d).c_str());
    } else if(gs.n == 2 && gs.faces == 1 && gs.points == 1) {
        Printf(false, "%FtA POINT AND A PLANE FACE");
        Vector pt = SK.GetEntity(gs.point[0])->PointGetNum();
        Printf(true,  "        point = " PT_AS_STR, COSTR(SK.GetEntity(gs.point[0]), pt));
        Vector n = SK.GetEntity(gs.face[0])->FaceGetNormalNum();
        Printf(true,  " plane normal = " PT_AS_NUM, CO(n));
        Vector pl = SK.GetEntity(gs.face[0])->FaceGetPointNum();
        Printf(false, "   plane thru = " PT_AS_STR, COSTR(SK.GetEntity(gs.face[0]), pl));
        double dd = n.Dot(pl) - n.Dot(pt);
        Printf(true,  "     distance = %Fi%s", SS.MmToString(dd).c_str());
    } else if(gs.n == 3 && gs.points == 2 && gs.vectors == 1) {
        Printf(false, "%FtTWO POINTS AND A VECTOR");
        Vector p0 = SK.GetEntity(gs.point[0])->PointGetNum();
        Printf(true,  "  pointA = " PT_AS_STR, COSTR(SK.GetEntity(gs.point[0]), p0));
        Vector p1 = SK.GetEntity(gs.point[1])->PointGetNum();
        Printf(false, "  pointB = " PT_AS_STR, COSTR(SK.GetEntity(gs.point[1]), p1));
        Vector v  = SK.GetEntity(gs.vector[0])->VectorGetNum();
        v = v.WithMagnitude(1);
        Printf(true,  "  vector = " PT_AS_NUM_LINK, CO_LINK(SK.GetEntity(gs.vector[0]), v));
        double d = (p1.Minus(p0)).Dot(v);
        Printf(true,  "  proj_d = %Fi%s", SS.MmToString(d).c_str());
    } else if(gs.n == 2 && gs.lineSegments == 1 && gs.points == 1) {
        Entity *ln = SK.GetEntity(gs.entity[0]);
        Vector lp0 = SK.GetEntity(ln->point[0])->PointGetNum(),
               lp1 = SK.GetEntity(ln->point[1])->PointGetNum();
        Printf(false, "%FtLINE SEGMENT AND POINT%E");
        Printf(true,  "   ln thru " PT_AS_STR, COSTR(SK.GetEntity(ln->point[0]), lp0));
        Printf(false, "           " PT_AS_STR, COSTR(SK.GetEntity(ln->point[1]), lp1));
        Entity *p  = SK.GetEntity(gs.point[0]);
        Vector pp = p->PointGetNum();
        Printf(true,  "     point " PT_AS_STR, COSTR(p, pp));
        Printf(true,  " pt-ln distance = %Fi%s%E",
            SS.MmToString(pp.DistanceToLine(lp0, lp1.Minus(lp0))).c_str());
        hEntity wrkpl = SS.GW.ActiveWorkplane();
        if(wrkpl != Entity::FREE_IN_3D && !(p->workplane == wrkpl && ln->workplane == wrkpl)) {
            Vector ppw  = pp.ProjectInto(wrkpl);
            Vector lp0w = lp0.ProjectInto(wrkpl);
            Vector lp1w = lp1.ProjectInto(wrkpl);
            Printf(false, "    or distance = %Fi%s%E (in workplane)",
                SS.MmToString(ppw.DistanceToLine(lp0w, lp1w.Minus(lp0w))).c_str());
        }
    } else if(gs.n == 2 && gs.vectors == 2) {
        Printf(false, "%FtTWO VECTORS");

        Vector v0 = SK.GetEntity(gs.entity[0])->VectorGetNum(),
               v1 = SK.GetEntity(gs.entity[1])->VectorGetNum();
        v0 = v0.WithMagnitude(1);
        v1 = v1.WithMagnitude(1);

        Printf(true,  "  vectorA = " PT_AS_NUM_LINK, CO_LINK(SK.GetEntity(gs.entity[0]), v0));
        Printf(false, "  vectorB = " PT_AS_NUM_LINK, CO_LINK(SK.GetEntity(gs.entity[1]), v1));

        double theta = acos(v0.Dot(v1));
        Printf(true,  "    angle = %Fi%2%E degrees", theta*180/PI);
        while(theta < PI/2) theta += PI;
        while(theta > PI/2) theta -= PI;
        Printf(false, " or angle = %Fi%2%E (mod 180)", theta*180/PI);
    } else if(gs.n == 2 && gs.faces == 2) {
        Printf(false, "%FtTWO PLANE FACES");

        ListFaces();

        Vector n0 = SK.GetEntity(gs.face[0])->FaceGetNormalNum();
        Vector n1 = SK.GetEntity(gs.face[1])->FaceGetNormalNum();

        double theta = acos(n0.Dot(n1));
        Printf(true,  "         angle = %Fi%2%E degrees", theta*180/PI);
        while(theta < PI/2) theta += PI;
        while(theta > PI/2) theta -= PI;
        Printf(false, "      or angle = %Fi%2%E (mod 180)", theta*180/PI);

        if(fabs(theta) < 0.01) {
            Vector p0 = SK.GetEntity(gs.face[0])->FaceGetPointNum();
            Vector p1 = SK.GetEntity(gs.face[1])->FaceGetPointNum();

            double d  = (p1.Minus(p0)).Dot(n0);
            Printf(true,  "      distance = %Fi%s", SS.MmToString(d).c_str());
        }
    } else if(gs.n == 3 && gs.faces == 3) {
        Printf(false, "%FtTHREE PLANE FACES");

        ListFaces();

        // We should probably compute and show the intersection point if there is one.

    } else if(gs.n == 0 && gs.constraints == 1) {
        Constraint *c = SK.GetConstraint(gs.constraint[0]);
        // Its alias, if it has one, and what it is.
        const std::string desc = c->alias.empty() ? c->HandleDescription() :
            ssprintf("%s  (%s)", c->alias.c_str(), c->HandleDescription().c_str());

        if(c->type == Constraint::Type::COMMENT) {
            Printf(false, "%FtCOMMENT%E  %s", desc.c_str());
            if(c->ptA != Entity::NO_ENTITY) {
                Vector p = SK.GetEntity(c->ptA)->PointGetNum();
                Printf(true,  "  attached to point at: " PT_AS_STR, COSTR(SK.GetEntity(c->ptA), p));
                Vector dv = c->disp.offset;
                Printf(false, "    distance = %Fi%s", SS.MmToString(dv.Magnitude()).c_str());
                Printf(false, "  d(x, y, z) = " PT_AS_STR_NO_LINK, COSTR_NO_LINK(dv));
            }
        } else if(c->HasLabel()) {
            if(c->reference) {
                Printf(false, "%FtREFERENCE%E  %s", desc.c_str());
            } else {
                Printf(false, "%FtDIMENSION%E  %s", desc.c_str());
            }
            Printf(true, "  %Fd%f%D%Ll%s  reference",
                   &ScreenConstraintToggleReference, gs.constraint[0].v,
                   c->reference ? CHECK_TRUE : CHECK_FALSE);
            // Which drive sets it's in, which say whether it drives.
            if(c->InDriveSet()) {
                Group *g = SK.GetGroup(c->group);
                std::string sets;
                for(int i = 0; i < (int)g->driveSets.size(); i++) {
                    if(!g->DriveSetHas(i, c->h.v)) continue;
                    if(!sets.empty()) sets += ", ";
                    sets += g->DriveSetName(i);
                }
                Printf(false, "  %Fgin the drive sets %s%E", sets.c_str());
                AddTip(0, MAX_COLS, "it drives while one of them does");
            }
            if(c->type == Constraint::Type::DIAMETER) {
                Printf(false, "  %Fd%f%D%Ll%s  use radius",
                       &ScreenConstraintShowAsRadius, gs.constraint[0].v,
                       c->other ? CHECK_TRUE : CHECK_FALSE);
            }
        } else {
            Printf(false, "%FtCONSTRAINT%E  %s", desc.c_str());
        }
        // Of a rigid body, all that it holds, to select.
        if(c->type == Constraint::Type::RIGID) {
            int held = (int)SS.RigidBodyEntities(c->h).size();
            Printf(true, "  %Fdholds %d lines, curves and points rigid%E  "
                         "%Fl%Ll%D%f[select them all]%E",
                   held, c->h.v, &ScreenSelectRigidBody);
        }
        if(c->type != Constraint::Type::COMMENT) {
            if(c->alias.empty()) {
                Printf(true, "  %Ftalias%E   (none) %Fl%Lc%D%f[set]%E",
                       gs.constraint[0].v, &ScreenChangeConstraintAlias);
            } else {
                Printf(true, "  %Ftalias%E   %s %Fl%Lc%D%f[change]%E %Fl%Lx%D%f[clear]%E",
                       c->alias.c_str(), gs.constraint[0].v, &ScreenChangeConstraintAlias,
                       gs.constraint[0].v, &ScreenChangeConstraintAlias);
            }
            AddTip(0, MAX_COLS, "a name for it, in the motion window and the dimension stream; "
                                "each names one dimension, whatever the case");
        }
        // The least and the most it may be.
        if(c->CanBeLimited()) {
            uint32_t v = gs.constraint[0].v;
            for(int which : { (int)Constraint::LIMIT_MIN, (int)Constraint::LIMIT_MAX }) {
                bool least = (which == Constraint::LIMIT_MIN);
                const char *name = least ? "least" : "most ";
                int set = least ? 'a' : 'c', clear = least ? 'b' : 'd';
                if(c->limits & which) {
                    double bound = least ? c->limitMin : c->limitMax;
                    Printf(least, "  %Ft%s%E   %s %Fl%Lp%D%f[change]%E %Fl%Lp%D%f[clear]%E",
                           name, c->LimitValueString(bound).c_str(),
                           set, v, &ScreenChangeConstraintLimit,
                           clear, v, &ScreenChangeConstraintLimit);
                } else {
                    Printf(least, "  %Ft%s%E   (none) %Fl%Lp%D%f[set]%E",
                           name, set, v, &ScreenChangeConstraintLimit);
                }
                AddTip(0, MAX_COLS, least ? "the least it may be; the moves are checked "
                                            "against it, and shown where they go past it" :
                                            "the most it may be; the moves are checked "
                                            "against it, and shown where they go past it");
            }
        }
        // And how far the real one may be from its value, for the uncertainty
        // of what it holds: what repeats on every move, and what's fixed;
        // how it's spread; and whether it's an axis the robot drives.
        if(c->CanHaveUncertainty()) {
            uint32_t v = gs.constraint[0].v;
            for(bool fixed : { false, true }) {
                double pm = fixed ? c->uncFixed : c->uncRepeat;
                const char *name = fixed ? "± fixed " : "± repeat";
                int set = fixed ? 'f' : 'r', clear = fixed ? 'F' : 'R';
                if(pm > 0) {
                    Printf(!fixed, "  %Ft%s%E  %s %Fl%Lp%D%f[change]%E %Fl%Lp%D%f[clear]%E",
                           name, SS.UncertaintyValueString(*c, pm).c_str(),
                           set, v, &ScreenChangeConstraintUnc,
                           clear, v, &ScreenChangeConstraintUnc);
                } else {
                    Printf(!fixed, "  %Ft%s%E  (none) %Fl%Lp%D%f[set]%E", name,
                           set, v, &ScreenChangeConstraintUnc);
                }
                AddTip(0, MAX_COLS, fixed ? "how far the real one may be from its value, the "
                                            "same on every move" :
                                            "how far the real one may be from its value, "
                                            "anew on every move");
            }
            Printf(false, "  %Fd%f%D%Lu%s  spread evenly%E",
                   &ScreenChangeConstraintUnc, v, c->uncUniform ? CHECK_TRUE : CHECK_FALSE);
            AddTip(0, MAX_COLS, "evenly within the ±, not as three standard deviations");
            Printf(false, "  %Fd%f%D%La%s  an axis the robot drives%E",
                   &ScreenChangeConstraintUnc, v, c->IsActuated() ? CHECK_TRUE : CHECK_FALSE);
            AddTip(0, MAX_COLS, "holds the pose as the robot makes it");
        }
        // And whether it's watched through the moves between poses.
        if(c->CanBeWatched()) {
            Printf(true, "  %Fd%f%D%Ll%s  watch through the moves%E",
                   &ScreenConstraintToggleWatched, gs.constraint[0].v,
                   c->watched ? CHECK_TRUE : CHECK_FALSE);
            AddTip(0, MAX_COLS, "measured at every step of the moves, in the motion window");
        }
        // And whether the motion tools may vary it, as a design variable.
        if(c->CanBeDesignVariable() || c->designVar) {
            Printf(false, "  %Fd%f%D%Ll%s  a design variable%E",
                   &ScreenConstraintToggleDesignVar, gs.constraint[0].v,
                   c->designVar ? CHECK_TRUE : CHECK_FALSE);
            AddTip(0, MAX_COLS, "for the motion tools to vary");
        }
        // An overlap rule: what each of its two is, the first and the second,
        // and whether just that curve; whether it holds now, or how much
        // it's broken by; and whether it's only checked.
        if(c->IsOverlapRule()) {
            uint32_t v = gs.constraint[0].v;
            for(int second = 0; second < 2; second++) {
                Printf(second == 0, "  %Ft%s%E  %s", second ? "second" : "first",
                       SS.OverlapSideName(*c, second != 0).c_str());
                Printf(false, "    %Fd%f%D%Lp%s  just this curve%E",
                       &ScreenOverlapSide, v, second ? 'b' : 'a',
                       (second ? c->other2 : c->other) ? CHECK_TRUE : CHECK_FALSE);
                AddTip(0, MAX_COLS, "not what it's part of");
                // Or all that moves with it, along the moves; as what it's
                // part of where that isn't known, which is marked, the why a
                // tip, so the row's there either way.
                std::string why = SS.OverlapBodyFallback(*c, second != 0);
                Printf(false, "    %Fd%f%D%Lp%s  the whole body it moves with%E%s",
                       &ScreenOverlapSide, v, second ? 'd' : 'c',
                       (second ? c->wholeBody2 : c->wholeBody) ? CHECK_TRUE : CHECK_FALSE,
                       why.empty() ? "" : "  (counted as what it's part of)");
                AddTip(0, MAX_COLS, why.empty() ? "along the moves" :
                                                  (why + "; along the moves, the whole body"));
            }
            if(c->overlapBroken) {
                Printf(true, "  %Fxbroken%E, by %s", SS.MmToStringSI(c->overlapBy).c_str());
            } else {
                Printf(true, "  %Fsholds%E");
            }
            Printf(false, "  %Fd%s%E", c->reference ? "only checked" : "held");
            AddTip(0, MAX_COLS, c->reference ? "as a reference: checked along the moves, not held" :
                                               "as a stop, while solving and dragging; checked "
                                               "along the moves");
            Printf(false, "  %Fd%f%D%Ll%s  a prod%E",
                   &ScreenOverlapReshapes, v, c->reshapesPoses ? CHECK_TRUE : CHECK_FALSE);
            AddTip(0, MAX_COLS, "dragged, it reshapes the poses, by their soft values, to keep "
                                "it all along the moves");
            // What it last pushed, or what stopped it, is said along the
            // foot of the sketch, as SayProdResult() has it.
            if(c->reshapesPoses) {
                Printf(false, "       %Fl%Ll%D%f[push clear]%E", v, &ScreenOverlapPushClear);
                AddTip(0, MAX_COLS, "the poses, now, by their soft values");
            }
        }
        // And whether it's shown and typed with its sign, as a position along
        // a rail; or, for how far apart two points are, made that.
        if(c->IsSignedDistance()) {
            Printf(false, "  %Fd%f%D%Ls%s  signed%E",
                   &ScreenConstraintSigned, gs.constraint[0].v,
                   c->signedValue ? CHECK_TRUE : CHECK_FALSE);
            AddTip(0, MAX_COLS, "shown and typed with its sign, through zero");
        } else if(SS.RailOfDistance(c->h).v) {
            Printf(false, "  %Fl%f%D%Lm[make it signed, along its line]%E",
                   &ScreenConstraintSigned, gs.constraint[0].v);
            AddTip(0, MAX_COLS, "so it can be zero, or past, as a position along a rail");
        }
        // A joint angle: which way it's positive, and that turned the other
        // way round, the sketch staying where it is.
        if(c->IsJointAngle()) {
            bool in3d = (c->workplane == Entity::FREE_IN_3D);
            const char *way = (c->jointAngle > 0)
                ? (in3d ? "right-handed, about its axis" : "counter-clockwise")
                : (in3d ? "left-handed, about its axis" : "clockwise");
            Printf(true, "  %Ftpositive%E  %s  %Fl%Lf%D%f[flip direction]%E", way,
                   gs.constraint[0].v, &ScreenConstraintFlipJoint);
            int flipCol = 2 + 8 + 2 + (int)strlen(way) + 2;
            AddTip(flipCol, MAX_COLS, "the sketch stays where it is; its values, at every pose "
                                      "of every motion set, and its limits, are negated");
        }

        if(c->IsProjectible()) {
            if(c->workplane == Entity::FREE_IN_3D) {
                Printf(true, "%FtNOT PROJECTED TO WORKPLANE%E");
            } else {
                Entity *w = SK.GetEntity(c->workplane);
                if(w->h.isFromRequest()) {
                    Printf(true, "%FtIN WORKPLANE%E  %Fl%Ll%D%f%h%s%E",
                        w->h.request().v,
                        (&TextWindow::ScreenSelectRequest), &(TextWindow::ScreenHoverRequest),
                        w->DescriptionString().c_str());
                } else {
                    Printf(true, "%FtIN WORKPLANE%E  %Fl%Ll%D%f%h%s%E",
                        w->h.group().v,
                        (&TextWindow::ScreenSelectGroup), (&TextWindow::ScreenHoverGroupWorkplane),
                        w->DescriptionString().c_str());
                }
            }
        }

        std::vector<hEntity> lhe = {};
        lhe.push_back(c->ptA);
        lhe.push_back(c->ptB);
        lhe.push_back(c->entityA);
        lhe.push_back(c->entityB);
        lhe.push_back(c->entityC);
        lhe.push_back(c->entityD);

        auto it = std::remove_if(lhe.begin(), lhe.end(), [](hEntity he) {
            return he == Entity::NO_ENTITY || !he.isFromRequest();
        });
        lhe.erase(it, lhe.end());

        if(!lhe.empty()) {
            if(c->reference) {
                Printf(true, "%FtMEASURES:%E");
            } else {
                Printf(true, "%FtCONSTRAINS:%E");
            }

            int a = 0;
            for(hEntity he : lhe) {
                Entity *e = SK.GetEntity(he);
                Printf(false, "%Bp   %Fl%Ll%D%f%h%s%E",
                    (a & 1) ? 'd' : 'a',
                    e->h.v, (&TextWindow::ScreenSelectEntity),
                    &(TextWindow::ScreenHoverEntity),
                    e->DescriptionString().c_str());
                a++;
            }
        }
    } else if(gs.n == 1 && gs.bodies == 1) {
        // A body picked from the envelope: what it's made of, as the envelope
        // has it, and what it's for.
        hEntity he = gs.body[0];
        std::vector<hEntity> curves;
        int b = SS.PoseEnvelopeBodyOf(he);
        if(b >= 0) {
            curves = SS.poseEnvelope.bodyCurves[b];
        } else if(!SS.PoseBodyOf(he, &curves)) {
            curves = { he };
        }
        Printf(false, "%FtBODY%E  that %s moves with, along the moves",
               SK.GetEntity(he)->DescriptionString().c_str());
        AddTip(0, MAX_COLS, "select something else too, then Constrain > Keep Apart, Keep "
                            "Inside, Keep Overlapping or Keep Not Inside, for a rule against "
                            "all of it, as the whole body it moves with");
        Printf(true, "%Ft%d LINE%s AND CURVE%s:%E", (int)curves.size(),
               curves.size() == 1 ? "" : "S", curves.size() == 1 ? "" : "S");
        int a = 0;
        for(hEntity hc : curves) {
            Entity *e = SK.entity.FindByIdNoOops(hc);
            if(!e) continue;
            Printf(false, "%Bp   %Fl%Ll%D%f%h%s%E", (a & 1) ? 'd' : 'a', e->h.v,
                   (&TextWindow::ScreenSelectEntity), &(TextWindow::ScreenHoverEntity),
                   e->DescriptionString().c_str());
            a++;
        }
        // And how near it comes to each obstacle, along the moves.
        const auto &all = SS.ObstacleClearances();
        int listed = 0;
        for(size_t i = 0; i < all.size(); i++) {
            const SolveSpaceUI::ObstacleClearance &oc = all[i];
            for(size_t j = 0; j < oc.bodies.size(); j++) {
                const SolveSpaceUI::BodyClearance &b = oc.bodies[j];
                if(std::find(curves.begin(), curves.end(), b.standIn) == curves.end()) continue;
                if(listed == 0) Printf(true, "%FtNEAREST TO EACH OBSTACLE, ALONG THE MOVES:%E");
                std::string name = SS.ObstacleName(oc.obstacle),
                            least = SS.ClearanceText(b.least, b.leastBound, oc.area),
                            now = SS.ClearanceText(b.now, b.nowBound, oc.area);
                bool close = std::isfinite(b.least) && b.least < oc.clearance - 1e2 * LENGTH_EPS;
                uint32_t link = MotionWindow::ClearanceLink(i, j);
                Printf(false, "%Bp   %Fl%Ll%D%f%h%s%E  %Fp%s%E %Fl%Ll%D%f%h[go]%E  now %s",
                       (listed & 1) ? 'd' : 'a', oc.obstacle.v, &MotionWindow::ScreenSelectObstacle,
                       &MotionWindow::ScreenHoverObstacle, name.c_str(), close ? 'x' : 'd',
                       least.c_str(), link, &MotionWindow::ScreenClearanceGo,
                       &MotionWindow::ScreenHoverClearanceBody, now.c_str());
                listed++;
            }
        }
    } else {
        int n = SS.GW.selection.n;
        Printf(false, "%FtSELECTED:%E %d item%s", n, n == 1 ? "" : "s");
        if(gs.bodies > 0) {
            Printf(false, "%Fd  %d of them a body picked from the envelope%E", gs.bodies);
            AddTip(0, MAX_COLS, "bodies are for an overlap rule: Constrain > Keep Apart, Keep "
                                "Inside, Keep Overlapping or Keep Not Inside");
        }
    }

    if(shown.screen == Screen::STYLE_INFO &&
       shown.style.v >= Style::FIRST_CUSTOM && gs.stylables > 0)
    {
        // If we are showing a screen for a particular style, then offer the
        // option to assign our selected entities to that style.
        Style *s = Style::Get(shown.style);
        Printf(true, "%Fl%D%f%Ll(assign to style %s)%E",
            shown.style.v,
            &ScreenAssignSelectionToStyle,
            s->DescriptionString().c_str());
    }
    // If any of the selected entities have an assigned style, then offer
    // the option to remove that style.
    bool styleAssigned = false;
    for(int i = 0; i < gs.entities; i++) {
        Entity *e = SK.GetEntity(gs.entity[i]);
        if(e->style.v != 0) {
            styleAssigned = true;
        }
    }
    for(int i = 0; i < gs.constraints; i++) {
        Constraint *c = SK.GetConstraint(gs.constraint[i]);
        if(c->type == Constraint::Type::COMMENT && c->disp.style.v != 0) {
            styleAssigned = true;
        }
    }
    if(styleAssigned) {
        Printf(true, "%Fl%D%f%Ll(remove assigned style)%E",
            0,
            &ScreenAssignSelectionToStyle);
    }

    // In pose mode, the paths that the selected points take between the
    // poses can be previewed, which is when they're selected.
    Group *active = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    if(active && active->PoseModeActive()) {
        bool anyPoints = gs.points > 0 || gs.lineSegments > 0 || gs.circlesOrArcs > 0;
        if(SS.posePreview.group == active->h) {
            Printf(true, "%Fl%D%f%Ll(stop previewing the paths between the poses)%E",
                   active->h.v, &TextWindow::ScreenPosePreview);
        } else if(anyPoints) {
            Printf(true, "%Fl%D%f%Ll(preview their paths between the poses)%E",
                   active->h.v, &TextWindow::ScreenPosePreview);
        }
        // And a point of it can be followed in the motion window, to see how
        // fast it goes itself, and to limit that; unless its dimensions put
        // it there already.
        if(gs.points == 1 && gs.n == 1) {
            Entity *pt = SK.GetEntity(gs.point[0]);
            const auto &tm = SS.poseTiming;
            auto at = std::find(tm.points.begin(), tm.points.end(), pt->h);
            size_t i = at - tm.points.begin();
            bool placed = at != tm.points.end() && i < tm.pointDims.size() &&
                          !tm.pointDims[i].empty();
            const Group::PointMotion *pm = active->PointMotionOf(pt->h);
            // Placed or not is known only once the moves are timed, so the
            // line's there either way, greyed when it's placed.
            if(pt->group == active->h && placed) {
                Printf(true, "%Fg(its dimensions place it)%E");
                AddTip(0, MAX_COLS, "as the motion window shows them");
            } else if(pt->group == active->h) {
                Printf(true, "%Fl%D%f%Ll%s%E", pt->h.v, &TextWindow::ScreenFollowPoint,
                       (pm && pm->follow) ? "(stop following its motion)"
                                          : "(follow its motion)");
                AddTip(0, MAX_COLS, "in the motion window, to see how fast it goes itself, "
                                    "and to limit that");
            }
        }
        // And where it is, a point, a line, or both, copied to the poses
        // ticked, as the poses' page does it, which isn't shown while
        // anything's selected; the point, or the line's start, of what moves.
        // Greyed, not gone, as S passes the poses.
        int from = active->PoseHere();
        bool others = false;
        std::vector<int> ticked = active->TickedPoses();
        for(int i : ticked) {
            others = others || (from >= 0 && active->PoseRoot(i) != active->PoseRoot(from));
        }
        if(!ticked.empty() && gs.n > 0 && gs.n == gs.points + gs.lineSegments &&
           gs.points <= 1 && gs.lineSegments <= 1 &&
           SK.GetEntity((gs.points == 1) ? gs.point[0]
                                         : SK.GetEntity(gs.entity[0])->point[0])->group ==
               active->h) {
            if(others) {
                Printf(true, "%Fl%Lw%D%f(copy where it is at %s to the poses ticked)%E",
                       active->h.v, &TextWindow::ScreenPoseCopyTicked,
                       active->PoseTitle(from).c_str());
                AddTip(0, MAX_COLS, "a point, a line, or both, copied as the poses' page does "
                                    "it; the point, or the line's start, of what moves");
            } else {
                Printf(true, "%Fg(copy where it is to the poses ticked)%E");
                AddTip(0, MAX_COLS, "greyed: no pose is ticked but the one it's at, or it isn't "
                                    "at a pose");
            }
        }
    }

    // And with only dimensions selected, all of a group with drive sets, a
    // new set of them, or a set's made them, as the group's page does it,
    // which isn't shown while anything's selected.
    if(gs.n == 0 && gs.constraints > 0) {
        hGroup hg = SK.GetConstraint(gs.constraint[0])->group;
        bool one = true, dims = false;
        for(hConstraint hc : gs.constraint) {
            Constraint *c = SK.GetConstraint(hc);
            one = one && c->group == hg;
            dims = dims || (c->HasLabel() && c->type != Constraint::Type::COMMENT);
        }
        Group *g = SK.group.FindByIdNoOops(hg);
        if(one && dims && g && hg != Group::HGROUP_REFERENCES && !g->driveSets.empty()) {
            Printf(true, "%Ftdrive sets%E  %Fl%Ln%D%f[new from selected]%E",
                   PoseLink(hg, 0), &TextWindow::ScreenDriveSet);
            for(int i = 0; i < (int)g->driveSets.size(); i++) {
                Printf(false, "   %s  %Fl%Lm%D%f[set to selected]%E",
                       g->DriveSetName(i).c_str(), PoseLink(hg, i + 1),
                       &TextWindow::ScreenDriveSet);
            }
        }
    }

    // And how free the shape of what's selected is, as a body, by its own
    // constraints alone: to hold it rigid, or dimension it till it's
    // determined; or if it's rigid, to let it go.
    if(gs.constraints == 0 && gs.faces == 0 && (gs.entities > 0 || gs.points > 1)) {
        std::vector<hEntity> entities = gs.point;
        entities.insert(entities.end(), gs.entity.begin(), gs.entity.end());
        int freedoms = SS.ShapeFreedoms(entities);
        bool rigid = false;
        if(freedoms >= 0) {
            SolveSpaceUI::BodyParts parts;
            SS.GatherBody(entities, &parts, NULL, /*quiet=*/true);
            for(const SolveSpaceUI::RigidBody &b : SS.RigidBodiesOf(SS.GW.activeGroup)) {
                for(hEntity p : b.points) {
                    if(std::find(parts.points.begin(), parts.points.end(), p) != parts.points.end()) {
                        rigid = true;
                    }
                }
            }
        }
        if(freedoms == 0 && rigid) {
            Printf(true, "%Ftshape%E  rigid  %Fl%Lu%f(unrigid)%E", &TextWindow::ScreenBodyCommand);
        } else if(freedoms == 0) {
            Printf(true, "%Ftshape%E  determined by its own constraints  %Fl%Lr%f(make rigid)%E",
                   &TextWindow::ScreenBodyCommand);
        } else if(freedoms > 0) {
            Printf(true, "%Ftshape%E  %d %s of its own  %Fl%Lr%f(make rigid)%E  "
                         "%Fl%Ld%f(fully dimension)%E",
                   freedoms, freedoms == 1 ? "freedom" : "freedoms",
                   &TextWindow::ScreenBodyCommand, &TextWindow::ScreenBodyCommand);
            if(rigid) {
                Printf(false, "       %Fl%Lu%f(unrigid what's rigid of it)%E",
                       &TextWindow::ScreenBodyCommand);
            }
        }
    }

    // And the other arrangements that the constraints allow the rest in, with
    // what's selected held where it is, as an elbow bent the other way about
    // a selected upper arm, once they're found: how many, which
    // this is of them, to go through them in turn, or to flip just one; in
    // pose mode, in every pose or just this one.
    if(gs.constraints == 0 && gs.faces == 0 && gs.points + gs.entities > 0) {
        std::vector<hEntity> entities = gs.point;
        entities.insert(entities.end(), gs.entity.begin(), gs.entity.end());
        const auto &bf = SS.branchFlips;
        if(!SS.BranchFlipsFoundFor(entities)) {
            Printf(true, "%Ftbranches%E  %Fl%Lf%f(find the flips)%E", &TextWindow::ScreenBranchFlips);
        } else {
            size_t k = bf.flips.size();
            if(k == 0) {
                Printf(true, "%Ftbranches%E  none: with this held, it's the only arrangement  "
                             "%Fl%Lf%f(find again)%E", &TextWindow::ScreenBranchFlips);
            } else {
                uint64_t bits = SS.BranchArrangement(), at = 0;
                for(uint64_t x = bits; x; x >>= 1) at ^= x;
                std::string of = (k < 31) ? ssprintf("%d", 1 << (int)k) : ssprintf("2^%d", (int)k);
                Printf(true, "%Ftbranches%E  with this held, %d %s, so %s arrangements; this is %s",
                       (int)k, k == 1 ? "flip" : "flips", of.c_str(),
                       ssprintf("%llu", (unsigned long long)at + 1).c_str());
                // %Lp takes its character from what's given, as 'p'.
                Printf(false, "          %Fl%Lp%f(previous)%E  %Fl%Ln%f(next)%E  "
                              "%Fl%Lf%f(find again)%E",
                       'p', &TextWindow::ScreenBranchFlips, &TextWindow::ScreenBranchFlips,
                       &TextWindow::ScreenBranchFlips);
                Group *g = SK.group.FindByIdNoOops(bf.group);
                if(g && g->PoseModeActive()) {
                    if(g->PosesMove()) {
                        Printf(false, "          in every pose");
                        AddTip(0, MAX_COLS, "moving between them");
                    } else {
                        Printf(false, "          %Fl%Le%f%s%E in every pose",
                               &TextWindow::ScreenBranchFlips,
                               bf.everyPose ? CHECK_TRUE : CHECK_FALSE);
                        AddTip(0, MAX_COLS, "not just this one");
                    }
                }
                const size_t MOST_LISTED = 12;
                for(size_t i = 0; i < k && i < MOST_LISTED; i++) {
                    const SolveSpaceUI::BranchFlip &f = bf.flips[i];
                    size_t moves = 0;
                    for(hEntity hp : f.points) {
                        Entity *p = SK.entity.FindByIdNoOops(hp);
                        if(p && p->group == bf.group) moves++;
                    }
                    Printf(false, "  %d  %s  about %s and %s, %d %s  %Fl%Lx%D%f(flip)%E",
                           (int)i + 1, (bits & ((uint64_t)1 << i)) ? "flipped " : "as found",
                           SS.PosePointName(f.a, {}).c_str(), SS.PosePointName(f.b, {}).c_str(),
                           (int)moves, moves == 1 ? "point moves" : "points move",
                           (uint32_t)i, &TextWindow::ScreenBranchFlips);
                }
                if(k > MOST_LISTED) {
                    Printf(false, "     and %d more", (int)(k - MOST_LISTED));
                }
            }
            std::string more;
            auto add = [&](int count, const char *what) {
                if(count <= 0) return;
                if(!more.empty()) more += "; ";
                more += ssprintf("%d %s", count, what);
            };
            add(bf.free, "free to go round anyway");
            add(bf.mirrored, "would mirror a rigid body or an arc");
            add(bf.failed, "wouldn't solve");
            if(!more.empty()) Printf(false, "          not flips: %s", more.c_str());
            if(bf.stopped) {
                Printf(false, "          stopped looking, with as many as it could take");
            }
        }
    }

    Printf(true, "%Fl%f%Ll(unselect all)%E", &TextWindow::ScreenUnselectAll);
}

void TextWindow::ScreenBodyCommand(int link, uint32_t v) {
    switch(link) {
        case 'r': MotionWindow::MenuMotion(Command::MOTION_MAKE_RIGID); break;
        case 'u': MotionWindow::MenuMotion(Command::MOTION_UNRIGID); break;
        case 'd': MotionWindow::MenuMotion(Command::MOTION_FULLY_DIMENSION); break;
    }
}

void TextWindow::ScreenBranchFlips(int link, uint32_t v) {
    switch(link) {
        case 'f': MotionWindow::MenuMotion(Command::MOTION_BRANCH_FLIPS); break;
        case 'n': Act::StepBranchArrangement(+1); break;
        case 'p': Act::StepBranchArrangement(-1); break;
        case 'x': Act::MakeBranchFlip(v); break;
        case 'e': Act::SetBranchFlipsEveryPose(!SS.branchFlips.everyPose); break;
    }
    SS.ScheduleShowTW();
}

void TextWindow::GoToScreen(Screen screen) {
    shown.screen = screen;
}

} // namespace SolveSpace
