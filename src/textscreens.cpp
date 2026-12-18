//-----------------------------------------------------------------------------
// The text-based browser window, used to view the structure of the model by
// groups and for other similar purposes.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"

namespace SolveSpace {

// The columns of a link of the row just printed, as found by its function and
// letter; false, if it printed nothing there.
static bool LinkCols(TextWindow *tw, TextWindow::LinkFunction *f, int link, int *c0, int *c1) {
    int r = tw->rows - 1;
    *c0 = *c1 = -1;
    if(r < 0) return false;
    for(int c = 0; c < TextWindow::MAX_COLS; c++) {
        if(tw->meta[r][c].f != f || tw->meta[r][c].link != link) continue;
        if(*c0 < 0) *c0 = c;
        *c1 = c + 1;
    }
    return *c0 >= 0;
}
// A tip on a link of the row just printed, over the cells it was printed in.
static void TipOnLink(TextWindow *tw, TextWindow::LinkFunction *f, int link,
                      const std::string &tip) {
    int c0, c1;
    if(LinkCols(tw, f, link, &c0, &c1)) tw->AddTip(c0, c1, tip);
}

//-----------------------------------------------------------------------------
// A navigation bar that always appears at the top of the window, with a
// link to bring us back home.
//-----------------------------------------------------------------------------
void TextWindow::ScreenHome(int link, uint32_t v) {
    SS.TW.GoToScreen(Screen::LIST_OF_GROUPS);
}
void TextWindow::ShowHeader(bool withNav) {
    ClearScreen();

    const char *header;
    std::string desc;
    if(SS.GW.LockedInWorkplane()) {
        header = "in plane: ";
        desc = SK.GetEntity(SS.GW.ActiveWorkplane())->DescriptionString();
    } else {
        header = "drawing / constraining in 3d";
        desc = "";
    }

    // Navigation buttons
    if(withNav) {
        Printf(false, " %Fl%Lh%fhome%E   %Ft%s%E%s",
            (&TextWindow::ScreenHome), header, desc.c_str());
    } else {
        Printf(false, "        %Ft%s%E%s", header, desc.c_str());
    }

    // Leave space for the icons that are painted here.
    Printf(false, "");
    Printf(false, "");
}

//-----------------------------------------------------------------------------
// The screen that shows a list of every group in the sketch, with options
// to hide or show them, and to view them in detail. This is our home page.
//-----------------------------------------------------------------------------
void TextWindow::ScreenSelectGroup(int link, uint32_t v) {
    GraphicsWindow::MenuEdit(Command::UNSELECT_ALL);
    SS.TW.GoToScreen(Screen::GROUP_INFO);
    SS.TW.shown.group.v = v;
}
void TextWindow::ScreenToggleGroupShown(int link, uint32_t v) {
    hGroup hg = { v };
    // Saved with the sketch, so remembered to undo, as showing them all is;
    // and what's selected let go of, as a tool's set-group-option visible
    // does, being the same.
    Group *g = SK.GetGroup(hg);
    if(!Act::SetGroupOption(hg, Act::GroupOption::VISIBLE, !g->visible)) return;
    // If a group was just shown, then it might not have been generated
    // previously, so regenerate.
    SS.GenerateAll();
}
// A group's paths drawn over the sketch: t, from the list of groups, those of
// the set it's in, or none; or as chosen on its page, n for none, o for the
// set it's in, a for every set but the tests.
void TextWindow::ScreenGroupPaths(int link, uint32_t v) {
    hGroup hg = { v };
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return;
    int paths = Group::PATHS_NONE;
    switch(link) {
        case 't':
            paths = (g->pathsShown == Group::PATHS_NONE) ? Group::PATHS_OWN_SET
                                                         : Group::PATHS_NONE;
            break;
        case 'o': paths = Group::PATHS_OWN_SET; break;
        case 'a': paths = Group::PATHS_EVERY_SET; break;
    }
    Act::SetGroupPaths(hg, paths);
}

// Which groups are shown is saved with the sketch, so it's remembered to undo.
bool Act::ShowGroups(GroupsShown which) {
    auto shown = [which](const Group *g) {
        switch(which) {
        case GroupsShown::ALL:           return true;
        case GroupsShown::UNCONSTRAINED: return g->solved.dof != 0;
        case GroupsShown::NONE:          return false;
        }
        return g->visible;
    };
    // Shown as they are already, nothing to undo.
    bool changes = false;
    for(hGroup hg : SK.groupOrder) {
        Group *g = SK.GetGroup(hg);
        changes = changes || (g->visible != shown(g));
    }
    if(!changes) return true;
    SS.UndoRemember();
    for(hGroup hg : SK.groupOrder) {
        Group *g = SK.GetGroup(hg);
        g->visible = shown(g);
    }
    SS.GW.persistentDirty = true;
    SS.GW.previewDirty = true;
    return true;
}
void TextWindow::ScreenShowGroupsSpecial(int link, uint32_t v) {
    switch(link) {
    case 's': Act::ShowGroups(Act::GroupsShown::ALL); break;
    case 'c': Act::ShowGroups(Act::GroupsShown::UNCONSTRAINED); break;
    case 'h': Act::ShowGroups(Act::GroupsShown::NONE); break;
    }
}
void TextWindow::ScreenActivateGroup(int link, uint32_t v) {
    SS.GW.activeGroup.v = v;
    SK.GetGroup(SS.GW.activeGroup)->Activate();
    SS.GW.ClearSuper();
}
// Failed to solve: whatever's pending in the sketch, as a drag, stopped; but
// what's selected, and the page shown, as they were, since that may be where
// a value's being typed or stepped. That it failed is said along the foot of
// the sketch, and by its dimensions' step row, which links to the page of
// what failed, as ERR in the list of groups does. Except a dimension's value
// dragged, which puts it back to where it last solved, and goes on.
void TextWindow::ReportHowGroupSolved(hGroup hg) {
    auto op = SS.GW.pending.operation;
    if(op != GraphicsWindow::Pending::NONE &&
       op != GraphicsWindow::Pending::DRAGGING_DIM_VALUE) {
        SS.GW.ClearPending();
    }
    SS.ScheduleShowTW();
}
void TextWindow::ScreenHowGroupSolved(int link, uint32_t v) {
    if(SS.GW.activeGroup.v != v) {
        ScreenActivateGroup(link, v);
    }
    SS.TW.GoToScreen(Screen::GROUP_SOLVE_INFO);
    SS.TW.shown.group.v = v;
    // Solved, with freedoms left: those shaken, one at a time.
    Group *g = SK.group.FindByIdNoOops(hGroup{ v });
    if(g && g->IsSolvedOkay() && g->solved.dof > 0) Act::ShakeFreedoms(g->h);
}
bool Act::ShakeFreedoms(hGroup hg, int driveSet) {
    return SS.ShakeFreedoms(hg, driveSet);
}
void TextWindow::ScreenShakeFreedoms(int link, uint32_t v) {
    Act::ShakeFreedoms(hGroup{ v });
}
void TextWindow::ScreenShowConfiguration(int link, uint32_t v) {
    SS.TW.GoToScreen(Screen::CONFIGURATION);
}
void TextWindow::ScreenShowEditView(int link, uint32_t v) {
    SS.TW.GoToScreen(Screen::EDIT_VIEW);
}
void TextWindow::ScreenGoToWebsite(int link, uint32_t v) {
    Platform::OpenInBrowser("http://solvespace.com/txtlink");
}
void TextWindow::ShowListOfGroups() {
    const char *radioTrue  = " " RADIO_TRUE  " ",
               *radioFalse = " " RADIO_FALSE " ",
               *checkTrue  = " " CHECK_TRUE  " ",
               *checkFalse = " " CHECK_FALSE " ";

    // The row's background, for where a group has no colour for its paths.
    auto rowColor = [](char bg) {
        for(const Color *c = bgColors; c->c; c++) {
            if(c->c == bg) return c->color;
        }
        return RgbaColor::From(0, 0, 0);
    };

    Printf(true, "%Ft active");
    Printf(false, "%Ft    shown dof path group-name%E");
    bool afterActive = false;
    bool backgroundParity = false;
    for(hGroup hg : SK.groupOrder) {
        Group *g = SK.GetGroup(hg);
        // After the active group, hidden, unless it isn't built on it.
        bool hidden = afterActive && !SS.LaterGroupShown(hg);

        std::string s = g->DescriptionString();
        bool active = (g->h == SS.GW.activeGroup);
        bool shown = g->visible;
        bool ok = g->IsSolvedOkay();
        bool warn = (g->type == Group::Type::DRAWING_WORKPLANE &&
                     g->polyError.how != PolyError::GOOD) ||
                    ((g->type == Group::Type::EXTRUDE ||
                      g->type == Group::Type::LATHE) &&
                     SK.GetGroup(g->opA)->polyError.how != PolyError::GOOD);
        int dof = g->solved.dof;
        char sdof[16] = "ok ";
        if(ok && dof > 0) {
            if(dof > 999) {
              strcpy(sdof, "###");
            } else {
              sprintf(sdof, "%-3d", dof);
            }
        }
        std::string suffix;
        if(g->forceToMesh || g->IsTriangleMeshAssembly()) {
            suffix = " (∆)";
        }

        bool ref = (g->h == Group::HGROUP_REFERENCES);
        // Whether it has poses to draw the paths between, in any of its sets;
        // ticked if they're drawn, grey if they can't be, as it isn't in pose
        // mode with none but those; and by it, the colour they're drawn in.
        bool posed = false;
        for(int i = 0; i < g->MotionSetCount() && !posed; i++) {
            int own = g->motionSets.empty() ? 0 : g->activeMotionSet;
            int n = 0;
            if(i == own) {
                n = g->PoseCount();
            } else {
                while(n < Group::MAX_POSES && (g->motionSets[i].posesTaught & (1 << n))) n++;
            }
            posed = (n >= 2);
        }
        bool pathable = !ref && !hidden && posed;
        bool pathsOn = pathable && g->pathsShown != Group::PATHS_NONE;
        bool pathsDrawn = pathsOn && !SS.GroupPathSets(g).empty();
        char bg = backgroundParity ? 'd' : 'a';
        RgbaColor swatch = (pathsOn && g->pathColor > 0) ? SolveSpaceUI::GroupPathColor(g->pathColor)
                                                         : rowColor(bg);
        Printf(false,
               "%Bp%Fd "
               "%Ft%s%Fb%D%f%Ll%s%E "
               "%Fb%s%D%f%Ll%s%E  "
               "%Fp%D%f%s%Ll%s%E "
               "%Fp%s%D%f%Lt%s%E%Bz %Bp "
               "%Fp%Ll%D%f%s%E%s",
               // Alternate between light and dark backgrounds, for readability
               backgroundParity ? 'd' : 'a',
               // Link that activates the group
               ref ? "   " : "",
               g->h.v, (&TextWindow::ScreenActivateGroup),
               ref ? "" : (active ? radioTrue : radioFalse),
               // Link that hides or shows the group
               hidden ? " - " : "",
               g->h.v, (&TextWindow::ScreenToggleGroupShown),
               hidden ? "" : (shown ? checkTrue : checkFalse),
               // Link to the errors, if a problem occurred while solving
               ok ? (warn ? 'm' : (dof > 0 ? 'i' : 's')) : 'x',
               g->h.v, (&TextWindow::ScreenHowGroupSolved),
               ok ? ((warn && SS.checkClosedContour) ? "err" : sdof) : "",
               ok ? "" : "ERR",
               // Link that draws its paths, or not, and their colour
               (pathsOn && !pathsDrawn) ? 'g' : 'l',
               hidden ? " - " : (pathable ? "" : "   "),
               g->h.v, (&TextWindow::ScreenGroupPaths),
               pathable ? (pathsOn ? checkTrue : checkFalse) : "",
               &swatch, bg,
               // Link to a screen that gives more details on the group
               g->suppress ? 'g' : 'l',
               g->h.v, (&TextWindow::ScreenSelectGroup), s.c_str(),
               suffix.c_str());

        if(active) afterActive = true;
        backgroundParity = !backgroundParity;
    }

    Printf(true, "  %Fl%Ls%fshow all%E / %Fl%Lc%fonly unconstrained%E / %Fl%Lh%fhide all%E",
        &(TextWindow::ScreenShowGroupsSpecial),
        &(TextWindow::ScreenShowGroupsSpecial),
        &(TextWindow::ScreenShowGroupsSpecial));
    Printf(true,  "  %Fl%Ls%fline styles%E /"
                   " %Fl%Ls%fview%E /"
                   " %Fl%Ls%fconfiguration%E",
        &(TextWindow::ScreenShowListOfStyles),
        &(TextWindow::ScreenShowEditView),
        &(TextWindow::ScreenShowConfiguration));

    // The active group's poses, its drive sets, if it has any, and its
    // dimensions, from which they're taught.
    ShowPoses(SS.GW.activeGroup, /*onHome=*/true);
    ShowDriveSets(SS.GW.activeGroup, /*onHome=*/true);
    ShowGroupDimensions(SS.GW.activeGroup);
}

//-----------------------------------------------------------------------------
// A group's poses: teaching them, pose mode, and moving between them. In full
// on the group's own screen, and in one line on the home screen for the
// active group, once it has a pose, so that playing a move is always to hand.
//-----------------------------------------------------------------------------

// Not the references, which have no poses.
bool Act::SetPoseMode(hGroup hg, bool on) {
    if(!SK.group.FindByIdNoOops(hg)) return false;
    if(hg == Group::HGROUP_REFERENCES) {
        Error(_("The references have no poses, to be in pose mode."));
        return false;
    }
    SS.SetPoseMode(hg, on);
    return true;
}
void TextWindow::ScreenPoseMode(int link, uint32_t v) {
    Group *g = SK.GetGroup(hGroup{ v });
    Act::SetPoseMode(g->h, !g->poseMode);
}
void TextWindow::ScreenPoseTeach(int link, uint32_t v) {
    SS.TeachPose(PoseLinkGroup(v), PoseLinkIndex(v));
}
// Refused before it moved, which it says, nothing's changed, so there's no
// step to undo; but stopped on the way, where it is is one.
bool Act::GoToPose(hGroup hg, int pose) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    double s = g->poseS;
    int editing = g->poseEditing, blendAt = g->poseBlendAt;
    SS.UndoRemember();
    if(SS.MovePoseTo(hg, pose)) return true;
    g = SK.GetGroup(hg);
    if(g->poseS == s && g->poseEditing == editing && g->poseBlendAt == blendAt) {
        SS.UndoUnremember();
    }
    return false;
}
void TextWindow::ScreenPoseGo(int link, uint32_t v) {
    Act::GoToPose(PoseLinkGroup(v), PoseLinkIndex(v));
}
void TextWindow::ScreenPoseEdit(int link, uint32_t v) {
    hGroup hg = PoseLinkGroup(v);
    if(SK.GetGroup(hg)->PoseEditing() == PoseLinkIndex(v)) {
        SS.StopPoseEdit(hg);
    } else {
        SS.EditPose(hg, PoseLinkIndex(v));
    }
}
// The next pose, being shaped: t to teach it, d to be done, teaching it if
// it's changed.
void TextWindow::ScreenPoseNext(int link, uint32_t v) {
    hGroup hg = { v };
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return;
    if(link == 't') {
        SS.TeachPose(hg, g->PoseCount());
    } else {
        SS.StopPoseEdit(hg);
    }
}
bool Act::AddPoseDrivers(hGroup hg) {
    if(!SK.group.FindByIdNoOops(hg)) return false;
    std::string said;
    int added = SS.AddPoseDrivers(hg, /*rememberForUndo=*/true, &said);
    if(added < 0) {
        Error("%s", said.c_str());
    } else {
        Message("%s", said.c_str());
    }
    return added >= 0;
}
void TextWindow::ScreenPoseAddDrivers(int link, uint32_t v) {
    Act::AddPoseDrivers(hGroup{ v });
}
void TextWindow::ScreenPoseInsert(int link, uint32_t v) {
    SS.InsertPose(PoseLinkGroup(v), PoseLinkIndex(v));
}
void TextWindow::ScreenPoseDelete(int link, uint32_t v) {
    SS.DeletePose(PoseLinkGroup(v), PoseLinkIndex(v));
}
// Whether a prod may change anything at a pose: the other way to what it
// does now.
void TextWindow::ScreenPoseLock(int link, uint32_t v) {
    hGroup hg = PoseLinkGroup(v);
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return;
    int i = PoseLinkIndex(v);
    SS.SetPoseLocked(hg, i, !g->PoseLocked(i));
}
// A pose ticked, or not, for what's typed or stepped to change it too; not
// remembered for undo, as what's selected isn't.
bool Act::TickPose(hGroup hg, int pose, bool ticked) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || pose < 0 || pose >= g->PoseCount()) return false;
    g->TickPose(pose, ticked);
    SS.ScheduleShowTW();
    return true;
}
void TextWindow::ScreenPoseTick(int link, uint32_t v) {
    hGroup hg = PoseLinkGroup(v);
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return;
    int i = PoseLinkIndex(v);
    Act::TickPose(hg, i, !g->PoseTicked(i));
}
bool Act::UntickPoses(hGroup hg) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    g->poseTicked.clear();
    SS.ScheduleShowTW();
    return true;
}
void TextWindow::ScreenPoseUntickAll(int link, uint32_t v) {
    Act::UntickPoses(hGroup{ v });
}
bool Act::CopyPoseToTicked(hGroup hg, bool all, hEntity point, hEntity line) {
    return SS.CopyPoseToTicked(hg, all, point, line);
}
// The pose the group is at copied to those ticked: a for every value, or w
// for where what's selected is, a point, a line, or both.
void TextWindow::ScreenPoseCopyTicked(int link, uint32_t v) {
    hEntity point = {}, line = {};
    if(link == 'w') {
        SS.GW.GroupSelection();
        const auto &gs = SS.GW.gs;
        if(gs.points == 1) point = gs.point[0];
        if(gs.lineSegments == 1) line = gs.entity[0];
        if(gs.n != gs.points + gs.lineSegments || gs.points > 1 || gs.lineSegments > 1) {
            point = {};
            line = {};
        }
    }
    Act::CopyPoseToTicked(hGroup{ v }, link == 'a', point, line);
}
// A pin let go of: of the group, and which, as PinLink says.
static uint32_t PinLink(hGroup hg, int i) { return (hg.v << 10) | (uint32_t)(i & 1023); }
bool Act::Unpin(hGroup hg, int pin) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || pin < 0 || pin >= (int)g->posePins.size()) return false;
    SS.RemovePosePin(hg, pin);
    return true;
}
void TextWindow::ScreenPoseUnpin(int link, uint32_t v) {
    Act::Unpin(hGroup{ v >> 10 }, (int)(v & 1023));
}
// A pose's own page, from its letter.
void TextWindow::ScreenPoseInfo(int link, uint32_t v) {
    SS.TW.shown.pose = v;
    SS.TW.GoToScreen(Screen::POSE_INFO);
    SS.ScheduleShowTW();
}
// Its alias: s to set or change it, x to clear it.
void TextWindow::ScreenPoseAlias(int link, uint32_t v) {
    hGroup hg = PoseLinkGroup(v);
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return;
    int i = PoseLinkIndex(v);
    if(link == 'x') {
        SS.SetPoseAlias(hg, i, "");
        return;
    }
    SS.TW.edit.meaning = Edit::POSE_ALIAS;
    SS.TW.edit.i = (int)v;
    SS.TW.ShowEditControl(10, g->PoseAliasOf(i));
}
// What it's linked to: l to link it to another, u to unlink it.
void TextWindow::ScreenPoseLinking(int link, uint32_t v) {
    hGroup hg = PoseLinkGroup(v);
    if(link == 'u') {
        SS.UnlinkPose(hg, PoseLinkIndex(v));
        return;
    }
    SS.TW.edit.meaning = Edit::POSE_LINK;
    SS.TW.edit.i = (int)v;
    SS.TW.ShowEditControl(10, "");
}

void TextWindow::ShowPoseInfo() {
    hGroup hg = PoseLinkGroup(shown.pose);
    Group *g = SK.group.FindByIdNoOops(hg);
    int i = PoseLinkIndex(shown.pose);
    if(!g || i >= g->PoseCount()) {
        GoToScreen(Screen::LIST_OF_GROUPS);
        Show();
        return;
    }
    int n = g->PoseCount();
    uint32_t link = PoseLink(hg, i);
    std::string label = g->PoseLabel(i);
    Printf(true, "%FtPOSE%E  %c%s%s   %Fdof %s%E", Group::PoseName(i),
           label.empty() ? "" : "  ", label.c_str(), g->DescriptionString().c_str());

    const std::string &alias = g->PoseAliasOf(i);
    if(alias.empty()) {
        Printf(true, "  %Ftalias%E   (none) %Fl%Ls%D%f[set]%E", link, &ScreenPoseAlias);
    } else {
        Printf(true, "  %Ftalias%E   %s %Fl%Ls%D%f[change]%E %Fl%Lx%D%f[clear]%E",
               alias.c_str(), link, &ScreenPoseAlias, link, &ScreenPoseAlias);
    }

    // The same position as others, or not.
    std::vector<int> linked = g->PoseLinked(i);
    int root = g->PoseRoot(i);
    if(root != i) {
        Printf(false, "  %Ftlinked%E  the same as %Fl%Lo%D%f%c%E, always %Fl%Lu%D%f[unlink]%E",
               PoseLink(hg, root), &ScreenPoseInfo, Group::PoseName(root),
               link, &ScreenPoseLinking);
    } else if(linked.size() > 1) {
        std::string also;
        for(int j : linked) {
            if(j != i) also += ssprintf("%s%c", also.empty() ? "" : ", ", Group::PoseName(j));
        }
        Printf(false, "  %Ftlinked%E  used again at %s %Fl%Lu%D%f[unlink this one]%E",
               also.c_str(), link, &ScreenPoseLinking);
    } else {
        Printf(false, "  %Ftlinked%E  no %Fl%Ll%D%f[link to another]%E",
               link, &ScreenPoseLinking);
    }
    if(linked.size() > 1) {
        std::string all;
        for(int j : linked) all += ssprintf("%s%c", all.empty() ? "" : ", ", Group::PoseName(j));
        AddTip(0, MAX_COLS, "changing any of " + all + " changes them all");
    }

    Printf(true, "  %Fl%Lg%D%f[go]%E %Fl%Le%D%f%s%E %Fl%Lt%D%f[teach]%E "
                 "%Fl%Li%D%f[insert after]%E %Fl%Lx%D%f[delete]%E",
           link, &ScreenPoseGo, link, &ScreenPoseEdit,
           (g->PoseEditing() == i) ? "[done]" : "[edit]",
           link, &ScreenPoseTeach, link, &ScreenPoseInsert, link, &ScreenPoseDelete);

    // The moves to it and from it.
    const auto &tm = SS.poseTiming;
    bool timed = (tm.group == hg && (int)tm.moves.size() == n - 1);
    for(int k : { i - 1, i }) {
        if(k < 0 || k + 1 >= n) continue;
        std::string time = timed ? ssprintf("  %.3g s", tm.moves[k].time) : std::string();
        Printf(k == i - 1 || i == 0, "  %Ftmove%E  %Fl%Lg%D%f%s%E%s",
               PoseLink(hg, k + 1), &ScreenPoseGo, g->PoseMoveName(k).c_str(), time.c_str());
    }

    // And where each dimension is at it.
    Printf(true, "%Ft dimensions at this pose%E");
    int a = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !(c.poseTaught & (1 << i)) || !c.CanBePosed()) continue;
        std::string value = c.LimitValueString(c.poseValue[i]);
        // Padded by the characters it has, as the degree sign is one, not two.
        int chars = 0;
        for(unsigned char ch : value) chars += ((ch & 0xC0) != 0x80) ? 1 : 0;
        Printf(false, "%Bp   %s%s %Fl%Ll%D%f%h%s%E",
               (a & 1) ? 'd' : 'a', value.c_str(),
               std::string(std::max(1, 14 - chars), ' ').c_str(),
               c.h.v, &ScreenSelectConstraint, &ScreenHoverConstraint,
               c.DescriptionString().c_str());
        a++;
    }
    if(a == 0) Printf(false, "%Ba   (none)");
    Printf(true, "(or %Fl%Ll%fback to home screen%E)", &ScreenHome);
}

// Each as a tool's is, saying why not.
void TextWindow::ScreenPoseStep(int link, uint32_t v) {
    Act::StepPose(hGroup{ v }, (link == '>') ? 1 : -1);
}
void TextWindow::ScreenPosePlay(int link, uint32_t v) {
    Act::PlayPoses(hGroup{ v }, !SS.posePlay.playing);
}
bool Act::SetPlayLoop(bool loop) {
    SS.posePlay.loop = loop;
    SS.ScheduleShowTW();
    SS.ScheduleShowMW();
    return true;
}
void TextWindow::ScreenPoseLoop(int link, uint32_t v) {
    Act::SetPlayLoop(!SS.posePlay.loop);
}
void TextWindow::ScreenPoseChangeS(int link, uint32_t v) {
    Group *g = SK.GetGroup(hGroup{ v });
    SS.TW.ShowEditControl(6, ssprintf("%.6g", g->poseS));
    SS.TW.edit.meaning = Edit::POSE_S;
    SS.TW.edit.group = g->h;
}
bool Act::SetPoseSteps(hGroup hg, int steps) {
    if(!SK.group.FindByIdNoOops(hg)) return false;
    if(steps < 1 || steps > 1000) {
        Error(_("The number of steps between the poses must be from 1 to 1000."));
        return false;
    }
    SS.UndoRemember();
    SK.GetGroup(hg)->poseSteps = steps;
    SS.MarkGroupDirty(hg);
    return true;
}
void TextWindow::ScreenPoseChangeSteps(int link, uint32_t v) {
    Group *g = SK.GetGroup(hGroup{ v });
    SS.TW.ShowEditControl(9, ssprintf("%d", g->PoseSteps()));
    SS.TW.edit.meaning = Edit::POSE_STEPS;
    SS.TW.edit.group = g->h;
}
void TextWindow::ScreenPosePreview(int link, uint32_t v) {
    SS.TogglePosePreview(hGroup{ v });
}
// The outline of all that the preview sweeps through, shown or not, or one of
// each body, or not; shown, with the preview, which it's of, if that isn't
// already.
// The preview begun, of the moves of the group, which is of what's selected
// too, from the link; but from a tool, of only what the moves sweep through,
// the envelope being of all of it either way.
static bool EnvelopeShown(hGroup hg, bool shown, int perBody) {
    if(!SK.group.FindByIdNoOops(hg)) return false;
    if(perBody >= 0) {
        SS.poseEnvelope.perBody = (perBody != 0);
        if(SS.poseEnvelope.perBody) SS.poseEnvelope.shown = true;
    } else {
        SS.poseEnvelope.shown = shown;
    }
    SS.poseEnvelope.key = 0;
    if(SS.poseEnvelope.shown && SS.posePreview.group != hg) Act::PreviewPaths(hg, true, {});
    SS.GW.Invalidate();
    SS.ScheduleShowTW();
    return true;
}
bool Act::ShowEnvelope(hGroup hg, bool shown) {
    return EnvelopeShown(hg, shown, -1);
}
bool Act::ShowEnvelopePerBody(hGroup hg, bool perBody) {
    return EnvelopeShown(hg, false, perBody ? 1 : 0);
}
void TextWindow::ScreenPoseEnvelope(int link, uint32_t v) {
    hGroup hg = { v };
    // With the preview, if it's begun, of what's selected too, as the
    // preview's own link has it.
    bool shown = (link == 'b') ? (!SS.poseEnvelope.perBody || SS.poseEnvelope.shown)
                               : !SS.poseEnvelope.shown;
    if(shown && SS.posePreview.group != hg) SS.TogglePosePreview(hg);
    if(link == 'b') {
        Act::ShowEnvelopePerBody(hg, !SS.poseEnvelope.perBody);
    } else {
        Act::ShowEnvelope(hg, !SS.poseEnvelope.shown);
    }
}
// How long the move to a pose takes: typed as seconds, or seconds and how long
// it speeds up for, or auto, for as little as its limits allow.
void TextWindow::ScreenPoseChangeTime(int link, uint32_t v) {
    hGroup hg = PoseLinkGroup(v);
    int i = PoseLinkIndex(v);
    Group *g = SK.GetGroup(hg);
    std::string now = "auto";
    if(g->poseTime[i] > 0) {
        now = ssprintf("%.6g", g->poseTime[i]);
        if(g->poseAccel[i] > 0) now += ssprintf(", %.6g", g->poseAccel[i] * g->poseTime[i]);
    }
    SS.TW.ShowEditControl(3, now);
    SS.TW.edit.meaning = Edit::POSE_TIME;
    SS.TW.edit.group = hg;
    SS.TW.edit.i = i;
}
// How much faster than real time the moves play.
void TextWindow::ScreenPoseChangeSpeed(int link, uint32_t v) {
    double speed = (SS.posePlay.speed > 0) ? SS.posePlay.speed : 1;
    SS.TW.ShowEditControl(3, ssprintf("%.6g", speed));
    SS.TW.edit.meaning = Edit::POSE_PLAY_SPEED;
}
// Follow a point's motion in the motion window, showing it there; or stop,
// and with that, any limits set on it there.
bool Act::FollowPoint(hEntity point, bool follow) {
    Group *g = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    if(!g) return false;
    const Group::PointMotion *was = g->PointMotionOf(point);
    if((was && was->follow) == follow) return true;
    if(!was) {
        int free = 0;
        for(const Group::PointMotion &pm : g->pointMotion) free += pm.point.v ? 0 : 1;
        if(free == 0) {
            Error(_("A group can follow, and limit, at most %d points."),
                  (int)Group::MAX_POINT_MOTIONS);
            return false;
        }
    }
    SS.UndoRemember();
    g = SK.GetGroup(SS.GW.activeGroup);
    Group::PointMotion *pm = g->AddPointMotion(point);
    if(follow) {
        pm->follow = 1;
    } else {
        *pm = {};
    }
    SS.MarkGroupDirty(g->h);
    return true;
}
void TextWindow::ScreenFollowPoint(int link, uint32_t v) {
    Group *g = SK.group.FindByIdNoOops(SS.GW.activeGroup);
    if(!g) return;
    const Group::PointMotion *pm = g->PointMotionOf(hEntity{ v });
    bool follow = !(pm && pm->follow);
    if(Act::FollowPoint(hEntity{ v }, follow) && follow) ScreenShowMotion(link, v);
}
// The motion window, for how the moves go in time: shown, or if it is, to the
// front.
void TextWindow::ScreenShowMotion(int link, uint32_t v) {
    bool shown = SS.GW.showMotionWindow;
    SS.GW.showMotionWindow = true;
    SS.GW.EnsureValidActives();
    SS.MW.Show();
    if(shown && SS.MW.window) SS.MW.window->Focus();
}

// Step a dimension down or up, by its spinners.
// Stalled, as a jog of what drives it says, only if this step was: a plain
// dimension's isn't jogged, which would leave the last jog's saying so.
bool Act::Nudge(hConstraint hc, int direction) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    SS.jogStalled = false;
    if(!c || !c->Nudge(direction)) return false;
    // Solve now, since the screen is redrawn as soon as this returns.
    SS.GenerateAll();
    return true;
}
void TextWindow::ScreenNudgeConstraint(int link, uint32_t v) {
    if(!Act::Nudge(hConstraint{ v }, (link == '+') ? 1 : -1)) return;
    // And again, held down, unless it's gone as far as it can.
    if(!SS.jogStalled) SS.TW.HoldNudge(hConstraint{ v }, link);
}
// Change how far the spinners step angles, 'a', or lengths, 'l'.
void TextWindow::ScreenChangeNudge(int link, uint32_t v) {
    if(link == 'a') {
        SS.TW.ShowEditControl(3, SS.DegreeToString(SS.nudgeAngle));
        SS.TW.edit.meaning = Edit::NUDGE_ANGLE;
    } else {
        SS.TW.ShowEditControl(3, SS.MmToString(SS.nudgeLength, true));
        SS.TW.edit.meaning = Edit::NUDGE_LENGTH;
    }
}

// What a dimension does in the move: 'd' drives, 'h' held, 'f' free. One not
// taking part in the moves is held or free by being a reference or not.
bool Act::SetPoseState(hConstraint hc, int state) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return false;
    if(c->CanChoosePoseDriver()) {
        SS.SetPoseState(hc, state);
    } else if(state != Constraint::POSE_DRIVES && c->reference != (state == Constraint::POSE_FREE)) {
        if(SS.DriveSetsDecide(hc)) return false;
        SS.UndoRemember();
        c = SK.GetConstraint(hc);
        c->reference = (state == Constraint::POSE_FREE);
        SS.MarkGroupDirty(c->group, /*onlyThis=*/true);
    }
    // Solve now, since the screen is redrawn as soon as this returns.
    SS.GenerateAll();
    return true;
}
void TextWindow::ScreenPoseState(int link, uint32_t v) {
    int state = (link == 'd') ? Constraint::POSE_DRIVES :
                (link == 'h') ? Constraint::POSE_HELD : Constraint::POSE_FREE;
    Act::SetPoseState(hConstraint{ v }, state);
}
bool Act::SetPoseDefines(hConstraint hc, int pose, bool on) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanChoosePoseDriver()) return false;
    SS.SetPoseDefines(hc, pose, on);
    return true;
}
// Whether a dimension defines the pose that the chosen move goes to: the
// other way to what it does now.
void TextWindow::ScreenPoseDefines(int link, uint32_t v) {
    hConstraint hc = { v };
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanChoosePoseDriver()) return;
    Group *g = SK.GetGroup(c->group);
    int at = g->PoseDriversTo(g->poseS);
    Act::SetPoseDefines(hc, at, !c->DefinesPose(at));
}
// The pose whose soft and hard values are shown: the one being edited, or
// that the move S is in goes to.
static int SoftShownAt(const Group *g) {
    int editing = g->PoseEditing();
    return (editing >= 0) ? editing : g->PoseDriversTo(g->poseS);
}
bool Act::SetPoseSoft(hConstraint hc, int pose, bool on) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanChoosePoseDriver()) return false;
    SS.SetPoseSoft(hc, pose, on);
    return true;
}
// Whether a prod may change a dimension's value at that pose: the other way
// to what it does now.
void TextWindow::ScreenPoseSoft(int link, uint32_t v) {
    hConstraint hc = { v };
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanChoosePoseDriver()) return;
    int at = SoftShownAt(SK.GetGroup(c->group));
    Act::SetPoseSoft(hc, at, !c->SoftAtPose(at));
}
// Lock a dimension against a drag that shapes a pose, or not.
void TextWindow::ScreenTogglePoseLocked(int link, uint32_t v) {
    hConstraint hc = { v };
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return;
    SS.LockAgainstShaping({ hc }, !c->poseLocked);
}
// Which of the dimensions are shown: saved with the group, and so remembered
// for undo, as the group's other choices are; what's hidden is let go of, as
// what's selected, or hovered.
static bool SetGroupShowsOnly(hGroup hg, bool hideUnaliased, bool on) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    int &flag = hideUnaliased ? g->hideUnaliased : g->poseHideOthers;
    if((flag != 0) == on) return true;
    SS.UndoRemember();
    g = SK.GetGroup(hg);
    (hideUnaliased ? g->hideUnaliased : g->poseHideOthers) = on ? 1 : 0;
    SS.GW.hover.Clear();
    SS.GW.ClearSelection();
    SS.GW.Invalidate();
    SS.ScheduleShowTW();
    return true;
}
bool Act::SetPoseHideOthers(hGroup hg, bool on) {
    return SetGroupShowsOnly(hg, /*hideUnaliased=*/false, on);
}
bool Act::SetHideUnaliased(hGroup hg, bool on) {
    return SetGroupShowsOnly(hg, /*hideUnaliased=*/true, on);
}
void TextWindow::ScreenPoseHideOthers(int link, uint32_t v) {
    Group *g = SK.GetGroup(hGroup{ v });
    Act::SetPoseHideOthers(g->h, !g->poseHideOthers);
}
void TextWindow::ScreenHideUnaliased(int link, uint32_t v) {
    Group *g = SK.GetGroup(hGroup{ v });
    Act::SetHideUnaliased(g->h, !g->hideUnaliased);
}
bool Act::SelectMovingDimensions(hGroup hg) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    int n = g->PoseCount(), all = (1 << n) - 1;
    SS.GW.ClearSelection();
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !c.CanBePosed() || (c.poseTaught & all) != all) continue;
        for(int i = 1; i < n; i++) {
            if(fabs(c.poseValue[i] - c.poseValue[0]) > 1e-9 * max(1.0, fabs(c.poseValue[0]))) {
                SS.GW.MakeSelected(c.h);
                break;
            }
        }
    }
    return true;
}
void TextWindow::ScreenPoseSelectMoving(int link, uint32_t v) {
    Act::SelectMovingDimensions(hGroup{ v });
}

// A group's motion sets: s to make one the group's own, n for a new one, c
// for a copy of the group's own, r to rename one, x to delete one, t to mark
// one as a test, or not, and o to draw the paths of the others too, or not.
void TextWindow::ScreenMotionSet(int link, uint32_t v) {
    hGroup hg = PoseLinkGroup(v);
    int i = PoseLinkIndex(v);
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return;
    switch(link) {
        case 's': SS.SwitchMotionSet(hg, i); break;
        case 'n': SS.NewMotionSet(hg, /*copy=*/false); break;
        case 'c': SS.NewMotionSet(hg, /*copy=*/true); break;
        case 'x': SS.DeleteMotionSet(hg, i); break;
        case 't':
            if(i < (int)g->motionSets.size()) {
                Act::SetMotionSetTest(hg, i, !g->motionSets[i].leftOut);
            }
            break;
        case 'o':
            Act::ShowOtherMotionSets(hg, g->pathsShown != Group::PATHS_EVERY_SET);
            break;
        case 'r':
            SS.TW.edit.meaning = Edit::MOTION_SET_NAME;
            SS.TW.edit.i = (int)v;
            SS.TW.ShowEditControl(5, g->MotionSetName(i));
            break;
    }
}

// The one that's the group's own, and the others, each with its poses; or,
// with just the one, a line to make others from.
void TextWindow::ShowMotionSets(hGroup hg) {
    Group *g = SK.GetGroup(hg);
    int count = g->MotionSetCount(), active = g->motionSets.empty() ? 0 : g->activeMotionSet;
    uint32_t own = PoseLink(hg, active);
    const char *newTip = "a new motion set: another motion of the same mechanism, with no "
                         "poses yet",
               *copyTip = "a new motion set, a copy of this one's poses",
               *testTip = "a test: left out of the paths of every set, and the analysis";
    if(count < 2) {
        Printf(false, "%Ft motion set%E  %s %Fl%Lr%D%f[rename]%E  %Fl%Ln%D%f[new]%E "
                      "%Fl%Lc%D%f[copy]%E",
               g->MotionSetName(0).c_str(), own, &ScreenMotionSet,
               own, &ScreenMotionSet, own, &ScreenMotionSet);
        TipOnLink(this, &ScreenMotionSet, 'n', newTip);
        TipOnLink(this, &ScreenMotionSet, 'c', copyTip);
        return;
    }
    Printf(false, "%Ft motion sets%E  %Fl%Ln%D%f[new]%E %Fl%Lc%D%f[copy]%E",
           own, &ScreenMotionSet, own, &ScreenMotionSet);
    TipOnLink(this, &ScreenMotionSet, 'n', newTip);
    TipOnLink(this, &ScreenMotionSet, 'c', copyTip);
    size_t width = 0;
    for(int i = 0; i < count; i++) width = std::max(width, g->MotionSetName(i).size());
    for(int i = 0; i < count; i++) {
        int n = 0;
        if(i == active) {
            n = g->PoseCount();
        } else {
            while(n < Group::MAX_POSES && (g->motionSets[i].posesTaught & (1 << n))) n++;
        }
        std::string name = g->MotionSetName(i),
                    pad = std::string(width - name.size(), ' '),
                    poses = ssprintf("%d pose%s", n, (n == 1) ? "" : "s");
        uint32_t link = PoseLink(hg, i);
        const char *test = g->motionSets[i].leftOut ? CHECK_TRUE : CHECK_FALSE;
        if(i == active) {
            Printf(false, "%Bp  >%Fd%s%E%s  %Fg%s%E  %Fl%Lt%D%f%s%E test  "
                          "%Fl%Lr%D%f[rename]%E %Fl%Lx%D%f[delete]%E",
                   (i & 1) ? 'd' : 'a', name.c_str(), pad.c_str(), poses.c_str(),
                   link, &ScreenMotionSet, test,
                   link, &ScreenMotionSet, link, &ScreenMotionSet);
        } else {
            Printf(false, "%Bp   %Fl%Ls%D%f%s%E%s  %Fg%s%E  %Fl%Lt%D%f%s%E test  "
                          "%Fl%Lr%D%f[rename]%E %Fl%Lx%D%f[delete]%E",
                   (i & 1) ? 'd' : 'a', link, &ScreenMotionSet, name.c_str(), pad.c_str(),
                   poses.c_str(), link, &ScreenMotionSet, test,
                   link, &ScreenMotionSet, link, &ScreenMotionSet);
        }
        TipOnLink(this, &ScreenMotionSet, 't', testTip);
    }
}

// Which of the group's paths are drawn over the sketch, whether or not it's
// the active group, kept with it; in its colour; and what's drawn, or why
// not, or what it's drawn from: the groups before it with poses of their
// own, each where it is, as it's built on them. All on the one line, so that
// nothing below moves as that changes.
void TextWindow::ShowGroupPaths(hGroup hg) {
    Group *g = SK.GetGroup(hg);
    int paths = g->pathsShown;
    bool sets = g->MotionSetCount() > 1;
    if(!sets && paths == Group::PATHS_EVERY_SET) paths = Group::PATHS_OWN_SET;
    auto radio = [&](int which) { return (paths == which) ? RADIO_TRUE : RADIO_FALSE; };
    RgbaColor color = SolveSpaceUI::GroupPathColor(g->pathColor);
    // What walking them found wrong, as they're walked, after the colour on
    // the same line, so that nothing below moves as it's found: of the one
    // set, or how many.
    std::string why, failed;
    const auto &gp = SS.groupPaths;
    bool drawable = paths != Group::PATHS_NONE && SS.GroupPathsDrawable(g, &why),
         drawn = drawable && !SS.GroupPathSets(g).empty();
    int failures = 0;
    for(const SolveSpaceUI::GroupPath &ghost : gp.ghosts) {
        if(!drawn || ghost.group != hg) continue;
        std::string set = sets ? " of " + g->MotionSetName(ghost.set) : "";
        if(!ghost.walked) {
            failed = ssprintf("the moves%s can't be walked", set.c_str());
        } else if(ghost.failedAt >= 0 && ghost.steps > 0) {
            failed = ssprintf("the moves%s can't be solved from S %.2f, past the red cross",
                              set.c_str(), (double)ghost.failedAt / ghost.steps);
        } else {
            continue;
        }
        failures++;
    }
    if(failures > 1) failed = ssprintf("the moves of %d sets can't be walked all along", failures);
    // Not drawn, and why, in a tip; or drawn where the groups before it that
    // it's built on, with poses, are now.
    std::string note, noteTip;
    if(paths != Group::PATHS_NONE && !drawable) {
        note = "not drawn";
        noteTip = why;
    } else if(paths != Group::PATHS_NONE && !drawn) {
        note = "nothing drawn";
        noteTip = std::string("turn on pose mode, with two poses or more") +
                  (sets ? ", or teach another set that isn't a test" : "");
    } else if(paths != Group::PATHS_NONE) {
        for(hGroup before : SS.GroupPathsDrawnFrom(g)) {
            Group *b = SK.GetGroup(before);
            note += (note.empty() ? "drawn with " : ", ") + b->DescriptionString();
            if(b->MotionSetCount() > 1) {
                note += " in " + b->MotionSetName(b->motionSets.empty() ? 0 : b->activeMotionSet);
            }
            note += ssprintf(" at S %.2f", b->poseS);
        }
    }
    std::string line = "%Ft paths%E  %Fl%Ln%D%f%s%E none  %Fl%Lo%D%f%s%E the set it's in";
    if(sets) line += "  %Fl%La%D%f%s%E every set but tests";
    // The swatch, or none, its colour taken either way, for what's after.
    line += (paths != Group::PATHS_NONE && g->pathColor > 0) ? "   %Bz  %Bd" : "%Bz%Bd";
    line += "  %Fx%s%E  %Fg%s%E";
    if(sets) {
        Printf(false, line.c_str(),
               hg.v, &ScreenGroupPaths, radio(Group::PATHS_NONE),
               hg.v, &ScreenGroupPaths, radio(Group::PATHS_OWN_SET),
               hg.v, &ScreenGroupPaths, radio(Group::PATHS_EVERY_SET), &color, failed.c_str(),
               note.c_str());
    } else {
        Printf(false, line.c_str(),
               hg.v, &ScreenGroupPaths, radio(Group::PATHS_NONE),
               hg.v, &ScreenGroupPaths, radio(Group::PATHS_OWN_SET), &color, failed.c_str(),
               note.c_str());
    }
    // The note, plain text, the last on the line.
    if(!noteTip.empty() && rows > 0) {
        int end = MAX_COLS;
        while(end > 0 && text[rows - 1][end - 1] == ' ') end--;
        AddTip(std::max(0, end - (int)note.size()), end, noteTip);
    }
}

// A group's drive sets, plus one, or the free set, as 0: s to make one drive;
// n for a new one of the dimensions selected; m to make one's dimensions those
// selected; r to rename one; x to delete one.
void TextWindow::ScreenDriveSet(int link, uint32_t v) {
    hGroup hg = PoseLinkGroup(v);
    int i = PoseLinkIndex(v);
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return;
    switch(link) {
        case 's': SS.SwitchDriveSet(hg, i); break;
        case 'n':
        case 'm': {
            SS.GW.GroupSelection();
            std::vector<hConstraint> chosen = SS.GW.gs.constraint;
            bool done = (link == 'n') ? Act::NewDriveSet(hg, chosen)
                                      : Act::SetDriveSetDimensions(hg, i - 1, chosen);
            if(done) SS.GW.ClearSelection();
            break;
        }
        case 'r':
            SS.TW.edit.meaning = Edit::DRIVE_SET_NAME;
            SS.TW.edit.i = (int)v;
            SS.TW.ShowEditControl(5, g->DriveSetName(i - 1));
            break;
        case 'x': SS.DeleteDriveSet(hg, i - 1); break;
        // What it would leave free, shaken one at a time, to see what moves.
        case 'f': Act::ShakeFreedoms(hg, i - 1); break;
    }
}

// The free set, and each of the others, with whether it can drive the group
// where it is, and its dimensions; or, with none, a line to make one from. In
// pose mode, as they'd drive the move whose drivers are chosen.
void TextWindow::ShowDriveSets(hGroup hg, bool onHome) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg == Group::HGROUP_REFERENCES) return;
    int count = (int)g->driveSets.size();
    const char *newTip = "a drive set of the dimensions selected: a way of driving it, "
                         "complete, as its joints, say, or where its tip is";
    if(count == 0) {
        if(onHome) return;
        Printf(true, "%Ft drive sets%E  %Fl%Ln%D%f[new from selected]%E",
               PoseLink(hg, 0), &ScreenDriveSet);
        TipOnLink(this, &ScreenDriveSet, 'n', newTip);
        return;
    }
    // In pose mode, which drives the move whose drivers are chosen, and so
    // the path it takes. Out of it, whether one drives at all. On the same
    // line either way, so that the sets stay where they are as that changes.
    bool posing = g->PoseModeActive();
    int to = posing ? g->PoseDriversTo(g->poseS) : 0;
    int driving = posing ? g->MoveDriveSet(to) : g->DriveSetDriving();
    std::string move = posing ? g->PoseMoveName(to - 1) : std::string();
    if(posing) {
        if(driving > 0) {
            Printf(true, "%Ft drive sets%E  %Fl%Ln%D%f[new from selected]%E   "
                         "%Fgthe move%E %Fi%s%E",
                   PoseLink(hg, 0), &ScreenDriveSet, move.c_str());
        } else {
            Printf(true, "%Ft drive sets%E  %Fl%Ln%D%f[new from selected]%E   "
                         "%Fxthe move %s is driven as none of the sets has it; choose one%E",
                   PoseLink(hg, 0), &ScreenDriveSet, move.c_str());
        }
        AddTip(0, 11, "one drives each move, and so the path it takes: the one marked; "
                      "choose another for another path");
    } else {
        Printf(true, "%Ft drive sets%E  %Fl%Ln%D%f[new from selected]%E   %Fx%s%E",
               PoseLink(hg, 0), &ScreenDriveSet,
               (driving < 0) ? "the sets' dimensions drive as none of them has it; choose one"
                             : "");
        AddTip(0, 11, "one drives, and the rest only measure; a switch moves nothing");
    }
    TipOnLink(this, &ScreenDriveSet, 'n', newTip);
    const std::vector<SolveSpaceUI::DriveSetCheck> &checks = SS.DriveSetChecks(hg);

    // Each name marked if it drives; else a link to make it drive. But in
    // pose mode, not the free set, which drives no move.
    size_t width = strlen("free");
    for(int i = 0; i < count; i++) width = std::max(width, g->DriveSetName(i).size());
    std::string moves = g->DriveSetName(g->DriveSetForMoves() - 1);
    std::string pad(width - strlen("free"), ' ');
    std::string freeSays = "moves taught now are driven by " + moves;
    if(posing) {
        Printf(false, "%Ba   %Fgfree%E%s  %Fgdrives no move%E", pad.c_str());
        AddTip(0, MAX_COLS, "the free set, for dragging, out of pose mode");
    } else if(driving == 0) {
        Printf(false, "%Ba  >%Fdfree%E%s  %Fg%s%E", pad.c_str(), freeSays.c_str());
        AddTip(0, MAX_COLS, "dragged freely, the sets' dimensions only measuring");
    } else {
        Printf(false, "%Ba   %Fl%Ls%D%ffree%E%s  %Fg%s%E", PoseLink(hg, 0), &ScreenDriveSet,
               pad.c_str(), freeSays.c_str());
        AddTip(0, MAX_COLS, "the free set: dragged freely, the sets' dimensions only measuring");
    }
    for(int i = 0; i < count; i++) {
        const Group::DriveSet &ds = g->driveSets[i];
        std::string s = g->DriveSetName(i), namePad(width - s.size(), ' ');
        char bg = (i & 1) ? 'a' : 'd';
        // Whether it can drive the group here, or in pose mode the move, and
        // if not, why not, briefly.
        std::string fit;
        char color = 'g';
        if(i < (int)checks.size()) {
            const SolveSpaceUI::DriveSetCheck &check = checks[i];
            switch(check.fit) {
                case SolveSpaceUI::DriveSetFit::COMPLETE:
                    fit = "complete";
                    color = 's';
                    break;
                case SolveSpaceUI::DriveSetFit::SINGULAR_HERE:
                    fit = "singular here";
                    color = 'm';
                    break;
                case SolveSpaceUI::DriveSetFit::FREEDOM_LEFT:
                    fit = ssprintf("%d %s left", check.dof,
                                   check.dof == 1 ? "freedom" : "freedoms");
                    color = 'x';
                    break;
                case SolveSpaceUI::DriveSetFit::TOO_MANY:
                    fit = "too many";
                    color = 'x';
                    break;
                case SolveSpaceUI::DriveSetFit::CANT_DRIVE:
                    fit = "can't drive";
                    color = 'x';
                    break;
            }
        }
        std::string fitPad = PadToColumns(fit, 16).substr(fit.size());
        uint32_t link = PoseLink(hg, i + 1);
        // Freedoms left, a link that shakes them, one at a time; or else not.
        int fitLink = (i < (int)checks.size() &&
                        checks[i].fit == SolveSpaceUI::DriveSetFit::FREEDOM_LEFT) ? 'f' : 0;
        if(driving == i + 1) {
            Printf(false, "%Bp  >%Fd%s%E%s  %Fp%Lp%D%f%s%E%s%Fl%Lm%D%f[set to selected]%E "
                          "%Fl%Lr%D%f[rename]%E %Fl%Lx%D%f[delete]%E",
                   bg, s.c_str(), namePad.c_str(), color, fitLink, link, &ScreenDriveSet,
                   fit.c_str(), fitPad.c_str(),
                   link, &ScreenDriveSet, link, &ScreenDriveSet, link, &ScreenDriveSet);
        } else {
            Printf(false, "%Bp   %Fl%Ls%D%f%s%E%s  %Fp%Lp%D%f%s%E%s%Fl%Lm%D%f[set to selected]%E "
                          "%Fl%Lr%D%f[rename]%E %Fl%Lx%D%f[delete]%E",
                   bg, link, &ScreenDriveSet, s.c_str(), namePad.c_str(), color, fitLink, link,
                   &ScreenDriveSet, fit.c_str(), fitPad.c_str(), link, &ScreenDriveSet, link,
                   &ScreenDriveSet, link, &ScreenDriveSet);
            TipOnLink(this, &ScreenDriveSet, 's', posing ? "make it drive the move"
                                                         : "make it drive");
        }
        TipOnLink(this, &ScreenDriveSet, 'f', "click to shake each freedom left, one at a time, "
                                              "to see what moves");
        TipOnLink(this, &ScreenDriveSet, 'm', "its dimensions made those selected");
        // Its dimensions, by name.
        std::string dims;
        for(uint32_t v : ds.dims) {
            if(!dims.empty()) dims += ", ";
            dims += Constraint::NameOf(hConstraint{ v });
        }
        Printf(false, "%Bp      %Fg%s%E", bg, dims.c_str());
    }
}

// Where S is among the poses, in words.
static std::string PosePlace(Group *g) {
    int n = g->PoseCount();
    double s = g->poseS;
    int nearest = (int)floor(s + 0.5);
    if(fabs(s - nearest) < 1e-6 && nearest >= 0 && nearest < n) {
        return "at " + g->PoseTitle(nearest);
    }
    if(s < 0) return "before " + g->PoseTitle(0);
    if(s > n - 1) return "after " + g->PoseTitle(n - 1);
    int k = g->PoseSegment(s);
    return g->PoseMoveName(k);
}

void TextWindow::ShowPoses(hGroup hg, bool onHome) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg == Group::HGROUP_REFERENCES) return;
    int n = g->PoseCount();
    bool on      = g->PoseModeActive(),
         playing = SS.posePlay.playing && SS.posePlay.group == hg,
         preview = SS.posePreview.group == hg;
    std::string s = ssprintf("%.3f", g->poseS), place = PosePlace(g);
    const char *mode = g->poseMode ? CHECK_TRUE : CHECK_FALSE;

    // On the home screen, for a group without poses, just how to begin.
    // But with motion sets, those too, to go back to one that has poses.
    if(onHome && n == 0 && !g->poseMode) {
        Printf(true, "%Ft poses%E  %Fl%Ln%D%f[teach first pose]%E",
               PoseLink(hg, 0), &ScreenPoseTeach);
        TipOnLink(this, &ScreenPoseTeach, 'n', "set the dimensions below for it first, or "
                                               "drag it there");
        if(g->MotionSetCount() > 1) ShowMotionSets(hg);
        return;
    }

    Printf(false, "");
    ShowMotionSets(hg);
    ShowGroupPaths(hg);
    Printf(false, "%Ft poses%E  %Fl%Lm%D%f%s%E  pose mode", hg.v, &ScreenPoseMode, mode);
    TipOnLink(this, &ScreenPoseMode, 'm', "the dimensions move with S, between the poses");
    // In pose mode, one line, whatever it holds, so that nothing below moves
    // as a pose is edited, as a dimension stepped at one begins to, or done:
    // the pose being edited, or the next being shaped, not yet taught; or
    // where S is; or with too few poses to move between, why it doesn't move,
    // it being then for dragging the group into each pose, to teach it.
    int editing = g->PoseEditing();
    const char *shapeTip = "drags and values change it";
    if(editing >= 0) {
        Printf(false, "%Bd   %Fiediting %c%E  %Fl%Le%D%f[done]%E",
               Group::PoseName(editing), PoseLink(hg, editing), &ScreenPoseEdit);
        AddTip(0, MAX_COLS, shapeTip);
    } else if(g->PoseNext()) {
        // After a pose is taught, the next, not yet taught; and where S is,
        // as it's shaped from there.
        std::string where = on ? ssprintf("   S  %s ", s.c_str()) : std::string();
        Printf(false, "%Bd   %Fishaping %c%E, not taught yet  %Fl%Lt%D%f[teach it]%E "
                      "%Fl%Ld%D%f[done]%E%s%Fl%Ls%D%f%s%E",
               Group::PoseName(n), hg.v, &ScreenPoseNext, hg.v, &ScreenPoseNext,
               where.c_str(), hg.v, &ScreenPoseChangeS, on ? "[change]" : "");
        TipOnLink(this, &ScreenPoseNext, 't', shapeTip);
        TipOnLink(this, &ScreenPoseNext, 'd', shapeTip);
    } else if(on) {
        Printf(false, "%Bd   S  %s %Fl%Ls%D%f[change]%E   %Fg%s%E",
               s.c_str(), hg.v, &ScreenPoseChangeS, place.c_str());
    } else if(g->poseMode) {
        Printf(false, "   %FxERR%E  %Fxteach at least two poses to move between them%E");
        AddTip(0, MAX_COLS, "till then, drags turn the joints, to shape each pose");
    }
    // With freedom left, posed by dragging: what the drags move gets the
    // dimensions that drive the moves, as the poses are taught. But free as
    // the free set has it, they're driven by a drive set. One line either
    // way, as what's solved changes, so that what's below stays where it is.
    bool freeSet = !g->driveSets.empty() && g->activeDriveSet == 0;
    if(freeSet && (g->poseMode || n >= 1) && !g->PoseModeActive()) {
        Printf(false, "   %Fdthe free set: moves taught are driven by %s%E",
               g->DriveSetName(g->DriveSetForMoves() - 1).c_str());
        AddTip(0, MAX_COLS, "drag it into each pose");
    } else if((g->poseMode || n >= 1) && SS.GW.ActiveWorkplane() != Entity::FREE_IN_3D &&
              hg == SS.GW.activeGroup) {
        if(g->IsSolvedOkay() && g->solved.dof > 0) {
            std::string left = ssprintf("%d %s left", g->solved.dof,
                                        g->solved.dof == 1 ? "freedom" : "freedoms");
            Printf(false, "   %Fd%s%E  %Fl%Ld%D%f%s%E", left.c_str(),
                   hg.v, &ScreenPoseAddDrivers, (n >= 2) ? "[add them now]" : "");
            AddTip(3, 3 + (int)left.size(), "drag it into each pose; what moves gets dimensions "
                                            "to drive the moves, as the next pose is taught, "
                                            "or it's done");
            TipOnLink(this, &ScreenPoseAddDrivers, 'd', "the dimensions that drive the moves, "
                                                         "added for what's moved, now");
        } else {
            Printf(false, "   %Fg%s%E", g->IsSolvedOkay() ? "no freedom left to drag it by"
                                                       : "freedoms not known, as it doesn't "
                                                         "solve");
        }
    }
    // With poses ticked, which they are, and the pose that the group is at
    // copied to them; greyed, not gone, as S passes the poses, so that
    // nothing below moves.
    std::vector<int> ticked = on ? g->TickedPoses() : std::vector<int>();
    if(!ticked.empty()) {
        std::string which;
        for(int i : ticked) which += (which.empty() ? "" : ", ") + g->PoseTitle(i);
        Printf(false, "%Bd   %Fiticked %s%E  %Fl%Lu%D%f[untick all]%E", which.c_str(), hg.v,
               &ScreenPoseUntickAll);
        int c0, c1;
        if(LinkCols(this, &ScreenPoseUntickAll, 'u', &c0, &c1)) {
            AddTip(3, c0 - 2, "a dimension typed, as a value or += or -= so much, or stepped, "
                              "is changed at each; a pin made, made at each");
        }
        int from = g->PoseHere();
        bool others = false;
        for(int i : ticked) others = others || (from >= 0 && g->PoseRoot(i) != g->PoseRoot(from));
        const char *whereTip = "select a point, as a tool's tip; and a line too, for the way "
                               "it points";
        if(others) {
            Printf(false, "%Bd   copy %s to them: %Fl%La%D%f[every value]%E "
                          "%Fl%Lw%D%f[where the selected is]%E",
                   g->PoseTitle(from).c_str(), hg.v, &ScreenPoseCopyTicked, hg.v,
                   &ScreenPoseCopyTicked);
            TipOnLink(this, &ScreenPoseCopyTicked, 'w', whereTip);
        } else {
            Printf(false, "%Bd   %Fgcopy the pose it's at to them: [every value] "
                          "[where the selected is]%E");
            AddTip(0, MAX_COLS, std::string("at a pose not ticked; ") + whereTip);
        }
    }

    // What walking along the moves found, if it's for this group; and how the
    // moves were timed with it.
    const auto &walk = SS.poseWalk;
    bool walked = on && walk.group == hg && (int)walk.segmentDof.size() == n - 1;
    bool timed = on && SS.poseTiming.group == hg && (int)SS.poseTiming.moves.size() == n - 1;
    // Each pose's name, and what it's linked to, in a column of their own
    // after its letter, as wide as the widest, so the rest stay in line; none
    // at all, if none has either.
    size_t nameCols = 0;
    for(int i = 0; i < n; i++) nameCols = std::max(nameCols, g->PoseLabel(i).size());
    auto named = [&](int i) {
        if(nameCols == 0) return std::string();
        std::string label = g->PoseLabel(i);
        return " " + label + std::string(nameCols - label.size(), ' ');
    };
    // A value as it's shown, for what the moves arrive at.
    auto shown = [](const Constraint &c, double v) {
        if(c.type == Constraint::Type::ANGLE) return SS.DegreeToString(v) + "°";
        if(c.ValueIsDistance()) return SS.MmToString(v, true);
        return ssprintf("%.3f", v);
    };
    for(int i = 0; i < n; i++) {
        std::string info, warn;
        // How many define it, which the moves are checked to arrive at; and
        // those that they arrive at otherwise.
        std::string defining = ssprintf("%d defining", SS.PoseDefiners(hg, i));
        if(walked && i < (int)walk.offDefined.size() && !walk.offDefined[i].empty()) {
            warn += "  arrives off:";
            for(const SolveSpaceUI::PoseOffDefinition &off : walk.offDefined[i]) {
                Constraint *c = SK.constraint.FindByIdNoOops(off.h);
                if(!c) continue;
                warn += " " + c->Name() + " " + shown(*c, off.arrived) + " (taught " +
                        shown(*c, off.defined) + ")";
            }
        }
        // And whether that, with what's held, is enough to tell where the
        // group is there, and agrees.
        if(walked && i < (int)walk.definedAgree.size()) {
            int free = walk.definedFree[i];
            if(!walk.definedAgree[i]) {
                warn += "  what defines it can't all be";
            } else if(i < (int)walk.assembledOtherwise.size() && walk.assembledOtherwise[i]) {
                warn += "  the moves arrive put together otherwise, as crossed: drive the "
                        "move by a joint that doesn't turn back on the way";
            } else if(free > 0) {
                warn += ssprintf("  %d degree%s of freedom not defined, as taught", free,
                                 free == 1 ? "" : "s");
            }
        }
        if(i == 0) info = defining;
        if(i > 0) {
            // And by which drive set, if one drives it.
            int set = g->MoveDriveSet(i);
            std::string by = (set > 0) ? " (" + g->DriveSetName(set - 1) + ")" : std::string();
            info = ssprintf("from %s, %d driving%s, ", g->PoseTitle(i - 1).c_str(),
                            SS.PoseDrivers(hg, i), by.c_str()) + defining;
            if(walked) {
                if(!walk.segmentSolved[i - 1]) {
                    warn += "  can't be solved";
                } else if(walk.segmentDof[i - 1] > 0) {
                    warn += ssprintf("  %d degree%s of freedom", walk.segmentDof[i - 1],
                                     walk.segmentDof[i - 1] == 1 ? "" : "s");
                }
            }
        }
        if(walked && walk.mismatch[i]) warn += "  arrives differently from how it leaves";
        bool here = (editing >= 0) ? (editing == i) : (on && fabs(g->poseS - i) < 1e-6);
        const char *at = here ? ">" : " ",
                   *edit = (editing == i) ? "[done]" : "[edit]";
        uint32_t link = PoseLink(hg, i);
        if(on) {
            // The move to it: going there chooses its drivers, as the one
            // chosen now shows; and how long it takes, typed, or by limits.
            bool chosen = (i == g->PoseDriversTo(g->poseS));
            std::string time, how;
            if(i > 0 && timed) {
                const auto &m = SS.poseTiming.moves[i - 1];
                time = ssprintf("  %.3g s", m.time);
                how = (m.why == SolveSpaceUI::MOVE_TIME_TYPED) ? "" : " auto";
            }
            // And whether a prod may change anything at it: grey as it is by
            // default, or as chosen.
            const char *lock = g->PoseLocked(i) ? CHECK_TRUE : CHECK_FALSE;
            char lockColor = (g->PoseLockChosen(i) < 0) ? 'g' : 'l';
            // And whether it's ticked, to be changed with the others ticked.
            const char *tick = g->PoseTicked(i) ? CHECK_TRUE : CHECK_FALSE;
            Printf(false, "%Bp %Fl%Ly%D%f%s%E%s%Fl%Lo%D%f%c%E%Fd%s%E  %Fl%Lt%D%f[teach]%E "
                          "%Fl%Lg%D%f[go]%E "
                          "%Fl%Le%D%f%s%E %Fl%Li%D%f[insert after]%E %Fl%Lx%D%f[delete]%E "
                          "%Fp%Lk%D%f%s lock%E"
                          "  %Fp%Lr%D%f%s%E%Fl%Lw%D%f%s%E%Fg%s%E%Fm%s%E",
                   (i & 1) ? 'd' : 'a', link, &ScreenPoseTick, tick, at, link, &ScreenPoseInfo,
                   Group::PoseName(i),
                   named(i).c_str(),
                   link, &ScreenPoseTeach, link, &ScreenPoseGo, link, &ScreenPoseEdit, edit,
                   link, &ScreenPoseInsert, link, &ScreenPoseDelete,
                   lockColor, link, &ScreenPoseLock, lock,
                   chosen ? 'i' : 'l', link, &ScreenPoseGo, info.c_str(),
                   link, &ScreenPoseChangeTime, time.c_str(), how.c_str(), warn.c_str());
            TipOnLink(this, &ScreenPoseTick, 'y', "ticked, what's typed into a dimension, or "
                                                  "stepped, is changed here too");
            TipOnLink(this, &ScreenPoseLock, 'k', "locked, a prod changes nothing there; grey "
                                                  "as by default, the ends");
            TipOnLink(this, &ScreenPoseGo, 'r', "go to it, to choose what drives the move to "
                                                "it: drives, held or free, in the dimensions "
                                                "below");
            TipOnLink(this, &ScreenPoseChangeTime, 'w', "how long the move to it takes: click "
                                                        "to type it, or auto");
            // And its pins, each to let go of; red, if it last stopped a push,
            // or with the group at its pose, it isn't where it's pinned.
            const auto &blocked = SS.prodBlocked;
            int there = g->PoseHere();
            for(size_t p = 0; p < g->posePins.size(); p++) {
                if(g->PoseIndexOfId(g->posePins[p].poseId) != i) continue;
                bool stops = blocked.group == hg && std::find(blocked.pins.begin(),
                                 blocked.pins.end(), (int)p) != blocked.pins.end();
                std::string how;
                if(there >= 0 && g->PoseRoot(there) == g->PoseRoot(i) &&
                   !SS.PinHeldNow(g, g->posePins[p], &how)) {
                    how = "  " + how;
                    stops = true;
                }
                Printf(false, "%Bp      %Fppinned%E %s %Fl%Lu%D%f[unpin]%E%Fx%s%E",
                       (i & 1) ? 'd' : 'a', stops ? 'x' : 'd',
                       SS.PosePinName(g->posePins[p]).c_str(), PinLink(hg, (int)p),
                       &ScreenPoseUnpin, how.c_str());
            }
        } else if(g->poseMode) {
            Printf(false, "%Bp  %s%Fl%Lo%D%f%c%E%Fd%s%E  %Fl%Lt%D%f[teach]%E %Fl%Le%D%f%s%E "
                          "%Fl%Li%D%f[insert after]%E %Fl%Lx%D%f[delete]%E",
                   (i & 1) ? 'd' : 'a', at, link, &ScreenPoseInfo, Group::PoseName(i),
                   named(i).c_str(),
                   link, &ScreenPoseTeach, link, &ScreenPoseEdit, edit,
                   link, &ScreenPoseInsert, link, &ScreenPoseDelete);
        } else {
            Printf(false, "%Bp  %s%Fl%Lo%D%f%c%E%Fd%s%E  %Fl%Lt%D%f[teach]%E "
                          "%Fl%Li%D%f[insert after]%E %Fl%Lx%D%f[delete]%E  %Fg%s%E",
                   (i & 1) ? 'd' : 'a', at, link, &ScreenPoseInfo, Group::PoseName(i),
                   named(i).c_str(),
                   link, &ScreenPoseTeach, link, &ScreenPoseInsert, link, &ScreenPoseDelete,
                   info.c_str());
        }
    }
    // A new pose to teach, or as many as there can be; and, with two or more,
    // how many dimensions change between them.
    std::string moving = (n >= 2) ? ssprintf("%d moving", SS.PoseDimensionsThatDiffer(hg))
                                  : std::string();
    if(n < Group::MAX_POSES) {
        Printf(false, "   %Fl%Ln%D%f[teach new pose]%E   %Fl%Ll%D%f%s%E",
               PoseLink(hg, n), &ScreenPoseTeach, hg.v, &ScreenPoseSelectMoving, moving.c_str());
        TipOnLink(this, &ScreenPoseTeach, 'n',
                  std::string("Ctrl+Shift+J") +
                  (g->poseMode ? "; then drag it into shape"
                               : (n < 2) ? "; teach at least two, then turn on pose mode" : ""));
    } else {
        Printf(false, "   %Fg(%d poses, the most there can be)%E   %Fl%Ll%D%f%s%E",
               (int)Group::MAX_POSES, hg.v, &ScreenPoseSelectMoving, moving.c_str());
    }
    TipOnLink(this, &ScreenPoseSelectMoving, 'l', "the dimensions that change between the "
                                                  "poses: click to select them");
    if(!on) return;
    double total = 0;
    if(timed) {
        total = SS.PoseTimelineLength(hg);
    }
    // Printf() has no %g, so the numbers here are formatted beforehand. How
    // the moves go in time is in the motion window.
    double speed = (SS.posePlay.speed > 0) ? SS.posePlay.speed : 1;
    std::string speedText = ssprintf("%.3gx", speed),
                totalText = timed ? ssprintf("%.3g s in all", total) : std::string();
    Printf(false, "%Ba   %Fl%L<%D%f[< step]%E  %Fl%Ly%D%f[%s]%E  %Fl%L>%D%f[step >]%E   "
                  "%Fl%Ll%D%f%s%E loop   speed %s %Fl%Ls%D%f[change]%E   %Fg%s%E  "
                  "%Fl%Lj%D%f[motion]%E",
           hg.v, &ScreenPoseStep, hg.v, &ScreenPosePlay, playing ? "stop" : "play",
           hg.v, &ScreenPoseStep,
           hg.v, &ScreenPoseLoop, SS.posePlay.loop ? CHECK_TRUE : CHECK_FALSE,
           speedText.c_str(), hg.v, &ScreenPoseChangeSpeed, totalText.c_str(),
           hg.v, &ScreenShowMotion);
    TipOnLink(this, &ScreenPoseChangeSpeed, 's', "how much faster than real time the moves "
                                                 "play");
    TipOnLink(this, &ScreenShowMotion, 'j', "the motion window: how the moves go in time");
    Printf(false, "%Bd   steps %d %Fl%Ll%D%f[change]%E in each move   %Fl%Ll%D%f%s%E "
                  "path preview   %Fl%Ll%D%f%s%E envelope  %Fl%Lb%D%f%s%E per body",
           g->PoseSteps(), hg.v, &ScreenPoseChangeSteps,
           hg.v, &ScreenPosePreview, preview ? CHECK_TRUE : CHECK_FALSE,
           hg.v, &ScreenPoseEnvelope, SS.poseEnvelope.shown ? CHECK_TRUE : CHECK_FALSE,
           hg.v, &ScreenPoseEnvelope, SS.poseEnvelope.perBody ? CHECK_TRUE : CHECK_FALSE);
    TipOnLink(this, &ScreenPoseEnvelope, 'l', "the outline of all that the preview sweeps "
                                              "through");
    TipOnLink(this, &ScreenPoseEnvelope, 'b', "an outline of each body");
}

//-----------------------------------------------------------------------------
// The dimensions of the active group, listed on the home screen, so that they
// can be edited, made reference or driving, and deleted without having to find
// them in the sketch. Only the active group's constraints are drawn, so these
// are also the only ones that can be highlighted by hovering over them here.
//-----------------------------------------------------------------------------
void TextWindow::ScreenEditConstraintValue(int link, uint32_t v) {
    hConstraint hc = { v };
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanBeTyped()) return;

    // The value starts after the three columns of indentation.
    SS.TW.ShowEditControl(3, c->EditValueString());
    SS.TW.edit.meaning = Edit::CONSTRAINT_VALUE;
    SS.TW.edit.constraint = hc;
}
bool Act::SetReference(hConstraint hc, bool on, bool onlyThisGroup) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || SS.DriveSetsDecide(hc)) return false;

    SS.UndoRemember();
    c = SK.GetConstraint(hc);
    c->reference = on;
    SS.MarkGroupDirty(c->group, onlyThisGroup);
    SS.ScheduleShowTW();
    return true;
}
void TextWindow::ScreenToggleConstraintReference(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(!c || !Act::SetReference(c->h, !c->reference, /*onlyThisGroup=*/true)) return;
    // The screen is redrawn as soon as this returns, so solve now, or it
    // would show the degrees of freedom and values from before the change.
    SS.GenerateAll();
}
bool Act::SetFollowing(hConstraint hc, bool on) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || c->jointLeader.v == 0) return false;
    if(on == !c->jointPaused) return true;
    Constraint::ToggleFollowing(hc);
    // Solve now, since the screen is redrawn as soon as this returns.
    SS.GenerateAll();
    c = SK.constraint.FindByIdNoOops(hc);
    return c && on == !c->jointPaused;
}
void TextWindow::ScreenToggleFollowing(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ v });
    if(c) Act::SetFollowing(c->h, c->jointPaused != 0);
}
bool Act::DeleteConstraint(hConstraint hc) {
    if(!SK.constraint.FindByIdNoOops(hc)) return false;

    // Delete it exactly as if it had been selected in the sketch, but don't
    // leave the hover pointing at it.
    SS.GW.hover.Clear();
    TextWindow::ScreenSelectConstraint(0, hc.v);
    SS.UndoRemember();
    SS.GW.DeleteSelection();
    return true;
}
void TextWindow::ScreenDeleteConstraint(int link, uint32_t v) {
    Act::DeleteConstraint(hConstraint{ v });
}
// Pad a string with spaces to the given number of columns of the text window,
// in which some characters are drawn wider than others.
// The colour of a dimension's name, by its kind: distances, angles, joint
// angles, diameters, and ratios.
char TextWindow::KindColor(const Constraint *c) {
    switch(c->type) {
        case Constraint::Type::ANGLE:
            return c->jointAngle ? 'j' : 'o';
        case Constraint::Type::DIAMETER:
            return 'n';
        case Constraint::Type::LENGTH_RATIO:
        case Constraint::Type::ARC_ARC_LEN_RATIO:
        case Constraint::Type::ARC_LINE_LEN_RATIO:
        case Constraint::Type::LENGTH_DIFFERENCE:
        case Constraint::Type::ARC_ARC_DIFFERENCE:
        case Constraint::Type::ARC_LINE_DIFFERENCE:
            return 'v';
        default:
            return 'l';
    }
}

std::string TextGridWindow::PadToColumns(const std::string &str, int cols) {
    // Like Printf(), there is nothing to lay out without a canvas.
    if(!canvas) return str;

    int width = 0;
    for(utf8_iterator it(str.c_str()); *it; ++it) {
        width += (int)canvas->GetBitmapFont()->GetWidth(*it);
    }
    return str + std::string(max(0, cols - width), ' ');
}
void TextWindow::ShowGroupDimensions(hGroup hg) {
    const int VALUE_COLS = 15, NUDGE_COLS = 7, DRIVES_COLS = 7, HELD_COLS = 5, FREE_COLS = 5,
              DEFINES_COLS = 8, SOFT_COLS = 5, REF_COLS = 5, LOCK_COLS = 5, DEL_COLS = 5;

    // In pose mode, which move is chosen, what each does in it, and whether
    // that's enough to make it; and a choice to show only what drives it.
    // And in pose mode, before there are two poses too, what's locked against
    // a drag that shapes a pose. In any mode, a choice to show only what has
    // an alias.
    Group *g = SK.group.FindByIdNoOops(hg);
    bool posing = g && g->PoseModeActive(), lockable = g && g->poseMode;
    const char *here = (hg == SS.GW.activeGroup) ? "active" : "this";
    int to = posing ? g->PoseDriversTo(g->poseS) : 0, softAt = posing ? SoftShownAt(g) : -1;
    if(posing) {
        Printf(true, "%Ft dimensions in %s group%E   %Fl%Lh%D%f%s%E show only what drives"
                     "   %Fl%La%D%f%s%E show only with aliases",
               here, hg.v, &ScreenPoseHideOthers, g->poseHideOthers ? CHECK_TRUE : CHECK_FALSE,
               hg.v, &ScreenHideUnaliased, g->hideUnaliased ? CHECK_TRUE : CHECK_FALSE);
        // The move chosen, and the pose whose soft values are shown, if not
        // the one it goes to; and whether what drives it is enough to make
        // it. Too many driving or held, as from choosing one to drive before
        // letting another go: which of them could be let go instead. Or, from
        // what walking the move found, whether there are enough: with degrees
        // of freedom left, what's free goes where it will, and a link shakes
        // them, one at a time, to see what moves. One line, whatever it says,
        // so that the dimensions below don't move as it changes.
        std::string move = ssprintf("move %c to %c", Group::PoseName(to - 1),
                                    Group::PoseName(to));
        if(softAt != to) move += ssprintf(", soft at %c", Group::PoseName(softAt));
        bool redundant = g->solved.how == SolveResult::REDUNDANT_OKAY ||
                         g->solved.how == SolveResult::REDUNDANT_DIDNT_CONVERGE;
        const auto &walk = SS.poseWalk;
        std::string says, tip;
        char color = 'g';
        int shake = 0;
        if(redundant && !g->allowRedundant) {
            std::string which;
            for(hConstraint hc : g->solved.remove) {
                Constraint *c = SK.constraint.FindByIdNoOops(hc);
                if(c && c->HasLabel() && !c->ActsAsReference()) which += " " + c->Name();
            }
            says = "too many driving and held, to agree: make free one of" +
                   (which.empty() ? std::string(" them") : which);
            color = 'x';
        } else if(walk.group == hg && (int)walk.segmentDof.size() == g->PoseCount() - 1) {
            int dof = walk.segmentDof[to - 1];
            if(!walk.segmentSolved[to - 1]) {
                says = "can't be solved with these driving";
                color = 'x';
            } else if(dof > 0) {
                says = ssprintf("%d degree%s of freedom left", dof, dof == 1 ? "" : "s");
                tip = "click to shake each, one at a time, to see what moves";
                color = 'm';
                shake = 'l';
            } else {
                says = "fully driven";
                color = 's';
            }
        } else {
            says = "not walked yet";
            tip = "whether what drives it is enough is found as the moves are walked";
        }
        Printf(false, "   %Fi%s%E  %Fp%Lp%D%f%s%E", move.c_str(), color, shake, hg.v,
               &ScreenShakeFreedoms, says.c_str());
        if(!tip.empty()) AddTip(3 + (int)move.size() + 2, MAX_COLS, tip);
    } else if(g) {
        Printf(true, "%Ft dimensions in %s group%E   %Fl%La%D%f%s%E show only with aliases",
               here, hg.v, &ScreenHideUnaliased, g->hideUnaliased ? CHECK_TRUE : CHECK_FALSE);
    } else {
        Printf(true, "%Ft dimensions in %s group", here);
    }
    // How far the spinners step them; and after, if the group failed to solve,
    // as a step may make it, a link to why, here, where it's stepped, rather
    // than going there.
    bool failed = g && !g->IsSolvedOkay();
    Printf(false, "   %Fgstep by%E %Fl%La%f%s%E%Fg,%E %Fl%Ll%f%s%E   %Fx%Ll%D%f%s%E",
           &ScreenChangeNudge, (SS.DegreeToString(SS.nudgeAngle) + "°").c_str(),
           &ScreenChangeNudge, SS.MmToString(SS.nudgeLength, true).c_str(),
           hg.v, &ScreenHowGroupSolved, failed ? "SOLVE FAILED: why?" : "");
    TipOnLink(this, &ScreenChangeNudge, 'a', "how far the spinners step angles");
    TipOnLink(this, &ScreenChangeNudge, 'l', "how far the spinners step lengths");
    // While a pose is shaped, if all that a drag could turn is locked, that
    // it can't shape it: in the status, not a row here, as a dimension stepped
    // at a pose begins shaping it, and a row added then would move the
    // dimensions from under the mouse.
    if(hg == SS.GW.activeGroup) {
        int locked = 0, editable = 0;
        for(const Constraint &c : SK.constraint) {
            if(c.group != hg || !c.CanBeLockedWhileShaping()) continue;
            if(c.poseLocked) locked++;
            if(c.IsPoseEditable() && !c.poseLocked) editable++;
        }
        bool stuck = lockable && g->PoseShaping() && locked > 0 && editable == 0;
        SS.SetStatus("lock", stuck ? "everything a drag would change is locked, so a drag "
                                     "can't shape the pose" : "");
    }
    std::string header = "   " + PadToColumns("value", VALUE_COLS) +
                         PadToColumns("step", NUDGE_COLS) +
                         (posing ? PadToColumns("drives", DRIVES_COLS) +
                                   PadToColumns("held", HELD_COLS) +
                                   PadToColumns("free", FREE_COLS) +
                                   PadToColumns("defines", DEFINES_COLS) +
                                   PadToColumns("soft", SOFT_COLS)
                                 : PadToColumns("ref", REF_COLS)) +
                         (lockable ? PadToColumns("lock", LOCK_COLS) : std::string()) +
                         PadToColumns("del", DEL_COLS) + "constraint";
    Printf(false, "%Ft%s", header.c_str());
    // What each column is, on its heading; in pose mode, in the move chosen.
    char poseFrom = posing ? Group::PoseName(to - 1) : ' ',
         poseTo   = posing ? Group::PoseName(to) : ' ',
         softPose = posing ? Group::PoseName(softAt) : ' ';
    std::string drivesTip = ssprintf("drives: set by S, from its value in %c to its value in %c",
                                     poseFrom, poseTo),
                definesTip = ssprintf("whether its value at %c defines %c, which the move is "
                                      "checked to arrive at; grey as by default: the joint "
                                      "angles, and what drives it", poseTo, poseTo),
                softTip = ssprintf("soft: whether a prod may change its value at %c; grey as by "
                                   "default: the joints, what changes from pose to pose, and "
                                   "what only measures, unless it defines it; but nothing at a "
                                   "locked pose, as the first and last are by default, nor "
                                   "what's locked", softPose);
    const char *heldTip = "held at its own value, through the move",
               *freeTip = "free: goes where it will, through the move",
               *refTip  = "a reference, which only measures",
               *lockTip = "locked against a drag that shapes a pose";
    int col = 3;
    auto tipColumn = [&](int cols, const std::string &tip) {
        AddTip(col, col + cols, tip);
        col += cols;
    };
    tipColumn(VALUE_COLS, "click to change it; grey, it only measures; red, past its limits");
    tipColumn(NUDGE_COLS, "step it down or up, by so much as above; held, again and again; or "
                          "by the wheel");
    if(posing) {
        tipColumn(DRIVES_COLS, drivesTip);
        tipColumn(HELD_COLS, heldTip);
        tipColumn(FREE_COLS, freeTip);
        tipColumn(DEFINES_COLS, definesTip);
        tipColumn(SOFT_COLS, softTip);
    } else {
        tipColumn(REF_COLS, refTip);
    }
    if(lockable) tipColumn(LOCK_COLS, lockTip);
    tipColumn(DEL_COLS, "delete it");
    tipColumn(MAX_COLS - col, "click to select it");

    // While the moves play, what drives any of them, so that the list stays
    // as it is as S passes from one move to the next.
    bool playing = posing && SS.posePlay.playing && SS.posePlay.group == hg;
    int moves = posing ? g->PoseCount() - 1 : 0;
    int a = 0, hidden = 0;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        if(!c.HasLabel() || c.type == Constraint::Type::COMMENT) continue;
        if(c.IsObstacleRule()) continue;
        // In pose mode, showing only what drives the move, just those; and
        // showing only what has an alias, just those.
        bool driving = posing && c.DrivesChosenMove(), drivesAny = driving;
        for(int k = 1; playing && k <= moves && !drivesAny; k++) {
            drivesAny = c.CanChoosePoseDriver() && c.PoseStateIn(k) == Constraint::POSE_DRIVES;
        }
        if((posing && g->poseHideOthers && !drivesAny) ||
           (g && g->hideUnaliased && c.alias.empty())) {
            hidden++;
            continue;
        }

        // Whether it's a reference, and whether it drives the move, are shown
        // in their own columns; whether it only measures, by the colour of
        // its value.
        // With > or < after it, if it's past its limits.
        std::string value = c.Label(/*marked=*/true);
        for(const char *tag : { " REF", " DRIVES", " LOCKED" }) {
            size_t at = value.find(tag);
            if(at != std::string::npos) value.erase(at, strlen(tag));
        }
        bool measures = c.ActsAsReference();

        // In pose mode, what it does in the move, of three; one that doesn't
        // take part in the moves is held or free by being a reference or not.
        // Otherwise whether it's a reference.
        bool choose = posing && c.CanChoosePoseDriver();
        int state = choose ? c.PoseStateInChosenMove() :
                    (c.reference ? Constraint::POSE_FREE : Constraint::POSE_HELD);
        auto radio = [&](int s) -> const char * {
            if(!posing || (s == Constraint::POSE_DRIVES && !choose)) return "";
            return (state == s) ? RADIO_TRUE : RADIO_FALSE;
        };
        const char *drives = radio(Constraint::POSE_DRIVES),
                   *held = radio(Constraint::POSE_HELD),
                   *loose = radio(Constraint::POSE_FREE),
                   *check = posing ? "" : (c.reference ? CHECK_TRUE : CHECK_FALSE);
        // And whether it defines the pose that the move goes to: grey as it
        // is by default, or as chosen.
        int definesAt = posing ? g->PoseDriversTo(g->poseS) : -1;
        bool canDefine = choose && !c.designVar;
        bool defines = canDefine && c.DefinesPose(definesAt);
        const char *definesBox = canDefine ? (defines ? CHECK_TRUE : CHECK_FALSE) : "";
        char definesColor =
            (canDefine && defines == c.DefinesPoseByDefault(definesAt)) ? 'g' : 'l';
        // And whether a prod may change it at the pose shown: grey as it is
        // by default, or as chosen.
        int softAt = posing ? SoftShownAt(g) : -1;
        bool canSoften = choose && c.CanBeSoftAtPose(softAt);
        bool soft = canSoften && c.SoftAtPose(softAt);
        const char *softBox = canSoften ? (soft ? CHECK_TRUE : CHECK_FALSE) : "";
        // Grey as by default, with nothing chosen; and grey if it's locked,
        // or the pose is, as chosen, which makes it hard.
        char softColor = (canSoften && (soft == c.SoftAtPoseUnchosen(softAt) ||
                                        c.LockedAgainstProds() ||
                                        g->PoseLockChosen(softAt) == 1)) ? 'g' : 'l';
        auto pad = [&](const char *s, int cols, bool shown) {
            return shown ? PadToColumns(s, cols).substr(strlen(s)) : std::string();
        };
        // And whether it's locked against a drag that shapes a pose.
        const char *lockBox = (lockable && c.CanBeLockedWhileShaping()) ?
                              (c.poseLocked ? CHECK_TRUE : CHECK_FALSE) : "";
        std::string lockPad = pad(lockBox, LOCK_COLS, lockable);
        // Spinners, where its value can be stepped now.
        bool nudge = c.CanNudge();
        const char *down = nudge ? "[-]" : "", *up = nudge ? "[+]" : "";
        std::string nudgePad = std::string(NUDGE_COLS - (nudge ? 6 : 0), ' ');
        // Always leave at least one space after a value, however long.
        std::string valuePad = PadToColumns(value + " ", VALUE_COLS).substr(value.size()),
                    drivesPad = pad(drives, DRIVES_COLS, posing),
                    heldPad = pad(held, HELD_COLS, posing),
                    freePad = pad(loose, FREE_COLS, posing),
                    definesPad = pad(definesBox, DEFINES_COLS, posing),
                    softPad = pad(softBox, SOFT_COLS, posing),
                    checkPad = pad(check, REF_COLS, !posing);

        std::string desc = c.DescriptionString();
        // For one that follows a joint angle, a link that stops or starts it.
        std::string follows;
        if(c.jointLeader.v != 0) {
            std::string leader = Constraint::NameOf(c.jointLeader);
            follows = c.jointPaused ? "  paused, " + leader : "  follows " + leader;
        }
        // For one driving the move: from what to what. For one held, if it
        // was taught otherwise at the pose that the move goes to, since it
        // then doesn't arrive there as it was taught.
        std::string posed;
        if(choose && state != Constraint::POSE_FREE) {
            auto show = [&](double v) {
                if(c.type == Constraint::Type::ANGLE) return SS.DegreeToString(v) + "°";
                if(c.ValueIsDistance()) return SS.MmToString(v, true);
                return ssprintf("%.3f", v);
            };
            int k = c.PoseDriversTo() - 1;
            std::string from = ssprintf("%c ", Group::PoseName(k)) + show(c.poseValue[k]),
                        to = ssprintf("%c ", Group::PoseName(k + 1)) + show(c.poseValue[k + 1]);
            if(state == Constraint::POSE_DRIVES) {
                posed = "  " + from + " to " + to;
            } else if(fabs(c.poseValue[k + 1] - c.poseValue[k]) >
                      1e-9 * max(1.0, fabs(c.poseValue[k]))) {
                posed = "  held, though taught " + from + ", " + to;
            }
        }
        // The kind of dimension, by the colour of its name.
        char kind = KindColor(&c);
        Printf(false, "%Bp   "
                      "%Fp%Ll%D%f%h%s%E%s"
                      "%Fl%L-%D%f%h%s%E%Fl%L+%D%f%h%s%E%s"
                      "%Fl%Ld%D%f%h%s%E%s"
                      "%Fl%Lh%D%f%h%s%E%s"
                      "%Fl%Lf%D%f%h%s%E%s"
                      "%Fp%Le%D%f%h%s%E%s"
                      "%Fp%Lo%D%f%h%s%E%s"
                      "%Fl%Ll%D%f%h%s%E%s"
                      "%Fl%Ll%D%f%h%s%E%s"
                      "%Fl%Ll%D%f%hdel%E%s"
                      "%Fp%Ll%D%f%h%s%E"
                      "%Fp%Ll%D%f%h%s%E"
                      "%Fg%s%E",
               // What drives the move is highlighted, as it is in the sketch.
               driving ? 'i' : ((a & 1) ? 'd' : 'a'),
               // The value; a driving one can be edited, a reference one is
               // only measured, so clicking it just selects the constraint;
               // unless at a pose, where what drives it is changed for it.
               (c.PastLimits() != 0) ? 'x' : (measures ? 'g' : 'l'),
               c.h.v,
               (measures && !c.JogsDrivers() && !SS.AppliesAtTickedPoses(&c))
                   ? (&TextWindow::ScreenSelectConstraint)
                   : (&TextWindow::ScreenEditConstraintValue),
               (&TextWindow::ScreenHoverConstraint),
               value.c_str(), valuePad.c_str(),
               // Step it down or up.
               c.h.v, (&TextWindow::ScreenNudgeConstraint), (&TextWindow::ScreenHoverConstraint),
               down,
               c.h.v, (&TextWindow::ScreenNudgeConstraint), (&TextWindow::ScreenHoverConstraint),
               up, nudgePad.c_str(),
               // In pose mode, what it does in the move.
               c.h.v, (&TextWindow::ScreenPoseState), (&TextWindow::ScreenHoverConstraint),
               drives, drivesPad.c_str(),
               c.h.v, (&TextWindow::ScreenPoseState), (&TextWindow::ScreenHoverConstraint),
               held, heldPad.c_str(),
               c.h.v, (&TextWindow::ScreenPoseState), (&TextWindow::ScreenHoverConstraint),
               loose, freePad.c_str(),
               // And whether it defines the pose that the move goes to.
               definesColor, c.h.v, (&TextWindow::ScreenPoseDefines),
               (&TextWindow::ScreenHoverConstraint), definesBox, definesPad.c_str(),
               // And whether a prod may change it there.
               softColor, c.h.v, (&TextWindow::ScreenPoseSoft),
               (&TextWindow::ScreenHoverConstraint), softBox, softPad.c_str(),
               // Otherwise, toggle between driving and reference.
               c.h.v,
               (&TextWindow::ScreenToggleConstraintReference),
               (&TextWindow::ScreenHoverConstraint),
               check, checkPad.c_str(),
               // Lock it against a drag that shapes a pose, or not.
               c.h.v,
               (&TextWindow::ScreenTogglePoseLocked),
               (&TextWindow::ScreenHoverConstraint),
               lockBox, lockPad.c_str(),
               // Delete it.
               c.h.v,
               (&TextWindow::ScreenDeleteConstraint),
               (&TextWindow::ScreenHoverConstraint),
               std::string(DEL_COLS - 3, ' ').c_str(),
               // Select it in the sketch.
               kind,
               c.h.v,
               (&TextWindow::ScreenSelectConstraint),
               (&TextWindow::ScreenHoverConstraint),
               desc.c_str(),
               // Stop or start it following its joint angle.
               c.jointPaused ? 'g' : 'l',
               c.h.v,
               (&TextWindow::ScreenToggleFollowing),
               (&TextWindow::ScreenHoverConstraint),
               follows.c_str(),
               posed.c_str());
        // And its boxes, each as its column's heading says.
        if(posing) {
            TipOnLink(this, &ScreenPoseState, 'd', drivesTip);
            TipOnLink(this, &ScreenPoseState, 'h', heldTip);
            TipOnLink(this, &ScreenPoseState, 'f', freeTip);
            TipOnLink(this, &ScreenPoseDefines, 'e', definesTip);
            TipOnLink(this, &ScreenPoseSoft, 'o', softTip);
        } else {
            TipOnLink(this, &ScreenToggleConstraintReference, 'l', refTip);
        }
        if(lockable) TipOnLink(this, &ScreenTogglePoseLocked, 'l', lockTip);
        a++;
    }
    // How many are hidden, while any are to be, as chosen, even none, so that
    // the line doesn't come and go as S passes from one move to another.
    bool notDriving = posing && g->poseHideOthers, unaliased = g && g->hideUnaliased;
    if(notDriving || unaliased) {
        const char *why = (notDriving && unaliased) ? "not driving the move or without an alias" :
                          notDriving ? "not driving the move" : "without an alias";
        Printf(false, "   %Fg(%d %s, hidden)%E", hidden, why);
    } else if(a == 0) {
        Printf(false, "%Ba   (none)");
    }
}


//-----------------------------------------------------------------------------
// The screen that shows information about a specific group, and allows the
// user to edit various things about it.
//-----------------------------------------------------------------------------
void TextWindow::ScreenHoverGroupWorkplane(int link, uint32_t v) {
    SS.GW.hover.Clear();
    hGroup hg = { v };
    SS.GW.hover.entity = hg.entity(0);
    SS.GW.hover.emphasized = true;
}
void TextWindow::ScreenHoverEntity(int link, uint32_t v) {
    SS.GW.hover.Clear();
    hEntity he = { v };
    SS.GW.hover.entity = he;
    SS.GW.hover.emphasized = true;
}
void TextWindow::ScreenHoverRequest(int link, uint32_t v) {
    SS.GW.hover.Clear();
    hRequest hr = { v };
    SS.GW.hover.entity = hr.entity(0);
    SS.GW.hover.emphasized = true;
}
void TextWindow::ScreenHoverConstraint(int link, uint32_t v) {
    if( SS.GW.showConstraints == GraphicsWindow::ShowConstraintMode::SCM_NOSHOW ) return;
    hConstraint hc = { v };
    SS.GW.hover.Clear();
    SS.GW.hover.constraint = hc;
    SS.GW.hover.emphasized = true;
}
void TextWindow::ScreenSelectEntity(int link, uint32_t v) {
    SS.GW.ClearSelection();
    GraphicsWindow::Selection sel = {};
    hEntity he = { v };
    sel.entity = he;
    SS.GW.selection.Add(&sel);
}
void TextWindow::ScreenSelectRequest(int link, uint32_t v) {
    SS.GW.ClearSelection();
    GraphicsWindow::Selection sel = {};
    hRequest hr = { v };
    sel.entity = hr.entity(0);
    SS.GW.selection.Add(&sel);
}
void TextWindow::ScreenSelectConstraint(int link, uint32_t v) {
    SS.GW.ClearSelection();
    GraphicsWindow::Selection sel = {};
    sel.constraint.v = v;
    SS.GW.selection.Add(&sel);
}

bool Act::SetGroupOption(hGroup hg, GroupOption option, bool on) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    SS.UndoRemember();
    g = SK.GetGroup(hg);

    bool two  = (g->subtype == Group::Subtype::TWO_SIDED ||
                 g->subtype == Group::Subtype::TWO_SKEWED),
         skew = (g->subtype == Group::Subtype::ONE_SKEWED ||
                 g->subtype == Group::Subtype::TWO_SKEWED),
         sided = (two || skew || g->subtype == Group::Subtype::ONE_SIDED);
    switch(option) {
        case GroupOption::TWO_SIDED:
            if(sided) two = on;
            break;
        case GroupOption::SKEWED:
            if(sided) skew = on;
            break;
        case GroupOption::SKIP_FIRST:      g->skipFirst = on; break;
        case GroupOption::SUPPRESS_SOLID:  g->suppress = on; break;
        case GroupOption::VISIBLE:         g->visible = on; break;
        case GroupOption::FORCE_TO_MESH:   g->forceToMesh = on; break;
        case GroupOption::RELAX:           g->relaxConstraints = on; break;
        case GroupOption::ALLOW_REDUNDANT: g->allowRedundant = on; break;
        case GroupOption::SUPPRESS_DOF:    g->suppressDofCalculation = on; break;
        case GroupOption::ALL_REFERENCE:   g->allDimsReference = on; break;
    }
    if(sided) {
        g->subtype = two ? (skew ? Group::Subtype::TWO_SKEWED : Group::Subtype::TWO_SIDED)
                         : (skew ? Group::Subtype::ONE_SKEWED : Group::Subtype::ONE_SIDED);
    }

    // Shown or hidden, it's only drawn again, not solved again with all
    // after it, which for a long sketch takes a while.
    if(option == GroupOption::VISIBLE) {
        SS.GW.persistentDirty = true;
        SS.GW.previewDirty = true;
    } else {
        SS.MarkGroupDirty(g->h);
    }
    SS.GW.ClearSuper();
    return true;
}

bool Act::SetGroupCombine(hGroup hg, Group::CombineAs how) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    SS.UndoRemember();
    g = SK.GetGroup(hg);

    if(g->type == Group::Type::EXTRUDE) {
        // When an extrude group is first created, it's positioned for a union
        // extrusion. If no constraints were added, flip it when we switch between
        // union/assemble and difference/intersection modes to avoid manual work doing the same.
        if(g->meshCombine != how && g->GetNumConstraints() == 0) {
            // I apologise for this if statement
            if((((Group::CombineAs::DIFFERENCE == g->meshCombine) ||
                 (Group::CombineAs::INTERSECTION == g->meshCombine)) &&
                (Group::CombineAs::DIFFERENCE != how) &&
                (Group::CombineAs::INTERSECTION != how)) ||
               ((Group::CombineAs::DIFFERENCE != g->meshCombine) &&
                (Group::CombineAs::INTERSECTION != g->meshCombine) &&
                ((Group::CombineAs::DIFFERENCE == how) ||
                 (Group::CombineAs::INTERSECTION == how)))) {
                g->ExtrusionForceVectorTo(g->ExtrusionGetVector().Negated());
            }
        }
    }
    g->meshCombine = how;

    SS.MarkGroupDirty(g->h);
    SS.GW.ClearSuper();
    return true;
}

void TextWindow::ScreenChangeGroupOption(int link, uint32_t v) {
    using Act::GroupOption;
    hGroup hg = SS.TW.shown.group;
    Group *g = SK.GetGroup(hg);
    bool skew = (g->subtype == Group::Subtype::ONE_SKEWED ||
                 g->subtype == Group::Subtype::TWO_SKEWED);

    switch(link) {
        case 's': Act::SetGroupOption(hg, GroupOption::TWO_SIDED, false); break;
        case 'S': Act::SetGroupOption(hg, GroupOption::TWO_SIDED, true); break;
        case 'w': Act::SetGroupOption(hg, GroupOption::SKEWED, !skew); break;

        case 'k': Act::SetGroupOption(hg, GroupOption::SKIP_FIRST, true); break;
        case 'K': Act::SetGroupOption(hg, GroupOption::SKIP_FIRST, false); break;

        case 'c': Act::SetGroupCombine(hg, (Group::CombineAs)v); break;

        case 'P': Act::SetGroupOption(hg, GroupOption::SUPPRESS_SOLID, !g->suppress); break;

        case 'r': Act::SetGroupOption(hg, GroupOption::RELAX, !g->relaxConstraints); break;

        case 'e': Act::SetGroupOption(hg, GroupOption::ALLOW_REDUNDANT, !g->allowRedundant); break;

        case 'D':
            Act::SetGroupOption(hg, GroupOption::SUPPRESS_DOF, !g->suppressDofCalculation);
            break;

        case 'v': Act::SetGroupOption(hg, GroupOption::VISIBLE, !g->visible); break;

        case 'd': Act::SetGroupOption(hg, GroupOption::ALL_REFERENCE, !g->allDimsReference); break;

        case 'f': Act::SetGroupOption(hg, GroupOption::FORCE_TO_MESH, !g->forceToMesh); break;
    }
}

bool Act::SetGroupShow(hGroup hg, int what, int how) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || what < 0 || what > 3 || how < 0 || how > 2) return false;
    int *own[] = { &g->showPoints, &g->showNormals, &g->showConstruction,
                   &g->showWorkplanes };
    if(*own[what] == how) return true;
    SS.UndoRemember();
    *own[what] = how;
    // Nothing hidden now stays selected or hovered; and it's only drawn
    // differently, so there's nothing to solve again.
    SS.GW.ClearSuper();
    SS.GW.Invalidate(/*clearPersistent=*/true);
    SS.ScheduleShowTW();
    return true;
}

// Of the group's own points, normals, construction and workplanes, in that
// order, three choices each: as the toolbar has it, always shown, or never.
void TextWindow::ScreenChangeGroupShow(int link, uint32_t v) {
    Act::SetGroupShow(SS.TW.shown.group, (int)(v / 3), (int)(v % 3));
}

bool Act::SetGroupColor(hGroup hg, Vector rgb) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    SS.UndoRemember();
    g = SK.GetGroup(hg);
    rgb = rgb.ClampWithin(0, 1);
    g->color = RgbaColor::FromFloat((float)rgb.x, (float)rgb.y, (float)rgb.z,
                                    g->color.alphaF());

    SS.MarkGroupDirty(g->h);
    SS.GW.ClearSuper();
    return true;
}

bool Act::SetGroupOpacity(hGroup hg, double alpha) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    if(alpha < 0 || alpha > 1) {
        Error(_("Opacity must be between zero and one."));
        return false;
    }
    SS.UndoRemember();
    g = SK.GetGroup(hg);
    g->color.alpha = (int)(255.1f * alpha);
    SS.MarkGroupDirty(g->h);
    SS.GW.ClearSuper();
    return true;
}

void TextWindow::ScreenColor(int link, uint32_t v) {
    Group *g = SK.GetGroup(SS.TW.shown.group);
    SS.TW.ShowEditControlWithColorPicker(3, g->color);
    SS.TW.edit.meaning = Edit::GROUP_COLOR;
    SS.TW.edit.group = g->h;
}
void TextWindow::ScreenOpacity(int link, uint32_t v) {
    Group *g = SK.GetGroup(SS.TW.shown.group);

    SS.TW.ShowEditControl(11, ssprintf("%.2f", g->color.alphaF()));
    SS.TW.edit.meaning = Edit::GROUP_OPACITY;
    SS.TW.edit.group = g->h;
}
bool Act::SetGroupRepeat(hGroup hg, double times) {
    if(!SK.group.FindByIdNoOops(hg)) return false;
    SS.UndoRemember();

    if((int)times < 1) {
        Error(_("Can't repeat fewer than 1 time."));
        return false;
    }
    if((int)times > 999) {
        Error(_("Can't repeat more than 999 times."));
        return false;
    }

    Group *g = SK.GetGroup(hg);
    g->valA = times;

    if(g->type == Group::Type::ROTATE) {
        // If the group does not contain any constraints, then
        // set the numerical guess to space the copies uniformly
        // over one rotation. Don't touch the guess if we're
        // already constrained, because that would break
        // convergence.
        if(g->GetNumConstraints() == 0) {
            double copies = (g->skipFirst) ? (times + 1) : times;
            SK.GetParam(g->h.param(3))->val = PI/(2*copies);
        }
    }

    SS.MarkGroupDirty(g->h);
    return true;
}

bool Act::RenameGroup(hGroup hg, const std::string &name) {
    if(!SK.group.FindByIdNoOops(hg)) return false;
    if(name.empty()) {
        Error(_("Group name cannot be empty"));
        return false;
    }
    SS.UndoRemember();

    Group *g = SK.GetGroup(hg);
    g->name = name;
    return true;
}

bool Act::SetGroupScale(hGroup hg, double scale) {
    if(!SK.group.FindByIdNoOops(hg)) return false;
    if(fabs(scale) < 1e-6) {
        Error(_("Scale cannot be zero."));
        return false;
    }
    SS.UndoRemember();
    Group *g = SK.GetGroup(hg);
    g->scale = scale;
    SS.MarkGroupDirty(g->h);
    return true;
}

// Kept in valB.
bool Act::SetHelixPitch(hGroup hg, double pitch) {
    if(!SK.group.FindByIdNoOops(hg)) return false;
    SS.UndoRemember();
    Group *g = SK.GetGroup(hg);
    g->valB = pitch;
    SS.MarkGroupDirty(g->h);
    return true;
}

void TextWindow::ScreenChangeExprA(int link, uint32_t v) {
    Group *g = SK.GetGroup(SS.TW.shown.group);

    SS.TW.ShowEditControl(10, ssprintf("%d", (int)g->valA));
    SS.TW.edit.meaning = Edit::TIMES_REPEATED;
    SS.TW.edit.group.v = v;
}
void TextWindow::ScreenChangeGroupName(int link, uint32_t v) {
    Group *g = SK.GetGroup(SS.TW.shown.group);
    SS.TW.ShowEditControl(12, g->DescriptionString().substr(5));
    SS.TW.edit.meaning = Edit::GROUP_NAME;
    SS.TW.edit.group.v = v;
}
void TextWindow::ScreenChangeGroupScale(int link, uint32_t v) {
    Group *g = SK.GetGroup(SS.TW.shown.group);

    SS.TW.ShowEditControl(13, ssprintf("%.3f", g->scale));
    SS.TW.edit.meaning = Edit::GROUP_SCALE;
    SS.TW.edit.group.v = v;
}
void TextWindow::ScreenChangeHelixPitch(int link, uint32_t v) {
    Group *g = SK.GetGroup(SS.TW.shown.group);
    double pitch = g->valB/SS.MmPerUnit();
    SS.TW.ShowEditControl(3, ssprintf("%.8f", pitch));
    SS.TW.edit.meaning = Edit::HELIX_PITCH;
    SS.TW.edit.group.v = v;
}
// Fixed, the pitch is one more equation, so it's solved again; and it's
// saved, so it's remembered to undo.
bool Act::SetHelixPitchFixed(hGroup hg, bool fixed) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || g->type != Group::Type::HELIX) return false;
    if(fixed == (g->valB != 0.0)) return true;
    SS.UndoRemember();
    g = SK.GetGroup(hg);
    if(fixed) {
        g->valB = SK.GetParam(g->h.param(7))->val * PI /
              (SK.GetParam(g->h.param(3))->val);
    } else {
        g->valB = 0.0;
    }
    SS.MarkGroupDirty(hg);
    SS.GW.Invalidate();
    return true;
}
void TextWindow::ScreenChangePitchOption(int link, uint32_t v) {
    Group *g = SK.GetGroup(SS.TW.shown.group);
    Act::SetHelixPitchFixed(g->h, g->valB == 0.0);
}
bool Act::DeleteGroup(hGroup hg) {
    if(hg == Group::HGROUP_REFERENCES || !SK.group.FindByIdNoOops(hg)) return false;
    SS.UndoRemember();

    if(hg == SS.GW.activeGroup) {
        SS.GW.activeGroup = SK.GetGroup(SS.GW.activeGroup)->PreviousGroup()->h;
    }

    // Reset the text window, since we're displaying information about
    // the group that's about to get deleted.
    SS.TW.ClearSuper();

    // This is a major change, so let's re-solve everything.
    SK.group.RemoveById(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    // Reset the graphics window. This will also recreate the default
    // group if it was removed.
    SS.GW.ClearSuper();
    return true;
}
void TextWindow::ScreenDeleteGroup(int link, uint32_t v) {
    Act::DeleteGroup(SS.TW.shown.group);
}
// Duplicated, with the suffix typed, as _2 at first, where the link is.
void TextWindow::ScreenDuplicateGroup(int link, uint32_t v) {
    hGroup hg = { v };
    if(hg == Group::HGROUP_REFERENCES || !SK.group.FindByIdNoOops(hg)) return;
    int row = SS.TW.hoveredRow, col = SS.TW.hoveredCol;
    for(int r = 0; r < SS.TW.rows; r++) {
        for(int c = 0; c < MAX_COLS; c++) {
            if(SS.TW.meta[r][c].f != &TextWindow::ScreenDuplicateGroup) continue;
            row = r;
            col = c;
            r = SS.TW.rows;
            break;
        }
    }
    if(row < 0) return;
    SS.TW.ShowEditControl(col, SS.DuplicateSuffix(hg), SS.TW.top[row]);
    SS.TW.edit.meaning = Edit::GROUP_DUPLICATE;
    SS.TW.edit.group = hg;
}
void TextWindow::ShowGroupInfo() {
    Group *g = SK.GetGroup(shown.group);
    const char *s = "???";

    if(shown.group == Group::HGROUP_REFERENCES) {
        Printf(true, "%FtGROUP  %E%s", g->DescriptionString().c_str());
        goto list_items;
    } else {
        Printf(true, "%FtGROUP  %E%s [%Fl%Ll%D%frename%E/%Fl%Ll%D%fdup%E/%Fl%Ll%D%fdel%E]",
            g->DescriptionString().c_str(),
            g->h.v, &TextWindow::ScreenChangeGroupName,
            g->h.v, &TextWindow::ScreenDuplicateGroup,
            g->h.v, &TextWindow::ScreenDeleteGroup);
    }

    // After the active group: shown as it is, as it isn't built on it, or why
    // it's hidden.
    if(Group *active = SK.group.FindByIdNoOops(SS.GW.activeGroup)) {
        if(g->order > active->order && SS.LaterGroupShown(g->h)) {
            Printf(false, "   %Fg(shown while %s is active, as it isn't built on it)%E",
                   active->DescriptionString().c_str());
            AddTip(0, MAX_COLS, "not to be picked, till it's active");
        } else if(g->order > active->order) {
            Printf(false, "   %Fg(hidden while %s is active, as %s)%E",
                   active->DescriptionString().c_str(), SS.WhyLaterGroupHidden(g->h).c_str());
        }
    }

    if(g->type == Group::Type::LATHE) {
        Printf(true, " %Ftlathe plane sketch");
    } else if(g->type == Group::Type::EXTRUDE || g->type == Group::Type::ROTATE ||
              g->type == Group::Type::TRANSLATE || g->type == Group::Type::REVOLVE ||
              g->type == Group::Type::HELIX) {
        if(g->type == Group::Type::EXTRUDE) {
            s = "extrude plane sketch";
        } else if(g->type == Group::Type::TRANSLATE) {
            s = "translate original sketch";
        } else if(g->type == Group::Type::HELIX) {
            s = "create helical extrusion";
        } else if(g->type == Group::Type::ROTATE) {
            s = "rotate original sketch";
        } else if(g->type == Group::Type::REVOLVE) {
            s = "revolve original sketch";
        }
        Printf(true, " %Ft%s%E", s);

        bool one  = ((g->subtype == Group::Subtype::ONE_SIDED) ||
                     (g->subtype == Group::Subtype::ONE_SKEWED));
        bool two  = ((g->subtype == Group::Subtype::TWO_SIDED) ||
                     (g->subtype == Group::Subtype::TWO_SKEWED));
        bool skew = ((g->subtype == Group::Subtype::ONE_SKEWED) ||
                     (g->subtype == Group::Subtype::TWO_SKEWED));
        
        if (g->type == Group::Type::EXTRUDE) {
        Printf(false,
            "%Ba   %f%Ls%Fd%s one-sided%E  "
                  "%f%LS%Fd%s two-sided%E  "
                  "%f%Lw%Fd%s skewed%E",
            &TextWindow::ScreenChangeGroupOption,
            one ? RADIO_TRUE : RADIO_FALSE,
            &TextWindow::ScreenChangeGroupOption,
            two ? RADIO_TRUE : RADIO_FALSE,
            &TextWindow::ScreenChangeGroupOption,
            skew ? CHECK_TRUE : CHECK_FALSE);
        } else {
        Printf(false,
            "%Ba   %f%Ls%Fd%s one-sided%E  "
                  "%f%LS%Fd%s two-sided%E",
            &TextWindow::ScreenChangeGroupOption,
            one ? RADIO_TRUE : RADIO_FALSE,
            &TextWindow::ScreenChangeGroupOption,
            two ? RADIO_TRUE : RADIO_FALSE);        
        }
        
        if(g->type == Group::Type::ROTATE || g->type == Group::Type::TRANSLATE) {
            if(g->subtype == Group::Subtype::ONE_SIDED) {
                bool skip = g->skipFirst;
                Printf(false,
                   "%Bd   %Ftstart  %f%LK%Fd%s with original%E  "
                         "%f%Lk%Fd%s with copy #1%E",
                    &ScreenChangeGroupOption,
                    !skip ? RADIO_TRUE : RADIO_FALSE,
                    &ScreenChangeGroupOption,
                    skip ? RADIO_TRUE : RADIO_FALSE);
            }

            int times = (int)(g->valA);
            Printf(false, "%Bp   %Ftrepeat%E %d time%s %Fl%Ll%D%f[change]%E",
                (g->subtype == Group::Subtype::ONE_SIDED) ? 'a' : 'd',
                times, times == 1 ? "" : "s",
                g->h.v, &TextWindow::ScreenChangeExprA);
        }
    } else if(g->type == Group::Type::LINKED) {
        Printf(true, " %Ftlink geometry from file%E");
        Platform::Path relativePath = g->linkFile.RelativeTo(SS.saveFile.Parent());
        if(relativePath.IsEmpty()) {
            Printf(false, "%Ba   '%s'", g->linkFile.raw.c_str());
        } else {
            Printf(false, "%Ba   '%s'", relativePath.raw.c_str());
        }
        Printf(false, "%Bd   %Ftscaled by%E %# %Fl%Ll%f%D[change]%E",
            g->scale,
            &TextWindow::ScreenChangeGroupScale, g->h.v);
    } else if(g->type == Group::Type::DRAWING_3D) {
        Printf(true, " %Ftsketch in 3d%E");
    } else if(g->type == Group::Type::DRAWING_WORKPLANE) {
        Printf(true, " %Ftsketch in new workplane%E");
    } else {
        Printf(true, "???");
    }
    Printf(false, "");

    if(g->type == Group::Type::HELIX) {
        Printf(false, "%Ft pitch - length per turn%E");

        if (fabs(g->valB) != 0.0) {
            Printf(false, "  %Ba %# %Fl%Ll%f%D[change]%E",
            g->valB / SS.MmPerUnit(),
            &TextWindow::ScreenChangeHelixPitch, g->h.v);
        } else {
            Printf(false, "  %Ba %# %E",
              SK.GetParam(g->h.param(7))->val * PI /
              ( (SK.GetParam(g->h.param(3))->val) * SS.MmPerUnit() ),
              &TextWindow::ScreenChangeHelixPitch, g->h.v);
        }
        Printf(false, "   %Fd%f%LP%s  fixed",
            &TextWindow::ScreenChangePitchOption,
            g->valB != 0 ? CHECK_TRUE : CHECK_FALSE);

        Printf(false, ""); // blank line    
    }

    if(g->type == Group::Type::EXTRUDE || g->type == Group::Type::LATHE ||
       g->type == Group::Type::REVOLVE || g->type == Group::Type::LINKED ||
       g->type == Group::Type::HELIX) {
        bool un   = (g->meshCombine == Group::CombineAs::UNION);
        bool diff = (g->meshCombine == Group::CombineAs::DIFFERENCE);
        bool intr = (g->meshCombine == Group::CombineAs::INTERSECTION);
        bool asy  = (g->meshCombine == Group::CombineAs::ASSEMBLE);

        Printf(false, " %Ftsolid model as");
        Printf(false, "%Ba   %f%D%Lc%Fd%s union%E  "
                             "%f%D%Lc%Fd%s assemble%E  ",
            &TextWindow::ScreenChangeGroupOption,
            Group::CombineAs::UNION,
            un ? RADIO_TRUE : RADIO_FALSE,
            &TextWindow::ScreenChangeGroupOption,
            Group::CombineAs::ASSEMBLE,
            (asy ? RADIO_TRUE : RADIO_FALSE));
        Printf(false, "%Ba   %f%D%Lc%Fd%s difference%E  "
                             "%f%D%Lc%Fd%s intersection%E  ",
            &TextWindow::ScreenChangeGroupOption,
            Group::CombineAs::DIFFERENCE,
            diff ? RADIO_TRUE : RADIO_FALSE,
            &TextWindow::ScreenChangeGroupOption,
            Group::CombineAs::INTERSECTION,
            intr ? RADIO_TRUE : RADIO_FALSE);

        if(g->type == Group::Type::EXTRUDE || g->type == Group::Type::LATHE ||
           g->type == Group::Type::REVOLVE || g->type == Group::Type::HELIX) {
            Printf(false,
                "%Bd   %Ftcolor   %E%Bz  %Bd (%@, %@, %@) %f%D%Lf%Fl[change]%E",
                &g->color,
                g->color.redF(), g->color.greenF(), g->color.blueF(),
                ScreenColor, top[rows-1] + 2);
            Printf(false, "%Bd   %Ftopacity%E %@ %f%Lf%Fl[change]%E",
                g->color.alphaF(),
                &TextWindow::ScreenOpacity);
        }

        if(g->type == Group::Type::EXTRUDE || g->type == Group::Type::LATHE ||
           g->type == Group::Type::REVOLVE || g->type == Group::Type::LINKED ||
           g->type == Group::Type::HELIX) {
            Printf(false, "   %Fd%f%LP%s  suppress this group's solid model",
                &TextWindow::ScreenChangeGroupOption,
                g->suppress ? CHECK_TRUE : CHECK_FALSE);
        }

        Printf(false, "");
    }

    Printf(false, " %f%Lv%Fd%s  show entities from this group",
        &TextWindow::ScreenChangeGroupOption,
        g->visible ? CHECK_TRUE : CHECK_FALSE);

    // And of them, its points, normals, construction and workplanes, as the
    // toolbar has them, or always, or never; its workplanes only if it has
    // one of its own, since only those are hidden, while it isn't active.
    // That's only ever its first entity, as a sketch in a new workplane
    // makes it, since workplanes aren't copied; so found, not searched for.
    // (In a block of its own, since the references' page jumps past it.)
    {
        Entity *wp = SK.entity.FindByIdNoOops(g->h.entity(0));
        bool ownWorkplane = (wp && wp->IsWorkplane());
        struct {
            const char *what;
            int         own;
            const char *note;
        } shows[] = {
            { "points",       g->showPoints,       "" },
            { "normals",      g->showNormals,      "" },
            { "construction", g->showConstruction, "" },
            { "workplane",    g->showWorkplanes,   "  when inactive" },
        };
        for(uint32_t i = 0; i < 4; i++) {
            if(i == 3 && !ownWorkplane) continue;
            int own = shows[i].own;
            Printf(false, "%Bp     %Ft%s%E"
                          "%f%D%LS%Fd%s as toolbar%E  "
                          "%f%D%LS%Fd%s always%E  "
                          "%f%D%LS%Fd%s never%E%s",
                (i % 2) ? 'd' : 'a', ssprintf("%-14s", shows[i].what).c_str(),
                &TextWindow::ScreenChangeGroupShow, i * 3 + Group::SHOW_AS_TOOLBAR,
                (own == Group::SHOW_AS_TOOLBAR) ? RADIO_TRUE : RADIO_FALSE,
                &TextWindow::ScreenChangeGroupShow, i * 3 + Group::SHOW_ALWAYS,
                (own == Group::SHOW_ALWAYS) ? RADIO_TRUE : RADIO_FALSE,
                &TextWindow::ScreenChangeGroupShow, i * 3 + Group::SHOW_NEVER,
                (own == Group::SHOW_NEVER) ? RADIO_TRUE : RADIO_FALSE,
                shows[i].note);
        }
    }

    // Whether the Boolean failed, which may change as it's made again, at the
    // end of its line, so that nothing moves as it does. (In a block of its
    // own, as the references' page jumps past it.)
    {
        const char *failed = g->booleanFailed ? "the Boolean operation failed" : "";
        if(!g->IsForcedToMeshBySource() && !g->IsTriangleMeshAssembly()) {
            Printf(false, " %f%Lf%Fd%s  force NURBS surfaces to triangle mesh%E  %Fx%s%E",
                &TextWindow::ScreenChangeGroupOption,
                g->forceToMesh ? CHECK_TRUE : CHECK_FALSE, failed);
            if(g->booleanFailed && !g->forceToMesh) {
                AddTip(0, MAX_COLS, "the Boolean operation failed: forcing a triangle mesh may "
                                    "fix it");
            }
        } else {
            Printf(false, " (model already forced to triangle mesh)  %Fx%s%E", failed);
        }
    }

    Printf(true, " %f%Lr%Fd%s  relax constraints and dimensions",
        &TextWindow::ScreenChangeGroupOption,
        g->relaxConstraints ? CHECK_TRUE : CHECK_FALSE);

    Printf(false, " %f%Le%Fd%s  allow redundant constraints",
        &TextWindow::ScreenChangeGroupOption,
        g->allowRedundant ? CHECK_TRUE : CHECK_FALSE);

    Printf(false, " %f%LD%Fd%s  suppress dof calculation",
        &TextWindow::ScreenChangeGroupOption,
        g->suppressDofCalculation ? CHECK_TRUE : CHECK_FALSE);
    AddTip(0, MAX_COLS, "improves solver performance");

    Printf(false, " %f%Ld%Fd%s  treat all dimensions as reference",
        &TextWindow::ScreenChangeGroupOption,
        g->allDimsReference ? CHECK_TRUE : CHECK_FALSE);

    // Its poses, its drive sets, and its dimensions, from which they're
    // taught and of which the sets are.
    ShowPoses(g->h, /*onHome=*/false);
    ShowDriveSets(g->h, /*onHome=*/false);
    ShowGroupDimensions(g->h);

list_items:
    Printf(false, "");
    Printf(false, "%Ft requests in group");

    int a = 0;
    for(auto &r : SK.request) {

        if(r.group == shown.group) {
            std::string s = r.DescriptionString();
            Printf(false, "%Bp   %Fl%Ll%D%f%h%s%E",
                   (a & 1) ? 'd' : 'a',
                   r.h.v,
                   (&TextWindow::ScreenSelectRequest),
                   &(TextWindow::ScreenHoverRequest),
                   s.c_str());
            a++;
        }
    }
    if(a == 0) Printf(false, "%Ba   (none)");

    a = 0;
    Printf(false, "");
    if(g->IsSolvedOkay() && g->solved.dof > 0) {
        // A link that shakes the freedoms, one at a time, to see what moves.
        Printf(false, "%Ft constraints in group (%E%Fl%Ll%D%f%d DOF%E%Ft)%E",
               g->h.v, &ScreenShakeFreedoms, g->solved.dof);
    } else {
        Printf(false, "%Ft constraints in group (%d DOF)", g->solved.dof);
    }
    for(auto &c : SK.constraint) {

        if(c.group == shown.group) {
            // A rigid body once, by the one that's labelled, with how many
            // points it holds.
            if(c.type == Constraint::Type::RIGID && c.ptA != c.entityA) continue;
            // Not what an obstacle keeps by itself, shown with the obstacle.
            if(c.IsObstacleRule()) continue;
            std::string s = c.DescriptionString();
            if(c.type == Constraint::Type::RIGID) {
                int points = 1;
                for(const Constraint &m : SK.constraint) {
                    if(m.SameRigidBody(c) && m.ptA.v) points++;
                }
                s += ssprintf(" (body of %d points)", points);
            }
            Printf(false, "%Bp   %Fl%Ll%D%f%h%s%E %s",
                   (a & 1) ? 'd' : 'a',
                   c.h.v,
                   (&TextWindow::ScreenSelectConstraint),
                   (&TextWindow::ScreenHoverConstraint),
                   s.c_str(),
                   c.heldByRigid ? "(held by rigid)" : c.reference ? "(ref)" : "");
            a++;
        }
    }
    if(a == 0) Printf(false, "%Ba   (none)");
}

//-----------------------------------------------------------------------------
// The screen that's displayed when the sketch fails to solve. A report of
// what failed, and (if the problem is a singular Jacobian) a list of
// constraints that could be removed to fix it.
//-----------------------------------------------------------------------------
void TextWindow::ScreenAllowRedundant(int link, uint32_t v) {
    SS.UndoRemember();

    Group *g = SK.GetGroup(SS.TW.shown.group);
    g->allowRedundant = true;
    SS.MarkGroupDirty(SS.TW.shown.group);

    SS.TW.shown.screen = Screen::GROUP_INFO;
    SS.TW.Show();
}
void TextWindow::ShowGroupSolveInfo() {
    Group *g = SK.GetGroup(shown.group);
    if(g->IsSolvedOkay()) {
        // Go back to the default group info screen
        shown.screen = Screen::GROUP_INFO;
        Show();
        return;
    }

    Printf(true, "%FtGROUP   %E%s", g->DescriptionString().c_str());
    const char *undoTip = "it may be possible to fix the problem by selecting Edit -> Undo";
    switch(g->solved.how) {
        case SolveResult::DIDNT_CONVERGE:
            Printf(true, "%FxSOLVE FAILED!%Fd unsolvable constraints");
            AddTip(0, MAX_COLS, undoTip);
            Printf(true, "the following constraints are incompatible");
            break;

        case SolveResult::REDUNDANT_DIDNT_CONVERGE:
            Printf(true, "%FxSOLVE FAILED!%Fd unsolvable constraints");
            AddTip(0, MAX_COLS, undoTip);
            Printf(true, "the following constraints are unsatisfied");
            break;

        case SolveResult::REDUNDANT_OKAY:
            Printf(true, "%FxSOLVE FAILED!%Fd redundant constraints");
            AddTip(0, MAX_COLS, undoTip);
            Printf(true, "remove any one of these to fix it");
            break;

        case SolveResult::TOO_MANY_UNKNOWNS:
            Printf(true, "Too many unknowns in a single group!");
            return;

        default: ssassert(false, "Unexpected solve result");
    }

    for(int i = 0; i < g->solved.remove.n; i++) {
        hConstraint hc = g->solved.remove[i];
        Constraint *c = SK.constraint.FindByIdNoOops(hc);
        if(!c) continue;

        Printf(false, "%Bp   %Fl%Ll%D%f%h%s%E",
            (i & 1) ? 'd' : 'a',
            c->h.v, (&TextWindow::ScreenSelectConstraint),
            (&TextWindow::ScreenHoverConstraint),
            c->DescriptionString().c_str());
    }

    if(g->solved.timeout) {
        Printf(true, "%Fxsome omitted, as the operation timed out%E");
    }

    if(g->solved.how == SolveResult::REDUNDANT_OKAY) {
        Printf(true, " %Fl%f%Llallow redundant constraints in this group%E",
               &TextWindow::ScreenAllowRedundant);
        AddTip(0, MAX_COLS, "which suppresses this error");
    }
}

//-----------------------------------------------------------------------------
// When we're stepping a dimension. User specifies the finish value, and
// how many steps to take in between current and finish, re-solving each
// time.
//-----------------------------------------------------------------------------
// Its finish as it's typed, into the dimension's own box: in the units
// shown, and as a radius, if shown so.
static std::string StepDimFinishText(const Constraint *c) {
    Constraint at = *c;
    at.valA = SS.TW.stepDim.finish;
    return at.EditValueString();
}
void TextWindow::ScreenStepDimFinish(int link, uint32_t v) {
    Constraint *c = SK.constraint.FindByIdNoOops(SS.TW.shown.constraint);
    if(!c) return;
    SS.TW.edit.meaning = Edit::STEP_DIM_FINISH;
    SS.TW.ShowEditControl(12, StepDimFinishText(c));
}
void TextWindow::ScreenStepDimSteps(int link, uint32_t v) {
    SS.TW.edit.meaning = Edit::STEP_DIM_STEPS;
    SS.TW.ShowEditControl(12, ssprintf("%d", SS.TW.stepDim.steps));
}
// Each step solved before the next; stopped if one can't be. Its dimension
// found again at each, as anything may be done between them. Each step as if
// typed, so that in pose mode, the pose is edited, and what's locked or
// pinned there is kept, and limits are kept; all one step for undo.
bool Act::StepDimension(hConstraint hc, double finish, int steps) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c) return false;
    if(c->type == Constraint::Type::COMMENT || !c->CanBeTyped()) {
        Error(_("Constraint must have a label, and must not be "
                "a reference dimension."));
        return false;
    }
    if(c->JointLeader()) {
        Error(_("%s follows a joint angle, so it can't be stepped by itself; step "
                "the joint angle that it follows."),
              c->DescriptionString().c_str());
        return false;
    }
    SS.UndoRemember();

    double start = c->valA;
    SS.TW.stepDim.finish = finish;
    SS.TW.stepDim.steps = min(300, max(1, steps));
    SS.TW.stepDim.time = GetMilliseconds();
    SS.TW.stepDim.step = 1;

    if(!SS.TW.stepDim.timer) {
        SS.TW.stepDim.timer = Platform::CreateTimer();
    }
    SS.TW.stepDim.timer->onTimeout = [=] {
        Constraint *c = SK.constraint.FindByIdNoOops(hc);
        if(c && SS.TW.stepDim.step <= SS.TW.stepDim.steps) {
            double value = start + ((finish - start)*SS.TW.stepDim.step)/SS.TW.stepDim.steps;
            // Remembered for undo once, as it began.
            SS.nudgeContinues = true;
            bool taken = c->ApplyEditedValue(c->TypedTextFor(value));
            SS.nudgeContinues = false;
            SS.MarkGroupDirty(SK.GetConstraint(hc)->group);
            SS.GenerateAll();
            if(!taken || !SS.ActiveGroupsOkay()) {
                // Refused, or failed to solve, so quit
                return;
            }
            if(SS.TW.stepDim.step == SS.TW.stepDim.steps) SS.PushProdsAfterEdit(hc);
            SS.TW.stepDim.step++;

            const int64_t STEP_MILLIS = 50;
            int64_t time = GetMilliseconds();
            if(time - SS.TW.stepDim.time < STEP_MILLIS) {
                SS.TW.stepDim.timer->RunAfterNextFrame();
            } else {
                SS.TW.stepDim.timer->RunAfter((unsigned)(time - SS.TW.stepDim.time - STEP_MILLIS));
            }
            SS.TW.stepDim.time = time;
        } else {
            // Done; its page, if that's shown, left as it is, with where it
            // is now to start from again.
            SS.ScheduleShowTW();
        }
        SS.GW.Invalidate();
    };
    SS.TW.stepDim.timer->RunAfterNextFrame();
    return true;
}
void TextWindow::ScreenStepDimGo(int link, uint32_t v) {
    Act::StepDimension(SS.TW.shown.constraint, SS.TW.stepDim.finish, SS.TW.stepDim.steps);
}
void TextWindow::ShowStepDimension() {
    Constraint *c = SK.constraint.FindByIdNoOops(shown.constraint);
    if(!c) {
        shown.screen = Screen::LIST_OF_GROUPS;
        Show();
        return;
    }

    Printf(true, "%FtSTEP DIMENSION%E %s", c->DescriptionString().c_str());

    // As typed into its box, both.
    Printf(true,  "%Ba   %Ftstart%E    %s", c->EditValueString().c_str());
    Printf(false, "%Bd   %Ftfinish%E   %s %Fl%Ll%f[change]%E",
        StepDimFinishText(c).c_str(), &ScreenStepDimFinish);
    Printf(false, "%Ba   %Ftsteps%E    %d %Fl%Ll%f%D[change]%E",
        stepDim.steps, &ScreenStepDimSteps);

    Printf(true, " %Fl%Ll%fstep dimension now%E", &ScreenStepDimGo);

    Printf(true, "(or %Fl%Ll%fcancel operation%E)", &ScreenHome);
}

//-----------------------------------------------------------------------------
// When we're creating tangent arcs (as requests, not as some parametric
// thing). User gets to specify the radius, and whether the old untrimmed
// curves are kept or deleted.
//-----------------------------------------------------------------------------
void TextWindow::ScreenChangeTangentArc(int link, uint32_t v) {
    switch(link) {
        case 'r': {
            SS.TW.edit.meaning = Edit::TANGENT_ARC_RADIUS;
            SS.TW.ShowEditControl(3, SS.MmToString(SS.tangentArcRadius, true));
            break;
        }

        case 'a': SS.tangentArcManual = !SS.tangentArcManual; break;
        case 'm': SS.tangentArcModify = !SS.tangentArcModify; break;
    }
}
void TextWindow::ShowTangentArc() {
    Printf(true, "%FtTANGENT ARC PARAMETERS%E");
    AddTip(0, MAX_COLS, "to create a tangent arc at a point, select that point and then "
                        "choose Sketch -> Tangent Arc at Point");

    Printf(true,  "%Ft radius of created arc%E");
    if(SS.tangentArcManual) {
        Printf(false, "%Ba   %s %Fl%Lr%f[change]%E",
            SS.MmToString(SS.tangentArcRadius).c_str(),
            &(TextWindow::ScreenChangeTangentArc));
    } else {
        Printf(false, "%Ba   automatic");
    }

    Printf(false, "");
    Printf(false, "  %Fd%f%La%s  choose radius automatically%E",
        &ScreenChangeTangentArc,
        !SS.tangentArcManual ? CHECK_TRUE : CHECK_FALSE);
    Printf(false, "  %Fd%f%Lm%s  modify original entities%E",
        &ScreenChangeTangentArc,
        SS.tangentArcModify ? CHECK_TRUE : CHECK_FALSE);

    Printf(true, "(or %Fl%Ll%fback to home screen%E)", &ScreenHome);
}

//-----------------------------------------------------------------------------
// The edit control is visible, and the user just pressed enter.
//-----------------------------------------------------------------------------
void TextWindow::EditControlDone(std::string s) {
    edit.showAgain = false;

    switch(edit.meaning) {
        case Edit::TIMES_REPEATED:
            if(Expr *e = Expr::From(s, /*popUpError=*/true)) {
                Act::SetGroupRepeat(edit.group, e->Eval());
            }
            break;

        case Edit::GROUP_NAME:
            Act::RenameGroup(edit.group, s);
            break;

        case Edit::GROUP_DUPLICATE: {
            size_t first = s.find_first_not_of(" 	"), last = s.find_last_not_of(" 	");
            std::string suffix =
                (first == std::string::npos) ? "" : s.substr(first, last - first + 1);
            SS.DuplicateGroup(edit.group, suffix);
            break;
        }

        case Edit::GROUP_SCALE:
            if(Expr *e = Expr::From(s, /*popUpError=*/true)) {
                Act::SetGroupScale(edit.group, e->Eval());
            }
            break;

        case Edit::HELIX_PITCH:
            if(Expr *e = Expr::From(s, /*popUpError=*/true)) {
                Act::SetHelixPitch(edit.group, SS.ExprToMm(e));
            }
            break;

        case Edit::GROUP_COLOR: {
            Vector rgb;
            if(sscanf(s.c_str(), "%lf, %lf, %lf", &rgb.x, &rgb.y, &rgb.z)==3) {
                Act::SetGroupColor(edit.group, rgb);
            } else {
                Error(_("Bad format: specify color as r, g, b"));
            }
            break;
        }
        case Edit::GROUP_OPACITY:
            if(Expr *e = Expr::From(s, /*popUpError=*/true)) {
                Act::SetGroupOpacity(edit.group, e->Eval());
            }
            break;

        case Edit::TTF_TEXT:
            Act::SetText(edit.request, s);
            break;

        case Edit::STEP_DIM_FINISH:
            // As typed into the dimension's box.
            if(Expr *e = Expr::From(s, /*popUpError=*/true)) {
                Constraint *c = SK.constraint.FindByIdNoOops(shown.constraint);
                double finish;
                if(c && c->ValueTyped(e, &finish)) stepDim.finish = finish;
            }
            break;

        case Edit::STEP_DIM_STEPS:
            stepDim.steps = min(300, max(1, atoi(s.c_str())));
            break;

        case Edit::POSE_S:
            if(Expr *e = Expr::From(s, /*popUpError=*/true)) {
                Group *g = SK.GetGroup(edit.group);
                SS.UndoRemember();
                if(g->PoseModeActive()) {
                    SS.MovePoseTo(g->h, e->Eval());
                } else {
                    g->poseS = e->Eval();
                }
            }
            break;

        case Edit::POSE_STEPS:
            if(Expr *e = Expr::From(s, /*popUpError=*/true)) {
                Act::SetPoseSteps(edit.group, (int)(e->Eval() + 0.5));
            }
            break;

        case Edit::CONSTRAINT_VALUE:
            if(Constraint *c = SK.constraint.FindByIdNoOops(edit.constraint)) {
                hConstraint hc = c->h;
                if(c->ApplyEditedValue(s)) {
                    SS.GenerateAll();
                    SS.PushProdsAfterEdit(hc);
                }
            }
            break;

        case Edit::NUDGE_ANGLE:
        case Edit::NUDGE_LENGTH:
            if(Expr *e = Expr::From(s, /*popUpError=*/true)) {
                double v = (edit.meaning == Edit::NUDGE_ANGLE) ? e->Eval() : SS.ExprToMm(e);
                if(v <= 0) {
                    Error(_("The spinners' step must be more than zero."));
                } else if(edit.meaning == Edit::NUDGE_ANGLE) {
                    SS.nudgeAngle = v;
                } else {
                    SS.nudgeLength = v;
                }
            }
            break;

        case Edit::POSE_TIME:
            MotionWindow::EditMoveTime(edit.group, edit.i, s);
            break;

        case Edit::POSE_PLAY_SPEED:
            MotionWindow::EditPlaySpeed(s);
            break;

        case Edit::CONSTRAINT_ALIAS:
            SS.SetConstraintAlias(edit.constraint, s);
            break;

        case Edit::OBSTACLE_CLEARANCE:
            if(Expr *e = Expr::From(s, /*popUpError=*/true)) {
                Act::SetObstacleClearance(edit.request.entity(0), SS.ExprToMm(e));
            }
            break;

        case Edit::OBSTACLE_DEFAULT:
            if(Expr *e = Expr::From(s, /*popUpError=*/true)) {
                Act::SetDefaultClearance(SS.ExprToMm(e));
            }
            break;

        case Edit::OBSTACLE_GOAL: {
            std::string t = s;
            t.erase(0, t.find_first_not_of(" \t"));
            if(t.find("none") == 0) {
                Act::SetObstacleGoal(edit.request.entity(0), 0);
            } else if(Expr *e = Expr::From(s, /*popUpError=*/true)) {
                Act::SetObstacleGoal(edit.request.entity(0), SS.ExprToMm(e));
            }
            break;
        }

        case Edit::POSE_ALIAS:
            SS.SetPoseAlias(PoseLinkGroup((uint32_t)edit.i), PoseLinkIndex((uint32_t)edit.i), s);
            break;

        case Edit::MOTION_SET_NAME:
            SS.RenameMotionSet(PoseLinkGroup((uint32_t)edit.i), PoseLinkIndex((uint32_t)edit.i),
                               s);
            break;

        case Edit::DRIVE_SET_NAME:
            SS.RenameDriveSet(PoseLinkGroup((uint32_t)edit.i),
                              PoseLinkIndex((uint32_t)edit.i) - 1, s);
            break;

        case Edit::POSE_LINK: {
            hGroup hg = PoseLinkGroup((uint32_t)edit.i);
            int target = SS.FindPose(hg, s);
            if(target < 0) {
                Error(_("There's no pose named “%s”; type its letter, as B, or its "
                        "alias."), s.c_str());
                break;
            }
            SS.LinkPose(hg, PoseLinkIndex((uint32_t)edit.i), target);
            break;
        }

        case Edit::CONSTRAINT_LIMIT_MIN:
            SS.SetConstraintLimit(edit.constraint, Constraint::LIMIT_MIN, s);
            break;

        case Edit::CONSTRAINT_LIMIT_MAX:
            SS.SetConstraintLimit(edit.constraint, Constraint::LIMIT_MAX, s);
            break;

        case Edit::CONSTRAINT_UNC_REPEAT:
        case Edit::CONSTRAINT_UNC_FIXED:
            SS.SetConstraintUncertainty(edit.constraint,
                                        edit.meaning == Edit::CONSTRAINT_UNC_FIXED, s);
            break;

        case Edit::TANGENT_ARC_RADIUS:
            if(Expr *e = Expr::From(s, /*popUpError=*/true)) {
                if(e->Eval() < LENGTH_EPS) {
                    Error(_("Radius cannot be zero or negative."));
                    break;
                }
                SS.tangentArcRadius = SS.ExprToMm(e);
            }
            break;

        default: {
            int cnt = 0;
            if(EditControlDoneForStyles(s))         cnt++;
            if(EditControlDoneForConfiguration(s))  cnt++;
            if(EditControlDoneForPaste(s))          cnt++;
            if(EditControlDoneForView(s))           cnt++;
            ssassert(cnt == 1, "Expected exactly one parameter to be edited");
            break;
        }
    }
    SS.GW.Invalidate();
    SS.ScheduleShowTW();

    if(!edit.showAgain) {
        HideEditControl();
        edit.meaning = Edit::NOTHING;
    }
}

} // namespace SolveSpace
