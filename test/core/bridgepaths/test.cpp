#include <set>
#include "solvespace.h"
#include "actions.h"
#include "bridge.h"

#include "harness.h"
// Of the bridge's tests' own fixture too, which this one's isn't.
#pragma GCC diagnostic ignored "-Wunused-function"
#include "../bridge/bridgetest.h"

// The paths of groups between their poses, drawn over the sketch whether or
// not each is the active group; and motion sets marked as tests. The fixture
// is bridgeanalysis's: the arm of group/poses' blend_demo, g:2, in pose mode,
// four poses, a link of it 10 mm long, c:5; and after it a group of its own,
// g:3, a wall. A copy of the arm, made just after it, is a second group with
// poses, so that two are drawn at once, each in its own colour.

static Group *G(uint32_t v) {
    return SK.GetGroup(hGroup{ v });
}

// The windows, the arm's copy made, and the wall's group active, so that both
// arms come before it. The copy's handle, in *copy.
class TwoArms : public Windows {
public:
    TwoArms() {
        SS.bridge.Answer("0 activate g:2");
        SS.bridge.Answer("0 act duplicate-group g:2");
        for(size_t i = 0; i + 1 < (size_t)SK.groupOrder.n; i++) {
            if(SK.groupOrder[i].v == 2) copy = SK.groupOrder[i + 1];
        }
        SS.bridge.Answer("0 activate g:3");
    }
    hGroup copy;
};

static const SolveSpaceUI::GroupPath *Ghost(hGroup hg, int set) {
    for(const SolveSpaceUI::GroupPath &ghost : SS.groupPaths.ghosts) {
        if(ghost.group == hg && ghost.set == set) return &ghost;
    }
    return NULL;
}

static std::string Do(const std::string &what) {
    return SS.bridge.Answer("1 act " + what);
}

static bool Ok(const std::string &answer) {
    return Has(answer, "\"ok\": true");
}

// Of the active group's page, or the home screen, the rows as shown.
static std::string Text() {
    return SS.bridge.Answer("2 textwindow");
}

//-----------------------------------------------------------------------------
// Drawn, and in what colour
//-----------------------------------------------------------------------------

// Both arms' paths drawn at once, before the active group, each walked, each
// in a colour of its own, kept with it; and said so.
TEST_CASE(two_groups_paths_drawn_at_once) {
    CHECK_LOAD("analysis_demo.slvs");
    TwoArms arms;
    CHECK_TRUE(arms.copy.v != 0 && G(arms.copy.v)->PoseModeActive());
    CHECK_TRUE(Ok(Do("set-group-paths g:2 set")));
    CHECK_TRUE(Ok(Do("set-group-paths g:" + ssprintf("%x", arms.copy.v) + " set")));
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.ghosts.size() == 2);
    const SolveSpaceUI::GroupPath *a = Ghost(hGroup{ 2 }, 0), *b = Ghost(arms.copy, 0);
    CHECK_TRUE(a != NULL && b != NULL && a->walked && b->walked);
    CHECK_TRUE(a->failedAt < 0 && b->failedAt < 0);
    // At every step of the three moves, a line at least.
    int frames = 0;
    for(const auto &line : a->lines) frames += (line.step >= 0);
    CHECK_TRUE(frames >= 3 * G(2)->PoseSteps() + 1);
    // Each its own colour, the first the Analyze style's, as the preview has
    // always been drawn in.
    CHECK_TRUE(G(2)->pathColor == 1 && G(arms.copy.v)->pathColor == 2);
    CHECK_TRUE(SolveSpaceUI::GroupPathColor(1).Equals(Style::Color(Style::ANALYZE)));
    CHECK_FALSE(SolveSpaceUI::GroupPathColor(1).Equals(SolveSpaceUI::GroupPathColor(2)));
    // And as a tool sees them.
    std::string seen = SS.bridge.Answer("3 describe g:2");
    CHECK_TRUE(Has(seen, "\"paths\": \"set\""));
    CHECK_TRUE(Has(seen, "\"pathColor\": \"#"));
    CHECK_TRUE(Has(seen, "\"pathsDrawn\""));
    CHECK_TRUE(Has(seen, "\"walked\": true"));
    // Nothing walked again, with nothing changed.
    CHECK_FALSE(SS.RefreshGroupPaths(/*all=*/false));
    CHECK_TRUE(SS.groupPaths.queue.empty() && !SS.groupPaths.walking.v);
}

// A colour kept with the group, which another's taking doesn't change; and a
// copy of the group made in a colour of its own.
TEST_CASE(path_colours_kept_with_each_group) {
    CHECK_LOAD("analysis_demo.slvs");
    TwoArms arms;
    std::string copy = ssprintf("g:%x", arms.copy.v);
    CHECK_TRUE(Ok(Do("set-group-paths " + copy + " set")));
    CHECK_TRUE(Ok(Do("set-group-paths g:2 set")));
    CHECK_TRUE(G(arms.copy.v)->pathColor == 1 && G(2)->pathColor == 2);
    // Not drawn, the colour's kept, and the same when drawn again.
    CHECK_TRUE(Ok(Do("set-group-paths " + copy + " none")));
    CHECK_TRUE(G(arms.copy.v)->pathColor == 1);
    CHECK_TRUE(Ok(Do("set-group-paths " + copy + " set")));
    CHECK_TRUE(G(arms.copy.v)->pathColor == 1);
    // A copy of the arm, drawn too, in another.
    SS.bridge.Answer("0 activate g:2");
    CHECK_TRUE(Ok(Do("duplicate-group g:2 _3")));
    hGroup third = {};
    for(size_t i = 0; i + 1 < (size_t)SK.groupOrder.n; i++) {
        if(SK.groupOrder[i].v == 2) third = SK.groupOrder[i + 1];
    }
    CHECK_TRUE(third.v != 0 && G(third.v)->pathColor == 0);
    CHECK_TRUE(G(third.v)->pathsShown == Group::PATHS_OWN_SET);
    SS.bridge.Answer("0 activate g:3");
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(G(third.v)->pathColor == 0);
    CHECK_TRUE(Ok(Do(ssprintf("set-group-paths g:%x sets", third.v))));
    CHECK_TRUE(G(third.v)->pathColor == 3);
}

// After the active group nothing's solved, so nothing's drawn, and why's said;
// kept, and drawn once a later group's active.
TEST_CASE(group_after_active_not_drawn) {
    CHECK_LOAD("analysis_demo.slvs");
    TwoArms arms;
    SS.bridge.Answer("0 activate g:2");
    std::string copy = ssprintf("g:%x", arms.copy.v);
    CHECK_TRUE(Ok(Do("set-group-paths " + copy + " set")));
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(Ghost(arms.copy, 0) == NULL);
    std::string why;
    CHECK_FALSE(SS.GroupPathsDrawable(G(arms.copy.v), &why));
    CHECK_TRUE(why.find("activate it, or a later group") != std::string::npos);
    // The list of groups: a dash where it can't be drawn, as for shown.
    SS.bridge.Answer("0 home");
    CHECK_TRUE(Has(Text(), "shown dof path group-name"));
    SS.bridge.Answer("0 activate " + copy);
    SS.RefreshGroupPaths(/*all=*/true);
    // Its own set's the preview now, as the active group's.
    CHECK_TRUE(Ghost(arms.copy, 0) == NULL);
    CHECK_TRUE(SS.posePreview.group == arms.copy);
    SS.bridge.Answer("0 activate g:3");
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(Ghost(arms.copy, 0) != NULL);
    CHECK_TRUE(!SS.posePreview.group.v);
}

//-----------------------------------------------------------------------------
// The active group: its set's the preview; its other sets, ghosts
//-----------------------------------------------------------------------------

// The active group's paths of the set it's in are the preview, as Preview Pose
// Paths has it; of every set, the others drawn as ghosts too, but tests.
TEST_CASE(active_groups_other_sets_drawn_but_tests) {
    CHECK_LOAD("analysis_demo.slvs");
    Windows windows;
    SS.bridge.Answer("0 activate g:2");
    CHECK_TRUE(Ok(Do("set-group-paths g:2 set")));
    CHECK_TRUE(SS.posePreview.group.v == 2);
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.ghosts.empty());
    // A copy of its set, made its own: the first drawn as a ghost.
    CHECK_TRUE(Ok(Do("new-motion-set g:2 copy")));
    CHECK_TRUE(G(2)->activeMotionSet == 1);
    CHECK_TRUE(Ok(Do("set-group-paths g:2 sets")));
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.ghosts.size() == 1 && Ghost(hGroup{ 2 }, 0) != NULL);
    CHECK_TRUE(SS.posePreview.group.v == 2);
    // Marked as a test, it's not; then it is again.
    CHECK_TRUE(Ok(Do("set-motion-set-test g:2 1 on")));
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.ghosts.empty());
    // The set it's in is drawn, a test or not.
    CHECK_TRUE(Ok(Do("set-motion-set-test g:2 2 on")));
    CHECK_TRUE(SS.posePreview.group.v == 2);
    CHECK_TRUE(Ok(Do("set-motion-set-test g:2 1 off")));
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(Ghost(hGroup{ 2 }, 0) != NULL);
    // As Motion > Show / Hide Other Motion Sets, back to the set it's in.
    MotionWindow::MenuMotion(Command::MOTION_SET_OTHERS);
    CHECK_TRUE(G(2)->pathsShown == Group::PATHS_OWN_SET);
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.ghosts.empty());
    MotionWindow::MenuMotion(Command::MOTION_SET_OTHERS);
    CHECK_TRUE(G(2)->pathsShown == Group::PATHS_EVERY_SET);
    // And none: the preview ended too.
    CHECK_TRUE(Ok(Do("preview-paths g:2 off")));
    CHECK_TRUE(G(2)->pathsShown == Group::PATHS_NONE && !SS.posePreview.group.v);
}

// A test's left out of the clearance between every set's sweeps too; the set
// the group's in, even so.
TEST_CASE(test_set_left_out_of_every_sets_sweep) {
    CHECK_LOAD("analysis_demo.slvs");
    Windows windows;
    SS.bridge.Answer("0 activate g:2");
    CHECK_TRUE(Ok(Do("new-motion-set g:2 copy")));
    std::vector<SolveSpaceUI::SweptPiece> pieces;
    int steps;
    bool moved;
    auto sets = [&]() {
        std::set<int> of;
        for(const auto &p : pieces) of.insert(p.set);
        return of;
    };
    CHECK_TRUE(SS.SweepOfEverySet(hGroup{ 2 }, &pieces, &steps, &moved));
    CHECK_TRUE(sets() == std::set<int>({ 0, 1 }));
    CHECK_TRUE(Ok(Do("set-motion-set-test g:2 1 on")));
    CHECK_TRUE(SS.SweepOfEverySet(hGroup{ 2 }, &pieces, &steps, &moved));
    CHECK_TRUE(sets() == std::set<int>({ 1 }));
    CHECK_TRUE(Ok(Do("set-motion-set-test g:2 2 on")));
    CHECK_TRUE(SS.SweepOfEverySet(hGroup{ 2 }, &pieces, &steps, &moved));
    CHECK_TRUE(sets() == std::set<int>({ 1 }));
}

//-----------------------------------------------------------------------------
// Marked as tests, from any group's page
//-----------------------------------------------------------------------------

// A set marked as a test whichever group's active, by its tick on the group's
// page as by the action; and the same as leaving it out of the analysis.
TEST_CASE(set_marked_test_from_any_group) {
    CHECK_LOAD("analysis_demo.slvs");
    TwoArms arms;
    SS.bridge.Answer("0 activate g:2");
    CHECK_TRUE(Ok(Do("new-motion-set g:2 copy")));
    SS.bridge.Answer("0 activate g:3");
    CHECK_TRUE(Ok(Do("set-motion-set-test g:2 main on")));
    CHECK_TRUE(G(2)->motionSets[0].leftOut);
    // Undone, as it's saved.
    CHECK_TRUE(Has(SS.bridge.Answer("3 undo"), "\"ok\": true"));
    CHECK_FALSE(G(2)->motionSets[0].leftOut);
    // By its tick, on the group's page, the wall's group still active.
    SS.bridge.Answer("0 click property id:select-group:2");
    std::string page = Text();
    CHECK_TRUE(Has(page, " test "));
    CHECK_TRUE(Has(page, " paths "));
    CHECK_TRUE(Has(page, "every set but tests"));
    uint32_t link = TextWindow::PoseLink(hGroup{ 2 }, 0);
    std::string answer = SS.bridge.Answer(ssprintf("4 click property id:motion-set.t:%x", link));
    CHECK_TRUE(Ok(answer));
    CHECK_TRUE(G(2)->motionSets[0].leftOut);
    // As leave-out-of-analysis, its old name, does.
    SS.bridge.Answer("0 activate g:2");
    CHECK_TRUE(Ok(Do("leave-out-of-analysis g:2 main off")));
    CHECK_FALSE(G(2)->motionSets[0].leftOut);
    // With the one set, there's none to mark.
    std::string copy = ssprintf("g:%x", arms.copy.v);
    CHECK_TRUE(Has(Do("set-motion-set-test " + copy + " 1 on"), "only the one motion set"));
}

//-----------------------------------------------------------------------------
// Saved, undone, and asked for wrongly
//-----------------------------------------------------------------------------

// Kept with the group, and saved; undone and redone, and opened again as it
// was; a fresh walk once opened.
TEST_CASE(paths_saved_and_undone) {
    CHECK_LOAD("analysis_demo.slvs");
    TwoArms arms;
    int steps = SS.undo.cnt;
    CHECK_TRUE(Ok(Do("set-group-paths g:2 sets")));
    CHECK_TRUE(SS.undo.cnt == steps + 1);
    // Set as it is, nothing to remember.
    CHECK_TRUE(Ok(Do("set-group-paths g:2 sets")));
    CHECK_TRUE(SS.undo.cnt == steps + 1);
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(Ghost(hGroup{ 2 }, 0) != NULL);
    SS.bridge.Answer("3 undo");
    CHECK_TRUE(G(2)->pathsShown == Group::PATHS_NONE && G(2)->pathColor == 0);
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.ghosts.empty());
    SS.bridge.Answer("4 redo");
    CHECK_TRUE(G(2)->pathsShown == Group::PATHS_EVERY_SET && G(2)->pathColor == 1);

    Platform::Path saved = helper->GetAssetPath(__FILE__, "paths.out.slvs");
    CHECK_TRUE(SS.SaveToFile(saved));
    CHECK_TRUE(SS.LoadFromFile(saved));
    SS.AfterNewFile();
    CHECK_TRUE(G(2)->pathsShown == Group::PATHS_EVERY_SET && G(2)->pathColor == 1);
    CHECK_TRUE(SS.groupPaths.ghosts.empty());
    Platform::RemoveFile(saved);
}

TEST_CASE(paths_asked_for_wrongly) {
    CHECK_LOAD("analysis_demo.slvs");
    TwoArms arms;
    CHECK_TRUE(Has(Do("set-group-paths g:2 all"), "isn't none, set"));
    CHECK_TRUE(Has(Do("set-group-paths g:1 set"), "references have no poses"));
    CHECK_TRUE(Has(Do("set-group-paths g:2"), "\"ok\": false"));
    CHECK_TRUE(Has(Do("set-motion-set-test g:2 elsewhere on"), "\"ok\": false"));
}

//-----------------------------------------------------------------------------
// Walked again only when what it's of changes
//-----------------------------------------------------------------------------

// A change in the active group, after them, walks neither again; one in an
// arm, that arm's alone; and moving it along its moves, which moves where
// it's drawn from, too.
TEST_CASE(walked_again_only_when_changed) {
    CHECK_LOAD("analysis_demo.slvs");
    TwoArms arms;
    Do("set-group-paths g:2 set");
    Do("set-group-paths " + ssprintf("g:%x", arms.copy.v) + " set");
    SS.RefreshGroupPaths(/*all=*/true);
    uint64_t a = Ghost(hGroup{ 2 }, 0)->key, b = Ghost(arms.copy, 0)->key;
    // The wall's group, the active one, regenerated: nothing to walk.
    SS.MarkGroupDirty(hGroup{ 3 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    CHECK_FALSE(SS.RefreshGroupPaths(/*all=*/false));
    CHECK_TRUE(Ghost(hGroup{ 2 }, 0)->key == a && Ghost(arms.copy, 0)->key == b);
    // The arm's link made longer: that arm walked again, with it.
    Constraint *c = SK.GetConstraint(hConstraint{ 5 });
    CHECK_EQ_EPS(c->valA, 10);
    c->valA = 11;
    SS.MarkGroupDirty(hGroup{ 2 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.RefreshGroupPaths(/*all=*/false);
    CHECK_TRUE(SS.groupPaths.queue.empty());
    CHECK_TRUE(Ghost(hGroup{ 2 }, 0)->key != a && Ghost(arms.copy, 0)->key == b);
    a = Ghost(hGroup{ 2 }, 0)->key;
    // Moved along its moves.
    G(2)->poseS = 1.5;
    SS.MarkGroupDirty(hGroup{ 2 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(Ghost(hGroup{ 2 }, 0)->key != a);
}

//-----------------------------------------------------------------------------
// Under the mouse
//-----------------------------------------------------------------------------

// A ghost under the mouse, with nothing else there, lit and named in a tip:
// its group, and which step it is, with S there; and as a tool sees it.
TEST_CASE(ghost_named_under_the_mouse) {
    CHECK_LOAD("analysis_demo.slvs");
    TwoArms arms;
    Do("set-group-paths g:2 set");
    SS.RefreshGroupPaths(/*all=*/true);
    const SolveSpaceUI::GroupPath *ghost = Ghost(hGroup{ 2 }, 0);
    CHECK_TRUE(ghost != NULL);
    SS.GW.ZoomToFit(SS.GW.GetCamera());
    // A frame's middle, of a step nearest the middle of the moves, where
    // nothing else is.
    int found = -1;
    for(size_t i = 0; i < ghost->lines.size() && found < 0; i++) {
        const SolveSpaceUI::GroupPathLine &line = ghost->lines[i];
        if(line.step < 0 || line.points.size() < 2) continue;
        Vector mid = line.points[0].Plus(line.points[1]).ScaledBy(0.5);
        Point2d mp = SS.GW.ProjectPoint(mid);
        SS.GW.HitTestMakeSelection(mp);
        if(SS.groupPaths.hovered >= 0 && SS.GW.hover.IsEmpty()) found = (int)i;
    }
    CHECK_TRUE(found >= 0);
    CHECK_TRUE(SS.groupPaths.hovered == 0);
    CHECK_TRUE(SS.groupPaths.ghosts[0].lit);
    CHECK_TRUE(SS.GW.groupPathTip.find(G(2)->DescriptionString()) != std::string::npos);
    CHECK_TRUE(SS.GW.groupPathTip.find(", step ") != std::string::npos);
    CHECK_TRUE(SS.GW.groupPathTip.find("(S ") != std::string::npos);
    std::string seen = SS.bridge.Answer("5 selection");
    CHECK_TRUE(Has(seen, "\"ghost\": {"));
    CHECK_TRUE(Has(seen, "\"group\": \"g:2\""));
    // Away from it, none.
    SS.GW.HitTestMakeSelection(Point2d::From(1e5, 1e5));
    CHECK_TRUE(SS.groupPaths.hovered < 0 && SS.GW.groupPathTip.empty());
    CHECK_FALSE(SS.groupPaths.ghosts[0].lit);
    CHECK_TRUE(Has(SS.bridge.Answer("6 selection"), "\"ghost\": null"));
}

// Not drawn, nor walked, while the analysis is exported, which is of each
// set alone; and back after.
TEST_CASE(ghosts_held_while_held) {
    CHECK_LOAD("analysis_demo.slvs");
    TwoArms arms;
    Do("set-group-paths g:2 set");
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.ghosts.size() == 1);
    SS.groupPaths.held++;
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.ghosts.empty());
    SS.groupPaths.held--;
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.ghosts.size() == 1);
}

//-----------------------------------------------------------------------------
// The groups after the active one that aren't built on it
//-----------------------------------------------------------------------------

// The arms, the copy not built on the arm: without the arm's obstacle, which
// keeps every group with poses after it clear of it, the copy's built on
// nothing of the arm's. The arm active, so that the copy's after it, as is
// the wall, which is drawn in the arm's workplane.
class ApartArms : public TwoArms {
public:
    ApartArms() {
        for(Request &r : SK.request) r.obstacle = 0;
        SS.bridge.Answer("0 activate g:2");
        SS.GenerateAll();
    }
    std::string Copy() const { return ssprintf("g:%x", copy.v); }
};

// The first point of a group's lines, where it's drawn.
static Vector FirstPoint(hGroup hg) {
    for(const Entity &e : SK.entity) {
        if(e.group == hg && e.IsPoint() && !e.construction && e.h.isFromRequest()) {
            return e.PointGetNum();
        }
    }
    return Vector::From(VERY_POSITIVE, 0, 0);
}

// Shown and solved while the arm's active, and its paths drawn, as a ghost;
// the wall not, and why said; on each one's page, and as a tool sees it.
TEST_CASE(later_group_not_built_on_active_shown) {
    CHECK_LOAD("analysis_demo.slvs");
    ApartArms arms;
    CHECK_TRUE(SS.LaterGroupShown(arms.copy));
    CHECK_TRUE(G(arms.copy.v)->IsVisible());
    CHECK_TRUE(G(arms.copy.v)->IsSolvedOkay());
    CHECK_TRUE(G(arms.copy.v)->laterSolvedFrom != 0);
    CHECK_FALSE(SS.LaterGroupShown(hGroup{ 3 }));
    CHECK_FALSE(G(3)->IsVisible());
    CHECK_TRUE(Has(SS.WhyLaterGroupHidden(hGroup{ 3 }), "a workplane it's drawn in"));
    // Nor the active group, nor one before it.
    CHECK_FALSE(SS.LaterGroupShown(hGroup{ 2 }));
    CHECK_FALSE(SS.LaterGroupShown(hGroup{ 1 }));
    // Its paths, drawn as a ghost.
    CHECK_TRUE(Ok(Do("set-group-paths " + arms.Copy() + " set")));
    SS.RefreshGroupPaths(/*all=*/true);
    const SolveSpaceUI::GroupPath *ghost = Ghost(arms.copy, 0);
    CHECK_TRUE(ghost != NULL && ghost->walked && ghost->failedAt < 0);
    // Said on each one's page.
    SS.bridge.Answer("0 click property id:select-group:" + ssprintf("%x", arms.copy.v));
    CHECK_TRUE(Has(Text(), "shown while g002"));
    SS.bridge.Answer("0 home");
    SS.bridge.Answer("0 click property id:select-group:3");
    CHECK_TRUE(Has(Text(), "hidden while g002"));
    CHECK_TRUE(Has(Text(), "a workplane it's drawn in"));
    // And as a tool sees them.
    CHECK_TRUE(Has(SS.bridge.Answer("3 describe " + arms.Copy()), "\"afterActive\": \"shown\""));
    std::string wall = SS.bridge.Answer("3 describe g:3");
    CHECK_TRUE(Has(wall, "\"afterActive\": \"hidden\""));
    CHECK_TRUE(Has(wall, "\"hiddenBecause\": "));
    CHECK_FALSE(Has(SS.bridge.Answer("3 describe g:2"), "afterActive"));
}

// Built on the active group, as the copy is, by the rule that keeps it clear
// of the arm's obstacle, hidden, and why said, as are its paths.
TEST_CASE(later_group_built_on_active_hidden) {
    CHECK_LOAD("analysis_demo.slvs");
    TwoArms arms;
    SS.bridge.Answer("0 activate g:2");
    CHECK_FALSE(SS.LaterGroupShown(arms.copy));
    CHECK_FALSE(G(arms.copy.v)->IsVisible());
    std::string why = SS.WhyLaterGroupHidden(arms.copy);
    CHECK_TRUE(Has(why, "built on the active group"));
    CHECK_TRUE(Has(why, "obstacle"));
    std::string paths;
    CHECK_FALSE(SS.GroupPathsDrawable(G(arms.copy.v), &paths));
    CHECK_TRUE(Has(paths, why));
}

// Solved again only when what it's solved from changes: not as the active
// group's changed, which it isn't built on; but as its own dimension is.
TEST_CASE(later_group_solved_only_when_its_inputs_change) {
    CHECK_LOAD("analysis_demo.slvs");
    ApartArms arms;
    Vector was = FirstPoint(arms.copy);
    // Marked, so as to see if it's solved again.
    G(arms.copy.v)->solved.dof = -999;
    Constraint *c = SK.GetConstraint(hConstraint{ 5 });
    CHECK_EQ_EPS(c->valA, 10);
    c->valA = 11;
    SS.MarkGroupDirty(hGroup{ 2 });
    SS.GenerateAll();
    CHECK_TRUE(G(arms.copy.v)->solved.dof == -999);
    CHECK_TRUE(FirstPoint(arms.copy).Equals(was));
    // Its own link's length, which it is solved from.
    Constraint *own = NULL;
    for(Constraint &oc : SK.constraint) {
        if(oc.group == arms.copy && oc.type == Constraint::Type::PT_PT_DISTANCE) own = &oc;
    }
    CHECK_TRUE(own != NULL);
    own->valA += 1;
    SS.MarkGroupDirty(hGroup{ 2 });
    SS.GenerateAll();
    CHECK_TRUE(G(arms.copy.v)->solved.dof != -999);
    CHECK_TRUE(G(arms.copy.v)->IsSolvedOkay());
}

// Nor when what it only measures comes out a digit off in the last place, as
// each solve finds it again: else each solve would change what it's solved
// from, and solve it, and walk its paths, again, at every frame the arm plays.
TEST_CASE(later_group_not_solved_again_for_what_it_measures) {
    CHECK_LOAD("analysis_demo.slvs");
    ApartArms arms;
    Constraint *own = NULL;
    for(Constraint &oc : SK.constraint) {
        if(oc.group == arms.copy && oc.type == Constraint::Type::PT_PT_DISTANCE) own = &oc;
    }
    CHECK_TRUE(own != NULL);
    hConstraint measured = own->h;
    own->reference = true;
    CHECK_TRUE(Ok(Do("set-group-paths " + arms.Copy() + " set")));
    SS.MarkGroupDirty(hGroup{ 2 });
    SS.GenerateAll();
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.ghosts.size() == 1);
    uint64_t walked = SS.groupPaths.ghosts[0].key;
    G(arms.copy.v)->solved.dof = -999;
    Constraint *c = SK.GetConstraint(measured);
    c->valA = nextafter(c->valA, c->valA + 1);
    SS.MarkGroupDirty(hGroup{ 2 });
    SS.GenerateAll();
    CHECK_TRUE(G(arms.copy.v)->solved.dof == -999);
    SS.RefreshGroupPaths(/*all=*/true);
    CHECK_TRUE(SS.groupPaths.queue.empty());
    CHECK_TRUE(SS.groupPaths.ghosts.size() == 1 && SS.groupPaths.ghosts[0].key == walked);
}

// Not to be picked, as the active group may be constrained to what's picked,
// and can't be to what comes after it; once activated, it is.
TEST_CASE(later_group_shown_not_picked) {
    CHECK_LOAD("analysis_demo.slvs");
    ApartArms arms;
    // The arm out of the way, so that only the copy's there.
    G(2)->visible = false;
    SS.GW.ZoomToFit(SS.GW.GetCamera());
    Point2d at = SS.GW.ProjectPoint(FirstPoint(arms.copy));
    SS.GW.HitTestMakeSelection(at);
    CHECK_TRUE(SS.GW.hover.IsEmpty() ||
               SK.GetEntity(SS.GW.hover.entity)->group != arms.copy);
    SS.bridge.Answer("0 activate " + arms.Copy());
    SS.GenerateAll();
    SS.GW.HitTestMakeSelection(at);
    CHECK_TRUE(SS.GW.hover.entity.v != 0 &&
               SK.GetEntity(SS.GW.hover.entity)->group == arms.copy);
}

// Hidden, as before, with the View menu's toggle off, and why said; by the
// menu, and from a tool, which says which are shown, and why the rest aren't.
TEST_CASE(later_groups_shown_toggled) {
    CHECK_LOAD("analysis_demo.slvs");
    ApartArms arms;
    std::string answer = Do("show-independent-groups off");
    CHECK_TRUE(Ok(answer));
    CHECK_TRUE(Has(answer, "\"on\": false"));
    CHECK_TRUE(Has(answer, "View > Show Independent Later Groups is off"));
    CHECK_FALSE(SS.LaterGroupShown(arms.copy));
    CHECK_FALSE(G(arms.copy.v)->IsVisible());
    SS.bridge.Answer("0 command show-independent-later-groups");
    CHECK_TRUE(SS.showIndependentGroups);
    CHECK_TRUE(SS.LaterGroupShown(arms.copy));
    answer = Do("show-independent-groups on");
    CHECK_TRUE(Has(answer, "\"shown\": [\"" + arms.Copy() + "\"]"));
    CHECK_TRUE(Has(answer, "\"group\": \"g:3\""));
}
