#include "solvespace.h"

#include "harness.h"

class NullMenuItem : public Platform::MenuItem {
public:
    void SetAccelerator(Platform::KeyboardEvent accel) override {}
    void SetIndicator(Indicator type) override {}
    void SetEnabled(bool enabled) override {}
    void SetActive(bool active) override {}
};

static void StubUndoMenus() {
    if(!SS.GW.undoMenuItem) SS.GW.undoMenuItem = std::make_shared<NullMenuItem>();
    if(!SS.GW.redoMenuItem) SS.GW.redoMenuItem = std::make_shared<NullMenuItem>();
}

static Constraint *Get(hConstraint hc) {
    return SK.GetConstraint(hc);
}

namespace {
// A link turning about a pivot, from a fixed stub of a base, with a joint
// angle between the two; and the link's length.
struct Pivot {
    hConstraint angle, length;
};
}

static Pivot MakePivot(Vector at, double degrees) {
    hRequest base = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(base.entity(1))->PointForceTo(at.Minus(Vector::From(6, 0, 0)));
    SK.GetEntity(base.entity(2))->PointForceTo(at);
    for(int i : { 1, 2 }) {
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, base.entity(i),
                              Entity::NO_ENTITY, Entity::NO_ENTITY);
    }
    double a = degrees * PI / 180;
    hRequest link = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(link.entity(1))->PointForceTo(at);
    SK.GetEntity(link.entity(2))->PointForceTo(at.Plus(Vector::From(8*cos(a), 8*sin(a), 0)));
    Constraint::ConstrainCoincident(base.entity(2), link.entity(1));
    Pivot p;
    p.length = Constraint::Constrain(Constraint::Type::PT_PT_DISTANCE,
                                     link.entity(1), link.entity(2), Entity::NO_ENTITY);
    Get(p.length)->valA = 8;
    p.angle = Constraint::Constrain(Constraint::Type::ANGLE, Entity::NO_ENTITY,
                                    Entity::NO_ENTITY, base.entity(0), link.entity(0));
    Get(p.angle)->ModifyToSatisfy();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(p.angle);
    Constraint::MenuConstrain(Command::JOINT_ANGLE);
    SS.GW.ClearSelection();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return p;
}

// Two pivots, the second following the first at half its angle.
struct Gears {
    Pivot lead, follow;
};

static Gears MakeGears() {
    StubUndoMenus();
    SK.request.RemoveById(hRequest{ 4 });
    SK.request.RemoveById(hRequest{ 5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Gears g;
    g.lead = MakePivot(Vector::From(0, 0, 0), 60);
    g.follow = MakePivot(Vector::From(20, 0, 0), 30);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(g.lead.angle);
    SS.GW.MakeSelected(g.follow.angle);
    Constraint::MenuConstrain(Command::RATIO);
    SS.GW.ClearSelection();
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return g;
}

namespace {
// The text window lays out its rows only with a canvas, which the headless
// build doesn't make; given one, they can be read, and clicked.
class TextWindowShown {
public:
    TextWindowShown()  { SS.TW.canvas = std::make_shared<CairoPixmapRenderer>(); }
    ~TextWindowShown() {
        SS.TW.canvas = nullptr;
        SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
        SS.TW.edit.meaning = TextWindow::Edit::NOTHING;
        SS.GW.ClearSelection();
        SS.moveAliasAnswer = nullptr;
    }
};
}

static std::string RowText(int r) {
    std::string s;
    for(int c = 0; c < TextGridWindow::MAX_COLS; c++) {
        uint32_t ch = SS.TW.text[r][c];
        s += (ch < 0x80) ? (char)ch : '?';
    }
    return s;
}

static int FindRow(const std::string &what) {
    for(int r = 0; r < SS.TW.rows; r++) {
        if(RowText(r).find(what) != std::string::npos) return r;
    }
    return -1;
}

static bool Click(const std::string &what) {
    int r = FindRow(what);
    if(r < 0) return false;
    int c = (int)RowText(r).find(what);
    auto item = SS.TW.meta[r][c];
    if(item.link == TextGridWindow::NOT_A_LINK || !item.f) return false;
    // As the mouse does, over it.
    SS.TW.hoveredRow = r;
    SS.TW.hoveredCol = c;
    item.f(item.link, item.data);
    SS.TW.Show();
    return true;
}

// Named by its alias wherever it's named: in its description, in what
// follows it, in the list of dimensions; its own page says what it is too.
TEST_CASE(alias_named_everywhere) {
    CHECK_LOAD("workplane.slvs");
    Gears g = MakeGears();
    TextWindowShown shown;
    std::string handle = Get(g.lead.angle)->HandleDescription();
    CHECK_TRUE(Get(g.lead.angle)->DescriptionString() == handle);
    CHECK_TRUE(Get(g.follow.angle)->Label().find(
                   "*" + ssprintf("c%03x", g.lead.angle.v)) != std::string::npos);

    CHECK_TRUE(SS.SetConstraintAlias(g.lead.angle, "JT1"));
    CHECK_EQ_STR(Get(g.lead.angle)->DescriptionString(), "JT1");
    CHECK_EQ_STR(Get(g.lead.angle)->Name(), "JT1");
    CHECK_TRUE(Get(g.lead.angle)->HandleDescription() == handle);
    CHECK_TRUE(Get(g.follow.angle)->Label().find("=0.5*JT1") != std::string::npos);

    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    SS.TW.Show();
    CHECK_TRUE(FindRow("follows JT1") >= 0);
    CHECK_TRUE(FindRow(handle) < 0);
    // Clicking its name goes to its page, which has both names.
    CHECK_TRUE(Click("JT1  "));
    CHECK_TRUE(SS.GW.gs.constraints == 1 && SS.GW.gs.constraint[0] == g.lead.angle);
    CHECK_TRUE(FindRow("JT1  (" + handle + ")") >= 0);
    CHECK_TRUE(FindRow("alias   JT1 [change] [clear]") >= 0);
}

// Set and changed from its page, as typed there; and cleared.
TEST_CASE(alias_set_from_its_page) {
    CHECK_LOAD("workplane.slvs");
    Gears g = MakeGears();
    TextWindowShown shown;
    SS.GW.MakeSelected(g.follow.angle);
    SS.TW.Show();
    CHECK_TRUE(FindRow("alias   (none) [set]") >= 0);
    CHECK_TRUE(Click("[set]"));
    CHECK_TRUE(SS.TW.edit.meaning == TextWindow::Edit::CONSTRAINT_ALIAS);
    // Still open to type in, though the page is shown again; at the row of
    // what was clicked.
    CHECK_TRUE(SS.TW.editControl.shown);
    CHECK_TRUE(SS.TW.editControl.halfRow == SS.TW.top[FindRow("alias   (none)")]);
    // Another selected instead, before it's typed, closes it: what's typed
    // isn't for that one.
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(g.lead.angle);
    SS.TW.Show();
    CHECK_FALSE(SS.TW.editControl.shown);
    SS.GW.ClearSelection();
    SS.GW.MakeSelected(g.follow.angle);
    SS.TW.Show();
    CHECK_TRUE(Click("[set]"));
    CHECK_TRUE(SS.TW.editControl.shown);
    CHECK_TRUE(SS.TW.edit.constraint == g.follow.angle);
    SS.TW.EditControlDone("  Gear2 ");
    CHECK_EQ_STR(Get(g.follow.angle)->alias, "Gear2");
    SS.TW.Show();
    CHECK_TRUE(FindRow("alias   Gear2 [change] [clear]") >= 0);
    CHECK_TRUE(Click("[clear]"));
    CHECK_TRUE(Get(g.follow.angle)->alias.empty());
    CHECK_TRUE(Get(g.follow.angle)->DescriptionString() ==
               Get(g.follow.angle)->HandleDescription());
}

TEST_CASE(alias_must_be_a_name) {
    CHECK_LOAD("workplane.slvs");
    Gears g = MakeGears();
    for(const char *bad : { "1st", "two words", "x+y", "c007", "C1F",
                            "a_name_much_too_long_to_be_one_alias" }) {
        CHECK_FALSE(SS.SetConstraintAlias(g.lead.angle, bad));
        CHECK_TRUE(Get(g.lead.angle)->alias.empty());
    }
    for(const char *good : { "JT1", "_base", "arm.upper-len", "cam", "c" }) {
        CHECK_TRUE(SS.SetConstraintAlias(g.lead.angle, good));
        CHECK_EQ_STR(Get(g.lead.angle)->alias, good);
    }
}

// An alias names one constraint. Given to another, it's moved, if told to,
// or left where it was.
TEST_CASE(alias_is_unique) {
    CHECK_LOAD("workplane.slvs");
    Gears g = MakeGears();
    TextWindowShown shown;
    CHECK_TRUE(SS.SetConstraintAlias(g.lead.angle, "JT1"));
    hConstraint askedFrom = {}, askedTo = {};
    SS.moveAliasAnswer = [&](hConstraint from, hConstraint to) {
        askedFrom = from;
        askedTo = to;
        return false;
    };
    // Taken as the same, whatever the case.
    CHECK_FALSE(SS.SetConstraintAlias(g.follow.angle, "jt1"));
    CHECK_TRUE(askedFrom == g.lead.angle && askedTo == g.follow.angle);
    CHECK_EQ_STR(Get(g.lead.angle)->alias, "JT1");
    CHECK_TRUE(Get(g.follow.angle)->alias.empty());

    SS.moveAliasAnswer = [](hConstraint, hConstraint) { return true; };
    CHECK_TRUE(SS.SetConstraintAlias(g.follow.angle, "JT1"));
    CHECK_EQ_STR(Get(g.follow.angle)->alias, "JT1");
    CHECK_TRUE(Get(g.lead.angle)->alias.empty());
    // The same alias again, on the same one, asks nothing.
    SS.moveAliasAnswer = [](hConstraint, hConstraint) { return false; };
    CHECK_TRUE(SS.SetConstraintAlias(g.follow.angle, "JT1"));
}

TEST_CASE(alias_undone) {
    CHECK_LOAD("workplane.slvs");
    Gears g = MakeGears();
    CHECK_TRUE(SS.SetConstraintAlias(g.lead.angle, "JT1"));
    CHECK_TRUE(SS.SetConstraintAlias(g.lead.angle, "Shoulder"));
    SS.UndoUndo();
    CHECK_EQ_STR(Get(g.lead.angle)->alias, "JT1");
    SS.UndoUndo();
    CHECK_TRUE(Get(g.lead.angle)->alias.empty());
}

// Saved and loaded; and a sketch without any saves as it did.
TEST_CASE(alias_saved) {
    CHECK_LOAD("workplane.slvs");
    Gears g = MakeGears();
    Platform::Path file = helper->GetAssetPath(__FILE__, "aliased.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(file));
    std::string text;
    CHECK_TRUE(ReadFile(file, &text));
    CHECK_TRUE(text.find("Constraint.alias") == std::string::npos);

    CHECK_TRUE(SS.SetConstraintAlias(g.lead.length, "Link_1"));
    CHECK_TRUE(SS.SaveToFile(file));
    CHECK_TRUE(ReadFile(file, &text));
    CHECK_TRUE(text.find("Constraint.alias=Link_1\n") != std::string::npos);
    CHECK_TRUE(SS.LoadFromFile(file));
    SS.AfterNewFile();
    CHECK_EQ_STR(Get(g.lead.length)->alias, "Link_1");
    CHECK_EQ_STR(Get(g.lead.length)->DescriptionString(), "Link_1");
    remove(file.raw.c_str());
}

// The tick before what's written, on its row, clicked.
static bool ClickTickBefore(const std::string &what) {
    int r = FindRow(what);
    if(r < 0) return false;
    for(int c = (int)RowText(r).find(what) - 1; c >= 0; c--) {
        auto item = SS.TW.meta[r][c];
        if(item.link == TextGridWindow::NOT_A_LINK || !item.f) continue;
        item.f(item.link, item.data);
        SS.TW.Show();
        return true;
    }
    return false;
}

// The list of dimensions can show just those with aliases, and the sketch
// too; and it's saved with the group.
TEST_CASE(alias_only_shown) {
    CHECK_LOAD("workplane.slvs");
    Gears g = MakeGears();
    TextWindowShown shown;
    CHECK_TRUE(SS.SetConstraintAlias(g.lead.angle, "JT1"));
    CHECK_TRUE(SS.SetConstraintAlias(g.follow.length, "LEN2"));
    // By its handle, which reads the same in any language.
    std::string unnamed = ssprintf("c%03x-", g.lead.length.v);
    std::vector<hConstraint> all = { g.lead.angle, g.lead.length, g.follow.angle,
                                     g.follow.length };
    SS.TW.GoToScreen(TextWindow::Screen::LIST_OF_GROUPS);
    SS.TW.Show();
    CHECK_TRUE(FindRow(unnamed) >= 0);
    CHECK_TRUE(FindRow("follows JT1") >= 0);
    for(hConstraint hc : all) CHECK_TRUE(Get(hc)->IsVisible());

    CHECK_TRUE(ClickTickBefore(" show only with aliases"));
    Group *grp = SK.GetGroup(SS.GW.activeGroup);
    CHECK_TRUE(grp->hideUnaliased);
    CHECK_TRUE(FindRow("JT1  ") >= 0);
    CHECK_TRUE(FindRow("LEN2") >= 0);
    CHECK_TRUE(FindRow(unnamed) < 0);
    CHECK_TRUE(FindRow("follows JT1") < 0);
    CHECK_TRUE(FindRow("without an alias, hidden)") >= 0);
    for(hConstraint hc : all) {
        CHECK_TRUE(Get(hc)->IsVisible() == (hc == g.lead.angle || hc == g.follow.length));
    }

    Platform::Path file = helper->GetAssetPath(__FILE__, "aliased_only.slvs", "out");
    CHECK_TRUE(SS.SaveToFile(file));
    std::string text;
    CHECK_TRUE(ReadFile(file, &text));
    CHECK_TRUE(text.find("Group.hideUnaliased=1\n") != std::string::npos);
    CHECK_TRUE(SS.LoadFromFile(file));
    SS.AfterNewFile();
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->hideUnaliased);
    remove(file.raw.c_str());

    SS.TW.Show();
    CHECK_TRUE(ClickTickBefore(" show only with aliases"));
    CHECK_FALSE(SK.GetGroup(SS.GW.activeGroup)->hideUnaliased);
    CHECK_TRUE(FindRow(unnamed) >= 0);
    CHECK_TRUE(FindRow("hidden)") < 0);
    for(hConstraint hc : all) CHECK_TRUE(Get(hc)->IsVisible());
}

// How many pixels of two pictures of the same size differ.
static int Differing(const std::shared_ptr<Pixmap> &a, const std::shared_ptr<Pixmap> &b) {
    int n = 0;
    for(size_t i = 0; i < a->data.size() && i < b->data.size(); i++) {
        if(a->data[i] != b->data[i]) n++;
    }
    return n;
}

// In the sketch, a dimension's alias is shown before its value; what's
// exported is the value alone. A constraint with no value has its alias
// shown beside it.
TEST_CASE(alias_in_the_sketch) {
    CHECK_LOAD("workplane.slvs");
    Gears g = MakeGears();
    std::string value = Get(g.lead.length)->Label();
    CHECK_TRUE(SS.SetConstraintAlias(g.lead.length, "LEN"));
    CHECK_EQ_STR(Get(g.lead.length)->ShownLabel(), "LEN " + value);
    CHECK_EQ_STR(Get(g.lead.length)->Label(), value);

    // A line, held horizontal; drawn without its alias, and with.
    hRequest line = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
    SK.GetEntity(line.entity(1))->PointForceTo(Vector::From(0, 15, 0));
    SK.GetEntity(line.entity(2))->PointForceTo(Vector::From(12, 15.5, 0));
    hConstraint level = Constraint::Constrain(Constraint::Type::HORIZONTAL, Entity::NO_ENTITY,
                                              Entity::NO_ENTITY, line.entity(0));
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SS.GW.offset = Vector::From(-6, -15, 0);
    SS.GW.scale  = 20;
    std::shared_ptr<Pixmap> without = Test::RenderGraphics(300, 200);
    CHECK_TRUE(SS.SetConstraintAlias(level, "LEVEL"));
    std::shared_ptr<Pixmap> with = Test::RenderGraphics(300, 200);
    CHECK_TRUE(Differing(without, with) > 50);
}
