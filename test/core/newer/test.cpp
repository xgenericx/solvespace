#include "solvespace.h"

#include "harness.h"

// angle.slvs is a right triangle, as in core/prune: two groups, the second a
// sketch with three lines and their constraints.

// The fixture's lines, with others put in after the lines that start as given:
// so a file as a newer version might write it.
static std::string WithLinesAdded(Test::Helper *helper, const char *file,
                                  const std::vector<std::pair<std::string, std::string>> &after) {
    std::string text;
    helper->CheckBool(__FILE__, __LINE__, "fixture read",
                      ReadFile(helper->GetAssetPath(file, "angle.slvs"), &text), true);
    std::string out;
    std::vector<bool> added(after.size(), false);
    size_t at = 0;
    while(at < text.size()) {
        size_t end = text.find('\n', at);
        if(end == std::string::npos) end = text.size();
        std::string line = text.substr(at, end - at);
        out += line + "\n";
        for(size_t i = 0; i < after.size(); i++) {
            if(!added[i] && line.compare(0, after[i].first.size(), after[i].first) == 0) {
                out += after[i].second + "\n";
                added[i] = true;
            }
        }
        at = end + 1;
    }
    for(bool a : added) helper->CheckBool(__FILE__, __LINE__, "line added", a, true);
    return out;
}

static bool Written(const Platform::Path &path, const std::string &text) {
    FILE *f = OpenFile(path, "wb");
    if(!f) return false;
    fwrite(text.data(), 1, text.size(), f);
    fclose(f);
    return true;
}

// What a newer version writes that this one doesn't know: values of things it
// has, and of things it doesn't, and markers for them. Skipped and counted, and
// all the rest loaded as it would be without them; not taken for a corrupt file.
TEST_CASE(newer_lines_skipped) {
    CHECK_LOAD("angle.slvs");
    CHECK_FALSE(SS.fileLoadError);
    CHECK_TRUE(SS.fileLoadUnknown == 0);
    const int groups = SK.group.n, requests = SK.request.n, constraints = SK.constraint.n;

    std::string text = WithLinesAdded(helper, __FILE__, {
        { "Group.name=sketch-in-plane", "Group.somethingNewer=7" },
        { "Constraint.h.v=", "Constraint.poseSomethingNewer=3 4 5" },
        { "AddConstraint", "SomethingNewer.of=00000002\nSomethingNewer.value=1.5\n"
                           "AddSomethingNewer" },
    });
    Platform::Path path = helper->GetAssetPath(__FILE__, "angle.slvs", "out");
    CHECK_TRUE(Written(path, text));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    CHECK_FALSE(SS.fileLoadError);
    CHECK_TRUE(SS.fileLoadUnknown == 5);
    CHECK_TRUE(SK.group.n == groups);
    CHECK_TRUE(SK.request.n == requests);
    CHECK_TRUE(SK.constraint.n == constraints);
    CHECK_TRUE(SK.GetGroup(SS.GW.activeGroup)->IsSolvedOkay());

    // And a motion set's line it doesn't know, told from one it can't read.
    bool unknown = false;
    CHECK_FALSE(SS.LoadMotionSetLine("MotionSet.somethingNewer=1", &unknown));
    CHECK_TRUE(unknown);
    CHECK_FALSE(SS.LoadMotionSetLine("MotionSet.pose=not a pose", &unknown));
    CHECK_FALSE(unknown);
}

// But what isn't anything a version would write is still taken for a corrupt
// file.
TEST_CASE(corrupt_line_still_an_error) {
    std::string text = WithLinesAdded(helper, __FILE__, {
        { "AddConstraint", "this is not anything a file has" },
    });
    Platform::Path path = helper->GetAssetPath(__FILE__, "angle.slvs", "out");
    CHECK_TRUE(Written(path, text));
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    CHECK_TRUE(SS.fileLoadError);
}

// A sketch linked into another, written by a newer version: its entities read,
// and the rest passed by, where it would have stopped at the first such line.
TEST_CASE(newer_lines_in_linked_sketch) {
    std::string text = WithLinesAdded(helper, __FILE__, {
        { "Group.name=sketch-in-plane", "Group.somethingNewer=7" },
        { "AddConstraint", "SomethingNewer.value=1.5\nAddSomethingNewer" },
    });
    Platform::Path path = helper->GetAssetPath(__FILE__, "angle.slvs", "out");
    CHECK_TRUE(Written(path, text));
    EntityList entities = {};
    SMesh mesh = {};
    SShell shell = {};
    CHECK_TRUE(SS.LoadEntitiesFromSlvs(path, &entities, &mesh, &shell));
    CHECK_TRUE(entities.n > 0);
    entities.Clear();
    mesh.Clear();
    shell.Clear();
}

// Every name in the table of what's saved is found, by the whole of it, and
// what's given put where it says; nothing else is.
TEST_CASE(every_saved_name_found) {
    Platform::Path path = helper->GetAssetPath(__FILE__, "angle.slvs");
    int names = 0;
    for(int i = 0; SS.SAVED[i].type != 0; i++) {
        const SolveSpaceUI::SaveTable &t = SS.SAVED[i];
        // A map reads the lines after it, from a file being loaded.
        if(t.fmt == 'M') continue;
        std::string key = t.desc, val;
        switch(t.fmt) {
            case 'd': val = "7";        break;
            case 'f': val = "2.5";      break;
            case 'x': val = "1f";       break;
            case 'b': val = "1";        break;
            case 'c': val = "ff0000ff"; break;
            case 'S': val = "named";    break;
            default:  val = "";         break;
        }
        CHECK_TRUE(SS.LoadUsingTable(path, &key[0], &val[0]));
        switch(t.fmt) {
            case 'd': CHECK_TRUE(*(int *)t.ptr == 7);                   break;
            case 'f': CHECK_TRUE(*(double *)t.ptr == 2.5);              break;
            case 'x': CHECK_TRUE(*(uint32_t *)t.ptr == 0x1f);           break;
            case 'b': CHECK_TRUE(*(bool *)t.ptr);                       break;
            case 'S': CHECK_TRUE(*(std::string *)t.ptr == "named");     break;
            default:                                                    break;
        }
        names++;
    }
    CHECK_TRUE(names > 300);
    for(std::string key : { "Group.nonesuch", "Group.h", "Group.h.v.w", "group.h.v", "" }) {
        std::string val = "1";
        CHECK_FALSE(SS.LoadUsingTable(path, &key[0], &val[0]));
    }
    SS.sv = {};
}
