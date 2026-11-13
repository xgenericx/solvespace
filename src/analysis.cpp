//-----------------------------------------------------------------------------
// For analysis: everything about a group's motion sets at once, in a folder,
// with a page that shows it all. Of each set, the sketch at each pose, as it's
// viewed, with the values of the dimensions that have aliases, which are
// tabled too; the paths previewed, as an image and as a drawing; the
// trajectory and its plots; and what's wrong along its moves.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

std::shared_ptr<Pixmap> SolveSpaceUI::RenderView() {
    Camera camera = GW.GetCamera();
    camera.pixelRatio = 1;
    camera.gridFit    = true;

    CairoPixmapRenderer canvas;
    canvas.antialias = true;
    canvas.SetLighting(GW.GetLighting());
    canvas.SetCamera(camera);
    canvas.Init();
    canvas.StartFrame();
    bool offscreen = GW.drawingOffscreen;
    GW.drawingOffscreen = true;
    GW.Draw(&canvas);
    GW.drawingOffscreen = offscreen;
    canvas.FlushFrame();
    canvas.FinishFrame();
    std::shared_ptr<Pixmap> frame = canvas.ReadFrame();
    canvas.Clear();
    return frame;
}

void SolveSpaceUI::ShowProgress(const std::string &what, double done) {
    progress.shown = true;
    progress.what  = what;
    progress.done  = std::max(0.0, std::min(1.0, done));
    if(GW.window) GW.window->Redraw();
}

void SolveSpaceUI::HideProgress() {
    progress.shown = false;
    progress.what.clear();
    if(GW.window) GW.window->Invalidate();
}

std::vector<std::string> SolveSpaceUI::PoseWalkWarnings(hGroup hg) {
    std::vector<std::string> said;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || !g->PoseModeActive()) return said;
    const auto &walk = poseWalk;
    int n = g->PoseCount();
    bool walked = walk.group == hg && (int)walk.segmentDof.size() == n - 1 &&
                  (int)walk.segmentSolved.size() == n - 1;
    if(!walked) {
        said.push_back("the moves weren't walked");
        return said;
    }
    for(int k = 0; k + 1 < n; k++) {
        int to = k + 1;
        std::string move = g->PoseMoveName(k) + ": ";
        if(!walk.segmentSolved[k]) {
            said.push_back(move + "can't be solved");
        } else if(walk.segmentDof[k] > 0) {
            said.push_back(move + ssprintf("not fully driven, %d degree%s of freedom left",
                                           walk.segmentDof[k],
                                           walk.segmentDof[k] == 1 ? "" : "s"));
        }
        if(to < (int)walk.mismatch.size() && walk.mismatch[to]) {
            said.push_back(move + "arrives at " + g->PoseTitle(to) +
                           " differently from how the next move leaves it");
        }
        if(k < (int)walk.pastLimits.size() && !walk.pastLimits[k].empty()) {
            std::string names;
            for(hConstraint hc : walk.pastLimits[k]) {
                names += (names.empty() ? "" : ", ") + Constraint::NameOf(hc);
            }
            said.push_back(move + "past the limits of " + names);
        }
        if(PoseNearSingularIn(k)) {
            said.push_back(move + ssprintf("near singular, %.2g of usual",
                                           walk.leastCondition[k]));
        }
    }
    // And where the moves arrive otherwise than the poses are defined, as the
    // motion window says it, a line each.
    std::string why;
    if(!PoseMovesArriveAsDefined(hg, &why)) {
        size_t from = 0;
        while(from < why.size()) {
            size_t end = why.find('\n', from);
            if(end == std::string::npos) end = why.size();
            std::string line = why.substr(from, end - from);
            line.erase(0, line.find_first_not_of(" \t"));
            if(!line.empty()) said.push_back(line);
            from = end + 1;
        }
    }
    return said;
}

namespace {

// Compared as people would, with the numbers in them as numbers: JT2 before
// JT10.
bool NaturallyBefore(const std::string &a, const std::string &b) {
    size_t i = 0, j = 0;
    while(i < a.size() && j < b.size()) {
        if(isdigit((unsigned char)a[i]) && isdigit((unsigned char)b[j])) {
            size_t ei = i, ej = j;
            while(ei < a.size() && isdigit((unsigned char)a[ei])) ei++;
            while(ej < b.size() && isdigit((unsigned char)b[ej])) ej++;
            std::string na = a.substr(i, ei - i), nb = b.substr(j, ej - j);
            na.erase(0, std::min(na.find_first_not_of('0'), na.size() - 1));
            nb.erase(0, std::min(nb.find_first_not_of('0'), nb.size() - 1));
            if(na.size() != nb.size()) return na.size() < nb.size();
            if(na != nb) return na < nb;
            i = ei;
            j = ej;
        } else {
            if(a[i] != b[j]) return a[i] < b[j];
            i++;
            j++;
        }
    }
    return a.size() - i < b.size() - j;
}

// The group's dimensions with aliases, by their aliases.
std::vector<hConstraint> AliasedDimensions(hGroup hg) {
    std::vector<hConstraint> dims;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || c.alias.empty() || !c.HasLabel()) continue;
        if(c.type == Constraint::Type::COMMENT || c.IsOverlapRule()) continue;
        dims.push_back(c.h);
    }
    std::sort(dims.begin(), dims.end(), [](hConstraint a, hConstraint b) {
        return NaturallyBefore(SK.GetConstraint(a)->alias, SK.GetConstraint(b)->alias);
    });
    return dims;
}

// A dimension's value as it's shown, without its unit; and that unit.
std::string ValueText(const Constraint &c, std::string *unit) {
    switch(c.type) {
        case Constraint::Type::ANGLE:
            *unit = "deg";
            return SS.DegreeToString(c.valA);
        case Constraint::Type::LENGTH_RATIO:
        case Constraint::Type::ARC_ARC_LEN_RATIO:
        case Constraint::Type::ARC_LINE_LEN_RATIO:
            *unit = "";
            return ssprintf("%.6g", c.valA);
        default: {
            *unit = SS.UnitName();
            bool sign = (c.JointLeader() && c.ValueCanBeNegative()) || c.ShowsSign();
            return SS.MmToString(sign ? c.valA : fabs(c.valA), /*editable=*/true);
        }
    }
}

// A name as a file or folder can have it.
std::string FileNameOf(const std::string &name) {
    std::string safe;
    for(char ch : name) safe += strchr("\\/:*?\"<>|", ch) ? '_' : ch;
    while(!safe.empty() && (safe.back() == ' ' || safe.back() == '.')) safe.pop_back();
    return safe.empty() ? std::string("set") : safe;
}

// And as a link in a page.
std::string LinkOf(const std::string &path) {
    std::string link;
    for(unsigned char ch : path) {
        if(isalnum(ch) || strchr("-_./", ch)) {
            link += (char)ch;
        } else {
            link += ssprintf("%%%02X", ch);
        }
    }
    return link;
}

std::string HtmlOf(const std::string &text) {
    std::string html;
    for(char ch : text) {
        switch(ch) {
            case '&': html += "&amp;"; break;
            case '<': html += "&lt;"; break;
            case '>': html += "&gt;"; break;
            case '"': html += "&quot;"; break;
            default:  html += ch; break;
        }
    }
    return html;
}

std::string CsvOf(const std::string &text) {
    if(text.find_first_of(",\"\n") == std::string::npos) return text;
    std::string quoted = "\"";
    for(char ch : text) quoted += (ch == '"') ? std::string("\"\"") : std::string(1, ch);
    return quoted + "\"";
}

// What one set came to, for the page.
struct SetExported {
    std::string                           name, folder;
    std::vector<std::string>              poses, images;
    std::vector<std::string>              dims;
    std::vector<std::vector<std::string>> values;
    bool                                  trajectory;
    std::vector<std::string>              warnings;
    // Of each obstacle, its nearest body, how near, when, its clearance and
    // goal, as the page tables them.
    std::vector<std::vector<std::string>> clearances;
};

}

bool SolveSpaceUI::ExportAnalysis(hGroup hg, const Platform::Path &page) {
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g || hg != GW.activeGroup || !g->PoseModeActive()) {
        Error(_("Turn on pose mode, with at least two poses, to export the analysis."));
        return false;
    }
    Platform::Path folder = page.Parent();
    int sets = g->MotionSetCount(), own = g->motionSets.empty() ? 0 : g->activeMotionSet;
    double ownS = g->poseS;
    // Nothing chosen or under the mouse in the images; and the paths previewed,
    // of the points followed, if they weren't already.
    GW.ClearSelection();
    GW.hover.Clear();
    bool previewed = (posePreview.group == hg);
    if(!previewed) {
        for(hEntity he : FollowedPoints(hg)) GW.MakeSelected(he);
        TogglePosePreview(hg);
        GW.ClearSelection();
    }
    std::vector<std::string> captionWas = GW.caption;

    std::vector<SetExported> done;
    // How far it's got: each set an equal share, and of that, each step, of
    // walking its moves, an image at each pose, then the paths, the drawing
    // of them, and the trajectory.
    auto step = [&](int i, int k, int of, const std::string &what) {
        std::string name = SK.GetGroup(hg)->MotionSetName(i);
        ShowProgress(ssprintf("Exporting the analysis: set %d of %d, %s: %s", i + 1, sets,
                              name.c_str(), what.c_str()),
                     (i + (double)k / std::max(1, of)) / sets);
    };
    for(int i = 0; i < sets; i++) {
        step(i, 0, 1, "walking its moves");
        if(sets > 1) SwitchMotionSet(hg, i, /*rememberForUndo=*/false);
        UpdatePoseWalk();
        g = SK.GetGroup(hg);
        double setS = g->poseS;
        SetExported set = {};
        set.name   = g->MotionSetName(i);
        set.folder = ssprintf("%d %s", i + 1, FileNameOf(set.name).c_str());
        Platform::Path dir = folder.Join(set.folder);
        if(!Platform::MakeDirectory(dir)) {
            Error(_("Couldn't make the folder '%s'."), dir.raw.c_str());
            break;
        }
        if(!g->PoseModeActive()) {
            set.warnings.push_back("fewer than two poses: nothing to walk");
            done.push_back(set);
            continue;
        }
        set.warnings = PoseWalkWarnings(hg);
        std::vector<hConstraint> dims = AliasedDimensions(hg);
        std::vector<std::string> units(dims.size());
        for(hConstraint hc : dims) set.dims.push_back(SK.GetConstraint(hc)->alias);
        set.values.assign(dims.size(), {});

        // At each pose, without the paths, which are an image of their own.
        auto preview = posePreview;
        bool enveloped = poseEnvelope.shown;
        posePreview.paths.clear();
        posePreview.frames.clear();
        posePreview.blendPaths.clear();
        poseEnvelope.shown = false;
        int n = g->PoseCount(), steps = 1 + n + 3;
        for(int j = 0; j < n; j++) {
            step(i, 1 + j, steps, ssprintf("pose %c", Group::PoseName(j)));
            MovePoseTo(hg, j);
            g = SK.GetGroup(hg);
            set.poses.push_back(g->PoseTitle(j));
            GW.caption = { set.name + "  -  pose " + g->PoseTitle(j) };
            for(size_t d = 0; d < dims.size(); d++) {
                Constraint *c = SK.GetConstraint(dims[d]);
                std::string value = ValueText(*c, &units[d]);
                set.values[d].push_back(value);
                std::string shown = units[d] == "deg" ? value + "°" :
                                    units[d].empty() ? value : value + " " + units[d];
                GW.caption.push_back(c->alias + "  " + shown);
            }
            std::string image = ssprintf("pose %c.png", Group::PoseName(j));
            RenderView()->WritePng(dir.Join(image), /*flip=*/true);
            set.images.push_back(image);
        }
        posePreview = preview;
        poseEnvelope.shown = enveloped;

        // The dimensions, a row each, by pose.
        std::string csv = "dimension,unit";
        for(const std::string &pose : set.poses) csv += "," + CsvOf(pose);
        csv += "\n";
        for(size_t d = 0; d < dims.size(); d++) {
            csv += CsvOf(set.dims[d]) + "," + CsvOf(units[d]);
            for(const std::string &v : set.values[d]) csv += "," + v;
            csv += "\n";
        }
        Platform::WriteFile(dir.Join("dimensions.csv"), csv);

        // How near each body comes to each obstacle along the moves, and when;
        // and those that come closer than its clearance, or its goal, warned of.
        const std::vector<ObstacleClearance> &clear = ObstacleClearances();
        if(!clear.empty()) {
            std::string unit = UnitName();
            std::string cc = "obstacle,body,least,at least,time (s),move,clearance,goal,unit\n";
            auto number = [&](double mm) {
                return std::isfinite(mm) ? MmToString(mm, /*editable=*/true) : std::string();
            };
            for(const ObstacleClearance &oc : clear) {
                std::string name = ObstacleName(oc.obstacle);
                if(!oc.counts) {
                    cc += CsvOf(name) + ",,,,,,"  + number(oc.clearance) + "," +
                          number(oc.goal) + "," + unit + "\n";
                    continue;
                }
                for(size_t j = 0; j < oc.bodies.size(); j++) {
                    const BodyClearance &b = oc.bodies[j];
                    double s = (b.leastAt >= 0) ? (double)b.leastAt / g->PoseSteps() : NAN;
                    std::string time = std::isfinite(s) ? ssprintf("%.4g", PoseTimeAtS(hg, s))
                                                        : std::string(),
                                move = std::isfinite(s) ? g->PoseMoveName(g->PoseSegment(s))
                                                        : std::string(),
                                body = ClearanceBodyName(b);
                    cc += CsvOf(name) + "," + CsvOf(body) + "," + number(b.least) + "," +
                          (b.leastBound ? "yes" : "no") + "," + time + "," + CsvOf(move) + "," +
                          number(oc.clearance) + "," + number(oc.goal) + "," + unit + "\n";
                    if(j == 0) {
                        set.clearances.push_back({ name, body,
                                                   ClearanceText(b.least, b.leastBound, oc.area),
                                                   time.empty() ? "" : time + " s, " + move,
                                                   number(oc.clearance),
                                                   oc.goal > 0 ? number(oc.goal) : "none" });
                    }
                    if(!std::isfinite(b.least) || b.leastBound) continue;
                    const double tol = 1e2 * LENGTH_EPS;
                    std::string where = time.empty() ? "" : " at " + time + " s, in " + move;
                    if(b.least < oc.clearance - tol) {
                        set.warnings.push_back(ssprintf("%s: %s comes within %s, closer than "
                            "its clearance of %s%s", name.c_str(), body.c_str(),
                            ClearanceText(b.least, false, oc.area).c_str(),
                            number(oc.clearance).c_str(), where.c_str()));
                    } else if(oc.goal > oc.clearance && b.least < oc.goal - tol) {
                        set.warnings.push_back(ssprintf("%s: %s comes within %s, closer than "
                            "its goal of %s%s", name.c_str(), body.c_str(),
                            ClearanceText(b.least, false, oc.area).c_str(),
                            number(oc.goal).c_str(), where.c_str()));
                    }
                }
            }
            Platform::WriteFile(dir.Join("clearances.csv"), cc);
        }

        // The paths, from the first pose, as an image and as a drawing.
        step(i, 1 + n, steps, "the paths");
        MovePoseTo(hg, 0);
        GW.caption = { set.name + "  -  the paths previewed, " + g->PoseTitle(0) + " to " +
                       g->PoseTitle(n - 1) };
        RenderView()->WritePng(dir.Join("paths.png"), /*flip=*/true);
        GW.caption.clear();
        step(i, 2 + n, steps, "the paths, as a drawing");
        ExportViewOrWireframeTo(dir.Join("paths.svg"), /*exportWireframe=*/false,
                                /*withPreview=*/true);
        exportMode = false;
        justExportedInfo.draw = false;
        GenerateAll(Generate::ALL);

        // The trajectory and its plots, if the moves make one; which they
        // don't, without arriving as the poses define, as the warnings say.
        step(i, 3 + n, steps, "the trajectory");
        std::string why;
        set.trajectory = PoseMovesArriveAsDefined(hg, &why) &&
                         ExportPoseTrajectory(hg, dir.Join("trajectory.csv"),
                                              dir.Join("trajectory.svg"));
        if(!set.trajectory) set.warnings.push_back("no trajectory: the moves don't make one");
        std::string warnings;
        for(const std::string &w : set.warnings) warnings += w + "\n";
        if(warnings.empty()) warnings = "nothing wrong along the moves\n";
        Platform::WriteFile(dir.Join("warnings.txt"), warnings);

        // And the set left where it was, as it leaves the group.
        MovePoseTo(hg, setS);
        done.push_back(set);
    }

    // Back as it was.
    ShowProgress("Exporting the analysis: putting the group back as it was", 1);
    if(sets > 1) SwitchMotionSet(hg, own, /*rememberForUndo=*/false);
    MovePoseTo(hg, ownS);
    GW.caption = captionWas;
    if(!previewed) ClearPosePreview();
    UpdatePoseWalk();
    HideProgress();

    // And the page that shows it all.
    std::string title = HtmlOf((saveFile.IsEmpty() ? std::string("sketch") : saveFile.FileStem()) +
                               " - " + SK.GetGroup(hg)->DescriptionString());
    std::string html =
        "<!DOCTYPE html>\n<html><head><meta charset=\"utf-8\">\n<title>" + title +
        "</title>\n<style>\n"
        "body { font-family: sans-serif; margin: 2em; }\n"
        "figure { display: inline-block; margin: 0 1em 1em 0; }\n"
        "figure img { max-width: 480px; border: 1px solid #ccc; }\n"
        "table { border-collapse: collapse; margin: 1em 0; }\n"
        "td, th { border: 1px solid #ccc; padding: .2em .6em; text-align: right; }\n"
        "th:first-child, td:first-child { text-align: left; }\n"
        ".warn { color: #b00; }\n"
        "</style></head><body>\n<h1>" + title + "</h1>\n<ul>\n";
    for(const SetExported &set : done) {
        html += "<li><a href=\"#" + LinkOf(set.folder) + "\">" + HtmlOf(set.name) + "</a></li>\n";
    }
    html += "</ul>\n";
    for(const SetExported &set : done) {
        std::string dir = LinkOf(set.folder) + "/";
        html += "<h2 id=\"" + LinkOf(set.folder) + "\">" + HtmlOf(set.name) + "</h2>\n";
        for(size_t j = 0; j < set.images.size(); j++) {
            html += "<figure><img src=\"" + dir + LinkOf(set.images[j]) + "\" alt=\"" +
                    HtmlOf(set.poses[j]) + "\"><figcaption>" + HtmlOf(set.poses[j]) +
                    "</figcaption></figure>\n";
        }
        if(!set.dims.empty()) {
            html += "<table><tr><th>dimension</th>";
            for(const std::string &pose : set.poses) html += "<th>" + HtmlOf(pose) + "</th>";
            html += "</tr>\n";
            for(size_t d = 0; d < set.dims.size(); d++) {
                html += "<tr><td>" + HtmlOf(set.dims[d]) + "</td>";
                for(const std::string &v : set.values[d]) html += "<td>" + HtmlOf(v) + "</td>";
                html += "</tr>\n";
            }
            html += "</table>\n";
        }
        if(!set.images.empty()) {
            html += "<figure><a href=\"" + dir + "paths.svg\"><img src=\"" + dir +
                    "paths.png\" alt=\"the paths\"></a><figcaption>the paths previewed "
                    "(<a href=\"" + dir + "paths.svg\">as a drawing</a>)</figcaption></figure>\n";
        }
        if(!set.clearances.empty()) {
            html += "<table><tr><th>obstacle</th><th>nearest</th><th>least</th><th>when</th>"
                    "<th>clearance</th><th>goal</th></tr>\n";
            for(const std::vector<std::string> &row : set.clearances) {
                html += "<tr>";
                for(const std::string &cell : row) html += "<td>" + HtmlOf(cell) + "</td>";
                html += "</tr>\n";
            }
            html += "</table>\n";
        }
        html += "<p><a href=\"" + dir + "dimensions.csv\">dimensions</a>";
        if(!set.clearances.empty()) {
            html += " &middot; <a href=\"" + dir + "clearances.csv\">clearances</a>";
        }
        if(set.trajectory) {
            html += " &middot; <a href=\"" + dir + "trajectory.csv\">trajectory</a> &middot; "
                    "<a href=\"" + dir + "trajectory.svg\">its plots</a>";
        }
        html += " &middot; <a href=\"" + dir + "warnings.txt\">warnings</a></p>\n";
        if(set.warnings.empty()) {
            html += "<p>Nothing wrong along the moves.</p>\n";
        } else {
            html += "<ul class=\"warn\">\n";
            for(const std::string &w : set.warnings) html += "<li>" + HtmlOf(w) + "</li>\n";
            html += "</ul>\n";
        }
    }
    html += "</body></html>\n";
    if(!Platform::WriteFile(page, html)) {
        Error(_("Couldn't write the page '%s'."), page.raw.c_str());
        return false;
    }
    return true;
}

}
