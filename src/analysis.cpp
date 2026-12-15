//-----------------------------------------------------------------------------
// For analysis: everything about a group's motion sets at once, in a folder,
// with a page that shows it all. Of each set, the sketch at each pose, as it's
// viewed, with the values of the dimensions that have aliases, which are
// tabled too; the paths previewed, as an image and as a drawing; the
// trajectory and its plots; a video of its moves; and what's wrong along them.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "video.h"

namespace SolveSpace {

namespace {
// Each frame, as rendered, bottom up, put the right way up as the encoder
// takes it: blue, green, red and one unused, cropped to the video's size, or
// filled out in black.
class Mp4VideoWriter : public VideoWriter {
public:
    Mp4::Writer         *writer = NULL;
    unsigned             width = 0, height = 0;
    std::vector<uint8_t> pixels;

    bool Add(const Pixmap &frame) override {
        if(!writer) return false;
        std::fill(pixels.begin(), pixels.end(), 0);
        size_t w = std::min((size_t)width, frame.width), h = std::min((size_t)height, frame.height);
        size_t px = (frame.format == Pixmap::Format::RGBA ||
                     frame.format == Pixmap::Format::BGRA) ? 4 : 3;
        bool bgr = (frame.format == Pixmap::Format::BGRA || frame.format == Pixmap::Format::BGR);
        for(size_t y = 0; y < h; y++) {
            const uint8_t *from = &frame.data[frame.stride * (frame.height - 1 - y)];
            uint8_t *row = &pixels[y * width * 4];
            for(size_t x = 0; x < w; x++) {
                const uint8_t *p = from + x * px;
                row[4 * x + 0] = bgr ? p[0] : p[2];
                row[4 * x + 1] = p[1];
                row[4 * x + 2] = bgr ? p[2] : p[0];
                row[4 * x + 3] = 255;
            }
        }
        return Mp4::Add(writer, pixels.data());
    }
    bool Finish() override {
        bool ok = Mp4::Finish(writer);
        writer = NULL;
        return ok;
    }
    ~Mp4VideoWriter() override { Mp4::Close(writer); }
};
}

std::unique_ptr<VideoWriter> VideoWriter::Open(const Platform::Path &path, size_t width,
                                               size_t height, int fps, std::string *why) {
    std::unique_ptr<Mp4VideoWriter> v(new Mp4VideoWriter());
    // Of an even size, as H.264 needs.
    v->width  = (unsigned)width & ~1u;
    v->height = (unsigned)height & ~1u;
#if defined(WIN32)
    std::wstring wide = Platform::Widen(path.raw);
#else
    std::wstring wide;
#endif
    v->writer = Mp4::Open(wide, v->width, v->height, fps, why);
    if(!v->writer) return nullptr;
    v->pixels.assign((size_t)v->width * v->height * 4, 0);
    return std::move(v);
}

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

// The group's moves played through in time, from the first pose to the last,
// as they play, each frame rendered as the view is: captioned with the motion
// set, the drive set, the time, and the move it's in. Written as a video, at
// analysisVideoFps; or kept as frames, if a test asks. Told how far it's got,
// from 0 to 1; and nothing, if it's made, or why not.
std::string SolveSpaceUI::ExportMovesVideo(hGroup hg, const Platform::Path &path,
                                           const std::string &setName,
                                           const std::string &driven,
                                           const std::function<void(double)> &progressed) {
    if(!PoseTimingReady(hg)) return "the moves aren't timed";
    double total = PoseTimelineLength(hg);
    int fps = std::max(1, analysisVideoFps);
    if(!(total > 0)) return "the moves take no time";
    int frames = (int)ceil(total * fps - 1e-9) + 1;
    Camera camera = GW.GetCamera();
    std::unique_ptr<VideoWriter> video;
    if(!analysisVideoFrames) {
        std::string why;
        video = VideoWriter::Open(path, (size_t)camera.width, (size_t)camera.height, fps, &why);
        if(!video) return why;
    }
    std::vector<std::string> captionWas = GW.caption;
    // Solved as playing solves, the same but sooner.
    const bool byAD = sys.jacobianByAD, byRigid = sys.placeByRigid;
    sys.jacobianByAD = true;
    sys.placeByRigid = poseWalk.byRigid;
    std::string why;
    for(int f = 0; f < frames; f++) {
        double t = std::min(total, (double)f / fps);
        if(!MovePoseToTime(hg, t)) {
            why = ssprintf("at %.3f s, where the sketch can't be solved", t);
            break;
        }
        Group *g = SK.GetGroup(hg);
        double s = g->poseS;
        int n = g->PoseCount();
        std::string move = (s >= n - 1 - 1e-9) ? "at " + g->PoseTitle(n - 1)
                                                : g->PoseMoveName(g->PoseSegment(s));
        GW.caption = { setName + "  -  " + ssprintf("%.2f s", t) + ", " + move };
        if(!driven.empty()) GW.caption.push_back("driven by " + driven);
        std::shared_ptr<Pixmap> frame = RenderView();
        // The first also as a picture beside it, to show till it's played.
        if(f == 0 && !analysisVideoFrames) frame->WritePng(path.WithExtension("png"), true);
        if(analysisVideoFrames) {
            analysisVideoFrames->push_back(frame);
        } else if(!video->Add(*frame)) {
            why = ssprintf("the video couldn't be written, at %.3f s", t);
            break;
        }
        if(progressed && (f % 10 == 0 || f == frames - 1)) progressed((double)(f + 1) / frames);
    }
    sys.jacobianByAD = byAD;
    sys.placeByRigid = byRigid;
    StopPoseBlend(hg);
    GW.caption = captionWas;
    if(video && !video->Finish() && why.empty()) why = "the video couldn't be finished";
    video.reset();
    if(!why.empty() && !analysisVideoFrames) Platform::RemoveFile(path);
    return why;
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
        // And over a speed or acceleration limit, in it or in the blend at
        // either end of it, as the motion window has it in red.
        const auto &tm = poseTiming;
        if(tm.group == hg && k < (int)tm.moves.size()) {
            std::string speeds, accels;
            for(const PoseRateOver &o : PoseMoveRatesOver(hg, tm.moves[k], tm.dims, tm.points)) {
                std::string name;
                if(o.dim.v) {
                    name = Constraint::NameOf(o.dim);
                } else {
                    size_t i = std::find(tm.points.begin(), tm.points.end(), o.point) -
                               tm.points.begin();
                    std::vector<hConstraint> placedBy;
                    if(i < tm.pointDims.size()) placedBy = tm.pointDims[i];
                    name = PosePointName(o.point, placedBy);
                }
                std::string &list = o.accel ? accels : speeds;
                list += (list.empty() ? "" : ", ") + name;
            }
            if(!speeds.empty()) said.push_back(move + "over the speed limits of " + speeds);
            if(!accels.empty()) said.push_back(move + "over the acceleration limits of " + accels);
        }
        // Nor counted in those, a blend at the pose it goes to that isn't
        // solved.
        int unsolved = (tm.group == hg) ? PoseBlendUnsolved(to) : 0;
        if(unsolved) {
            said.push_back(move + "blending at " + g->PoseTitle(to) +
                           (unsolved == 1 ? ": can't be solved through"
                                          : ": not solved through yet") +
                           ", so how fast anything goes in it isn't counted");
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

// A name as a file or folder can have it: nor a tab, nor any other control
// character, in it.
std::string FileNameOf(const std::string &name) {
    std::string safe;
    for(char ch : name) {
        safe += ((unsigned char)ch < 32 || strchr("\\/:*?\"<>|", ch)) ? '_' : ch;
    }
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

// Which drive set drives the group's moves, by name: the one, if it drives
// them all; or move by move, as "A to B" and the set's name, if not. Nothing,
// with no drive sets; and none drives a move whose dimensions are all free,
// nor one driven by some of more than one set.
std::string DrivenBy(const Group *g) {
    if(g->driveSets.empty()) return "";
    auto nameOf = [&](int k) {
        return k > 0 ? g->DriveSetName(k - 1) : k == 0 ? std::string("the free set")
                                                       : std::string("no one drive set");
    };
    int n = g->PoseCount();
    std::vector<int> sets;
    for(int to = 1; to < n; to++) sets.push_back(g->MoveDriveSet(to));
    if(sets.empty()) return "";
    bool same = true;
    for(int k : sets) same = same && k == sets[0];
    if(same) return nameOf(sets[0]);
    std::string each;
    for(int to = 1; to < n; to++) {
        each += ssprintf("%s%s to %s: %s", to > 1 ? "; " : "", g->PoseTitle(to - 1).c_str(),
                         g->PoseTitle(to).c_str(), nameOf(sets[to - 1]).c_str());
    }
    return each;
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
    // Which drive set drives the moves: its name, if one drives them all, or
    // of each move, by its poses, if not; or nothing, with no drive sets.
    std::string                           driven;
    bool                                  video;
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
    // Of the motion sets, those not left out of it.
    std::vector<int> chosen;
    for(int i = 0; i < sets; i++) {
        if(i >= (int)g->motionSets.size() || !g->motionSets[i].leftOut) chosen.push_back(i);
    }
    if(chosen.empty()) {
        Error(_("Every motion set is marked as a test, and tests are left out of the "
                "analysis; untick test for at least one to export."));
        return false;
    }
    // Where a tool chose the page, each set's folder beside it written into
    // only if it's new or empty, unless the page was to be written over; and
    // then not over the sketch, nor what it links or shows, in it.
    if(Platform::dialogsForTool.active) {
        for(int i : chosen) {
            Platform::Path dir = folder.Join(
                ssprintf("%d %s", i + 1, FileNameOf(g->MotionSetName(i)).c_str()));
            std::vector<Platform::Path> there;
            bool listed = Platform::ListDirectory(dir, &there);
            std::string why;
            if(!Platform::PathExists(dir) || (listed && there.empty())) continue;
            if(!Platform::dialogsForTool.overwrite) {
                why = "won't write into " + dir.raw + ", which has files in it already, "
                      "unless told to overwrite them";
            } else if(!listed) {
                why = "won't write into " + dir.raw + ": can't tell what's in it";
            }
            for(const Platform::Path &file : there) {
                if(why.empty()) Platform::MayWriteBeside(file, &why);
            }
            if(!why.empty()) {
                Error("no analysis exported: %s", why.c_str());
                return false;
            }
        }
    }
    // Nothing chosen or under the mouse in the images; and the paths previewed,
    // of the points followed, if they weren't already.
    GW.ClearSelection();
    GW.hover.Clear();
    bool previewed = (posePreview.group == hg);
    if(!previewed) StartPosePreview(hg, FollowedPoints(hg));
    // Nor the other groups' paths, nor its other sets', drawn as ghosts, as
    // the analysis is of each set alone; till it's done, however it ends.
    struct Held {
        Held()  { SS.groupPaths.held++; SS.GW.Invalidate(); }
        ~Held() { SS.groupPaths.held--; SS.ScheduleGroupPaths(); SS.GW.Invalidate(); }
    } held;
    std::vector<std::string> captionWas = GW.caption;

    std::vector<SetExported> done;
    // How far it's got: each set an equal share, and of that, each step, of
    // walking its moves, an image at each pose, then the paths, the drawing
    // of them, the trajectory, and the video.
    int at = 0;
    auto step = [&](int i, double k, int of, const std::string &what) {
        std::string name = SK.GetGroup(hg)->MotionSetName(i);
        int count = (int)chosen.size();
        ShowProgress(ssprintf("Exporting the analysis: set %d of %d, %s: %s", at + 1, count,
                              name.c_str(), what.c_str()),
                     (at + (double)k / std::max(1, of)) / count);
    };
    for(; at < (int)chosen.size(); at++) {
        int i = chosen[at];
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
        set.driven = DrivenBy(g);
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
        int n = g->PoseCount(), steps = 1 + n + 4;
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
        if(!set.driven.empty()) GW.caption.push_back("driven by " + set.driven);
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
        // Nor where the sketch can't be solved, which is said why.
        std::string why, whyNot;
        set.trajectory = PoseMovesArriveAsDefined(hg, &why) &&
                         ExportPoseTrajectory(hg, dir.Join("trajectory.csv"),
                                              dir.Join("trajectory.svg"), &whyNot);
        if(!set.trajectory) {
            set.warnings.push_back("no trajectory: " +
                                   (whyNot.empty() ? std::string("the moves don't make one")
                                                   : whyNot));
        }

        // And a video of the moves, played in time, as viewed, and as the
        // paths are previewed; each frame captioned with when it is, and in
        // which move.
        if(analysisVideo) {
            step(i, 4 + n, steps, "the video");
            std::string whyNot = ExportMovesVideo(hg, dir.Join("moves.mp4"), set.name,
                                                  set.driven, [&](double done) {
                step(i, 4 + n + done, steps, "the video");
            });
            set.video = whyNot.empty();
            if(!set.video) set.warnings.push_back("no video: " + whyNot);
        }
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
        "figure video { max-width: 960px; border: 1px solid #ccc; }\n"
        "table { border-collapse: collapse; margin: 1em 0; }\n"
        "td, th { border: 1px solid #ccc; padding: .2em .6em; text-align: right; }\n"
        "th:first-child, td:first-child { text-align: left; }\n"
        ".warn { color: #b00; }\n"
        "</style></head><body>\n<h1>" + title + "</h1>\n<ul>\n";
    for(const SetExported &set : done) {
        html += "<li><a href=\"#" + LinkOf(set.folder) + "\">" + HtmlOf(set.name) + "</a></li>\n";
    }
    html += "</ul>\n";
    // And those left out, named, so it's plain they weren't forgotten.
    std::string leftOut;
    for(int i = 0; i < sets; i++) {
        if(std::find(chosen.begin(), chosen.end(), i) != chosen.end()) continue;
        leftOut += (leftOut.empty() ? "" : ", ") + HtmlOf(SK.GetGroup(hg)->MotionSetName(i));
    }
    if(!leftOut.empty()) html += "<p>Left out: " + leftOut + ".</p>\n";
    for(const SetExported &set : done) {
        std::string dir = LinkOf(set.folder) + "/";
        html += "<h2 id=\"" + LinkOf(set.folder) + "\">" + HtmlOf(set.name) + "</h2>\n";
        if(!set.driven.empty()) html += "<p>Driven by " + HtmlOf(set.driven) + ".</p>\n";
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
        // Loaded only as it's played, its first frame shown till then: a
        // browser decodes only so many videos at once, and past that, those
        // loaded first, when the page opens, are shown broken.
        if(set.video) {
            html += "<figure><video controls loop preload=\"none\" poster=\"" + dir +
                    "moves.png\" src=\"" + dir + "moves.mp4\"></video>"
                    "<figcaption>the moves, played in time (<a href=\"" + dir +
                    "moves.mp4\">the video</a>)</figcaption></figure>\n";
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
