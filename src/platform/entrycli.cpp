//-----------------------------------------------------------------------------
// Our main() function for the command-line interface.
//
// Copyright 2016 whitequark
//-----------------------------------------------------------------------------

#include <cstdio>
#include <string>

#include "solvespace.h"
#include "config.h"
#include "bridge.h"

using namespace SolveSpace;

static void ShowUsage(const std::string &cmd) {
    fprintf(stderr, "Usage: %s <command> <options> <filename> [filename...]", cmd.c_str());
//-----------------------------------------------------------------------------> 80 col */
    fprintf(stderr, R"(
    When run, performs an action specified by <command> on every <filename>.

Common options:
    -o, --output <pattern>
        For an input file <name>.slvs, replaces the '%%' symbol in <pattern>
        with <name> and uses it as output file. For example, when using
        --output %%-2d.png for input files f/a.slvs and f/b.slvs, output files
        f/a-2d.png and f/b-2d.png will be written.
    -v, --view <direction>
        Selects the camera direction. <direction> can be one of "top", "bottom",
        "left", "right", "front", "back", or "isometric".
    -t, --chord-tol <tolerance>
        Selects the chord tolerance, used for converting exact curves to
        piecewise linear, and exact surfaces into triangle meshes.
        For export commands, the unit is mm, and the default is 1.0 mm.
        For non-export commands, the unit is %%, and the default is 1.0 %%.
    -b, --bg-color <on|off>
        Whether to export the background colour in vector formats. Defaults to off.

Commands:
    version
        Prints the current solvespace version.
    thumbnail --output <pattern> --size <size> --view <direction>
              [--chord-tol <tolerance>]
        Outputs a rendered view of the sketch, like the SolveSpace GUI would.
        <size> is <width>x<height>, in pixels. Graphics acceleration is
        not used, and the output may look slightly different from the GUI.
    export-view --output <pattern> --view <direction> [--chord-tol <tolerance>]
                [--bg-color <on|off>]
        Exports a view of the sketch, in a 2d vector format.
    export-wireframe --output <pattern> [--chord-tol <tolerance>]
        Exports a wireframe of the sketch, in a 3d vector format.
    export-mesh --output <pattern> [--chord-tol <tolerance>]
        Exports a triangle mesh of solids in the sketch, with exact surfaces
        being triangulated first.
    export-surfaces --output <pattern>
        Exports exact surfaces of solids in the sketch, if any.
    regenerate [--chord-tol <tolerance>]
        Reloads all imported files, regenerates the sketch, and saves it.
        Note that, although this is not an export command, it uses absolute
        chord tolerance, and can be used to prepare assemblies for export.
    serve [--port <port>] [--idle-exit <minutes>] [--size <size>]
          [--protect <path> ...] <filename>
        Loads the sketch, and lets tools on this computer see and change it
        through the bridge (see developer_docs/bridge-protocol.md), on the
        port, or any if it's 0, the default; until a tool asks it to quit,
        or none has been heard from for that many minutes (60; 0 for never).
        <size> is <width>x<height>, in pixels, of the window that isn't
        there (800x600). Each file given by --protect, which may be given
        again and again, is never written for a tool, even told to
        overwrite it, as the sketch's own file isn't.
)");

    auto FormatListFromFileFilters = [](const std::vector<Platform::FileFilter> &filters) {
        std::string descr;
        for(auto filter : filters) {
            descr += "\n        ";
            descr += filter.name;
            descr += " (";
            bool first = true;
            for(auto extension : filter.extensions) {
                if(!first) {
                    descr += ", ";
                }
                descr += extension;
                first = false;
            }
            descr += ")";
        }
        return descr;
    };

    fprintf(stderr, R"(
File formats:
    thumbnail:%s
    export-view:%s
    export-wireframe:%s
    export-mesh:%s
    export-surfaces:%s
)", FormatListFromFileFilters(Platform::RasterFileFilters).c_str(),
    FormatListFromFileFilters(Platform::VectorFileFilters).c_str(),
    FormatListFromFileFilters(Platform::Vector3dFileFilters).c_str(),
    FormatListFromFileFilters(Platform::MeshFileFilters).c_str(),
    FormatListFromFileFilters(Platform::SurfaceFileFilters).c_str());
}

namespace {
// A window that shows nothing, 800 by 600 unless it's made another size, so
// that what's done over the real one can be done without it.
class NullWindow : public Platform::Window {
public:
    double width = 800, height = 600;
    double GetPixelDensity() override { return 96; }
    double GetDevicePixelRatio() override { return 1; }
    bool IsVisible() override { return true; }
    void SetVisible(bool visible) override {}
    void Focus() override {}
    bool IsFullScreen() override { return false; }
    void SetFullScreen(bool fullScreen) override {}
    void SetTitle(const std::string &title) override {}
    void SetMenuBar(Platform::MenuBarRef menuBar) override {}
    void GetContentSize(double *width, double *height) override {
        *width = this->width;
        *height = this->height;
    }
    void SetMinContentSize(double width, double height) override {}
    void FreezePosition(Platform::SettingsRef settings, const std::string &key) override {}
    void ThawPosition(Platform::SettingsRef settings, const std::string &key) override {}
    void SetCursor(Cursor cursor) override {}
    void SetTooltip(const std::string &text, double x, double y, double width,
                    double height) override {}
    // Shown and hidden as the real one is, since while it's shown the mouse
    // does nothing over the sketch, and a click there only hides it.
    bool editorShown = false;
    bool IsEditorVisible() override { return editorShown; }
    void ShowEditor(double x, double y, double fontHeight, double minWidth, bool isMonospace,
                    const std::string &text) override { editorShown = true; }
    void HideEditor() override { editorShown = false; }
    void SetScrollbarVisible(bool visible) override {}
    void ConfigureScrollbar(double min, double max, double pageSize) override {}
    double GetScrollbarPosition() override { return 0; }
    void SetScrollbarPosition(double pos) override {}
    void Invalidate() override {}
};

class NullMenuItem : public Platform::MenuItem {
public:
    void SetAccelerator(Platform::KeyboardEvent accel) override {}
    void SetIndicator(Indicator type) override {}
    void SetEnabled(bool enabled) override {}
    void SetActive(bool active) override {}
};
}

// The sketch loaded, with no window, for tools to see and change through the
// bridge, until one asks it to quit, or none has been heard from for so long.
static bool Serve(const std::vector<std::string> &args) {
    std::string file;
    int port = 0, idleMinutes = 60, width = 800, height = 600;
    for(size_t argn = 2; argn < args.size(); argn++) {
        if(args[argn] == "--port" && argn + 1 < args.size()) {
            port = atoi(args[++argn].c_str());
        } else if(args[argn] == "--idle-exit" && argn + 1 < args.size()) {
            idleMinutes = atoi(args[++argn].c_str());
        } else if(args[argn] == "--protect" && argn + 1 < args.size()) {
            ForTool::protectedFiles.push_back(
                Platform::Path::From(args[++argn]).Expand(/*fromCurrentDirectory=*/true));
        } else if(args[argn] == "--size" && argn + 1 < args.size()) {
            char x;
            argn++;
            if(sscanf(args[argn].c_str(), "%d%c%d", &width, &x, &height) != 3 || x != 'x' ||
               width < 1 || height < 1 || width > 16384 || height > 16384) {
                fprintf(stderr, "A size is <width>x<height>, in pixels, as 800x600.\n");
                return false;
            }
        } else if(file.empty() && args[argn][0] != '-') {
            file = args[argn];
        } else {
            fprintf(stderr, "Unrecognized option '%s'.\n", args[argn].c_str());
            return false;
        }
    }
    if(file.empty()) {
        fprintf(stderr, "An input file must be specified.\n");
        return false;
    }
    if(port < 0 || port > 65535) {
        fprintf(stderr, "A port is from 0 to 65535.\n");
        return false;
    }

    SS.Init();
    Platform::Path path = Platform::Path::From(file).Expand(/*fromCurrentDirectory=*/true);
    if(!SS.LoadFromFile(path)) {
        fprintf(stderr, "Cannot load '%s'!\n", file.c_str());
        return false;
    }
    SS.AfterNewFile();
    // As the GUI names what it's opened, without the \\?\ of a long path.
    SS.saveFile = path;
    if(path.raw.compare(0, 4, "\\\\?\\") == 0) SS.saveFile.raw = path.raw.substr(4);
    // What the user's file links or shows is the copy's too: never written,
    // for as long as this lasts, whatever's relinked in it.
    ForTool::ProtectWhatItLinks();
    // For the Property Browser's text and the motion window's, as they would
    // be shown.
    SS.TW.canvas = CreateRenderer();
    SS.MW.canvas = CreateRenderer();
    SS.ScheduleShowTW();

    GraphicsWindow &gw = SS.GW;
    std::shared_ptr<NullWindow> window = std::make_shared<NullWindow>();
    window->width  = width;
    window->height = height;
    gw.window = window;
    SS.TW.window = std::make_shared<NullWindow>();
    // And made another size by a tool, as by the user, while it's there.
    std::weak_ptr<NullWindow> resized = window;
    ForTool::resizeWindow = [resized](int width, int height) {
        if(std::shared_ptr<NullWindow> w = resized.lock()) {
            w->width  = width;
            w->height = height;
        }
    };
    // With the window, the menus' items that it shows ticked, stood in for.
    for(Platform::MenuItemRef *item :
        { &gw.showGridMenuItem, &gw.dimSolidModelMenuItem, &gw.perspectiveProjMenuItem,
          &gw.explodeMenuItem, &gw.showToolbarMenuItem, &gw.showTextWndMenuItem,
          &gw.showMotionWndMenuItem, &gw.fullScreenMenuItem, &gw.unitsMmMenuItem,
          &gw.unitsMetersMenuItem, &gw.unitsInchesMenuItem, &gw.unitsFeetInchesMenuItem,
          &gw.inWorkplaneMenuItem, &gw.in3dMenuItem, &gw.undoMenuItem, &gw.redoMenuItem }) {
        if(!*item) *item = std::make_shared<NullMenuItem>();
    }
    gw.scale = gw.ZoomToFit(gw.GetCamera());

    SS.bridge.headless = true;
    SS.bridge.port     = port;
    SS.bridge.Start();
    if(!SS.bridge.error.empty()) {
        fprintf(stderr, "Cannot serve: %s.\n", SS.bridge.error.c_str());
        SS.bridge.Stop();
        return false;
    }
    fprintf(stderr, "Serving '%s' on port %d.\n", file.c_str(), SS.bridge.listening);
    // What's scheduled from here on is done as it comes due, as in the GUI;
    // not what was scheduled before, which was the bridge's polling, which
    // this does, and autosaving, since a tool saves what it changes, or not.
    Platform::ServeTimers(true);
    while(!SS.bridge.quit) {
        // Till a tool connects or sends something, or the next timer's due.
        int64_t next = Platform::MillisecondsTillNextTimer();
        SS.bridge.Wait((next < 0 || next > 1000) ? 1000 : (int)next);
        Platform::RunDueTimers();
        SS.bridge.Poll();
        if(idleMinutes > 0 && SS.bridge.Tools() == 0 &&
           GetMilliseconds() - SS.bridge.lastHeard > (int64_t)idleMinutes * 60 * 1000) {
            fprintf(stderr, "No tool for %d minutes; stopping.\n", idleMinutes);
            break;
        }
    }
    Platform::ServeTimers(false);
    SS.bridge.Stop();
    gw.window = nullptr;
    SS.TW.window = nullptr;
    return true;
}

static bool RunCommand(const std::vector<std::string> args) {
    if(args.size() < 2) return false;

    if(args[1] == "serve") return Serve(args);

    for(const std::string &arg : args) {
        if(arg == "--help" || arg == "-h") {
            ShowUsage(args[0]);
            return true;
        }
    }

    std::function<void(const Platform::Path &)> runner;

    std::vector<Platform::Path> inputFiles;
    auto ParseInputFile = [&](size_t &argn) {
        std::string arg = args[argn];
        if(arg[0] != '-') {
            inputFiles.push_back(Platform::Path::From(arg));
            return true;
        } else return false;
    };

    std::string outputPattern;
    auto ParseOutputPattern = [&](size_t &argn) {
        if(argn + 1 < args.size() && (args[argn] == "--output" ||
                                      args[argn] == "-o")) {
            argn++;
            outputPattern = args[argn];
            return true;
        } else return false;
    };

    Vector projUp = {}, projRight = {};
    auto ParseViewDirection = [&](size_t &argn) {
        if(argn + 1 < args.size() && (args[argn] == "--view" ||
                                      args[argn] == "-v")) {
            argn++;
            if(args[argn] == "top") {
                projRight = Vector::From(1, 0, 0);
                projUp    = Vector::From(0, 0, -1);
            } else if(args[argn] == "bottom") {
                projRight = Vector::From(1, 0, 0);
                projUp    = Vector::From(0, 0, 1);
            } else if(args[argn] == "left") {
                projRight = Vector::From(0, 0, 1);
                projUp    = Vector::From(0, 1, 0);
            } else if(args[argn] == "right") {
                projRight = Vector::From(0, 0, -1);
                projUp    = Vector::From(0, 1, 0);
            } else if(args[argn] == "front") {
                projRight = Vector::From(1, 0, 0);
                projUp    = Vector::From(0, 1, 0);
            } else if(args[argn] == "back") {
                projRight = Vector::From(-1, 0, 0);
                projUp    = Vector::From(0, 1, 0);
            } else if(args[argn] == "isometric") {
                projRight = Vector::From(0.707,  0.000, -0.707);
                projUp    = Vector::From(-0.408, 0.816, -0.408);
            } else {
                fprintf(stderr, "Unrecognized view direction '%s'\n", args[argn].c_str());
            }
            return true;
        } else return false;
    };

    double chordTol = 1.0;
    auto ParseChordTolerance = [&](size_t &argn) {
        if(argn + 1 < args.size() && (args[argn] == "--chord-tol" ||
                                      args[argn] == "-t")) {
            argn++;
            if(sscanf(args[argn].c_str(), "%lf", &chordTol) == 1) {
                return true;
            } else return false;
        } else return false;
    };

    bool bg_color = false;
    auto ParseBgColor = [&](size_t &argn) {
        if(argn + 1 < args.size() && (args[argn] == "--bg-color" ||
                                      args[argn] == "-b")) {
            argn++;
            if(args[argn] == "on") {
                bg_color = true;
                return true;
            } else if(args[argn] == "off") {
                bg_color = false;
                return true;
            } else return false;
        } else return false;
    };

    unsigned width = 0, height = 0;
    if(args[1] == "version") {
        fprintf(stderr, "SolveSpace version %s \n\n", PACKAGE_VERSION);
        return false;
    } else if(args[1] == "thumbnail") {
        auto ParseSize = [&](size_t &argn) {
            if(argn + 1 < args.size() && args[argn] == "--size") {
                argn++;
                if(sscanf(args[argn].c_str(), "%ux%u", &width, &height) == 2) {
                    return true;
                } else return false;
            } else return false;
        };

        for(size_t argn = 2; argn < args.size(); argn++) {
            if(!(ParseInputFile(argn) ||
                 ParseOutputPattern(argn) ||
                 ParseViewDirection(argn) ||
                 ParseChordTolerance(argn) ||
                 ParseSize(argn))) {
                fprintf(stderr, "Unrecognized option '%s'.\n", args[argn].c_str());
                return false;
            }
        }

        if(width == 0 || height == 0) {
            fprintf(stderr, "Non-zero viewport size must be specified.\n");
            return false;
        }

        if(EXACT(projUp.Magnitude() == 0 || projRight.Magnitude() == 0)) {
            fprintf(stderr, "View direction must be specified.\n");
            return false;
        }

        runner = [&](const Platform::Path &output) {
            Camera camera = {};
            camera.pixelRatio = 1;
            camera.gridFit    = true;
            camera.width      = width;
            camera.height     = height;
            camera.projUp     = projUp;
            camera.projRight  = projRight;

            SS.GW.projUp      = projUp;
            SS.GW.projRight   = projRight;
            SS.GW.scale       = SS.GW.ZoomToFit(camera);
            camera.scale      = SS.GW.scale;
            camera.offset     = SS.GW.offset;
            SS.GenerateAll();

            CairoPixmapRenderer pixmapCanvas;
            pixmapCanvas.antialias = true;
            pixmapCanvas.SetLighting(SS.GW.GetLighting());
            pixmapCanvas.SetCamera(camera);
            pixmapCanvas.Init();

            pixmapCanvas.StartFrame();
            SS.GW.Draw(&pixmapCanvas);
            pixmapCanvas.FlushFrame();
            pixmapCanvas.FinishFrame();
            pixmapCanvas.ReadFrame()->WritePng(output, /*flip=*/true);

            pixmapCanvas.Clear();
        };
    } else if(args[1] == "export-view") {
        for(size_t argn = 2; argn < args.size(); argn++) {
            if(!(ParseInputFile(argn) ||
                 ParseOutputPattern(argn) ||
                 ParseViewDirection(argn) ||
                 ParseChordTolerance(argn) ||
                 ParseBgColor(argn))) {
                fprintf(stderr, "Unrecognized option '%s'.\n", args[argn].c_str());
                return false;
            }
        }

        if(EXACT(projUp.Magnitude() == 0 || projRight.Magnitude() == 0)) {
            fprintf(stderr, "View direction must be specified.\n");
            return false;
        }

        runner = [&](const Platform::Path &output) {
            SS.GW.projRight          = projRight;
            SS.GW.projUp             = projUp;
            SS.exportChordTol        = chordTol;
            SS.exportBackgroundColor = bg_color;

            SS.ExportViewOrWireframeTo(output, /*exportWireframe=*/false);
        };
    } else if(args[1] == "export-wireframe") {
        for(size_t argn = 2; argn < args.size(); argn++) {
            if(!(ParseInputFile(argn) ||
                 ParseOutputPattern(argn) ||
                 ParseChordTolerance(argn))) {
                fprintf(stderr, "Unrecognized option '%s'.\n", args[argn].c_str());
                return false;
            }
        }

        runner = [&](const Platform::Path &output) {
            SS.exportChordTol = chordTol;

            SS.ExportViewOrWireframeTo(output, /*exportWireframe=*/true);
        };
    } else if(args[1] == "export-mesh") {
        for(size_t argn = 2; argn < args.size(); argn++) {
            if(!(ParseInputFile(argn) ||
                 ParseOutputPattern(argn) ||
                 ParseChordTolerance(argn))) {
                fprintf(stderr, "Unrecognized option '%s'.\n", args[argn].c_str());
                return false;
            }
        }

        runner = [&](const Platform::Path &output) {
            SS.exportChordTol = chordTol;

            SS.ExportMeshTo(output);
        };
    } else if(args[1] == "export-surfaces") {
        for(size_t argn = 2; argn < args.size(); argn++) {
            if(!(ParseInputFile(argn) ||
                 ParseOutputPattern(argn))) {
                fprintf(stderr, "Unrecognized option '%s'.\n", args[argn].c_str());
                return false;
            }
        }

        runner = [&](const Platform::Path &output) {
            StepFileWriter sfw = {};
            sfw.ExportSurfacesTo(output);
        };
    } else if(args[1] == "regenerate") {
        for(size_t argn = 2; argn < args.size(); argn++) {
            if(!(ParseInputFile(argn) ||
                 ParseChordTolerance(argn))) {
                fprintf(stderr, "Unrecognized option '%s'.\n", args[argn].c_str());
                return false;
            }
        }

        outputPattern = "%.slvs";

        runner = [&](const Platform::Path &output) {
            SS.exportChordTol = chordTol;
            SS.exportMode = true;

            SS.SaveToFile(output);
        };
    } else {
        fprintf(stderr, "Unrecognized command '%s'.\n", args[1].c_str());
        return false;
    }

    if(outputPattern.empty()) {
        fprintf(stderr, "An output pattern must be specified.\n");
        return false;
    } else if(outputPattern.find('%') == std::string::npos && inputFiles.size() > 1) {
        fprintf(stderr,
                "Output pattern must include a %% symbol when using multiple inputs!\n");
        return false;
    }

    if(inputFiles.empty()) {
        fprintf(stderr, "At least one input file must be specified.\n");
        return false;
    }

    for(const Platform::Path &inputFile : inputFiles) {
        Platform::Path absInputFile = inputFile.Expand(/*fromCurrentDirectory=*/true);

        Platform::Path outputFile = Platform::Path::From(outputPattern);
        size_t replaceAt = outputFile.raw.find('%');
        if(replaceAt != std::string::npos) {
            Platform::Path outputSubst = inputFile.Parent();
            if(outputSubst.IsEmpty()) {
                outputSubst = Platform::Path::From(inputFile.FileStem());
            } else {
                outputSubst = outputSubst.Join(inputFile.FileStem());
            }
            outputFile.raw.replace(replaceAt, 1, outputSubst.raw);
        }
        Platform::Path absOutputFile = outputFile.Expand(/*fromCurrentDirectory=*/true);

        SS.Init();
        if(!SS.LoadFromFile(absInputFile)) {
            fprintf(stderr, "Cannot load '%s'!\n", inputFile.raw.c_str());
            return false;
        }
        SS.AfterNewFile();
        runner(absOutputFile);
        SK.Clear();
        SS.Clear();

        fprintf(stderr, "Written '%s'.\n", outputFile.raw.c_str());
    }

    return true;
}

int main(int argc, char **argv) {
    std::vector<std::string> args = Platform::InitCli(argc, argv);

    if(args.size() == 1) {
        ShowUsage(args[0]);
        return 0;
    }

    if(!RunCommand(args)) {
        return 1;
    } else {
        return 0;
    }
}
