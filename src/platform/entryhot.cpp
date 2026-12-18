//-----------------------------------------------------------------------------
// Entry points of the hot reloadable DLL; the loader executable calls these.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include <windows.h>

namespace SolveSpace {
namespace Platform {
// In guiwin.cpp, not in gui.h.
void CancelReload();
}
}

using namespace SolveSpace;

// Returns when the program is to end, or is to be reloaded and has been saved to do so.
static bool RunUntilQuitOrReload(const Platform::Path &sessionDir) {
    for(;;) {
        Platform::RunGui();
        if(!Platform::ReloadRequested()) return false;

        // RunGui() goes on waiting, and returns again only after more messages or a
        // timeout, so that this isn't done in a loop with nothing to wait on.
        if(!SS.ReadyToReload()) continue;

        if(SS.SaveSession(sessionDir)) return true;

        dbp("Not reloading: the session could not be saved.");
        Platform::CancelReload();
    }
}

extern "C" __declspec(dllexport) int SolveSpaceRun(const wchar_t *sessionDir, int restore) {
    // On Windows the arguments are those of the process, as the loader was given them.
    std::vector<std::string> args = Platform::InitGui(0, NULL);

    Platform::Open3DConnexion();
    SS.Init();

    Platform::Path session = Platform::Path::From(Platform::Narrow(sessionDir));
    bool restored = false;
    if(restore && Platform::FileExists(session.Join("session.slvs"))) {
        restored = SS.RestoreSession(session);
        if(!restored) dbp("Could not restore the session; starting empty.");
    }

    if(!restored && args.size() >= 2) {
        if(args.size() > 2) {
            dbp("Only the first file passed on command line will be opened.");
        }

        SS.Load(Platform::Path::From(args.back()));
    }

    bool reload = RunUntilQuitOrReload(session);
    if(reload) SS.FreezeSettings();

    Platform::Close3DConnexion();
    SS.Teardown();
    Platform::ClearGui();

    return reload ? 1 : 0;
}

// Called from the loader's watcher thread, whatever this one is doing.
extern "C" __declspec(dllexport) void SolveSpaceRequestReload(void) {
    Platform::RequestReload();
}
