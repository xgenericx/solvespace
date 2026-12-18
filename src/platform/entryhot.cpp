//-----------------------------------------------------------------------------
// Entry points of the hot reloadable DLL; the loader executable calls these.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include <windows.h>

using namespace SolveSpace;

extern "C" __declspec(dllexport) int SolveSpaceRun(const wchar_t *sessionDir, int restore) {
    std::vector<std::string> args = Platform::InitGui(0, NULL);

    Platform::Open3DConnexion();
    SS.Init();

    if(args.size() >= 2) {
        if(args.size() > 2) {
            dbp("Only the first file passed on command line will be opened.");
        }

        SS.Load(Platform::Path::From(args.back()));
    }

    Platform::RunGui();

    Platform::Close3DConnexion();
    SS.Clear();
    SK.Clear();
    Platform::ClearGui();

    return 0;
}

extern "C" __declspec(dllexport) void SolveSpaceRequestReload(void) {
}
