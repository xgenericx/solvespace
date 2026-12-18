//-----------------------------------------------------------------------------
// Tiny loader for the hot-reloadable build of SolveSpace. The whole application lives in
// solvespace-hot.dll next to this exe; we load a shadow copy of it (so the linker can overwrite the
// original), run it, and when the original changes on disk ask it to return so we can swap in the
// new build and restore the session.
//-----------------------------------------------------------------------------
#include <windows.h>
#include <stdarg.h>
#include <stdio.h>
#include <wchar.h>
#include <string>

typedef int (*RunFn)(const wchar_t *sessionDir, int restore);
typedef void (*RequestReloadFn)(void);

static const wchar_t *const SourceName = L"solvespace-hot.dll";
static const DWORD PollMs   = 250;
static const DWORD StableMs = 500;

struct FileStamp {
    FILETIME writeTime;
    ULONGLONG size;

    FileStamp() : size(0) { writeTime.dwLowDateTime = 0; writeTime.dwHighDateTime = 0; }
    bool operator==(const FileStamp &o) const {
        return size == o.size && writeTime.dwLowDateTime == o.writeTime.dwLowDateTime &&
               writeTime.dwHighDateTime == o.writeTime.dwHighDateTime;
    }
    bool operator!=(const FileStamp &o) const { return !(*this == o); }
};

// Shared with the watcher thread. g_requestReload is non-null only while a DLL is loaded and its
// Run() is in progress; it is only ever called or changed with g_lock held.
static CRITICAL_SECTION g_lock;
static RequestReloadFn  g_requestReload = NULL;
static FileStamp        g_loadedStamp;
static HANDLE           g_stopEvent = NULL;
static std::wstring     g_sourcePath;

static void Log(const wchar_t *fmt, ...) {
    wchar_t body[1024];
    va_list args;
    va_start(args, fmt);
    _vsnwprintf(body, sizeof(body) / sizeof(body[0]) - 1, fmt, args);
    va_end(args);
    body[sizeof(body) / sizeof(body[0]) - 1] = 0;

    std::wstring line = L"[hotloader] ";
    line += body;
    line += L"\n";
    OutputDebugStringW(line.c_str());

    HANDLE err = GetStdHandle(STD_ERROR_HANDLE);
    if(err != NULL && err != INVALID_HANDLE_VALUE) {
        char utf8[3200];
        int n = WideCharToMultiByte(CP_UTF8, 0, line.c_str(), (int)line.size(),
                                    utf8, sizeof(utf8), NULL, NULL);
        DWORD written;
        if(n > 0) WriteFile(err, utf8, (DWORD)n, &written, NULL);
    }
}

static bool GetStamp(const std::wstring &path, FileStamp *stamp) {
    WIN32_FILE_ATTRIBUTE_DATA data;
    if(!GetFileAttributesExW(path.c_str(), GetFileExInfoStandard, &data)) return false;
    stamp->writeTime = data.ftLastWriteTime;
    stamp->size = ((ULONGLONG)data.nFileSizeHigh << 32) | data.nFileSizeLow;
    return true;
}

// The linker may still hold the file open for writing; an exclusive open only succeeds once done.
static bool CanOpenExclusive(const std::wstring &path) {
    HANDLE h = CreateFileW(path.c_str(), GENERIC_READ, 0, NULL, OPEN_EXISTING,
                           FILE_ATTRIBUTE_NORMAL, NULL);
    if(h == INVALID_HANDLE_VALUE) return false;
    CloseHandle(h);
    return true;
}

static std::wstring ErrorText(DWORD code) {
    wchar_t *msg = NULL;
    DWORD n = FormatMessageW(FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM |
                             FORMAT_MESSAGE_IGNORE_INSERTS, NULL, code, 0, (LPWSTR)&msg, 0, NULL);
    std::wstring text;
    if(n > 0 && msg != NULL) {
        text = msg;
        while(!text.empty() && (text.back() == L'\r' || text.back() == L'\n' ||
                                text.back() == L' ')) {
            text.erase(text.size() - 1);
        }
    }
    if(msg != NULL) LocalFree(msg);
    wchar_t num[32];
    _snwprintf(num, 32, L" (error %lu)", (unsigned long)code);
    return text + num;
}

static DWORD WINAPI WatcherThread(LPVOID) {
    FileStamp candidate;        // latest differing stamp observed
    DWORD candidateSince = 0;
    bool haveCandidate = false;
    FileStamp requestedFor;     // stamp we already asked a reload for
    bool requested = false;

    while(WaitForSingleObject(g_stopEvent, PollMs) == WAIT_TIMEOUT) {
        FileStamp now;
        if(!GetStamp(g_sourcePath, &now)) continue;

        EnterCriticalSection(&g_lock);
        FileStamp loaded = g_loadedStamp;
        LeaveCriticalSection(&g_lock);

        if(now == loaded) {
            haveCandidate = false;
            requested = false;
            continue;
        }
        if(requested && now == requestedFor) continue;

        DWORD tick = GetTickCount(); // wrap-safe: only differences are used
        if(!haveCandidate || now != candidate) {
            candidate = now;
            candidateSince = tick;
            haveCandidate = true;
            continue;
        }
        if(tick - candidateSince < StableMs) continue;
        if(!CanOpenExclusive(g_sourcePath)) continue;

        bool sent = false;
        EnterCriticalSection(&g_lock);
        if(g_requestReload != NULL && g_loadedStamp != now) {
            g_requestReload();
            sent = true;
        }
        LeaveCriticalSection(&g_lock);
        if(sent) {
            Log(L"source DLL changed, reload requested");
            requested = true;
            requestedFor = now;
        }
    }
    return 0;
}

struct Loaded {
    HMODULE module;
    RunFn run;
    RequestReloadFn requestReload;
    std::wstring shadowPath;
    FileStamp stamp;

    Loaded() : module(NULL), run(NULL), requestReload(NULL) {}
};

// Returns an empty string on success, otherwise a description of what failed.
static std::wstring LoadShadow(const std::wstring &dir, int serial, Loaded *out) {
    wchar_t name[64];
    _snwprintf(name, 64, L"solvespace-hot.live.%d.dll", serial);
    out->shadowPath = dir + L"\\" + name;

    // Stamp before copying, so a rebuild landing mid-copy is still seen as different.
    if(!GetStamp(g_sourcePath, &out->stamp)) {
        return L"Cannot find " + g_sourcePath + L": " + ErrorText(GetLastError());
    }
    if(!CopyFileW(g_sourcePath.c_str(), out->shadowPath.c_str(), FALSE)) {
        return L"Cannot copy " + g_sourcePath + L": " + ErrorText(GetLastError());
    }
    out->module = LoadLibraryW(out->shadowPath.c_str());
    if(out->module == NULL) {
        DWORD err = GetLastError();
        DeleteFileW(out->shadowPath.c_str());
        return L"Cannot load " + std::wstring(name) + L": " + ErrorText(err);
    }
    out->run = (RunFn)GetProcAddress(out->module, "SolveSpaceRun");
    out->requestReload = (RequestReloadFn)GetProcAddress(out->module, "SolveSpaceRequestReload");
    if(out->run == NULL || out->requestReload == NULL) {
        FreeLibrary(out->module);
        out->module = NULL;
        DeleteFileW(out->shadowPath.c_str());
        return L"The DLL does not export SolveSpaceRun and SolveSpaceRequestReload.";
    }
    return L"";
}

static void DeleteStaleShadows(const std::wstring &dir) {
    WIN32_FIND_DATAW fd;
    HANDLE h = FindFirstFileW((dir + L"\\solvespace-hot.live.*.dll").c_str(), &fd);
    if(h == INVALID_HANDLE_VALUE) return;
    do {
        // Fails harmlessly if another loader instance has it loaded.
        DeleteFileW((dir + L"\\" + fd.cFileName).c_str());
    } while(FindNextFileW(h, &fd));
    FindClose(h);
}

static void RemoveTree(const std::wstring &path) {
    WIN32_FIND_DATAW fd;
    HANDLE h = FindFirstFileW((path + L"\\*").c_str(), &fd);
    if(h != INVALID_HANDLE_VALUE) {
        do {
            std::wstring name = fd.cFileName;
            if(name == L"." || name == L"..") continue;
            std::wstring full = path + L"\\" + name;
            if(fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) {
                RemoveTree(full);
            } else {
                SetFileAttributesW(full.c_str(), FILE_ATTRIBUTE_NORMAL);
                DeleteFileW(full.c_str());
            }
        } while(FindNextFileW(h, &fd));
        FindClose(h);
    }
    RemoveDirectoryW(path.c_str());
}

static int RunLoop(const std::wstring &dir, const std::wstring &sessionDir) {
    int serial = 0;
    int restore = 0;
    Loaded cur;

    for(;;) {
        Loaded next;
        std::wstring error = LoadShadow(dir, ++serial, &next);
        if(!error.empty()) {
            Log(L"load failed: %ls", error.c_str());
            if(restore == 0) {
                MessageBoxW(NULL, error.c_str(), L"SolveSpace hot loader", MB_OK | MB_ICONERROR);
                return 1;
            }
            std::wstring text = error + L"\n\nRetry after rebuilding, or Cancel to exit "
                                        L"(the session will be lost).";
            int choice = MessageBoxW(NULL, text.c_str(), L"SolveSpace hot loader",
                                     MB_RETRYCANCEL | MB_ICONERROR);
            if(choice == IDRETRY) continue;
            return 1;
        }
        cur = next;
        Log(L"loaded %ls (restore=%d)", cur.shadowPath.c_str(), restore);

        EnterCriticalSection(&g_lock);
        g_loadedStamp = cur.stamp;
        g_requestReload = cur.requestReload;
        LeaveCriticalSection(&g_lock);

        int result = cur.run(sessionDir.c_str(), restore);
        Log(L"SolveSpaceRun returned %d", result);

        EnterCriticalSection(&g_lock);
        g_requestReload = NULL;
        LeaveCriticalSection(&g_lock);

        FreeLibrary(cur.module);
        if(GetModuleHandleW(cur.shadowPath.c_str()) != NULL) {
            Log(L"WARNING: %ls did NOT unload; something still holds a reference to it",
                cur.shadowPath.c_str());
        } else {
            Log(L"unloaded %ls", cur.shadowPath.c_str());
        }
        if(!DeleteFileW(cur.shadowPath.c_str())) {
            Log(L"could not delete %ls: %ls", cur.shadowPath.c_str(),
                ErrorText(GetLastError()).c_str());
        }

        if(result != 1) return 0;
        restore = 1;
    }
}

int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR, int) {
    wchar_t exePath[MAX_PATH];
    DWORD len = GetModuleFileNameW(NULL, exePath, MAX_PATH);
    if(len == 0 || len >= MAX_PATH) {
        MessageBoxW(NULL, L"Cannot determine the loader's location.", L"SolveSpace hot loader",
                    MB_OK | MB_ICONERROR);
        return 1;
    }
    std::wstring dir = exePath;
    dir = dir.substr(0, dir.find_last_of(L'\\'));
    g_sourcePath = dir + L"\\" + SourceName;

    wchar_t temp[MAX_PATH];
    DWORD tlen = GetTempPathW(MAX_PATH, temp);
    std::wstring tempDir = (tlen > 0 && tlen < MAX_PATH) ? temp : dir + L"\\";
    wchar_t sessionName[64];
    _snwprintf(sessionName, 64, L"solvespace-hot-%lu", (unsigned long)GetCurrentProcessId());
    std::wstring sessionDir = tempDir + sessionName;
    CreateDirectoryW(sessionDir.c_str(), NULL);

    DeleteStaleShadows(dir);

    InitializeCriticalSection(&g_lock);
    g_stopEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    HANDLE watcher = CreateThread(NULL, 0, WatcherThread, NULL, 0, NULL);

    int code = RunLoop(dir, sessionDir);

    SetEvent(g_stopEvent);
    if(watcher != NULL) {
        WaitForSingleObject(watcher, INFINITE);
        CloseHandle(watcher);
    }
    CloseHandle(g_stopEvent);
    DeleteCriticalSection(&g_lock);

    RemoveTree(sessionDir);
    Log(L"exit %d", code);
    return code;
}
