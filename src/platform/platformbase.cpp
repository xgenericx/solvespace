#include <atomic>
#include <cstdarg>
#include <cstdio>

#include <mimalloc.h>

#if defined(WIN32)
#   include <Windows.h>
#endif // defined(WIN32)

#include "util.h"
#include "platform.h"

namespace SolveSpace {
namespace Platform {

//-----------------------------------------------------------------------------
// Debug output, on Windows.
//-----------------------------------------------------------------------------

#if defined(WIN32)

#if !defined(_alloca)
// Fix for compiling with MinGW.org GCC-6.3.0-1
#define _alloca alloca
#include <malloc.h>
#endif

void DebugPrint(const char *fmt, ...)
{
    va_list va;
    va_start(va, fmt);
    int len = _vscprintf(fmt, va) + 1;
    va_end(va);

    va_start(va, fmt);
    char *buf = (char *)_alloca(len);
    _vsnprintf(buf, len, fmt, va);
    va_end(va);

    // The native version of OutputDebugString, unlike most others,
    // is OutputDebugStringA.
    OutputDebugStringA(buf);
    OutputDebugStringA("\n");

#ifndef NDEBUG
    // Duplicate to stderr in debug builds, but not in release; this is slow.
    fputs(buf, stderr);
    fputc('\n', stderr);
#endif
}

#endif

//-----------------------------------------------------------------------------
// Debug output, on *nix.
//-----------------------------------------------------------------------------

#if !defined(WIN32)

void DebugPrint(const char *fmt, ...) {
    va_list va;
    va_start(va, fmt);
    vfprintf(stderr, fmt, va);
    fputc('\n', stderr);
    va_end(va);
}

#endif

//-----------------------------------------------------------------------------
// Temporary arena.
//-----------------------------------------------------------------------------

// Each thread's own, since a heap is only allocated from by its thread. What
// a thread working for another allocates, as each does while surfaces are
// worked on at once, is used by that other after, as long as its own; so all
// are let go of when it lets go of its own, each by its own thread, as only
// it may: the next time it allocates, if everything's been let go of since
// its was made.
static std::atomic<uint64_t> TempLetGo(0);

struct MimallocHeap {
    mi_heap_t *heap = NULL;
    // How many times everything had been let go of when it was made.
    uint64_t   made = 0;

    ~MimallocHeap() {
        if(heap == NULL) return;
        if(made == TempLetGo.load()) {
            // Its thread's ending, while what's in it may still be used, by
            // the thread it worked for: kept, though nothing will let go of it.
            mi_heap_delete(heap);
        } else {
            mi_heap_destroy(heap);
        }
    }
};

static thread_local MimallocHeap TempArena;

void *AllocTemporary(size_t size) {
    uint64_t letGo = TempLetGo.load();
    if(TempArena.heap != NULL && TempArena.made != letGo) {
        mi_heap_destroy(TempArena.heap);
        TempArena.heap = NULL;
    }
    if(TempArena.heap == NULL) {
        TempArena.heap = mi_heap_new();
        TempArena.made = letGo;
        ssassert(TempArena.heap != NULL, "out of memory");
    }
    void *ptr = mi_heap_zalloc(TempArena.heap, size);
    ssassert(ptr != NULL, "out of memory");
    return ptr;
}

void FreeAllTemporary() {
    TempLetGo++;
    MimallocHeap temp;
    std::swap(TempArena.heap, temp.heap);
    std::swap(TempArena.made, temp.made);
}

}
}
