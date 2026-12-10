//-----------------------------------------------------------------------------
// Platform-dependent functionality.
//
// Copyright 2017 whitequark
//-----------------------------------------------------------------------------

#ifndef SOLVESPACE_PLATFORM_H
#define SOLVESPACE_PLATFORM_H

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace SolveSpace {
namespace Platform {

// UTF-8 ⟷ UTF-16 conversion, for Windows.
#if defined(WIN32)
std::string Narrow(const wchar_t *s);
std::wstring Widen(const char *s);
std::string Narrow(const std::wstring &s);
std::wstring Widen(const std::string &s);
#endif

#if defined(_WIN32)
    const std::string embeddedFont = "res://fonts/BitstreamVeraSans-Roman-builtin.ttf";
#else   // Linux and macOS
    const std::string embeddedFont = "BitstreamVeraSans-Roman-builtin.ttf";
#endif

// A filesystem path, respecting the conventions of the current platform.
// Transformation functions return an empty path on error.
class Path {
public:
    std::string raw;

    static Path From(std::string raw);
    static Path CurrentDirectory();
    // The running program itself; empty where that can't be found.
    static Path Executable();

    void Clear() { raw.clear(); }

    bool Equals(const Path &other) const;
    bool IsEmpty() const { return raw.empty(); }
    bool IsAbsolute() const;
    bool HasExtension(std::string ext) const;

    std::string FileName() const;
    std::string FileStem() const;
    std::string Extension() const;

    Path WithExtension(std::string ext) const;
    Path Parent() const;
    Path Join(const std::string &component) const;
    Path Join(const Path &other) const;
    Path Expand(bool fromCurrentDirectory = false) const;
    Path RelativeTo(const Path &base) const;

    // Converting to and from a platform-independent representation
    // (conventionally, the Unix one).
    static Path FromPortable(const std::string &repr);
    std::string ToPortable() const;
};

struct PathLess {
    bool operator()(const Path &a, const Path &b) const { return a.raw < b.raw; }
};

// File manipulation functions.
bool FileExists(const Platform::Path &filename);
FILE *OpenFile(const Platform::Path &filename, const char *mode);
bool ReadFile(const Platform::Path &filename, std::string *data);
bool WriteFile(const Platform::Path &filename, const std::string &data);
void RemoveFile(const Platform::Path &filename);
// A directory made, if it isn't there: true if it's there after. And an empty
// one removed.
bool MakeDirectory(const Platform::Path &path);
void RemoveEmptyDirectory(const Platform::Path &path);
// What's in a directory, each by its path, but . and ..; false if it isn't
// one, or can't be read.
bool ListDirectory(const Platform::Path &path, std::vector<Platform::Path> *entries);
// Whether there's anything at the path: a file, a directory, or a link, even
// to nothing; or something that can't be looked at.
bool PathExists(const Platform::Path &path);
// Which file is at the path, however the path's spelled: the volume it's on,
// and its number there. False if there's none, or it can't be told.
bool FileIdentity(const Platform::Path &path, uint64_t *volume, uint64_t *index);
// Of a link to a file, as a symbolic link: the file it leads to, in the end;
// or else the path.
Platform::Path FileLinkedTo(const Platform::Path &path);
// A file made for writing, that wasn't there; or null, if one was.
FILE *CreateNewFile(const Platform::Path &filename);
// One file put in another's place, as one step, replacing it; tried again a
// few times, briefly, while the other's held open, as by a virus scanner.
bool MoveFileOver(const Platform::Path &from, const Platform::Path &to);

// Resource loading function.
const void *LoadResource(const std::string &name, size_t *size);

// Startup and command-line argument handling.
std::vector<std::string> InitCli(int argc, char **argv);

// Temporary arena functions.
void *AllocTemporary(size_t size);
void FreeAllTemporary();

} // namespace Platform
} // namespace SolveSpace

#endif
