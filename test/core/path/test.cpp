#include "solvespace.h"
#include "harness.h"

using Platform::Path;

#if defined(WIN32)
#define S "\\"
#define R "C:"
#define U "\\\\?\\C:"
#else
#define S "/"
#define R ""
#define U ""
#endif

TEST_CASE(from_raw) {
    Path path = Path::From("/foo");
    CHECK_EQ_STR(path.raw, "/foo");
}

#if defined(WIN32) || defined(__APPLE__)
TEST_CASE(equals_win32_apple) {
    CHECK_TRUE(Path::From(R S "foo").Equals(Path::From(R S "foo")));
    CHECK_TRUE(Path::From(R S "foo").Equals(Path::From(R S "FOO")));
    CHECK_FALSE(Path::From(R S "foo").Equals(Path::From(R S "bar")));
}
#else
TEST_CASE(equals_unix) {
    CHECK_TRUE(Path::From(R S "foo").Equals(Path::From(R S "foo")));
    CHECK_FALSE(Path::From(R S "foo").Equals(Path::From(R S "FOO")));
    CHECK_FALSE(Path::From(R S "foo").Equals(Path::From(R S "bar")));
}
#endif

#if defined(WIN32)
TEST_CASE(is_absolute_win32) {
    CHECK_TRUE(Path::From("c:\\foo").IsAbsolute());
    CHECK_TRUE(Path::From("\\\\?\\c:\\").IsAbsolute());
    CHECK_TRUE(Path::From("\\\\server\\share\\").IsAbsolute());
    CHECK_TRUE(Path::From("c:/foo").IsAbsolute());
    CHECK_TRUE(Path::From("c:\\foo/bar").IsAbsolute());
    CHECK_TRUE(Path::From("//server/share/").IsAbsolute());
    CHECK_FALSE(Path::From("c:foo").IsAbsolute());
    CHECK_FALSE(Path::From("\\\\?").IsAbsolute());
    CHECK_FALSE(Path::From("\\\\server\\").IsAbsolute());
    CHECK_FALSE(Path::From("\\\\?\\c:").IsAbsolute());
    CHECK_FALSE(Path::From("\\\\server\\share").IsAbsolute());
    CHECK_FALSE(Path::From("foo").IsAbsolute());
    CHECK_FALSE(Path::From("/foo").IsAbsolute());
}
#else
TEST_CASE(is_absolute_unix) {
    CHECK_TRUE(Path::From("/foo").IsAbsolute());
    CHECK_FALSE(Path::From("c:/foo").IsAbsolute());
    CHECK_FALSE(Path::From("c:\\foo").IsAbsolute());
    CHECK_FALSE(Path::From("\\\\?\\foo").IsAbsolute());
    CHECK_FALSE(Path::From("c:foo").IsAbsolute());
    CHECK_FALSE(Path::From("foo").IsAbsolute());
}
#endif

TEST_CASE(has_extension) {
    CHECK_TRUE(Path::From("foo.bar").HasExtension("bar"));
    CHECK_TRUE(Path::From("foo.bar").HasExtension("BAR"));
    CHECK_TRUE(Path::From("foo.bAr").HasExtension("BaR"));
    CHECK_TRUE(Path::From("foo.bar").HasExtension("bar"));
    CHECK_FALSE(Path::From("foo.bar").HasExtension("baz"));
}

TEST_CASE(file_name) {
    CHECK_EQ_STR(Path::From("foo").FileName(), "foo");
    CHECK_EQ_STR(Path::From("foo" S "bar").FileName(), "bar");
}

TEST_CASE(file_stem) {
    CHECK_EQ_STR(Path::From("foo").FileStem(), "foo");
    CHECK_EQ_STR(Path::From("foo" S "bar").FileStem(), "bar");
    CHECK_EQ_STR(Path::From("foo.ext").FileStem(), "foo");
    CHECK_EQ_STR(Path::From("foo" S "bar.ext").FileStem(), "bar");
}

TEST_CASE(extension) {
    CHECK_EQ_STR(Path::From("foo").Extension(), "");
    CHECK_EQ_STR(Path::From("foo.bar").Extension(), "bar");
    CHECK_EQ_STR(Path::From("foo.bar.baz").Extension(), "baz");
}

TEST_CASE(with_extension) {
    CHECK_EQ_STR(Path::From("foo.bar").WithExtension("").raw, "foo");
    CHECK_EQ_STR(Path::From("foo.bar").WithExtension("baz").raw, "foo.baz");
    CHECK_EQ_STR(Path::From("foo").WithExtension("baz").raw, "foo.baz");
}

TEST_CASE(parent) {
    Path path;
    path = Path::From("foo" S "bar");
    CHECK_EQ_STR(path.Parent().raw, "foo" S);
    path = Path::From("foo" S "bar" S);
    CHECK_EQ_STR(path.Parent().raw, "foo" S);
    path = Path::From(R S "foo" S "bar");
    CHECK_EQ_STR(path.Parent().raw, R S "foo" S);
    path = Path::From(R S "foo");
    CHECK_EQ_STR(path.Parent().raw, R S);

    path = Path::From("");
    CHECK_TRUE(path.Parent().IsEmpty());
    path = Path::From("foo");
    CHECK_TRUE(path.Parent().IsEmpty());
    path = Path::From("foo" S);
    CHECK_TRUE(path.Parent().IsEmpty());
    path = Path::From(R S);
    CHECK_TRUE(path.Parent().IsEmpty());
}

#if defined(WIN32)
TEST_CASE(parent_win32) {
    Path path;
    path = Path::From(U S);
    CHECK_TRUE(path.Parent().IsEmpty());
    // With slashes, or some of each, as Windows takes them: so what a file so
    // named links is found beside it.
    CHECK_EQ_STR(Path::From("C:/foo/bar.slvs").Parent().raw, "C:/foo/");
    CHECK_EQ_STR(Path::From("C:\\foo/bar/").Parent().raw, "C:\\foo/");
    CHECK_EQ_STR(Path::From("//server/share/foo").Parent().raw, "//server/share/");
    CHECK_TRUE(Path::From("C:/").Parent().IsEmpty());
    CHECK_EQ_STR(Path::From("C:/foo/bar.slvs").FileName(), "bar.slvs");
    CHECK_EQ_STR(Path::From("C:/foo/bar.slvs").FileStem(), "bar");
    CHECK_EQ_STR(Path::From("C:/foo/bar.slvs").Parent().Join(Path::From("..\\baz.slvs"))
                     .Expand().raw, "\\\\?\\C:\\baz.slvs");
}
#endif

TEST_CASE(join) {
    Path path;
    path = Path::From("foo");
    CHECK_EQ_STR(path.Join(Path::From("bar")).raw, "foo" S "bar");
    path = Path::From("foo" S);
    CHECK_EQ_STR(path.Join(Path::From("bar")).raw, "foo" S "bar");

    path = Path::From("");
    CHECK_EQ_STR(path.Join(Path::From("bar")).raw, "." S "bar");
    path = Path::From("foo");
    CHECK_EQ_STR(path.Join(Path::From("")).raw, "foo" S);
    path = Path::From("foo");
    CHECK_TRUE(path.Join(Path::From(R S "bar")).IsEmpty());
    path = Path::From("");
    CHECK_EQ_STR(path.Join(Path::From("")).raw, "." S);
}

TEST_CASE(expand) {
    Path path;
    path = Path::From("foo");
    CHECK_EQ_STR(path.Expand().raw, "foo");
    path = Path::From("foo" S "bar");
    CHECK_EQ_STR(path.Expand().raw, "foo" S "bar");
    path = Path::From("foo" S);
    CHECK_EQ_STR(path.Expand().raw, "foo");
    path = Path::From("foo" S ".");
    CHECK_EQ_STR(path.Expand().raw, "foo");
    path = Path::From("foo" S "." S "bar");
    CHECK_EQ_STR(path.Expand().raw, "foo" S "bar");
    path = Path::From("foo" S ".." S "bar");
    CHECK_EQ_STR(path.Expand().raw, "bar");
    path = Path::From("foo" S "..");
    CHECK_EQ_STR(path.Expand().raw, ".");
    path = Path::From(R S "foo" S "..");
    CHECK_EQ_STR(path.Expand().raw, U S);
    path = Path::From(R S);
    CHECK_EQ_STR(path.Expand().raw, U S);

    path = Path::From(R S "..");
    CHECK_TRUE(path.Expand().IsEmpty());
    path = Path::From(R S ".." S "foo");
    CHECK_TRUE(path.Expand().IsEmpty());
    path = Path::From("..");
    CHECK_TRUE(path.Expand().IsEmpty());
}

#if defined(WIN32)
TEST_CASE(expand_win32) {
    Path path;
    path = Path::From(R S "foo");
    CHECK_EQ_STR(path.Expand().raw, U S "foo");
    path = Path::From(U S "foo");
    CHECK_EQ_STR(path.Expand().raw, U S "foo");
    // With slashes, or some of each, as Windows takes them.
    path = Path::From("C:/foo/bar");
    CHECK_EQ_STR(path.Expand().raw, U S "foo" S "bar");
    path = Path::From("C:\\foo/../bar/baz");
    CHECK_EQ_STR(path.Expand().raw, U S "bar" S "baz");
    path = Path::From("//server/share/foo");
    CHECK_EQ_STR(path.Expand().raw, "\\\\server\\share\\foo");
    path = Path::From("foo/bar");
    CHECK_EQ_STR(path.Expand().raw, "foo" S "bar");
}

// A file named with slashes, as a tool or the command line may name it,
// written and read.
TEST_CASE(a_file_named_with_slashes_win32) {
    const char *temp = getenv("TEMP");
    CHECK_TRUE(temp != NULL);
    std::string dir = temp;
    for(char &c : dir) {
        if(c == '\\') c = '/';
    }
    Path file = Path::From(dir + "/slvs_path_test.txt");
    CHECK_TRUE(Platform::WriteFile(file, "written"));
    std::string read;
    CHECK_TRUE(Platform::ReadFile(file, &read));
    CHECK_EQ_STR(read, "written");
    Platform::RemoveFile(file);
    CHECK_FALSE(Platform::FileExists(file));
}

// A file the same file, however Windows takes its name: with slashes or
// backslashes, in either case, and with or without the \\?\ of a long path.
TEST_CASE(equals_however_named_win32) {
    CHECK_TRUE(Path::From("C:/foo/bar.slvs").Equals(Path::From("C:\\foo\\bar.slvs")));
    CHECK_TRUE(Path::From("c:/Foo\\BAR.slvs").Equals(Path::From("C:\\foo/bar.slvs")));
    CHECK_TRUE(Path::From("\\\\?\\C:\\foo\\bar.slvs").Equals(Path::From("C:/foo/bar.slvs")));
    CHECK_FALSE(Path::From("C:/foo/bar.slvs").Equals(Path::From("C:/foo/baz.slvs")));
    CHECK_FALSE(Path::From("C:/foo/bar.slvs").Equals(Path::From("D:/foo/bar.slvs")));
    // Not a drive's, after \\?\: as it is.
    CHECK_FALSE(Path::From("\\\\?\\UNC\\host\\a").Equals(Path::From("UNC\\host\\a")));
}

// A file to open named in full, as the open dialog names it.
TEST_CASE(in_full_win32) {
    CHECK_EQ_STR(SolveSpaceUI::InFull(Path::From("C:/foo/./bar/../a.slvs")).raw,
                 "C:\\foo\\a.slvs");
    CHECK_EQ_STR(SolveSpaceUI::InFull(Path::From("C:\\foo\\a.slvs")).raw, "C:\\foo\\a.slvs");
    Path cwd = SolveSpaceUI::InFull(Path::CurrentDirectory());
    CHECK_EQ_STR(SolveSpaceUI::InFull(Path::From("foo/a.slvs")).raw,
                 cwd.raw + "\\foo\\a.slvs");
}

// Opened as named with slashes, and then as named with backslashes: one file
// in the recent list, not two.
TEST_CASE(recent_once_however_named_win32) {
    std::vector<Path> was = SS.recentFiles;
    SS.recentFiles.clear();
    SS.AddToRecentList(Path::From("C:/foo/a.slvs"));
    SS.AddToRecentList(Path::From("C:/foo/b.slvs"));
    SS.AddToRecentList(Path::From("C:\\foo\\A.slvs"));
    CHECK_TRUE(SS.recentFiles.size() == 2);
    CHECK_EQ_STR(SS.recentFiles[0].raw, "C:\\foo\\A.slvs");
    CHECK_EQ_STR(SS.recentFiles[1].raw, "C:/foo/b.slvs");
    SS.recentFiles = was;
}
#endif

TEST_CASE(expand_from_cwd) {
    Path cwd = Path::CurrentDirectory().Expand();

    Path path;
    path = Path::From(R S "foo");
    CHECK_EQ_STR(path.Expand(/*fromCurrentDirectory=*/true).raw,
                 U S "foo");
    path = Path::From("foo" S "bar");
    CHECK_EQ_STR(path.Expand(/*fromCurrentDirectory=*/true).raw,
                 cwd.raw + S "foo" S "bar");
    path = Path::From(".." S "bar");
    CHECK_EQ_STR(path.Expand(/*fromCurrentDirectory=*/true).raw,
                 cwd.Parent().raw + "bar");
}

TEST_CASE(relative_to) {
    Path base;
    base = Path::From(R S "foo" S "bar");
    CHECK_EQ_STR(Path::From(R S "foo").RelativeTo(base).raw,
                 "..");
    base = Path::From(R S "foo" S "bar");
    CHECK_EQ_STR(Path::From(R S "foo" S "baz").RelativeTo(base).raw,
                 ".." S "baz");
    base = Path::From(R S "foo" S "bar");
    CHECK_EQ_STR(Path::From(R S "foo" S "bar" S "quux").RelativeTo(base).raw,
                 "quux");
    base = Path::From(R S "foo" S "bar");
    CHECK_EQ_STR(Path::From(R S "foo" S "bar").RelativeTo(base).raw,
                 ".");

    base = Path::From("foo");
    CHECK_TRUE(Path::From(R S "foo" S "bar").RelativeTo(base).IsEmpty());
    base = Path::From(R S "foo" S "bar");
    CHECK_TRUE(Path::From("foo").RelativeTo(base).IsEmpty());
}

#if defined(WIN32)
TEST_CASE(relative_to_win32) {
    Path base;
    base = Path::From("C:\\foo");
    CHECK_EQ_STR(Path::From("\\\\?\\C:\\bar").RelativeTo(base).raw,
                 "..\\bar");
    base = Path::From("C:\\foo");
    CHECK_EQ_STR(Path::From("c:\\FOO").RelativeTo(base).raw,
                 ".");

    base = Path::From("C:\\foo");
    CHECK_TRUE(Path::From("D:\\bar").RelativeTo(base).IsEmpty());
    CHECK_TRUE(Path::From("\\\\server\\share\\bar").RelativeTo(base).IsEmpty());
}
#elif defined(__APPLE__)
TEST_CASE(relative_to_apple) {
    Path base;
    base = Path::From("/users/foo");
    CHECK_EQ_STR(Path::From("/Users/FOO").RelativeTo(base).raw,
                 ".");
}
#else
TEST_CASE(relative_to_unix) {
    Path base;
    base = Path::From("/users/foo");
    CHECK_EQ_STR(Path::From("/Users/FOO").RelativeTo(base).raw,
                 "../../Users/FOO");
}
#endif

TEST_CASE(from_portable) {
    CHECK_EQ_STR(Path::FromPortable("foo/bar").raw, "foo" S "bar");
}

TEST_CASE(to_portable) {
    CHECK_EQ_STR(Path::From("foo" S "bar").ToPortable(), "foo/bar");
}
