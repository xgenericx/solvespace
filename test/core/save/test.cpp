#include <algorithm>
#include <chrono>
#include <climits>
#include <functional>
#include <random>
#include "solvespace.h"
#include "bridge.h"

#include "harness.h"
#if defined(WIN32)
#   include <windows.h>
#else
#   include <unistd.h>
#endif
#include "../bridge/bridgetest.h"

// Saving: what's written, and how long it takes on a large sketch.

static double MsSince(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t)
        .count();
}

static std::string Quoted(const Platform::Path &path) {
    std::string quoted = "\"";
    for(char ch : path.raw) {
        if(ch == '"' || ch == '\\') quoted += '\\';
        quoted += ch;
    }
    return quoted + "\"";
}

static std::string HashIn(const std::string &answer) {
    size_t at = answer.find("\"hash\": \"");
    return (at == std::string::npos) ? "" : answer.substr(at + 9, 16);
}

//-----------------------------------------------------------------------------
// Numbers, as a file has them, written exactly as printf writes them: of
// those that are hard to, and of many others, so many as SAVE_NUMBERS says,
// if it's given.
//-----------------------------------------------------------------------------

static int mismatches;

static void Compare(double v) {
    std::string fixed, general, twelve;
    AppendFixed(&fixed, v, 20);
    AppendGeneral(&general, v, 17);
    AppendGeneral(&twelve, v, 12);
    bool same = fixed == ssprintf("%.20f", v) && general == ssprintf("%.17g", v) &&
                twelve == ssprintf("%.12g", v);
    if(!same && mismatches++ < 10) {
        fprintf(stderr, "  %a: %s %s %s, not %s %s %s\n", v, fixed.c_str(),
                general.c_str(), twelve.c_str(), ssprintf("%.20f", v).c_str(),
                ssprintf("%.17g", v).c_str(), ssprintf("%.12g", v).c_str());
    }
}

static double FromBits(uint64_t bits) {
    double v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

// One of n, in each of the ways numbers are hard to write: any at all; those
// written quickly, below 2^64 and above 2^-120; with few digits, as typed; and
// exactly halfway between two of twenty places, or of 17 or 12 digits.
static double Hard(std::mt19937_64 &random, uint64_t i) {
    uint64_t r = random();
    switch(i % 6) {
        case 0: return FromBits(r);
        case 1: {
            uint64_t exponent = 1023 - 121 + (r >> 52) % 186;
            return FromBits((r & 0x800fffffffffffffull) | (exponent << 52));
        }
        case 2: {
            double v = (double)(int64_t)(r % 2000000001) - 1e9;
            static const double scale[] = { 1, 10, 100, 1e3, 1e4, 1e6, 1e9, 1e12 };
            return v / scale[(r >> 40) % 8];
        }
        case 3: {
            // Odd, over 2^21: twenty-one places, the last a five.
            uint64_t m = ((r >> 11) | 1) & ((1ull << 53) - 1);
            return ldexp((double)m, -21) * ((r & 1) ? -1 : 1);
        }
        default: {
            // Some whole number, and an odd number of 2^-k after it, for as
            // many digits in all as one more than 17 or 12: a five after them.
            int digits = 1 + (int)(r % 6), all = (i % 6 == 4) ? 18 : 13;
            int k = all - digits;
            uint64_t whole = 1;
            for(int d = 1; d < digits; d++) whole *= 10;
            whole += (r >> 8) % (whole * 9);
            uint64_t odd = (((r >> 32) << 1) | 1) & ((1ull << k) - 1);
            return ldexp((double)((whole << k) | odd), -k);
        }
    }
}

TEST_CASE(numbers_written_as_printf_writes_them) {
    mismatches = 0;
    std::vector<double> hard = {
        0.0, -0.0, 0.1, -0.1, 0.5, 1, -1, 1.5, 2.5, 9.5, 0.125, 1.0 / 3, 2.0 / 3, 100,
        1e-300, -1e-300, 1e300, 4.9406564584124654e-324, 2.2250738585072009e-308,
        2.2250738585072014e-308, 1.7976931348623157e308, 1e-20, 5e-21, 4.9999999999e-21,
        5.0000000001e-21, 1e-5, 1e-4, 0.0001, 0.00001234, 1e15, 1e16, 1e17, 1e18, 1e19,
        1e20, 1e21, 123456789012345678.0, 9007199254740991.0, 9007199254740992.0,
        9007199254740993.0, 0.99999999999999989, 0.999999999999999, 99999999999999999.0,
        999999999999.5, 99999999999.95, 3.99999999999999778, 4, 1e-9, 1e-10, 1.5e-9,
        INFINITY, -INFINITY, NAN, ldexp(1, 63), ldexp(1, 64), ldexp(1, 64) - 2048,
        -ldexp(1, 64) + 2048, ldexp(1, -21), ldexp(3, -21), ldexp(1, -67), ldexp(1, -68),
        ldexp(1, -120), ldexp(1, -121), ldexp(1, -122), ldexp(1, -1074),
    };
    for(int k = -1074; k < 1024; k++) {
        double p = ldexp(1, k);
        for(double v : { p, nextafter(p, 0), nextafter(p, INFINITY), -p }) hard.push_back(v);
    }
    for(int e = -320; e <= 308; e++) {
        double p = pow(10, e);
        for(double v : { p, nextafter(p, 0), nextafter(p, INFINITY), 5 * p, 9.5 * p }) {
            hard.push_back(v);
        }
    }
    for(double v : hard) Compare(v);
    CHECK_TRUE(mismatches == 0);

    const char *many = getenv("SAVE_NUMBERS");
    uint64_t n = many ? strtoull(many, NULL, 10) : 120000;
    std::mt19937_64 random(20261209);
    auto started = std::chrono::steady_clock::now();
    for(uint64_t i = 0; i < n; i++) Compare(Hard(random, i));
    if(many) fprintf(stderr, "  %llu more in %.0f ms\n", (unsigned long long)n,
                     MsSince(started));
    CHECK_TRUE(mismatches == 0);

    // And to fewer places, and digits, as they're asked for.
    for(double v : { 0.1, 2.5, 0.125, 1e-7, 123.456, -0.0, 1e15 + 0.5, ldexp(5, -4) }) {
        for(int p = 1; p <= 20; p++) {
            std::string fixed;
            AppendFixed(&fixed, v, p);
            CHECK_EQ_STR(fixed, ssprintf("%.*f", p, v));
        }
        for(int p = 0; p <= 18; p++) {
            std::string general;
            AppendGeneral(&general, v, p);
            CHECK_EQ_STR(general, ssprintf("%.*g", p, v));
        }
    }
}

TEST_CASE(formats_written_as_printf_writes_them) {
    std::string s;
    ssappendf(&s, "%d %d %d %d %d|", 0, -1, 42, INT_MAX, INT_MIN);
    ssappendf(&s, "%08x %08x %08x %x %x|", 0u, 0xffffffffu, 0xabcu, 0u, 0x80000000u);
    ssappendf(&s, "%s=%c%%|%5d|%05d|%3s|", "Group.name", 'x', -42, -42, "a");
    ssappendf(&s, "%.20f %20.20f %.17g %.12g %f %g", 0.1, -2.5, 0.1, 1e-5, 1.5, 1e-5);
    CHECK_EQ_STR(s, ssprintf("%d %d %d %d %d|", 0, -1, 42, INT_MAX, INT_MIN) +
                    ssprintf("%08x %08x %08x %x %x|", 0u, 0xffffffffu, 0xabcu, 0u, 0x80000000u) +
                    ssprintf("%s=%c%%|%5d|%05d|%3s|", "Group.name", 'x', -42, -42, "a") +
                    ssprintf("%.20f %20.20f %.17g %.12g %f %g", 0.1, -2.5, 0.1, 1e-5, 1.5,
                             1e-5));
}

//-----------------------------------------------------------------------------
// The fingerprint: of what's open, in memory; the same for a snapshot of it,
// saved anywhere, and what's loaded from that; never by saving it over the
// sketch, nor what it links.
//-----------------------------------------------------------------------------

static Platform::Path OutPath(Test::Helper *helper, const char *name) {
    return helper->GetAssetPath(__FILE__, name, "out");
}

TEST_CASE(fingerprint_of_what_shows_a_file_on_another_volume) {
    CHECK_LOAD("../bridge/two_points.slvs");
    InEnglish();
    std::string before = HashIn(SS.bridge.Answer("1 fingerprint"));
    CHECK_TRUE(before.size() == 16);
    // As an image on a share, and a sketch linked from it, neither of which
    // a file here can say where it is relative to itself.
    Request *last = NULL;
    for(Request &r : SK.request) last = &r;
    last->file = Platform::Path::From("\\\\nowhere\\share\\picture.png");
    SK.GetGroup(SS.GW.activeGroup)->linkFile =
        Platform::Path::From("\\\\nowhere\\share\\part.slvs");
    std::string after = HashIn(SS.bridge.Answer("2 fingerprint"));
    CHECK_TRUE(after.size() == 16 && after != before);
    // Nor can a file be saved here, as it's said.
    Platform::Path copy = OutPath(helper, "two_points.slvs");
    Platform::RemoveFile(copy);
    std::string snapshot = SS.bridge.Answer("3 snapshot " + Quoted(copy));
    CHECK_TRUE(Has(snapshot, "\"ok\": false"));
    CHECK_FALSE(SS.SaveToFile(copy));
    CHECK_FALSE(FileExists(copy));
}

TEST_CASE(fingerprint_of_a_snapshot_elsewhere_with_what_it_links) {
    CHECK_LOAD("../../group/link/normal.slvs");
    InEnglish();
    std::string hash = HashIn(SS.bridge.Answer("1 fingerprint"));
    Platform::Path copy = OutPath(helper, "linked.slvs");
    Platform::RemoveFile(copy);
    std::string snapshot = SS.bridge.Answer("2 snapshot " + Quoted(copy));
    CHECK_TRUE(Has(snapshot, "\"ok\": true"));
    CHECK_EQ_STR(HashIn(snapshot), hash);
    std::string saved;
    CHECK_TRUE(ReadFile(copy, &saved));
    CHECK_TRUE(Has(saved, "Group.impFileRel=../../group/link/rect_v20.slvs\n"));
    CHECK_TRUE(SS.LoadFromFile(copy));
    SS.AfterNewFile();
    CHECK_EQ_STR(HashIn(SS.bridge.Answer("3 fingerprint")), hash);
    Platform::RemoveFile(copy);
}

TEST_CASE(fingerprint_of_what_is_nothing_to_within_1e9) {
    CHECK_LOAD("../bridge/two_points.slvs");
    InEnglish();
    // Saved as 0.00000000000000000000, and loaded as nothing, which isn't.
    SK.GetConstraint(hConstraint{ 1 })->maxSpeed = 1e-25;
    std::string hash = HashIn(SS.bridge.Answer("1 fingerprint"));
    Platform::Path copy = OutPath(helper, "two_points.slvs");
    Platform::RemoveFile(copy);
    std::string snapshot = SS.bridge.Answer("2 snapshot " + Quoted(copy));
    CHECK_EQ_STR(HashIn(snapshot), hash);
    CHECK_TRUE(SS.LoadFromFile(copy));
    SS.AfterNewFile();
    CHECK_TRUE(SK.GetConstraint(hConstraint{ 1 })->maxSpeed == 0);
    CHECK_EQ_STR(HashIn(SS.bridge.Answer("3 fingerprint")), hash);
    Platform::RemoveFile(copy);
}

TEST_CASE(fingerprint_of_a_dimension_style_not_where_its_label_is) {
    CHECK_LOAD("../bridge/two_points.slvs");
    InEnglish();
    std::string hash = HashIn(SS.bridge.Answer("1 fingerprint"));
    Constraint *c = SK.GetConstraint(hConstraint{ 1 });
    c->disp.offset = c->disp.offset.Plus(Vector{ 3, 4, 5 });
    CHECK_EQ_STR(HashIn(SS.bridge.Answer("2 fingerprint")), hash);
    c->disp.style = hStyle{ Style::FIRST_CUSTOM };
    CHECK_TRUE(HashIn(SS.bridge.Answer("3 fingerprint")) != hash);
}

TEST_CASE(snapshot_not_over_the_sketch_nor_what_it_links) {
    CHECK_LOAD("../bridge/two_points.slvs");
    InEnglish();
    Platform::Path sketch = OutPath(helper, "sketch.slvs"),
                   part   = OutPath(helper, "part.slvs");
    // And what the part links, as a linked sketch, which this one doesn't
    // read, but its own file's the user's too.
    Platform::Path grand = OutPath(helper, "grand.slvs"), other = OutPath(helper, "other.slvs"),
                   fresh = OutPath(helper, "fresh.slvs");
    CHECK_TRUE(SS.SaveToFile(sketch));
    CHECK_TRUE(SS.SaveToFile(grand));
    std::string partText;
    CHECK_TRUE(ReadFile(grand, &partText));
    CHECK_TRUE(WriteFile(part, partText + "Group.impFileRel=" + grand.FileName() + "\n"));
    CHECK_TRUE(SS.SaveToFile(other));
    Platform::RemoveFile(fresh);
    CHECK_TRUE(SS.LoadFromFile(sketch));
    SS.AfterNewFile();
    SS.saveFile = sketch;
    SK.GetGroup(SS.GW.activeGroup)->linkFile = part;
    std::string was, wasPart, wasGrand, wasOther;
    CHECK_TRUE(ReadFile(sketch, &was) && ReadFile(part, &wasPart) &&
               ReadFile(grand, &wasGrand) && ReadFile(other, &wasOther));
    // As it's named, or as Windows has it in another case, or by another way
    // there; or as the same file's named otherwise: by a link to it, by its
    // short name, as a stream of it, or with a dot or a space after it.
    std::vector<Platform::Path> overs = { sketch, part, grand };
    std::string upper = sketch.raw;
#if defined(WIN32)
    std::transform(upper.begin(), upper.end(), upper.begin(), ::toupper);
#endif
    overs.push_back(Platform::Path::From(upper));
    overs.push_back(sketch.Parent().Join("..").Join("save").Join(sketch.FileName()));
    Platform::Path linked = OutPath(helper, "linked.slvs");
    Platform::RemoveFile(linked);
#if defined(WIN32)
    if(CreateHardLinkW(Platform::Widen(linked.raw).c_str(), Platform::Widen(sketch.raw).c_str(),
                       NULL)) {
        overs.push_back(linked);
    }
    std::wstring shortName(1024, L'\0');
    DWORD length = GetShortPathNameW(Platform::Widen(sketch.raw).c_str(), &shortName[0],
                                     (DWORD)shortName.size());
    if(length > 0 && length < shortName.size()) {
        shortName.resize(length);
        overs.push_back(Platform::Path::From(Platform::Narrow(shortName)));
    }
    overs.push_back(Platform::Path::From(sketch.raw + "::$DATA"));
    overs.push_back(Platform::Path::From(sketch.raw + "."));
    overs.push_back(Platform::Path::From(sketch.raw + " "));
#else
    if(symlink(sketch.raw.c_str(), linked.raw.c_str()) == 0) overs.push_back(linked);
#endif
    for(const Platform::Path &over : overs) {
        for(const char *overwrite : { "", " overwrite" }) {
            std::string answer = SS.bridge.Answer("1 snapshot " + Quoted(over) + overwrite);
            CHECK_TRUE(Has(answer, "\"ok\": false"));
            CHECK_TRUE(Has(answer, "no snapshot: won't write"));
        }
    }
    // Nor over another file that's there, unless it's to be overwritten; and
    // one that isn't needs nothing.
    std::string answer = SS.bridge.Answer("2 snapshot " + Quoted(other));
    CHECK_TRUE(Has(answer, "\"ok\": false"));
    CHECK_TRUE(Has(answer, "which is there already, unless told to overwrite it"));
    std::string isOther;
    CHECK_TRUE(ReadFile(other, &isOther) && isOther == wasOther);
    CHECK_TRUE(Has(SS.bridge.Answer("3 snapshot " + Quoted(other) + " overwrite"),
                   "\"ok\": true"));
    CHECK_TRUE(ReadFile(other, &isOther) && isOther != wasOther);
    CHECK_TRUE(Has(SS.bridge.Answer("4 snapshot " + Quoted(fresh)), "\"ok\": true"));
    CHECK_TRUE(FileExists(fresh));
    std::string is, isPart, isGrand;
    CHECK_TRUE(ReadFile(sketch, &is) && ReadFile(part, &isPart) && ReadFile(grand, &isGrand));
    CHECK_TRUE(is == was && isPart == wasPart && isGrand == wasGrand);
    SS.saveFile = {};
    for(const Platform::Path &file : { linked, sketch, part, grand, other, fresh }) {
        Platform::RemoveFile(file);
    }
}

// A screenshot is a picture, and written only where a snapshot would be: not
// over the sketch, nor what it shows, nor what's there, though it's empty, as
// a temporary file just made is, unless it's to be overwritten.
TEST_CASE(screenshot_only_a_png_where_a_snapshot_would_be) {
    CHECK_LOAD("../bridge/two_points.slvs");
    InEnglish();
    Windows windows;
    Platform::Path sketch = OutPath(helper, "shot.slvs"), shown = OutPath(helper, "shown.png"),
                   png = OutPath(helper, "shot.png"), upper = OutPath(helper, "upper.PNG"),
                   empty = OutPath(helper, "empty.png");
    for(const Platform::Path &file : { png, upper }) Platform::RemoveFile(file);
    CHECK_TRUE(SS.SaveToFile(sketch));
    CHECK_TRUE(WriteFile(shown, "the picture shown"));
    CHECK_TRUE(WriteFile(empty, ""));
    SS.saveFile = sketch;
    SK.GetGroup(SS.GW.activeGroup)->linkFile = shown;
    std::string was;
    CHECK_TRUE(ReadFile(sketch, &was));
    for(const char *overwrite : { "", " overwrite" }) {
        std::string answer = SS.bridge.Answer("1 screenshot " + Quoted(sketch) + overwrite);
        CHECK_TRUE(Has(answer, "\"error\": \"no screenshot: "));
        CHECK_TRUE(Has(answer, "shot.out.slvs isn't a .png"));
        answer = SS.bridge.Answer("2 screenshot " + Quoted(shown) + overwrite);
        CHECK_TRUE(Has(answer, "\"error\": \"no screenshot: won't write over "));
        CHECK_TRUE(Has(answer, "which is the sketch, or what it links or shows"));
    }
    std::string is, isShown;
    CHECK_TRUE(ReadFile(sketch, &is) && is == was);
    CHECK_TRUE(ReadFile(shown, &isShown) && isShown == "the picture shown");
    // A new one, in any case, is written; and then, as one that's there, it's
    // written over only if it's to be.
    CHECK_TRUE(Has(SS.bridge.Answer("3 screenshot " + Quoted(png) + " 40x30"), "\"ok\": true"));
    CHECK_TRUE(Has(SS.bridge.Answer("4 screenshot " + Quoted(upper)), "\"ok\": true"));
    CHECK_TRUE(FileExists(png) && FileExists(upper));
    CHECK_TRUE(Has(SS.bridge.Answer("5 screenshot " + Quoted(png)),
                   "which is there already, unless told to overwrite it"));
    CHECK_TRUE(Has(SS.bridge.Answer("6 screenshot " + Quoted(png) + " 40x30 fit overwrite"),
                   "\"ok\": true"));
    CHECK_TRUE(Has(SS.bridge.Answer("7 screenshot " + Quoted(empty)), "there already"));
    CHECK_TRUE(Has(SS.bridge.Answer("8 screenshot " + Quoted(empty) + " overwrite"),
                   "\"ok\": true"));
    std::string picture;
    CHECK_TRUE(ReadFile(empty, &picture) && picture.compare(1, 3, "PNG") == 0);
    CHECK_TRUE(Has(SS.bridge.Answer("9 screenshot " + Quoted(png) + " overwrite 40x30"),
                   "screenshot <path> [<width>x<height>] [fit] [overwrite]"));
    SS.saveFile = {};
    for(const Platform::Path &file : { sketch, shown, png, upper, empty }) {
        Platform::RemoveFile(file);
    }
}

// Save As, or an export, saves only where a snapshot would be written, but
// that Save As may save over the sketch's own file; otherwise the dialog's
// cancelled, saying why. A dialog to open a file takes any.
TEST_CASE(saved_as_only_where_a_snapshot_would_be) {
    CHECK_LOAD("../bridge/two_points.slvs");
    InEnglish();
    Windows windows;
    Platform::Path sketch = OutPath(helper, "asm.slvs"), part = OutPath(helper, "asm_part.slvs"),
                   other = OutPath(helper, "asm_other.slvs"),
                   fresh = OutPath(helper, "asm_fresh.slvs");
    CHECK_TRUE(SS.SaveToFile(part));
    CHECK_TRUE(WriteFile(other, "another file"));
    Platform::RemoveFile(fresh);
    SK.GetGroup(SS.GW.activeGroup)->linkFile = part;
    CHECK_TRUE(SS.SaveToFile(sketch));
    SS.saveFile = sketch;
    std::string wasPart;
    CHECK_TRUE(ReadFile(part, &wasPart));
    auto saveAs = [&](const Platform::Path &to, const char *overwrite) {
        SS.bridge.Answer("1 answer-next file " + Quoted(to) + overwrite);
        return SS.bridge.Answer("2 command save-as");
    };
    for(const char *overwrite : { "", " overwrite" }) {
        std::string answer = saveAs(part, overwrite);
        CHECK_TRUE(Has(answer, "-> cancel: won't write over "));
        CHECK_TRUE(Has(answer, "which is the sketch, or what it links or shows"));
        CHECK_FALSE(Has(answer, "not taken"));
        CHECK_TRUE(SS.saveFile.Equals(sketch));
    }
    std::string isPart, isOther;
    CHECK_TRUE(ReadFile(part, &isPart) && isPart == wasPart);
    std::string answer = saveAs(other, "");
    CHECK_TRUE(Has(answer, "-> cancel: won't write over "));
    CHECK_TRUE(Has(answer, "which is there already, unless told to overwrite it"));
    CHECK_TRUE(ReadFile(other, &isOther) && isOther == "another file");
    CHECK_TRUE(SS.saveFile.Equals(sketch));
    CHECK_FALSE(Has(saveAs(other, " overwrite"), "cancel"));
    CHECK_TRUE(ReadFile(other, &isOther) && isOther != "another file");
    CHECK_TRUE(SS.saveFile.Equals(other));
    SS.saveFile = sketch;
    CHECK_FALSE(Has(saveAs(fresh, ""), "cancel"));
    CHECK_TRUE(FileExists(fresh) && SS.saveFile.Equals(fresh));
    SS.saveFile = sketch;
    SS.unsaved = true;
    CHECK_FALSE(Has(saveAs(sketch, ""), "cancel"));
    CHECK_TRUE(SS.saveFile.Equals(sketch) && !SS.unsaved);
    // But an export isn't to the sketch's own file.
    std::string was;
    CHECK_TRUE(ReadFile(sketch, &was));
    SS.bridge.Answer("3 answer-next file " + Quoted(sketch) + " overwrite");
    answer = SS.bridge.Answer("4 command export-triangle-mesh");
    CHECK_TRUE(Has(answer, "-> cancel: won't write over "));
    std::string is;
    CHECK_TRUE(ReadFile(sketch, &is) && is == was);
    // And what's opened, as what's linked, is anything.
    int groups = SK.groupOrder.n;
    SS.bridge.Answer("5 answer-next file " + Quoted(part));
    answer = SS.bridge.Answer("6 command link-assemble");
    CHECK_FALSE(Has(answer, "cancel"));
    CHECK_TRUE(SK.groupOrder.n == groups + 1);
    SS.saveFile = {};
    for(const Platform::Path &file : { sketch, part, other, fresh }) Platform::RemoveFile(file);
}

// What serve's told to protect, as a sandbox is told of the user's own file,
// which it's a copy of, isn't written, though it's to be overwritten: by a
// snapshot, nor as the file chosen to save to, by an export or Save As,
// though it's the sketch's own; as it's named, nor as it's named otherwise.
TEST_CASE(what_it_linked_as_served_stays_protected_though_unlinked) {
    CHECK_LOAD("../bridge/two_points.slvs");
    InEnglish();
    Windows windows;
    Platform::Path sketch = OutPath(helper, "served.slvs"),
                   part = OutPath(helper, "served_part.slvs");
    CHECK_TRUE(SS.SaveToFile(part));
    SK.GetGroup(SS.GW.activeGroup)->linkFile = part;
    CHECK_TRUE(SS.SaveToFile(sketch));
    SS.saveFile = sketch;
    std::vector<Platform::Path> was = ForTool::protectedFiles;
    ForTool::protectedFiles.clear();
    ForTool::ProtectWhatItLinks();
    // The link dropped, as a tool may in a sandbox: the part's still kept.
    SK.GetGroup(SS.GW.activeGroup)->linkFile = Platform::Path();
    std::string answer = SS.bridge.Answer("1 snapshot " + Quoted(part) + " overwrite");
    ForTool::protectedFiles = was;
    CHECK_TRUE(Has(answer, "which serve was told to protect"));
    std::string is;
    CHECK_TRUE(ReadFile(part, &is) && is.find("Group.") != std::string::npos);
}

TEST_CASE(not_over_what_serve_protects) {
    CHECK_LOAD("../bridge/two_points.slvs");
    InEnglish();
    Windows windows;
    Platform::Path live = OutPath(helper, "live.slvs"), copy = OutPath(helper, "live_copy.slvs"),
                   linked = OutPath(helper, "live_link.slvs");
    Platform::RemoveFile(linked);
    CHECK_TRUE(WriteFile(live, "the user's sketch"));
    CHECK_TRUE(SS.SaveToFile(copy));
    SS.saveFile = copy;
    ForTool::protectedFiles = { live };
    std::vector<Platform::Path> overs = { live };
#if defined(WIN32)
    std::string upper = live.raw;
    std::transform(upper.begin(), upper.end(), upper.begin(), ::toupper);
    overs.push_back(Platform::Path::From(upper));
    if(CreateHardLinkW(Platform::Widen(linked.raw).c_str(), Platform::Widen(live.raw).c_str(),
                       NULL)) {
        overs.push_back(linked);
    }
#else
    if(symlink(live.raw.c_str(), linked.raw.c_str()) == 0) overs.push_back(linked);
#endif
    for(const Platform::Path &over : overs) {
        std::string answer = SS.bridge.Answer("1 snapshot " + Quoted(over) + " overwrite");
        CHECK_TRUE(Has(answer, "\"error\": \"no snapshot: won't write over "));
        CHECK_TRUE(Has(answer, "which serve was told to protect"));
        for(const char *command : { "save-as", "export-triangle-mesh" }) {
            SS.bridge.Answer("2 answer-next file " + Quoted(over) + " overwrite");
            answer = SS.bridge.Answer(std::string("3 command ") + command);
            CHECK_TRUE(Has(answer, "-> cancel: won't write over "));
            CHECK_TRUE(Has(answer, "which serve was told to protect"));
        }
    }
    std::string is;
    CHECK_TRUE(ReadFile(live, &is) && is == "the user's sketch");
    CHECK_TRUE(SS.saveFile.Equals(copy));
    // Nor the sketch's own file, protected, by Save As, as it otherwise may.
    ForTool::protectedFiles = { copy };
    SS.bridge.Answer("4 answer-next file " + Quoted(copy));
    CHECK_TRUE(Has(SS.bridge.Answer("5 command save-as"), "which serve was told to protect"));
    // And, with nothing protected, what's there is written over, told to be.
    ForTool::protectedFiles.clear();
    CHECK_TRUE(Has(SS.bridge.Answer("6 snapshot " + Quoted(live) + " overwrite"),
                   "\"ok\": true"));
    SS.saveFile = {};
    for(const Platform::Path &file : { linked, live, copy }) Platform::RemoveFile(file);
}

// What an export writes beside the file a tool chose for it is held to what
// the file is: an OBJ's materials, and a trajectory's plots, not over the
// sketch, nor what it links or shows, nor what's there unless the file was
// to be written over; and an analysis not into a set's folder that has
// files in it unless the page was, nor over what it links or shows there.
TEST_CASE(exported_beside_only_where_the_file_may_be) {
    CHECK_LOAD("../bridgemotion/blend_demo.slvs");
    InEnglish();
    Windows windows;
    Platform::Path obj = OutPath(helper, "beside.obj"), mtl = obj.WithExtension("mtl"),
                   csv = OutPath(helper, "beside.csv"), svg = csv.WithExtension("svg"),
                   page = OutPath(helper, "beside.html"),
                   dir = page.Parent().Join("1 main"), kept = dir.Join("kept.png");
    for(const Platform::Path &file : { obj, csv, page }) Platform::RemoveFile(file);
    CHECK_TRUE(WriteFile(mtl, "materials"));
    CHECK_TRUE(WriteFile(svg, "plots"));
    CHECK_TRUE(Platform::MakeDirectory(dir));
    CHECK_TRUE(WriteFile(kept, "kept"));
    auto exported = [&](const Platform::Path &to, const char *overwrite, const char *how) {
        SS.bridge.Answer("1 answer-next file " + Quoted(to) + overwrite);
        return SS.bridge.Answer(std::string("2 ") + how);
    };
    const char *mesh = "command export-triangle-mesh",
               *table = "click motion \"[table and plots]\"",
               *analysis = "click motion \"[everything, of the motion set]\"";
    SS.MW.tab = MotionWindow::TAB_OUTPUT;
    SS.MW.Show();
    std::string answer = exported(obj, "", mesh);
    CHECK_TRUE(Has(answer, "\"error\": \"no mesh exported: won't write over "));
    CHECK_TRUE(Has(answer, "beside.out.mtl, which is there already, unless told to "
                           "overwrite it"));
    answer = exported(csv, "", table);
    CHECK_TRUE(Has(answer, "\"error\": \"no trajectory exported: won't write over "));
    CHECK_TRUE(Has(answer, "beside.out.svg, which is there already"));
    SS.MW.tab = MotionWindow::TAB_OUTPUT;
    answer = exported(page, "", analysis);
    CHECK_TRUE(Has(answer, "\"error\": \"no analysis exported: won't write into "));
    CHECK_TRUE(Has(answer, "1 main, which has files in it already, unless told to "
                           "overwrite them"));
    // Nor, told to, over what the sketch links or shows.
    Group *g = SK.GetGroup(SS.GW.activeGroup);
    std::string link = g->linkFile.raw;
    for(const Platform::Path &shown : { mtl, svg, kept }) {
        SK.GetGroup(SS.GW.activeGroup)->linkFile = shown;
        SS.MW.tab = MotionWindow::TAB_OUTPUT;
        answer = exported(shown.Equals(mtl) ? obj : shown.Equals(svg) ? csv : page,
                          " overwrite", shown.Equals(mtl) ? mesh :
                                        shown.Equals(svg) ? table : analysis);
        CHECK_TRUE(Has(answer, "which is the sketch, or what it links or shows"));
    }
    SK.GetGroup(SS.GW.activeGroup)->linkFile = Platform::Path::From(link);
    std::string is;
    CHECK_TRUE(ReadFile(mtl, &is) && is == "materials");
    CHECK_TRUE(ReadFile(svg, &is) && is == "plots");
    CHECK_TRUE(ReadFile(kept, &is) && is == "kept");
    CHECK_FALSE(FileExists(obj) || FileExists(csv) || FileExists(page));
    // But told to, the table, and its plots, are written.
    SS.MW.tab = MotionWindow::TAB_OUTPUT;
    CHECK_TRUE(Has(exported(csv, " overwrite", table), "\"ok\": true"));
    CHECK_TRUE(FileExists(csv) && ReadFile(svg, &is) && is != "plots");
    SS.MW.tab = MotionWindow::TAB_TIMING;
    Platform::RemoveFile(kept);
    Platform::RemoveEmptyDirectory(dir);
    for(const Platform::Path &file : { obj, mtl, csv, svg, page }) Platform::RemoveFile(file);
}

// Saved over what's there whole, or not at all: written beside it first, and
// put in its place; or over it, while another program has it open.
TEST_CASE(saved_whole_or_not_at_all) {
    CHECK_LOAD("../bridge/two_points.slvs");
    InEnglish();
    Platform::Path file = OutPath(helper, "whole.slvs");
    CHECK_TRUE(WriteFile(file, "what was there\n"));
    CHECK_TRUE(SS.SaveToFile(file));
    std::string saved;
    CHECK_TRUE(ReadFile(file, &saved));
    CHECK_TRUE(Has(saved, "SolveSpaceREVa") && Has(saved, "AddGroup"));
    CHECK_FALSE(Platform::PathExists(Platform::Path::From(file.raw + ".0.tmp")));
    // While it's open, as by another program.
    CHECK_TRUE(WriteFile(file, "what was there\n"));
    FILE *reader = Platform::OpenFile(file, "rb");
    CHECK_TRUE(reader != NULL);
    CHECK_TRUE(SS.SaveToFile(file));
    if(reader) fclose(reader);
    std::string again;
    CHECK_TRUE(ReadFile(file, &again) && again == saved);
    CHECK_FALSE(Platform::PathExists(Platform::Path::From(file.raw + ".0.tmp")));
    // Into somewhere that's not a file: nothing's left behind.
    Platform::Path dir = OutPath(helper, "whole.dir");
    CHECK_TRUE(Platform::MakeDirectory(dir));
    Platform::dialogsForTool.active = true;
    CHECK_FALSE(SS.SaveToFile(dir));
    Platform::dialogsForTool.active = false;
    Platform::dialogsForTool.said.clear();
    Platform::dialogsForTool.codes.clear();
    CHECK_FALSE(Platform::PathExists(Platform::Path::From(dir.raw + ".0.tmp")));
    Platform::RemoveEmptyDirectory(dir);
    CHECK_FALSE(Platform::PathExists(dir));
    Platform::RemoveFile(file);
}

// An autosave that can't be made, as every few minutes it's tried, says so
// once a session for each reason, and not while the user's dragging.
TEST_CASE(an_autosave_that_fails_says_so_once) {
    CHECK_LOAD("../bridge/two_points.slvs");
    InEnglish();
    Platform::dialogsForTool.active = true;
    Platform::dialogsForTool.said.clear();
    SS.autosaveSaid.clear();
    SS.saveFile = OutPath(helper, "nowhere.dir").Join("sketch.slvs");
    SS.unsaved = true;
    SS.GW.orig.mouseDown = true;
    SS.Autosave();
    CHECK_TRUE(Platform::dialogsForTool.said.empty());
    SS.GW.orig.mouseDown = false;
    SS.Autosave();
    SS.Autosave();
    CHECK_TRUE(Platform::dialogsForTool.said.size() == 1);
    // Another reason, as an image on another volume, is said too, once.
    Request *last = NULL;
    for(Request &r : SK.request) last = &r;
    last->file = Platform::Path::From("\\\\nowhere\\share\\picture.png");
    SS.Autosave();
    SS.Autosave();
    CHECK_TRUE(Platform::dialogsForTool.said.size() == 2);
    // And a save that's asked for still says why it fails, every time.
    CHECK_FALSE(SS.SaveToFile(SS.saveFile, /*autosave=*/true));
    CHECK_FALSE(SS.SaveToFile(SS.saveFile, /*autosave=*/true));
    CHECK_TRUE(Platform::dialogsForTool.said.size() == 4);
    Platform::dialogsForTool.active = false;
    Platform::dialogsForTool.said.clear();
    Platform::dialogsForTool.codes.clear();
    SS.autosaveSaid.clear();
    SS.saveFile = {};
    SS.unsaved = false;
}

// What's text isn't rounded as a number is, nor is a number dropped that, if
// it weren't there, wouldn't be loaded as nothing.
TEST_CASE(fingerprint_of_text_and_numbers_not_nothing_without_them) {
    CHECK_LOAD("../bridge/two_points.slvs");
    InEnglish();
    Group *g = SK.GetGroup(SS.GW.activeGroup);
    g->name = "";
    std::string unnamed = HashIn(SS.bridge.Answer("1 fingerprint"));
    g->name = "0.0";
    std::string zero = HashIn(SS.bridge.Answer("2 fingerprint"));
    g->name = "0.0000000000001";
    std::string almost = HashIn(SS.bridge.Answer("3 fingerprint"));
    CHECK_TRUE(unnamed != zero && zero != almost && unnamed != almost);
    // A scale that's 0 isn't saved, and is loaded as 1; one that's nearly 0
    // is saved, and loaded as it is.
    g->scale = 0;
    std::string none = HashIn(SS.bridge.Answer("4 fingerprint"));
    g->scale = 1e-10;
    std::string tiny = HashIn(SS.bridge.Answer("5 fingerprint"));
    CHECK_TRUE(none != tiny);
    Platform::Path copy = OutPath(helper, "scaled.slvs");
    Platform::RemoveFile(copy);
    std::string snapshot = SS.bridge.Answer("6 snapshot " + Quoted(copy));
    CHECK_EQ_STR(HashIn(snapshot), tiny);
    CHECK_TRUE(SS.LoadFromFile(copy));
    SS.AfterNewFile();
    CHECK_EQ_STR(HashIn(SS.bridge.Answer("7 fingerprint")), tiny);
    Platform::RemoveFile(copy);
}

//-----------------------------------------------------------------------------
// Each sketch named in the file SAVE_FILES, a path to a line, saved into the
// directory SAVE_DUMP as it's saved, autosaved, and fingerprinted, so that
// what one version writes can be compared with another's, byte for byte.
//-----------------------------------------------------------------------------
TEST_CASE(saved_into_a_directory) {
    const char *files = getenv("SAVE_FILES"), *dump = getenv("SAVE_DUMP");
    if(!files || !dump) return;
    InEnglish();
    std::string list;
    CHECK_TRUE(ReadFile(Platform::Path::From(files), &list));
    Platform::Path dir = Platform::Path::From(dump);
    std::string hashes;
    int n = 0;
    size_t at = 0;
    while(at < list.size()) {
        size_t end = list.find('\n', at);
        if(end == std::string::npos) end = list.size();
        std::string name = list.substr(at, end - at);
        at = end + 1;
        if(!name.empty() && name.back() == '\r') name.pop_back();
        if(name.empty()) continue;
        n++;
        Platform::Path path = Platform::Path::From(name);
        // Not those that are only entities, to be linked, with no groups.
        if(!SS.LoadFromFile(path) || SK.group.IsEmpty()) {
            hashes += ssprintf("%d not loaded %s\n", n, name.c_str());
            continue;
        }
        SS.AfterNewFile();
        SS.saveFile = path;
        Windows windows;
        std::string fingerprint = SS.bridge.Answer("1 fingerprint");
        SS.SaveToFile(dir.Join(ssprintf("%03d-auto.slvs", n)), /*autosave=*/true);
        std::string snapshot = SS.bridge.Answer(
            "2 snapshot " + Quoted(dir.Join(ssprintf("%03d-snap.slvs", n))) + " overwrite");
        SS.SaveToFile(dir.Join(ssprintf("%03d-full.slvs", n)));
        // And as triangles, as a mesh is saved, if it has a shell.
        Group *last = SK.GetGroup(*SK.groupOrder.Last());
        if(!last->runningShell.IsEmpty()) {
            for(Group &g : SK.group) g.forceToMesh = true;
            SS.MarkGroupDirty(SK.groupOrder[0]);
            SS.SaveToFile(dir.Join(ssprintf("%03d-mesh.slvs", n)));
        }
        hashes += ssprintf("%d %s %s %s\n", n, HashIn(fingerprint).c_str(),
                           HashIn(snapshot).c_str(), name.c_str());
    }
    WriteFile(dir.Join("hashes.txt"), hashes);
    fprintf(stderr, "  %d sketches saved into %s\n", n, dump);
}

//-----------------------------------------------------------------------------
// How long saving takes on the sketch given by SAVE_TIME, a large one: the
// least and the middle of several tries.
//-----------------------------------------------------------------------------

static double Median(std::vector<double> v) {
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

static void Timed(const char *what, int n, std::function<void(int)> f) {
    std::vector<double> ms;
    for(int i = 0; i < n; i++) {
        auto t = std::chrono::steady_clock::now();
        f(i);
        ms.push_back(MsSince(t));
    }
    fprintf(stderr, "  %-34s least %9.3f  median %9.3f ms  (%d)\n", what,
            *std::min_element(ms.begin(), ms.end()), Median(ms), n);
}

TEST_CASE(timed_saving_a_large_sketch) {
    const char *file = getenv("SAVE_TIME");
    if(!file) return;
    InEnglish();
    Platform::Path path = Platform::Path::From(file);
    auto started = std::chrono::steady_clock::now();
    CHECK_TRUE(SS.LoadFromFile(path));
    SS.AfterNewFile();
    SS.saveFile = path;
    fprintf(stderr, "%s: loaded in %.0f ms\n", path.FileName().c_str(), MsSince(started));
    Windows windows;
    Platform::Path out = path.Parent().Join("timed-save.slvs");
    Timed("SaveToFile, autosave", 10, [&](int) { SS.SaveToFile(out, /*autosave=*/true); });
    std::string data;
    Timed("reading it back", 10, [&](int) { ReadFile(out, &data); });
    fprintf(stderr, "  autosave: %d bytes\n", (int)data.size());
    Timed("SaveToFile", 3, [&](int) { SS.SaveToFile(out); });
    ReadFile(out, &data);
    fprintf(stderr, "  save: %d bytes\n", (int)data.size());
    Timed("fingerprint", 10, [](int) { SS.bridge.Answer("1 fingerprint"); });
    Timed("snapshot", 10, [&](int) { SS.bridge.Answer("1 snapshot " + Quoted(out) + " overwrite"); });
    fprintf(stderr, "  %s\n", SS.bridge.Answer("1 fingerprint").c_str());
    Platform::RemoveFile(out);
}
