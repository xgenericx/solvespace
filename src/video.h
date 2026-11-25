//-----------------------------------------------------------------------------
// An MP4 of H.264 written frame by frame, by Media Foundation, on Windows; of
// nothing of SolveSpace's own, as the system's headers it's made with clash
// with SolveSpace's.
//-----------------------------------------------------------------------------
#ifndef SOLVESPACE_VIDEO_H
#define SOLVESPACE_VIDEO_H

#include <cstdint>
#include <string>

namespace SolveSpace {
namespace Mp4 {

struct Writer;
// Opened to be written to, of a width and height that are even, as H.264
// needs, at so many frames a second; or not, and why.
Writer *Open(const std::wstring &path, unsigned width, unsigned height, int fps,
             std::string *why);
// Each frame as blue, green, red and one unused byte, from the top row down.
bool Add(Writer *w, const uint8_t *frame);
// Written to the end, and closed, whether it was or not.
bool Finish(Writer *w);
void Close(Writer *w);

}
}

#endif
