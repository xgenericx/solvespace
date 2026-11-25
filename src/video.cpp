//-----------------------------------------------------------------------------
// Frames written as a video: an MP4 of H.264, by Media Foundation, on Windows.
// Its libraries are found as it's run, not linked, so that SolveSpace starts
// on an edition of Windows without them, and only this is missing there.
//-----------------------------------------------------------------------------
#if defined(WIN32)
#   undef WINVER
#   undef _WIN32_WINNT
#   define WINVER       0x0A00
#   define _WIN32_WINNT 0x0A00
#   include <windows.h>
#   include <initguid.h>
#   include <mfapi.h>
#   include <mfidl.h>
#   include <mfreadwrite.h>
#endif
#include <algorithm>
#include <cstdio>
#include "video.h"

namespace SolveSpace {
namespace Mp4 {

#if defined(WIN32)
namespace {

// What's used of Media Foundation, found in its libraries.
struct MediaFoundation {
    bool loaded = false;
    HRESULT (WINAPI *startup)(ULONG, DWORD);
    HRESULT (WINAPI *shutdown)();
    HRESULT (WINAPI *createAttributes)(IMFAttributes **, UINT32);
    HRESULT (WINAPI *createMediaType)(IMFMediaType **);
    HRESULT (WINAPI *createMemoryBuffer)(DWORD, IMFMediaBuffer **);
    HRESULT (WINAPI *createSample)(IMFSample **);
    HRESULT (WINAPI *createSinkWriterFromURL)(LPCWSTR, IMFByteStream *, IMFAttributes *,
                                             IMFSinkWriter **);

    bool Load() {
        if(loaded) return true;
        HMODULE plat = LoadLibraryW(L"mfplat.dll"), rw = LoadLibraryW(L"mfreadwrite.dll");
        if(!plat || !rw) return false;
        startup = (decltype(startup))GetProcAddress(plat, "MFStartup");
        shutdown = (decltype(shutdown))GetProcAddress(plat, "MFShutdown");
        createAttributes = (decltype(createAttributes))GetProcAddress(plat, "MFCreateAttributes");
        createMediaType = (decltype(createMediaType))GetProcAddress(plat, "MFCreateMediaType");
        createMemoryBuffer =
            (decltype(createMemoryBuffer))GetProcAddress(plat, "MFCreateMemoryBuffer");
        createSample = (decltype(createSample))GetProcAddress(plat, "MFCreateSample");
        createSinkWriterFromURL =
            (decltype(createSinkWriterFromURL))GetProcAddress(rw, "MFCreateSinkWriterFromURL");
        loaded = startup && shutdown && createAttributes && createMediaType &&
                 createMemoryBuffer && createSample && createSinkWriterFromURL;
        return loaded;
    }
};
MediaFoundation mf;

template<typename T>
void Release(T **p) {
    if(*p) (*p)->Release();
    *p = NULL;
}

}

struct Writer {
    IMFSinkWriter *writer = NULL;
    DWORD          stream = 0;
    unsigned       width = 0, height = 0;
    int            fps = 0;
    LONGLONG       frames = 0;
    bool           comStarted = false, mfStarted = false;

    // Of each frame, in hundreds of nanoseconds, as Media Foundation times.
    LONGLONG FrameTime(LONGLONG k) const { return k * 10000000LL / fps; }
};

Writer *Open(const std::wstring &path, unsigned width, unsigned height, int fps,
             std::string *why) {
    if(!mf.Load()) {
        if(why) *why = "this Windows has no Media Foundation, as an N edition hasn't";
        return NULL;
    }
    if(width < 2 || height < 2 || (width & 1) || (height & 1) || fps <= 0) {
        if(why) *why = "the view is too small";
        return NULL;
    }
    Writer *v = new Writer();
    v->width  = width;
    v->height = height;
    v->fps    = fps;
    v->comStarted = SUCCEEDED(CoInitializeEx(NULL, COINIT_APARTMENTTHREADED));
    v->mfStarted = SUCCEEDED(mf.startup(MF_VERSION, MFSTARTUP_FULL));
    if(!v->mfStarted) {
        if(why) *why = "Media Foundation wouldn't start";
        Close(v);
        return NULL;
    }

    // A high bit rate, for thin lines over black: about a sixth of a bit for
    // each pixel of each frame, but at least 8 and at most 80 Mbit/s.
    double rate = 0.16 * (double)width * (double)height * fps;
    UINT32 bitRate = (UINT32)std::max(8e6, std::min(80e6, rate));

    IMFAttributes *attributes = NULL;
    IMFMediaType *out = NULL, *in = NULL;
    bool ok = SUCCEEDED(mf.createAttributes(&attributes, 1)) &&
              SUCCEEDED(attributes->SetUINT32(MF_SINK_WRITER_DISABLE_THROTTLING, TRUE)) &&
              SUCCEEDED(mf.createSinkWriterFromURL(path.c_str(), NULL, attributes, &v->writer));
    ok = ok && SUCCEEDED(mf.createMediaType(&out)) &&
         SUCCEEDED(out->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video)) &&
         SUCCEEDED(out->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_H264)) &&
         SUCCEEDED(out->SetUINT32(MF_MT_AVG_BITRATE, bitRate)) &&
         SUCCEEDED(out->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive)) &&
         SUCCEEDED(out->SetUINT32(MF_MT_MPEG2_PROFILE, 100 /* High */)) &&
         SUCCEEDED(MFSetAttributeSize(out, MF_MT_FRAME_SIZE, width, height)) &&
         SUCCEEDED(MFSetAttributeRatio(out, MF_MT_FRAME_RATE, fps, 1)) &&
         SUCCEEDED(MFSetAttributeRatio(out, MF_MT_PIXEL_ASPECT_RATIO, 1, 1)) &&
         SUCCEEDED(v->writer->AddStream(out, &v->stream));
    ok = ok && SUCCEEDED(mf.createMediaType(&in)) &&
         SUCCEEDED(in->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video)) &&
         SUCCEEDED(in->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_RGB32)) &&
         SUCCEEDED(in->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive)) &&
         SUCCEEDED(in->SetUINT32(MF_MT_DEFAULT_STRIDE, width * 4)) &&
         SUCCEEDED(MFSetAttributeSize(in, MF_MT_FRAME_SIZE, width, height)) &&
         SUCCEEDED(MFSetAttributeRatio(in, MF_MT_FRAME_RATE, fps, 1)) &&
         SUCCEEDED(MFSetAttributeRatio(in, MF_MT_PIXEL_ASPECT_RATIO, 1, 1)) &&
         SUCCEEDED(v->writer->SetInputMediaType(v->stream, in, NULL)) &&
         SUCCEEDED(v->writer->BeginWriting());
    Release(&in);
    Release(&out);
    Release(&attributes);
    if(!ok) {
        if(why) {
            char said[120];
            snprintf(said, sizeof(said), "the H.264 encoder wouldn't take a %ux%u video at %d "
                     "frames a second", width, height, fps);
            *why = said;
        }
        Close(v);
        return NULL;
    }
    return v;
}

bool Add(Writer *v, const uint8_t *frame) {
    if(!v || !v->writer) return false;
    DWORD size = (DWORD)v->width * v->height * 4;
    IMFMediaBuffer *buffer = NULL;
    IMFSample *sample = NULL;
    BYTE *to = NULL;
    bool ok = SUCCEEDED(mf.createMemoryBuffer(size, &buffer)) &&
              SUCCEEDED(buffer->Lock(&to, NULL, NULL));
    if(ok) {
        memcpy(to, frame, size);
        buffer->Unlock();
        LONGLONG at = v->FrameTime(v->frames), next = v->FrameTime(v->frames + 1);
        ok = SUCCEEDED(buffer->SetCurrentLength(size)) &&
             SUCCEEDED(mf.createSample(&sample)) && SUCCEEDED(sample->AddBuffer(buffer)) &&
             SUCCEEDED(sample->SetSampleTime(at)) &&
             SUCCEEDED(sample->SetSampleDuration(next - at)) &&
             SUCCEEDED(v->writer->WriteSample(v->stream, sample));
    }
    Release(&sample);
    Release(&buffer);
    if(ok) v->frames++;
    return ok;
}

bool Finish(Writer *v) {
    if(!v) return false;
    bool ok = v->writer && v->frames > 0 && SUCCEEDED(v->writer->Finalize());
    Close(v);
    return ok;
}

void Close(Writer *v) {
    if(!v) return;
    Release(&v->writer);
    if(v->mfStarted) mf.shutdown();
    if(v->comStarted) CoUninitialize();
    delete v;
}

#else

struct Writer {};

Writer *Open(const std::wstring &path, unsigned width, unsigned height, int fps,
             std::string *why) {
    if(why) *why = "videos are made only on Windows";
    return NULL;
}
bool Add(Writer *v, const uint8_t *frame) { return false; }
bool Finish(Writer *v) { return false; }
void Close(Writer *v) {}

#endif

}
}
