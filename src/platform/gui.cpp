//-----------------------------------------------------------------------------
// Platform-dependent GUI functionality that has only minor differences.
//
// Copyright 2018 whitequark
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {
namespace Platform {

int dialogsUp = 0;

//-----------------------------------------------------------------------------
// Dialogs answered for a tool
//-----------------------------------------------------------------------------

DialogsForTool dialogsForTool;

namespace {
class MessageDialogForTool final : public MessageDialog {
public:
    std::string           message, description;
    std::vector<Response> offered;

    void SetType(Type type) override {}
    void SetTitle(std::string title) override {}
    void SetMessage(std::string m) override { message = m; }
    void SetDescription(std::string d) override { description = d; }
    void AddButton(std::string label, Response response, bool isDefault) override {
        offered.push_back(response);
    }

    Response RunModal() override {
        auto offers = [&](Response r) {
            return std::find(offered.begin(), offered.end(), r) != offered.end();
        };
        // The first answer asked for that it offers, taken.
        const std::pair<const char *, Response> named[] = {
            { "yes", Response::YES }, { "no", Response::NO },
            { "ok", Response::OK }, { "cancel", Response::CANCEL } };
        Response r = Response::NONE;
        auto &answers = dialogsForTool.answers;
        for(auto it = answers.begin(); it != answers.end(); it++) {
            for(const auto &n : named) {
                if(*it == n.first && offers(n.second)) r = n.second;
            }
            if(r != Response::NONE) {
                answers.erase(it);
                break;
            }
        }
        if(r == Response::NONE) {
            r = offers(Response::CANCEL) ? Response::CANCEL :
                offers(Response::NO)     ? Response::NO     : Response::OK;
        }
        const char *names[] = { "none", "ok", "yes", "no", "cancel" };
        std::string text = message;
        if(!description.empty()) text += " " + description;
        dialogsForTool.said.push_back("dialog: " + text + " -> " + names[(int)r]);
        return r;
    }
};

class FileDialogForTool final : public FileDialog {
public:
    std::string title;
    Path        path;

    void SetTitle(std::string t) override { title = t; }
    void SetCurrentName(std::string name) override {}
    Path GetFilename() override { return path; }
    void SetFilename(Path p) override { path = p; }
    void SuggestFilename(Path p) override { path = p; }
    void AddFilter(std::string name, std::vector<std::string> extensions) override {}
    void FreezeChoices(SettingsRef settings, const std::string &key) override {}
    void ThawChoices(SettingsRef settings, const std::string &key) override {}

    bool RunModal() override {
        std::string what = "dialog: choose a file" + (title.empty() ? "" : " (" + title + ")");
        // The first file asked for, taken.
        auto &answers = dialogsForTool.answers;
        for(auto it = answers.begin(); it != answers.end(); it++) {
            if(it->compare(0, 5, "file:") != 0) continue;
            path = Path::From(it->substr(5));
            answers.erase(it);
            dialogsForTool.said.push_back(what + " -> " + path.raw);
            return true;
        }
        dialogsForTool.said.push_back(what + " -> cancel");
        return false;
    }
};
}

MessageDialogRef CreateMessageDialogForTool() {
    return std::make_shared<MessageDialogForTool>();
}

FileDialogRef CreateFileDialogForTool() {
    return std::make_shared<FileDialogForTool>();
}

//-----------------------------------------------------------------------------
// Keyboard events
//-----------------------------------------------------------------------------

std::string AcceleratorDescription(const KeyboardEvent &accel) {
    std::string label;
    if(accel.controlDown) {
#ifdef __APPLE__
        label += "⌘+";
#else
        label += "Ctrl+";
#endif
    }

    if(accel.shiftDown) {
        label += "Shift+";
    }

    switch(accel.key) {
        case KeyboardEvent::Key::FUNCTION:
            label += ssprintf("F%d", accel.num);
            break;

        case KeyboardEvent::Key::CHARACTER:
            if(accel.chr == '\t') {
                label += "Tab";
            } else if(accel.chr == ' ') {
                label += "Space";
            } else if(accel.chr == '\x1b') {
                label += "Esc";
            } else if(accel.chr == '\x7f') {
                label += "Del";
            } else if(accel.chr != 0) {
                label += toupper((char)(accel.chr & 0xff));
            }
            break;
    }

    return label;
}

//-----------------------------------------------------------------------------
// Settings
//-----------------------------------------------------------------------------

void Settings::FreezeBool(const std::string &key, bool value) {
    FreezeInt(key, (int)value);
}

bool Settings::ThawBool(const std::string &key, bool defaultValue) {
    return ThawInt(key, (int)defaultValue) != 0;
}

void Settings::FreezeColor(const std::string &key, RgbaColor value) {
    FreezeInt(key, value.ToPackedInt());
}

RgbaColor Settings::ThawColor(const std::string &key, RgbaColor defaultValue) {
    return RgbaColor::FromPackedInt(ThawInt(key, defaultValue.ToPackedInt()));
}

//-----------------------------------------------------------------------------
// File dialogs
//-----------------------------------------------------------------------------

void FileDialog::AddFilter(const FileFilter &filter) {
    AddFilter(Translate("file-type", filter.name.c_str()), filter.extensions);
}

void FileDialog::AddFilters(const std::vector<FileFilter> &filters) {
    for(auto filter : filters) AddFilter(filter);
}

std::vector<FileFilter> SolveSpaceModelFileFilters = {
    { CN_("file-type", "SolveSpace models"), { "slvs" } },
};

std::vector<FileFilter> SolveSpaceLinkFileFilters = {
    { CN_("file-type", "ALL"), { "slvs", "emn", "stl" } },
    { CN_("file-type", "SolveSpace models"), { "slvs" } },
    { CN_("file-type", "IDF circuit board"), { "emn" } },
    { CN_("file-type", "STL triangle mesh"), { "stl" } },
};

std::vector<FileFilter> RasterFileFilters = {
    { CN_("file-type", "PNG image"), { "png" } },
};

std::vector<FileFilter> MeshFileFilters = {
    { CN_("file-type", "STL mesh"), { "stl" } },
    { CN_("file-type", "Wavefront OBJ mesh"), { "obj" } },
    { CN_("file-type", "Three.js-compatible mesh, with viewer"), { "html" } },
    { CN_("file-type", "Three.js-compatible mesh, mesh only"), { "js" } },
    { CN_("file-type", "VRML text file"), { "wrl" } },
};

std::vector<FileFilter> SurfaceFileFilters = {
    { CN_("file-type", "STEP file"), { "step", "stp" } },
};

std::vector<FileFilter> VectorFileFilters = {
    { CN_("file-type", "PDF file"), { "pdf" } },
    { CN_("file-type", "Encapsulated PostScript"), { "eps",  "ps" } },
    { CN_("file-type", "Scalable Vector Graphics"), { "svg" } },
    { CN_("file-type", "STEP file"), { "step", "stp" } },
    { CN_("file-type", "DXF file (AutoCAD 2007)"), { "dxf" } },
    { CN_("file-type", "HPGL file"), { "plt",  "hpgl" } },
    { CN_("file-type", "G Code"), { "ngc",  "txt" } },
};

std::vector<FileFilter> Vector3dFileFilters = {
    { CN_("file-type", "STEP file"), { "step", "stp" } },
    { CN_("file-type", "DXF file (AutoCAD 2007)"), { "dxf" } },
};

std::vector<FileFilter> ImportFileFilters = {
    { CN_("file-type", "AutoCAD DXF and DWG files"), { "dxf", "dwg" } },
};

std::vector<FileFilter> CsvFileFilters = {
    { CN_("file-type", "Comma-separated values"), { "csv" } },
};

std::vector<FileFilter> HtmlFileFilters = {
    { CN_("file-type", "Web page"), { "html" } },
};


}
}
