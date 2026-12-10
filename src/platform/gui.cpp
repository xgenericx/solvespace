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
    std::string           title, message, description;
    std::vector<Response> offered;

    void SetType(Type type) override {}
    void SetTitle(std::string t) override { title = t; }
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
        // But one that only says ok takes none, as it asks nothing: what's
        // asked for is left for the dialogs after it.
        bool asks = !(offered.size() == 1 && offered[0] == Response::OK);
        for(auto it = answers.begin(); asks && it != answers.end(); it++) {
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
        // By its title, as one of its own has, or else by what it says.
        std::string english = Untranslated(title);
        bool own = !title.empty() && english != "Error" && english != "Message" &&
                   english != "Question" && english != "Warning";
        dialogsForTool.codes.push_back(MessageCode(own ? english : Untranslated(message)));
        return r;
    }
};

class FileDialogForTool final : public FileDialog {
public:
    std::string title;
    Path        path;
    bool        save = false;
    // Which dialog it is, by the choices it keeps: "Sketch" for the sketch's.
    std::string key;

    void SetTitle(std::string t) override { title = t; }
    void SetCurrentName(std::string name) override {}
    Path GetFilename() override { return path; }
    void SetFilename(Path p) override { path = p; }
    void SuggestFilename(Path p) override { path = p; }
    void AddFilter(std::string name, std::vector<std::string> extensions) override {}
    void FreezeChoices(SettingsRef settings, const std::string &key) override {}
    void ThawChoices(SettingsRef settings, const std::string &k) override { key = k; }

    bool RunModal() override {
        std::string what = "dialog: choose a file" + (title.empty() ? "" : " (" + title + ")");
        // The first file asked for, taken; but, to save to, only one the tool
        // may have written, and otherwise cancelled.
        auto &answers = dialogsForTool.answers;
        for(auto it = answers.begin(); it != answers.end(); it++) {
            bool overwrite = it->compare(0, 15, "file-overwrite:") == 0;
            if(!overwrite && it->compare(0, 5, "file:") != 0) continue;
            Path chosen = Path::From(it->substr(overwrite ? 15 : 5));
            answers.erase(it);
            std::string why;
            if(save && !MayChooseToSave(chosen, key == "Sketch", overwrite, &why)) {
                dialogsForTool.said.push_back(what + " -> cancel: " + why);
                dialogsForTool.codes.push_back("choose-a-file");
                return false;
            }
            path = chosen;
            dialogsForTool.overwrite = overwrite;
            dialogsForTool.said.push_back(what + " -> " + path.raw);
            dialogsForTool.codes.push_back("choose-a-file");
            return true;
        }
        dialogsForTool.said.push_back(what + " -> cancel");
        dialogsForTool.codes.push_back("choose-a-file");
        return false;
    }
};

// A label as it's shown: with each & that marks a mnemonic taken out, and
// && as &.
std::string Shown(const std::string &label) {
    std::string shown;
    for(size_t i = 0; i < label.size(); i++) {
        if(label[i] == '&' && i + 1 < label.size()) i++;
        shown += label[i];
    }
    return shown;
}

class MenuItemForTool final : public MenuItem {
public:
    std::string label;
    bool        enabled = true;
    bool        active  = false;

    void SetAccelerator(KeyboardEvent accel) override {}
    void SetIndicator(Indicator type) override {}
    void SetEnabled(bool e) override { enabled = e; }
    void SetActive(bool a) override { active = a; }
};

class MenuForTool final : public Menu {
public:
    // An item, or a submenu, or, with neither, a separator.
    struct Entry {
        std::shared_ptr<MenuItemForTool> item;
        std::shared_ptr<MenuForTool>     submenu;
        std::string                      label;
    };
    std::vector<Entry> entries;

    MenuItemRef AddItem(const std::string &label, std::function<void()> onTrigger,
                        bool mnemonics) override {
        auto item = std::make_shared<MenuItemForTool>();
        item->label     = mnemonics ? Shown(label) : label;
        item->onTrigger = onTrigger;
        entries.push_back({ item, nullptr, item->label });
        return item;
    }
    MenuRef AddSubMenu(const std::string &label) override {
        auto submenu = std::make_shared<MenuForTool>();
        entries.push_back({ nullptr, submenu, Shown(label) });
        return submenu;
    }
    void AddSeparator() override { entries.push_back({}); }

    // Its items, as they're shown, kept; and the one to be chosen found.
    void Keep(int depth, MenuItemForTool **choice) {
        for(const Entry &e : entries) {
            DialogsForTool::MenuItemShown shown = {};
            shown.label     = e.label;
            shown.separator = !e.item && !e.submenu;
            shown.submenu   = (bool)e.submenu;
            shown.enabled   = !e.item || e.item->enabled;
            shown.checked   = e.item && e.item->active;
            shown.depth     = depth;
            dialogsForTool.menu.push_back(shown);
            if(e.item && !*choice && e.item->enabled && !dialogsForTool.choose.empty() &&
               e.label == dialogsForTool.choose) {
                *choice = e.item.get();
            }
            if(e.submenu) e.submenu->Keep(depth + 1, choice);
        }
    }

    void PopUp() override {
        dialogsForTool.menuShown = true;
        dialogsForTool.menu.clear();
        MenuItemForTool *choice = NULL;
        Keep(0, &choice);
        if(!choice) return;
        dialogsForTool.chosen = true;
        // As the user's click on it would, while the menu's still up.
        std::function<void()> onTrigger = choice->onTrigger;
        if(onTrigger) onTrigger();
    }

    void Clear() override { entries.clear(); }
};
}

MessageDialogRef CreateMessageDialogForTool() {
    return std::make_shared<MessageDialogForTool>();
}

FileDialogRef CreateFileDialogForTool(bool save) {
    auto dialog  = std::make_shared<FileDialogForTool>();
    dialog->save = save;
    return dialog;
}

MenuRef CreateMenuForTool() {
    return std::make_shared<MenuForTool>();
}

//-----------------------------------------------------------------------------
// Timers, headless
//-----------------------------------------------------------------------------

namespace {
struct Armed {
    int64_t  due;
    uint64_t order;
    Timer   *timer;
};
// Never destroyed, since timers that are may outlive it, at exit.
std::vector<Armed> &AllArmed() {
    static std::vector<Armed> *armed = new std::vector<Armed>();
    return *armed;
}
bool     servingTimers = false;
uint64_t armings       = 0;

void Disarm(Timer *timer) {
    std::vector<Armed> &armed = AllArmed();
    armed.erase(std::remove_if(armed.begin(), armed.end(),
                               [&](const Armed &a) { return a.timer == timer; }),
                armed.end());
}

class TimerForHeadless final : public Timer {
public:
    void RunAfter(unsigned milliseconds) override {
        Disarm(this);
        if(!servingTimers) return;
        AllArmed().push_back({ GetMilliseconds() + milliseconds, armings++, this });
    }

    ~TimerForHeadless() override { Disarm(this); }
};
}

TimerRef CreateTimerForHeadless() {
    return std::make_shared<TimerForHeadless>();
}

void ServeTimers(bool serve) {
    servingTimers = serve;
    if(!serve) AllArmed().clear();
}

void RunDueTimers() {
    uint64_t before = armings;
    for(;;) {
        std::vector<Armed> &armed = AllArmed();
        int64_t now = GetMilliseconds();
        auto next = armed.end();
        for(auto it = armed.begin(); it != armed.end(); it++) {
            if(it->order >= before || it->due > now) continue;
            if(next == armed.end() || it->due < next->due ||
               (it->due == next->due && it->order < next->order)) {
                next = it;
            }
        }
        if(next == armed.end()) break;
        Timer *timer = next->timer;
        armed.erase(next);
        // Copied, since what it does may destroy the timer, or arm it again.
        std::function<void()> onTimeout = timer->onTimeout;
        if(onTimeout) onTimeout();
    }
}

int64_t MillisecondsTillNextTimer() {
    std::vector<Armed> &armed = AllArmed();
    if(armed.empty()) return -1;
    int64_t due = armed[0].due;
    for(const Armed &a : armed) due = std::min(due, a.due);
    return std::max((int64_t)0, due - GetMilliseconds());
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
