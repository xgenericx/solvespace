//-----------------------------------------------------------------------------
// The bridge: what its parts share. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#ifndef SOLVESPACE_BRIDGE_H
#define SOLVESPACE_BRIDGE_H

namespace SolveSpace {
namespace ForTool {

std::string Quote(const std::string &s);

// An object, its members added in order, each already written as JSON.
class Object {
public:
    Object &Add(const char *key, const std::string &json) {
        if(text.size() > 1) text += ", ";
        text += Quote(key) + ": " + json;
        return *this;
    }
    std::string Done() const { return text + "}"; }
private:
    std::string text = "{";
};

typedef std::vector<std::string> Args;

struct Verb {
    const char *name;
    // Changes the sketch, or what's selected; refused while it mustn't be.
    bool        changes;
    // Headless only.
    bool        headless;
    bool      (*fn)(const Args &args, std::string *result, std::string *why);
};


// A part's verbs.
struct Verbs {
    const Verb *verb;
    size_t      n;
};
extern const Verbs seeVerbs, changeVerbs, windowsVerbs, mouseVerbs, viewVerbs, menuVerbs,
                   watchVerbs, timersVerbs, actionsVerbs;

// parts
std::string Quote(const std::string &s);
std::string Number(double v);
inline std::string Boolean(bool b) { return b ? "true" : "false"; }
std::string Point(Vector v);
std::string Array(const std::vector<std::string> &items);
void AppendUtf8(std::string *out, uint32_t c);
bool Split(const std::string &line, std::vector<std::string> *args);
inline std::string Handle(char kind, uint32_t v) { return Quote(ssprintf("%c:%x", kind, v)); }
inline std::string Handle(hEntity h)     { return Handle('e', h.v); }
inline std::string Handle(hConstraint h) { return Handle('c', h.v); }
inline std::string Handle(hGroup h)      { return Handle('g', h.v); }
inline std::string Handle(hRequest h)    { return Handle('r', h.v); }
inline std::string Handle(hParam h)      { return Handle('p', h.v); }

bool ParseHandle(const std::string &s, char *kind, uint32_t *v);
const char *SolveName(SolveResult how);
std::string CommandName(const char *label);
bool CommandRefused(Command id);
bool PutAwayRefused(Command id, std::string *why);
std::string Item(Entity *e);
std::string Item(Constraint *c);
std::string Item(Request *r);
std::string Item(const GraphicsWindow::Selection &s);
// The group's path drawn as a ghost that's under the mouse, or null.
std::string GhostHovered();
std::string Workplane(hEntity wrkpl);
std::string Describe(Entity *e);
std::string Describe(Constraint *c);
std::string Describe(Group *g);
std::string Describe(Request *r);
bool Describe(const std::string &name, std::string *json, std::string *why);
bool Screenshot(const Platform::Path &path, int width, int height, bool fit);
int ProcessId();
Platform::Path InfoDirectory();
bool Fingerprint(std::string *hash);
std::string SketchEditing();
bool Dragging();
bool DrawingNew();
bool BeingDrawn();
// see
bool VerbState(const Args &, std::string *result, std::string *why);
bool VerbSelection(const Args &, std::string *result, std::string *why);
Platform::Path AbsolutePath(const std::string &path);
std::string Plain(const Platform::Path &path);
// Whether a tool may have a file written there: never over the sketch, nor
// what it links or shows, however that's named; and over anything else
// that's there only if it's to overwrite it; but for Save As, which may
// write over the sketch's own file. Why not, if it mayn't.
bool MayWrite(const Platform::Path &path, bool overwrite, std::string *why,
              bool saveAs = false);
// What MayWrite never has written, as the sketch's own file isn't, however
// it's named: given to solvespace-cli serve by --protect, as a sandbox is
// given the user's file it's a copy of.
extern std::vector<Platform::Path> protectedFiles;
// What the sketch links or shows, as it is now, added to them.
void ProtectWhatItLinks();
// Whether a tool may change the user's own settings, as units, which they
// choose in Configuration; on, unless they've turned it off.
bool ToolsMaySetConfig();
void SetToolsMaySetConfig(bool may);
// change
// Whether an undo may be done now, however it's asked for; why not, if not.
bool MayUndo(std::string *why);
// windows
void CloseEditBoxes();
// What a window shows, as Window says; or null, for the motion window while
// it's hidden, which isn't shown again, so that what it showed last may be
// gone.
std::string WindowIfShown(const std::string &name);
TextGridWindow *WindowNamed(const std::string &name);
std::string TextOf(TextGridWindow *w, int r, int c0, int c1);
std::string Trimmed(const std::string &s);
std::string Window(const std::string &name);
bool WindowArg(const Args &args, size_t i, std::string *name, std::string *why);
void ShowAgain(TextGridWindow *w);
// change
bool Selectable(const Args &args, std::vector<GraphicsWindow::Selection> *list,
                std::string *why);
void SelectionChanged();
bool Select(const Args &args, std::string *result, std::string *why, bool only, bool add);
// What answer-next has asked for, for the request after it.
extern std::vector<std::string> answersNext;
// mouse
bool ParsePoint(const Args &args, size_t i, Vector *p);
void MouseTo(Vector p, bool leftDown, bool shift, bool ctrl);
bool Reachable(Vector p);
// Whether the sketch's window is minimized, so that the mouse can't be over
// it; and why, if it is.
bool Minimized(std::string *why);
std::string MouseResult(const Vector *p);
// While it lasts, the view as it was, to be put back as it ends, unless
// what's done has changed it from what Reach made it, as Zoom to Fit would:
// and meanwhile, where the window remembers the mouse was kept where it was in
// the sketch, as the view's changed, since a point being drawn moves as far
// as the mouse does, on the screen, from there.
class ViewKept {
public:
    ViewKept();
    ~ViewKept();
    void Set(Vector offset, double scale);
    // The view panned, so that the middle's in the middle of the window, and
    // zoomed out till each of the points is where the user could put the
    // mouse, if they aren't; false if they can't be, however far it's zoomed.
    bool Reach(const std::vector<Vector> &points, Vector middle);
private:
    Vector offset;
    double scale;
    // As Reach left it.
    Vector reachedOffset;
    double reachedScale;
};
// view
std::string View();
// How the window that isn't there, headless, is made another size; set by
// solvespace-cli serve, and empty in the GUI.
extern std::function<void(int width, int height)> resizeWindow;
// The Property Browser's icons along its top, in order: each by a name that
// stays as it is, whether what it shows is shown, which of its three ways it
// is, for those that have three, and what's said over it; and one clicked, as
// the mouse would. In textwin.cpp.
struct Icon {
    std::string name;
    bool        on;
    std::string state;
    std::string tip;
};
std::vector<Icon> Icons();
bool ClickIcon(const std::string &name);
// watch
// What a wait watches, as it is: each a number that changes whenever it does.
void Watched(unsigned watched, uint64_t *seen);
// A wait's answer: what of it changed, and the state.
std::string WaitResult(unsigned changed);
// The fingerprint of what's just been saved there, as an autosave is.
bool FingerprintSaved(const Platform::Path &saved, std::string *hash);

// actions
// What the edit boxes and links do, done at once: by name, with what they're
// done to and the value, checked as the user's typing would be. Each part's
// in its own file.
struct Action {
    const char *name;
    // What it takes, as it's shown, as g:<group> <text>.
    const char *params;
    const char *about;
    bool      (*fn)(const Args &args, std::string *result, std::string *why);
};
struct Actions {
    const Action *action;
    size_t        n;
};
// The Property Browser's, and the motion window's.
extern const Actions propertyActions, motionActions;
// Groups, requests and constraints, in bridgeactionssketch.cpp; styles, in
// bridgeactionsstyle.cpp; poses, in bridgeactionspose.cpp.
extern const Actions sketchActions, styleActions, poseActions;
const Action *ActionNamed(const std::string &name);
// Whether there's an edit box meaning, or a setting, so named.
bool IsMeaning(const std::string &name);
bool IsSetting(const std::string &name);
// The user's own settings, kept with them: whether a box's meaning, or a
// link, as its id, changes one; and refused, as config set is, while they've
// said tools mayn't, with why.
bool UsersSetting(TextWindow::Edit meaning);
bool ChangesUsersSettings(const std::string &linkId);
bool SettingsLeftToUser(std::string *why);
// A request to edit, by the edit box's meaning, for what has no action yet;
// and the meanings, by name. In bridgeactions.cpp.
bool VerbEdit(const Args &args, std::string *result, std::string *why);
// A style that's there, or one of those every sketch has, which is made when
// it's first wanted.
bool StyleThere(hStyle hs);

// links
// What a link does, named from the function it calls and what it's done to,
// as activate-group:2; and every function's name, in the order ui.h declares
// them. In bridgelinks.cpp.
std::string LinkId(int link, uint32_t data, TextGridWindow::LinkFunction *f);
std::vector<std::string> LinkNames();

// operations
// Every link, and how a tool does what it does, by name: which of what it
// does, by the character it's told, or "" for all; the verb, and what it's
// given first, or several, with "; " between; and a note, of what's given
// next, or why. And what's done over the sketch. In bridgeoperations.cpp.
struct Operation {
    const char *link;
    const char *which;
    const char *how;
    const char *note;
};
extern const Operation operations[];
extern const size_t operationCount;
struct Gesture {
    const char *name;
    const char *about;
};
extern const Gesture gestures[];
extern const size_t gestureCount;
bool VerbOperations(const Args &args, std::string *result, std::string *why);

}
}

#endif
