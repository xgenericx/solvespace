//-----------------------------------------------------------------------------
// Declarations relating to our user interface, in both the graphics and
// text browser window.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------

#ifndef SOLVESPACE_UI_H
#define SOLVESPACE_UI_H

#include <cstdint>
#include <cstring>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "dsc.h"
#include "platform/gui.h"
#include "sketch.h"

namespace SolveSpace {

class Camera;
class Lighting;
class Canvas;
class UiCanvas;
class BatchCanvas;
class ViewportCanvas;
class Pixmap;

class Locale {
public:
    std::string language;
    std::string region;
    uint16_t    lcid;
    std::string displayName;

    std::string Culture() const {
        return language + "-" + region;
    }
};

struct LocaleLess {
    bool operator()(const Locale &a, const Locale &b) const {
        return a.language < b.language ||
            (a.language == b.language && a.region < b.region);
    }
};

const std::set<Locale, LocaleLess> &Locales();
bool SetLocale(const std::string &name);
bool SetLocale(uint16_t lcid);

const std::string &Translate(const char *msgid);
const std::string &Translate(const char *msgctxt, const char *msgid);
const std::string &TranslatePlural(const char *msgid, unsigned n);
const std::string &TranslatePlural(const char *msgctxt, const char *msgid, unsigned n);
// A message as it was in English, before it was translated; or as it is, if it
// wasn't translated, or isn't known.
std::string Untranslated(const std::string &text);
// A message by a name that doesn't change with the language: its first
// sentence, in English, in short, as bad-selection-for-horizontal-vertical-
// constraint.
std::string MessageCode(const std::string &english);

inline const char *N_(const char *msgid) {
    return msgid;
}
inline const char *CN_(const char *msgctxt, const char *msgid) {
    return msgid;
}
#if defined(LIBRARY)
inline const char *_(const char *msgid) {
    return msgid;
}
inline const char *C_(const char *msgctxt, const char *msgid) {
    return msgid;
}
#else
inline const char *_(const char *msgid) {
    return Translate(msgid).c_str();
}
inline const char *C_(const char *msgctxt, const char *msgid) {
    return Translate(msgctxt, msgid).c_str();
}
#endif

// This table describes the top-level menus in the graphics window.
enum class Command : uint32_t {
    NONE = 0,
    // File
    NEW = 100,
    OPEN,
    OPEN_RECENT,
    SAVE,
    SAVE_AS,
    EXPORT_IMAGE,
    EXPORT_MESH,
    EXPORT_SURFACES,
    EXPORT_VIEW,
    EXPORT_SECTION,
    EXPORT_WIREFRAME,
    IMPORT,
    EXIT,
    // View
    ZOOM_IN,
    ZOOM_OUT,
    ZOOM_TO_FIT,
    SHOW_GRID,
    DIM_SOLID_MODEL,
    SHOW_INDEPENDENT_GROUPS,
    PERSPECTIVE_PROJ,
    EXPLODE_SKETCH,
    ONTO_WORKPLANE,
    NEAREST_ORTHO,
    NEAREST_ISO,
    CENTER_VIEW,
    SHOW_TOOLBAR,
    SHOW_TEXT_WND,
    SHOW_MOTION_WND,
    WINDOWS_INTO_VIEW,
    UNITS_INCHES,
    UNITS_FEET_INCHES,
    UNITS_MM,
    UNITS_METERS,
    FULL_SCREEN,
    // Edit
    UNDO,
    REDO,
    CUT,
    COPY,
    PASTE,
    PASTE_TRANSFORM,
    DELETE,
    SELECT_CHAIN,
    SELECT_ALL,
    SNAP_TO_GRID,
    ROTATE_90,
    UNSELECT_ALL,
    REGEN_ALL,
    EDIT_LINE_STYLES,
    VIEW_PROJECTION,
    CONFIGURATION,
    // Request
    SEL_WORKPLANE,
    FREE_IN_3D,
    DATUM_POINT,
    WORKPLANE,
    LINE_SEGMENT,
    CONSTR_SEGMENT,
    CIRCLE,
    ARC,
    RECTANGLE,
    CUBIC,
    TTF_TEXT,
    IMAGE,
    FIT_IMAGE,
    SNAP_TO_IMAGE,
    IMAGE_FIT_PICK,
    SPLIT_CURVES,
    TANGENT_ARC,
    CONSTRUCTION,
    OBSTACLE,
    WORK_AREA,
    PUSH_BRUSH,
    // Group
    GROUP_3D,
    GROUP_WRKPL,
    GROUP_EXTRUDE,
    GROUP_HELIX,
    GROUP_LATHE,
    GROUP_REVOLVE,
    GROUP_ROT,
    GROUP_TRANS,
    GROUP_LINK,
    GROUP_RECENT,
    GROUP_DUPLICATE,
    // Constrain
    DISTANCE_DIA,
    REF_DISTANCE,
    ANGLE,
    REF_ANGLE,
    CLEARANCE,
    KEEP_INSIDE,
    KEEP_OVERLAPPING,
    KEEP_APART,
    KEEP_NOT_INSIDE,
    OTHER_ANGLE,
    FLIP_WAY_ROUND,
    JOINT_ANGLE,
    REFERENCE,
    EQUAL,
    RATIO,
    DIFFERENCE,
    ON_ENTITY,
    SYMMETRIC,
    AT_MIDPOINT,
    HORIZONTAL,
    VERTICAL,
    PARALLEL,
    PERPENDICULAR,
    ORIENTED_SAME,
    WHERE_DRAGGED,
    COMMENT,
    // Analyze
    VOLUME,
    AREA,
    PERIMETER,
    INTERFERENCE,
    NAKED_EDGES,
    SHOW_DOF,
    SHAKE_DOF,
    CENTER_OF_MASS,
    TRACE_PT,
    STOP_TRACING,
    STEP_DIM,
    POSE_MODE,
    POSE_TEACH_NEW,
    POSE_RETEACH,
    POSE_PATH_PREVIEW,
    // Motion
    MOTION_PLAY,
    MOTION_STEP_BACK,
    MOTION_STEP_FORWARD,
    MOTION_WATCH,
    MOTION_DESIGN_VAR,
    MOTION_TIMING,
    MOTION_DESIGN,
    MOTION_CHECKS,
    MOTION_OUTPUT,
    MOTION_UNCERTAINTY,
    MOTION_TRACK_UNCERTAINTY,
    MOTION_SPLINES,
    MOTION_SET_NEW,
    MOTION_SET_COPY,
    MOTION_SET_NEXT,
    MOTION_SET_OTHERS,
    MOTION_DRIVE_SET_NEW,
    MOTION_DRIVE_SET_NEXT,
    MOTION_MAKE_SIGNED,
    MOTION_MAKE_CHAIN,
    MOTION_LOCK,
    MOTION_UNLOCK,
    MOTION_MAKE_RIGID,
    MOTION_UNRIGID,
    MOTION_FULLY_DIMENSION,
    MOTION_BRANCH_FLIPS,
    MOTION_MIRROR,
    MOTION_TOGGLE_PIN,
    // Help
    LOCALE,
    WEBSITE,
    MOTION_TOOLS_GUIDE,
    GITHUB,
    ABOUT,
};

class Button;

// What's drawn, as a number, to tell whether it's changed: of 64-bit words,
// each mixed in at once, not byte by byte.
struct ShownPrinter {
    uint64_t h = 1469598103934665603ull;

    void Word(uint64_t w) {
        h = (h ^ w) * 1099511628211ull;
        h ^= h >> 32;
    }
    void Number(double d) {
        uint64_t w;
        memcpy(&w, &d, sizeof(w));
        Word(w);
    }
    void Bytes(const void *p, size_t n) {
        const unsigned char *c = (const unsigned char *)p;
        for(; n >= sizeof(uint64_t); c += sizeof(uint64_t), n -= sizeof(uint64_t)) {
            uint64_t w;
            memcpy(&w, c, sizeof(w));
            Word(w);
        }
        uint64_t w = 0;
        memcpy(&w, c, n);
        Word(w ^ ((uint64_t)n << 56));
    }
};

// A window of rows of text, in colours, with links in it, and an edit control
// to type into, scrolled up and down: the property browser, and the motion
// window.
class TextGridWindow {
public:
    enum {
        MAX_COLS = 130,
        MIN_COLS = 45,
        MAX_ROWS = 4000
    };

    typedef struct {
        char      c;
        RgbaColor color;
    } Color;
    static const Color fgColors[];
    static const Color bgColors[];

    float bgColorTable[256*3];
    float fgColorTable[256*3];

    enum {
        CHAR_WIDTH_    = 9,
        CHAR_HEIGHT    = 16,
        LINE_HEIGHT    = 20,
        LEFT_MARGIN    = 6,
    };

#define CHECK_FALSE "\xEE\x80\x80" // U+E000
#define CHECK_TRUE  "\xEE\x80\x81"
#define RADIO_FALSE "\xEE\x80\x82"
#define RADIO_TRUE  "\xEE\x80\x83"

    int scrollPos;      // The scrollbar position, in half-row units
    int halfRows;       // The height of our window, in half-row units

    uint32_t text[MAX_ROWS][MAX_COLS];
    typedef void LinkFunction(int link, uint32_t v);
    enum { NOT_A_LINK = 0 };
    struct Cell {
        char            fg;
        char            bg;
        RgbaColor       bgRgb;
        int             link;
        uint32_t        data;
        LinkFunction   *f;
        LinkFunction   *h;
    }       meta[MAX_ROWS][MAX_COLS];
    int hoveredRow, hoveredCol;

    // A link, as it's told from any other, wherever it's shown; or none.
    struct CellLink {
        int             link;
        uint32_t        data;
        LinkFunction   *f;
    };
    CellLink LinkAt(int r, int c) const;
    static bool SameLink(const CellLink &a, const CellLink &b);

    // The user at work in the window: the mouse in it, where, and when it last
    // did anything there; the link under it then, and whether the window's
    // been shown again since; whether a link the user clicked is being done,
    // and an edit box it opened; and whether the user's just done something,
    // whose showing isn't held. What's shown again meanwhile, if it would move
    // or change the links, is held back, till the user's done; and how.
    enum { HOLD_MS = 2000, HOLD_CHECK_MS = 500, HOLD_RETRY_MS = 100 };
    struct {
        bool        inside;
        double      x, y;
        int64_t     at, triedAt;
        CellLink    hovered;
        bool        shownSince;
        bool        inEvent;
        bool        editing;
        bool        acted;
        bool        trying;
        bool        heldBack;
    } user = {};
    Platform::TimerRef holdTimer;
    struct HeldRows {
        int                     rows, scrollPos, hoveredRow, hoveredCol, halfRow;
        bool                    shownSince;
        std::vector<int>        top;
        std::vector<uint32_t>   text;
        std::vector<Cell>       meta;
    };
    void UserAt(double x, double y);
    void UserHovered(int r, int c);
    bool ClickMeant(int r, int c);
    void UserLeft();
    void UserActed();
    bool HoldsRedraw();
    uint64_t LayoutPrint() const;
    void SaveRows(HeldRows *held) const;
    void RestoreRows(const HeldRows &held);
    bool TryHeld();
    void HoldBack();
    void FindHovered();

    int top[MAX_ROWS]; // in half-line units, or -1 for unused
    int rows;
    bool clearedOnce;

    Platform::WindowRef window;
    std::shared_ptr<ViewportCanvas> canvas;

    void MakeColorTable(const Color *in, float *out);
    void Printf(bool half, const char *fmt, ...);
    void ClearScreen();
    // Fitted to the window again, and, unless it's said not to be, drawn.
    void Resize(bool redraw = true);
    void ScrollbarEvent(double newPos);
    // Into a print: the rows of text, where each is, and where it's scrolled;
    // all of them, or only those drawn, as scrolled.
    void PrintRows(ShownPrinter *p, bool onlyDrawn = false) const;
    std::string PadToColumns(const std::string &str, int cols);

    // Painting: the canvas, set up for the window; the text on it; and then
    // done. And which row and column of the text is at a point; and the link
    // underlined, with the mouse at a row and column, as where it starts, or
    // -1 if none is.
    bool StartPaint(UiCanvas *uiCanvas, double *width, double *height);
    void PaintText(UiCanvas *uiCanvas, double width);
    void FinishPaint();
    bool RowColAt(double x, double y, int *r, int *c);
    int UnderlinedAt(int r, int c) const;

    struct {
        int     halfRow;
        int     col;
        // Whether it's shown, which with no window, as when testing, is all
        // there is of it; and what it was opened with.
        bool    shown;
        std::string value;

        struct {
            RgbaColor rgb;
            double    h, s, v;
            bool      show;
            bool      picker1dActive;
            bool      picker2dActive;
        }       colorPicker;

        // The link it was opened from, which it's kept with: the half-row of
        // that link's row, and how far below that it is; whether it's yet to
        // be shown again since, and whether, being shown again, it's gone.
        struct {
            bool        set;
            bool        fresh;
            bool        lost;
            CellLink    link;
            int         top, below;
        }       anchor;
    } editControl;

    void HideEditControl();
    void ShowEditControl(int col, const std::string &str, int halfRow = -1);
    void KeepEditWithRow();
    void PlaceEditor();
};

class TextWindow : public TextGridWindow {
public:
    void Draw(Canvas *canvas);

    void Paint();
    void MouseEvent(bool isClick, bool leftDown, double x, double y);
    void MouseLeave();

    enum DrawOrHitHow : uint32_t {
        PAINT = 0,
        HOVER = 1,
        CLICK = 2
    };
    void DrawOrHitTestIcons(UiCanvas *canvas, DrawOrHitHow how,
                            double mx, double my);
    Button *hoveredButton;
    // All that Paint draws, as a number, to tell whether showing it again has
    // changed it since it was last drawn; when it hasn't, it isn't drawn again.
    uint64_t ShownPrint();
    uint64_t shownPrint;

    // A dimension's spinner held down, which steps it again and again, until
    // it's let go, or the mouse leaves it; and the wheel over a spinner,
    // which steps it as the spinner does.
    struct {
        Platform::TimerRef timer;
        hConstraint        constraint;
        int                link;
        bool               down;
    } nudgeHeld = {};
    bool HoveredSpinner(hConstraint *hc, int *link);
    void HoldNudge(hConstraint hc, int link);
    void RepeatNudge();
    bool NudgeByWheel(double x, double y, double delta, bool fine);

    Vector HsvToRgb(Vector hsv);
    Vector RgbToHsv(Vector rgb);
    std::shared_ptr<Pixmap> HsvPattern2d(int w, int h);
    std::shared_ptr<Pixmap> HsvPattern1d(double hue, double sat, int w, int h);
    void ColorPickerDone();
    bool DrawOrHitTestColorPicker(UiCanvas *canvas, DrawOrHitHow how,
                                  bool leftDown, double x, double y);

    void Init();

    void Show();
    // Shown again, as asked for, unless that's held back; whether it was.
    bool ShowUnlessHeld();
    // What the row just printed is for, from one column to another of it,
    // said when hovered over; as the motion window's are.
    void AddTip(int col0, int col1, const std::string &text);
    struct Tip {
        int         row, col0, col1;
        std::string text;
    };
    std::vector<Tip>    tips;
    // What's said now, and for which cells, as rows alike say the same.
    std::string         shownTip;
    int                 shownRow = -1, shownCol0 = -1;
    const Tip *TipAt(int row, int col);
    void ShowTipAt(int r, int c);
    void HideTip();

    // State for the screen that we are showing in the text window.
    enum class Screen : uint32_t {
        LIST_OF_GROUPS      = 0,
        GROUP_INFO          = 1,
        GROUP_SOLVE_INFO    = 2,
        CONFIGURATION       = 3,
        STEP_DIMENSION      = 4,
        LIST_OF_STYLES      = 5,
        STYLE_INFO          = 6,
        PASTE_TRANSFORMED   = 7,
        EDIT_VIEW           = 8,
        TANGENT_ARC         = 9,
        IMAGE_FIT           = 10,
        POSE_INFO           = 11
    };
    typedef struct {
        Screen  screen;

        hGroup      group;
        hStyle      style;

        hConstraint constraint;
        // The pose shown, as PoseLink makes it.
        uint32_t    pose;

        struct {
            int         times;
            Vector      trans;
            double      theta;
            Vector      origin;
            double      scale;
        }           paste;
    } ShownState;
    ShownState shown;

    enum class Edit : uint32_t {
        NOTHING               = 0,
        // For multiple groups
        TIMES_REPEATED        = 1,
        GROUP_NAME            = 2,
        GROUP_SCALE           = 3,
        GROUP_COLOR           = 4,
        GROUP_OPACITY         = 5,
        GROUP_DUPLICATE       = 6,
        // For the configuration screen
        LIGHT_DIRECTION       = 100,
        LIGHT_INTENSITY       = 101,
        COLOR                 = 102,
        CHORD_TOLERANCE       = 103,
        MAX_SEGMENTS          = 104,
        CAMERA_TANGENT        = 105,
        GRID_SPACING          = 106,
        DIGITS_AFTER_DECIMAL  = 107,
        DIGITS_AFTER_DECIMAL_DEGREE = 108,
        EXPORT_SCALE          = 109,
        EXPORT_OFFSET         = 110,
        CANVAS_SIZE           = 111,
        G_CODE_DEPTH          = 112,
        G_CODE_SAFE_HEIGHT    = 113,
        G_CODE_PASSES         = 114,
        G_CODE_FEED           = 115,
        G_CODE_PLUNGE_FEED    = 116,
        AUTOSAVE_INTERVAL     = 117,
        LIGHT_AMBIENT         = 118,
        FIND_CONSTRAINT_TIMEOUT = 119,
        EXPLODE_DISTANCE      = 120,
        ANIMATION_SPEED       = 121,
        STREAM_PORT           = 122,
        BRIDGE_PORT           = 123,
        // For TTF text
        TTF_TEXT              = 300,
        // For the step dimension screen
        STEP_DIM_FINISH       = 400,
        STEP_DIM_STEPS        = 401,
        // For the styles stuff
        STYLE_WIDTH           = 500,
        STYLE_TEXT_HEIGHT     = 501,
        STYLE_TEXT_ANGLE      = 502,
        STYLE_COLOR           = 503,
        STYLE_FILL_COLOR      = 504,
        STYLE_NAME            = 505,
        BACKGROUND_COLOR      = 506,
        STYLE_STIPPLE_PERIOD  = 508,
        // For paste transforming
        PASTE_TIMES_REPEATED  = 600,
        PASTE_ANGLE           = 601,
        PASTE_SCALE           = 602,
        // For view
        VIEW_SCALE            = 700,
        VIEW_ORIGIN           = 701,
        VIEW_PROJ_RIGHT       = 702,
        VIEW_PROJ_UP          = 703,
        // For tangent arc
        TANGENT_ARC_RADIUS    = 800,
        // For helix pitch
        HELIX_PITCH           = 802,
        // For the dimensions on the home screen
        CONSTRAINT_VALUE      = 900,
        // For poses
        POSE_S                = 901,
        POSE_STEPS            = 902,
        NUDGE_ANGLE           = 903,
        NUDGE_LENGTH          = 904,
        POSE_TIME             = 905,
        POSE_PLAY_SPEED       = 906,
        DIM_MAX_SPEED         = 907,
        DIM_MAX_ACCEL         = 908,
        DIM_PEAK_SPEED        = 909,
        DIM_PEAK_ACCEL        = 910,
        POSE_RAMP             = 911,
        POSE_AT_TIME          = 912,
        POINT_MAX_SPEED       = 913,
        POINT_MAX_ACCEL       = 914,
        POINT_PEAK_SPEED      = 915,
        POINT_PEAK_ACCEL      = 916,
        POSE_BLEND            = 917,
        POSE_JERK             = 918,
        CONSTRAINT_ALIAS      = 919,
        CONSTRAINT_LIMIT_MIN  = 920,
        CONSTRAINT_LIMIT_MAX  = 921,
        POSE_ALIAS            = 922,
        POSE_LINK             = 923,
        MOTION_SET_NAME       = 924,
        OBSTACLE_CLEARANCE    = 925,
        OBSTACLE_DEFAULT      = 926,
        DRIVE_SET_NAME        = 927,
        CONSTRAINT_UNC_REPEAT = 930,
        CONSTRAINT_UNC_FIXED  = 931,
        // In the motion tools.
        DESIGN_VALUE          = 950,
        SWEEP_FROM            = 951,
        SWEEP_TO              = 952,
        SWEEP_COUNT           = 953,
        SINGULAR_BELOW        = 954,
        EXPORT_EVERY          = 955,
        CLEARANCE_GOAL        = 956,
        CLEARANCE_OF          = 957,
        OBSTACLE_GOAL         = 928
    };
    struct {
        bool        showAgain;
        Edit        meaning;
        int         i;
        hGroup      group;
        hRequest    request;
        hStyle      style;
        hConstraint constraint;
    } edit;

    static void ReportHowGroupSolved(hGroup hg);

    void ShowEditControlWithColorPicker(int col, RgbaColor rgb);

    void ClearSuper();

    void ShowHeader(bool withNav);
    // These are self-contained screens, that show some information about
    // the sketch.
    void ShowListOfGroups();
    void ShowGroupDimensions(hGroup hg);
    void ShowPoses(hGroup hg, bool onHome);
    void ShowGroupInfo();
    void ShowGroupSolveInfo();
    void ShowConfiguration();
    void ShowListOfStyles();
    void ShowStyleInfo();
    void ShowStepDimension();
    void ShowPasteTransformed();
    void ShowEditView();
    void ShowTangentArc();
    void ShowImageFit();
    void ShowPoseInfo();
    // Special screen, based on selection
    void DescribeSelection();
    void ShowObstacleInfo(hEntity of);

    void GoToScreen(Screen screen);

    // All of these are callbacks from the GUI code; first from when
    // we're describing an entity
    static void ScreenEditTtfText(int link, uint32_t v);
    static void ScreenToggleTtfKerning(int link, uint32_t v);
    static void ScreenSetTtfFont(int link, uint32_t v);
    static void ScreenUnselectAll(int link, uint32_t v);

    // when we're describing a constraint
    static void ScreenConstraintToggleReference(int link, uint32_t v);
    static void ScreenConstraintToggleWatched(int link, uint32_t v);
    static void ScreenConstraintToggleDesignVar(int link, uint32_t v);
    static void ScreenConstraintSigned(int link, uint32_t v);
    static void ScreenConstraintFlipJoint(int link, uint32_t v);
    static void ScreenOverlapSide(int link, uint32_t v);
    static void ScreenOverlapReshapes(int link, uint32_t v);
    // An obstacle's clearance typed; it made the other kind, or not one; and
    // the clearance that new ones keep.
    static void ScreenChangeObstacleClearance(int link, uint32_t v);
    static void ScreenChangeObstacleGoal(int link, uint32_t v);
    static void ScreenSelectRigidBody(int link, uint32_t v);
    static void ScreenObstacleKind(int link, uint32_t v);
    static void ScreenChangeDefaultClearance(int link, uint32_t v);
    static void ScreenOverlapPushClear(int link, uint32_t v);
    static void ScreenChangeConstraintAlias(int link, uint32_t v);
    static void ScreenChangeConstraintLimit(int link, uint32_t v);
    static void ScreenChangeConstraintUnc(int link, uint32_t v);
    static void ScreenConstraintShowAsRadius(int link, uint32_t v);

    // and the rest from the stuff in textscreens.cpp
    static void ScreenSelectGroup(int link, uint32_t v);
    static void ScreenActivateGroup(int link, uint32_t v);
    static void ScreenToggleGroupShown(int link, uint32_t v);
    static void ScreenGroupPaths(int link, uint32_t v);
    static void ScreenHowGroupSolved(int link, uint32_t v);
    static void ScreenShakeFreedoms(int link, uint32_t v);
    static void ScreenShowGroupsSpecial(int link, uint32_t v);
    static void ScreenDeleteGroup(int link, uint32_t v);
    static void ScreenDuplicateGroup(int link, uint32_t v);

    static void ScreenHoverGroupWorkplane(int link, uint32_t v);
    static void ScreenHoverRequest(int link, uint32_t v);
    static void ScreenImageFit(int link, uint32_t v);
    static void ScreenHoverEntity(int link, uint32_t v);
    static void ScreenHoverConstraint(int link, uint32_t v);
    static void ScreenSelectRequest(int link, uint32_t v);
    static void ScreenSelectEntity(int link, uint32_t v);
    static void ScreenSelectConstraint(int link, uint32_t v);

    static void ScreenChangeGroupOption(int link, uint32_t v);
    static void ScreenChangeGroupShow(int link, uint32_t v);
    static void ScreenColor(int link, uint32_t v);
    static void ScreenOpacity(int link, uint32_t v);

    static void ScreenShowListOfStyles(int link, uint32_t v);
    static void ScreenShowStyleInfo(int link, uint32_t v);
    static void ScreenDeleteStyle(int link, uint32_t v);
    static void ScreenChangeStylePatternType(int link, uint32_t v);
    static void ScreenChangeStyleYesNo(int link, uint32_t v);
    static void ScreenCreateCustomStyle(int link, uint32_t v);
    static void ScreenLoadFactoryDefaultStyles(int link, uint32_t v);
    static void ScreenAssignSelectionToStyle(int link, uint32_t v);

    static void ScreenShowConfiguration(int link, uint32_t v);
    static void ScreenShowEditView(int link, uint32_t v);
    static void ScreenGoToWebsite(int link, uint32_t v);

    static void ScreenChangeArcDimDefault(int link, uint32_t v);
    static void ScreenChangeShowFullFilePath(int link, uint32_t v);
    static void ScreenChangeFixExportColors(int link, uint32_t v);
    static void ScreenChangeExportBackgroundColor(int link, uint32_t v);
    static void ScreenChangeBackFaces(int link, uint32_t v);
    static void ScreenChangeShowContourAreas(int link, uint32_t v);
    static void ScreenChangeCheckClosedContour(int link, uint32_t v);
    static void ScreenChangeCameraNav(int link, uint32_t v);
    static void ScreenChangeTurntableNav(int link, uint32_t v);
    static void ScreenChangeImmediatelyEditDimension(int link, uint32_t v);
    static void ScreenChangeAutomaticLineConstraints(int link, uint32_t v);
    static void ScreenChangePwlCurves(int link, uint32_t v);
    static void ScreenChangeCanvasSizeAuto(int link, uint32_t v);
    static void ScreenChangeCanvasSize(int link, uint32_t v);
    static void ScreenChangeShadedTriangles(int link, uint32_t v);

    static void ScreenAllowRedundant(int link, uint32_t v);

    struct {
        double  finish;
        int     steps;

        Platform::TimerRef timer;
        int64_t time;
        int     step;
    } stepDim;
    static void ScreenStepDimSteps(int link, uint32_t v);
    static void ScreenStepDimFinish(int link, uint32_t v);
    static void ScreenStepDimGo(int link, uint32_t v);

    static void ScreenChangeTangentArc(int link, uint32_t v);

    static void ScreenPasteTransformed(int link, uint32_t v);

    static void ScreenHome(int link, uint32_t v);
    static void ScreenEditConstraintValue(int link, uint32_t v);
    static void ScreenToggleConstraintReference(int link, uint32_t v);
    static void ScreenDeleteConstraint(int link, uint32_t v);
    static void ScreenToggleFollowing(int link, uint32_t v);
    static void ScreenPoseMode(int link, uint32_t v);
    static void ScreenPoseTeach(int link, uint32_t v);
    static void ScreenPoseGo(int link, uint32_t v);
    static void ScreenPoseEdit(int link, uint32_t v);
    static void ScreenPoseAddDrivers(int link, uint32_t v);
    static void ScreenPoseNext(int link, uint32_t v);
    static void ScreenPoseInfo(int link, uint32_t v);
    static void ScreenPoseAlias(int link, uint32_t v);
    static void ScreenPoseLinking(int link, uint32_t v);
    static void ScreenPoseStep(int link, uint32_t v);
    static void ScreenPosePlay(int link, uint32_t v);
    static void ScreenPoseLoop(int link, uint32_t v);
    static void ScreenPoseChangeS(int link, uint32_t v);
    static void ScreenPoseChangeSteps(int link, uint32_t v);
    static void ScreenPosePreview(int link, uint32_t v);
    static void ScreenPoseSelectMoving(int link, uint32_t v);
    static void ScreenPoseInsert(int link, uint32_t v);
    static void ScreenPoseDelete(int link, uint32_t v);
    static void ScreenPoseLock(int link, uint32_t v);
    static void ScreenPoseTick(int link, uint32_t v);
    static void ScreenPoseUntickAll(int link, uint32_t v);
    static void ScreenPoseCopyTicked(int link, uint32_t v);
    static void ScreenPoseUnpin(int link, uint32_t v);
    static void ScreenPoseState(int link, uint32_t v);
    static void ScreenPoseDefines(int link, uint32_t v);
    static void ScreenTogglePoseLocked(int link, uint32_t v);
    static void ScreenPoseSoft(int link, uint32_t v);
    static void ScreenPoseEnvelope(int link, uint32_t v);
    static void ScreenBodyCommand(int link, uint32_t v);
    static void ScreenBranchFlips(int link, uint32_t v);
    static void ScreenNudgeConstraint(int link, uint32_t v);
    static void ScreenChangeNudge(int link, uint32_t v);
    static void ScreenPoseChangeTime(int link, uint32_t v);
    static void ScreenPoseChangeSpeed(int link, uint32_t v);
    static void ScreenShowMotion(int link, uint32_t v);
    static void ScreenFollowPoint(int link, uint32_t v);
    static void ScreenPoseHideOthers(int link, uint32_t v);
    static void ScreenHideUnaliased(int link, uint32_t v);
    static void ScreenMotionSet(int link, uint32_t v);
    void ShowMotionSets(hGroup hg);
    void ShowGroupPaths(hGroup hg);
    static void ScreenDriveSet(int link, uint32_t v);
    void ShowDriveSets(hGroup hg, bool onHome);

    // These ones do stuff with the edit control
    static void ScreenChangeExprA(int link, uint32_t v);
    static void ScreenChangeGroupName(int link, uint32_t v);
    static void ScreenChangeGroupScale(int link, uint32_t v);
    static void ScreenChangeHelixPitch(int link, uint32_t v);
    static void ScreenChangePitchOption(int link, uint32_t v);
    static void ScreenChangeLightDirection(int link, uint32_t v);
    static void ScreenChangeLightIntensity(int link, uint32_t v);
    static void ScreenChangeLightAmbient(int link, uint32_t v);
    static void ScreenChangeColor(int link, uint32_t v);
    static void ScreenChangeChordTolerance(int link, uint32_t v);
    static void ScreenChangeMaxSegments(int link, uint32_t v);
    static void ScreenChangeExportChordTolerance(int link, uint32_t v);
    static void ScreenChangeExportMaxSegments(int link, uint32_t v);
    static void ScreenChangeCameraTangent(int link, uint32_t v);
    static void ScreenChangeGridSpacing(int link, uint32_t v);
    static void ScreenChangeExplodeDistance(int link, uint32_t v);
    static void ScreenChangeDigitsAfterDecimal(int link, uint32_t v);
    static void ScreenChangeDigitsAfterDecimalDegree(int link, uint32_t v);
    static void ScreenChangeUseSIPrefixes(int link, uint32_t v);
    static void ScreenChangeExportScale(int link, uint32_t v);
    static void ScreenChangeExportOffset(int link, uint32_t v);
    static void ScreenChangeGCodeParameter(int link, uint32_t v);
    static void ScreenChangeAutosaveInterval(int link, uint32_t v);
    static void ScreenChangeFindConstraintTimeout(int link, uint32_t v);
    static void ScreenChangeAnimationSpeed(int link, uint32_t v);
    static void ScreenChangeStreamDimensions(int link, uint32_t v);
    static void ScreenChangeStreamPort(int link, uint32_t v);
    static void ScreenChangeBridge(int link, uint32_t v);
    static void ScreenChangeBridgePort(int link, uint32_t v);
    static void ScreenChangeBridgeConfig(int link, uint32_t v);
    static void ScreenChangeStyleName(int link, uint32_t v);
    static void ScreenChangeStyleMetric(int link, uint32_t v);
    static void ScreenChangeStyleTextAngle(int link, uint32_t v);
    static void ScreenChangeStyleColor(int link, uint32_t v);
    static void ScreenChangeBackgroundColor(int link, uint32_t v);
    static void ScreenChangePasteTransformed(int link, uint32_t v);
    static void ScreenChangeViewScale(int link, uint32_t v);
    static void ScreenChangeViewToFullScale(int link, uint32_t v);
    static void ScreenChangeViewOrigin(int link, uint32_t v);
    static void ScreenChangeViewProjection(int link, uint32_t v);

    bool EditControlDoneForStyles(const std::string &s);
    bool EditControlDoneForConfiguration(const std::string &s);
    bool EditControlDoneForPaste(const std::string &s);
    bool EditControlDoneForView(const std::string &s);
    void EditControlDone(std::string s);

    // A link's data for a pose of a group: the group, and which pose.
    static uint32_t PoseLink(hGroup hg, int index) { return (hg.v << 5) | (uint32_t)index; }
    static hGroup PoseLinkGroup(uint32_t v) { return hGroup{ v >> 5 }; }
    static int PoseLinkIndex(uint32_t v) { return (int)(v & 31); }
    // The colour of a dimension's name, by its kind.
    static char KindColor(const Constraint *c);
};

// The motion of the active group, as it goes between its poses in time:
// playing it, and going to a time; a table of the moves, how long each takes
// and what set that; a table of the dimensions that drive any move, their
// limits, and how fast each goes, and speeds up or slows down, in the move
// that S is in, and in any; and plots of those, a row of them for each, of its
// value, speed and acceleration against time, which S can be moved along by
// clicking or dragging on them. Hovering over any of it says what it is.
class MotionWindow : public TextGridWindow {
public:
    void Init();
    void Show();
    // Shown again, as asked for, unless that's held back; whether it was.
    bool ShowUnlessHeld();
    void ShowMotion();
    void Paint();
    void MouseEvent(bool isClick, bool leftDown, double x, double y);
    void MouseLeave();
    void EditAt(int col, const std::string &str);
    void EditControlDone(std::string s);

    struct {
        TextWindow::Edit    meaning;
        hGroup              group;
        int                 i;
        hConstraint         constraint;
        hEntity             point;
    } edit;

    // What the cells of the tables are, from one column to another of a row
    // of the text, said when hovered over; and what's said now.
    struct Tip {
        int         row, col0, col1;
        std::string text;
    };
    std::vector<Tip>    tips;
    std::string         shownTip;
    void AddTip(int col0, int col1, const std::string &text);
    const Tip *TipAt(int row, int col);

    // The plots: a row of them for each of the dimensions that drive any move,
    // then for each of the points that they place; each with its value, or
    // for a point how far it has gone along its path, and its speed and its
    // acceleration, at each of the times, found from the walk; the range of
    // each to plot, and its limit, if any; its units and colour; and the row
    // of text that it begins on.
    enum { PLOT_ROWS = 4, PLOT_NAME_COLS = 24 };
    enum { VALUE = 0, SPEED = 1, ACCEL = 2 };
    enum { UNIT_NONE = 0, UNIT_ANGLE = 1, UNIT_DISTANCE = 2 };
    struct PlotRow {
        hConstraint         dim;
        hEntity             point;
        int                 unit;
        char                color;
        int                 row;
        std::vector<double> curve[3];
        double              low[3], high[3], limit[3];
    };
    hGroup                              group;
    int                                 plotHeaderRow;
    std::vector<PlotRow>                plots;
    std::vector<double>                 curveTime;
    std::vector<double>                 poseTimes;
    double                              totalTime;
    double                              nowTime;
    bool                                scrubbing;
    bool                                scrubRemembered;
    int                                 scrubColumn;

    // Where each plot is in the window, for a window this wide; which column
    // of them a point is in, and the time there; and the time at a point
    // across a column, as far as the plots go, as when dragging.
    struct PlotBox {
        double      left, right, top, bottom;
        size_t      dim;
        int         quantity;
    };
    std::vector<PlotBox> PlotBoxes(double width);
    // All that's shown, as a number, to tell if it's changed since it was
    // last drawn; when it hasn't, it isn't drawn again.
    uint64_t ShownPrint() const;
    uint64_t shownPrint = 0;
    bool PlotTimeAt(double width, double x, double y, int *column, double *t);
    double PlotTimeAcross(double width, int column, double x);
    void ScrubTo(double t);
    void PaintPlots(UiCanvas *uiCanvas, double width);

    // What's typed for them, shared with the property browser.
    static bool EditPlaySpeed(const std::string &s);
    static bool EditMoveTime(hGroup hg, int to, const std::string &s);
    static bool EditBlend(hGroup hg, int at, const std::string &s);
    static bool EditJerk(hGroup hg, int to, const std::string &s);

    static void ScreenChangeSpeed(int link, uint32_t v);
    static void ScreenChangeTimeNow(int link, uint32_t v);
    static void ScreenChangeMoveTime(int link, uint32_t v);
    static void ScreenChangeRamp(int link, uint32_t v);
    static void ScreenChangeBlend(int link, uint32_t v);
    static void ScreenChangeJerk(int link, uint32_t v);
    static void ScreenChangeLimit(int link, uint32_t v);
    static void ScreenChangePeak(int link, uint32_t v);
    static void ScreenChangePointLimit(int link, uint32_t v);
    static void ScreenChangePointPeak(int link, uint32_t v);
    static void ScreenExport(int link, uint32_t v);
    static void ScreenExportAnalysis(int link, uint32_t v);
    static void ScreenAnalysisSet(int link, uint32_t v);
    static void ScreenAnalysisVideo(int link, uint32_t v);

    // Its tabs: the timing, as above; the design variables, and sweeping
    // them; checks on the moves; and what's made of them. See motiontabs.cpp.
    enum { TAB_TIMING = 0, TAB_DESIGN = 1, TAB_CHECKS = 2, TAB_OUTPUT = 3, TAB_UNCERTAINTY = 4 };
    int tab = TAB_TIMING;
    void ShowTabs(Group *g);
    bool ShowHowToBegin(Group *g);
    void ShowDesign(hGroup hg);
    void ShowWatched(hGroup hg);
    void ShowNearSingular(hGroup hg);
    void ShowClearances(hGroup hg);
    // A link to an obstacle's clearance, by its place in the list, and of
    // one of its bodies, by its place among them.
    static uint32_t ClearanceLink(size_t obstacle, size_t body);
    void ShowSweepGap(hGroup hg);
    void ShowOutput(hGroup hg);
    // The uncertainty: the ± of the inputs, and what's tracked and what's
    // measured, as they make it. See uncertainty.cpp and motiontabs.cpp.
    void ShowUncertainty(hGroup hg);
    static void ScreenUncTrack(int link, uint32_t v);
    static void ScreenUncUntrack(int link, uint32_t v);
    static void ScreenUncHide(int link, uint32_t v);
    void ShowOverlays();
    bool EditTabDone(const std::string &s);
    static void ShowTab(int tab);
    static void MenuMotion(Command id);
    static void ScreenTab(int link, uint32_t v);
    static void ScreenSweepGapOther(int link, uint32_t v);
    static void ScreenSweepGapFind(int link, uint32_t v);
    static void ScreenSweepGapMouse(int link, uint32_t v);
    static void ScreenSweepGapClear(int link, uint32_t v);
    static void ScreenSweepClear(int link, uint32_t v);
    static void ScreenSweepEverySet(int link, uint32_t v);
    static void ScreenSweepGapEverySet(int link, uint32_t v);
    static void ScreenGuide(int link, uint32_t v);
    static void ScreenChangeSingularBelow(int link, uint32_t v);
    static void ScreenPathsAsSplines(int link, uint32_t v);
    static void ScreenChangeExportEvery(int link, uint32_t v);
    static void ScreenExportAs(int link, uint32_t v);
    static void ScreenMarkSelected(int link, uint32_t v);
    static void ScreenUnmark(int link, uint32_t v);
    static void ScreenChangeDesignValue(int link, uint32_t v);
    static void ScreenSweepOther(int link, uint32_t v);
    static void ScreenSweepFrom(int link, uint32_t v);
    static void ScreenSweepTo(int link, uint32_t v);
    static void ScreenSweepCount(int link, uint32_t v);
    static void ScreenSweepRun(int link, uint32_t v);
    static void ScreenSweepApply(int link, uint32_t v);
    static void ScreenWatchSelected(int link, uint32_t v);
    static void ScreenClearanceSelected(int link, uint32_t v);
    static void ScreenUnwatch(int link, uint32_t v);
    static void ScreenShowOverlay(int link, uint32_t v);
    static void ScreenRemoveOverlay(int link, uint32_t v);
    static void ScreenHoverObstacle(int link, uint32_t v);
    static void ScreenSelectObstacle(int link, uint32_t v);
    static void ScreenHoverClearanceBody(int link, uint32_t v);
    static void ScreenSelectClearanceBody(int link, uint32_t v);
    static void ScreenClearanceGo(int link, uint32_t v);
    static void ScreenClearanceOpen(int link, uint32_t v);
    static void ScreenClearanceShown(int link, uint32_t v);
    static void ScreenPushToGoals(int link, uint32_t v);
    static void ScreenChangeObstacleGoal(int link, uint32_t v);
    static void ScreenChangeObstacleClearanceHere(int link, uint32_t v);
};

class GraphicsWindow {
public:
    void Init();

    Platform::WindowRef   window;

    void PopulateMainMenu();
    void PopulateRecentFiles();

    Platform::KeyboardEvent AcceleratorForCommand(Command id);
    void ActivateCommand(Command id);
    // Each command on the menus, with the menu it's on, as labelled there.
    static void ForEachCommand(
        const std::function<void(const char *menu, const char *label, Command id)> &f);

    static void MenuView(Command id);
    static void MenuEdit(Command id);
    static void MenuRequest(Command id);
    void DeleteSelection();
    void CopySelection();
    void PasteClipboard(Vector trans, double theta, double scale);
    static void MenuClipboard(Command id);

    Platform::MenuRef openRecentMenu;
    Platform::MenuRef linkRecentMenu;

    Platform::MenuItemRef showGridMenuItem;
    Platform::MenuItemRef snapToImageMenuItem;
    Platform::MenuItemRef dimSolidModelMenuItem;
    Platform::MenuItemRef showIndependentGroupsMenuItem;
    Platform::MenuItemRef perspectiveProjMenuItem;
    Platform::MenuItemRef explodeMenuItem;
    Platform::MenuItemRef showToolbarMenuItem;
    Platform::MenuItemRef showTextWndMenuItem;
    Platform::MenuItemRef showMotionWndMenuItem;
    Platform::MenuItemRef fullScreenMenuItem;

    Platform::MenuItemRef unitsMmMenuItem;
    Platform::MenuItemRef unitsMetersMenuItem;
    Platform::MenuItemRef unitsInchesMenuItem;
    Platform::MenuItemRef unitsFeetInchesMenuItem;

    Platform::MenuItemRef inWorkplaneMenuItem;
    Platform::MenuItemRef in3dMenuItem;

    Platform::MenuItemRef undoMenuItem;
    Platform::MenuItemRef redoMenuItem;

    std::shared_ptr<ViewportCanvas> canvas;
    std::shared_ptr<BatchCanvas>    persistentCanvas;
    bool persistentDirty;
    // The linked groups whose entities are kept as they were, as a large
    // drawing is, drawn by themselves: so that they're drawn again only when
    // how they look changes, not at each frame of a move over them; and what
    // they were drawn as, to see that. Regenerating marks only the rest dirty.
    std::shared_ptr<BatchCanvas>    steadyCanvas;
    uint64_t steadyDrawnAs;
    bool entitiesDirty;
    uint64_t SteadyLook();
    // The path preview, which changes only when the moves are walked again:
    // the moves into and out of a pose being edited by themselves, which are
    // all that change as it's shaped; and the rest.
    std::shared_ptr<BatchCanvas>    previewCanvas, previewEditedCanvas;
    bool previewDirty, previewEditedDirty;
    // Drawn into a canvas of its own, not the window's, as for an image: so
    // with none of the window's batches, each drawn into it instead; and, if
    // any, these lines in the top left corner, as what the image is of.
    bool drawingOffscreen;
    std::vector<std::string> caption;
    // Which steps were of the moves being edited, as they were drawn.
    std::vector<char> previewEditedSteps;
    // And of each path previewed, which body of the envelope it's drawn in the
    // colour of, as it was drawn.
    std::vector<int> previewPathBodies;
    void UpdatePreviewPathBodies();
    static RgbaColor BodyColor(int body);
    enum class PreviewPart { ALL, STILL, EDITED };

    // Drawn over the sketch by the motion tools, as the family of paths a
    // sweep finds: each overlay named, shown or hidden, its lines in the
    // sketch's own coordinates drawn in a batch of its own, again only when
    // they change; and places marked with a cross, sized on the screen.
    struct OverlayLine {
        std::vector<Vector> points;
        RgbaColor           color;
        double              width;
    };
    struct OverlayMark {
        Vector              at;
        RgbaColor           color;
    };
    struct Overlay {
        std::string                  name;
        bool                         shown;
        std::vector<OverlayLine>     lines;
        std::vector<OverlayMark>     marks;
        std::shared_ptr<BatchCanvas> batch;
        bool                         dirty;
    };
    std::vector<Overlay> overlays;
    Overlay *FindOverlay(const std::string &name);
    void SetOverlay(const std::string &name, std::vector<OverlayLine> lines,
                    std::vector<OverlayMark> marks = {});
    void ShowOverlay(const std::string &name, bool shown);
    void RemoveOverlay(const std::string &name);
    void DrawOverlays(Canvas *canvas, bool cached);
    // The groups' paths drawn as ghosts, see grouppaths.cpp; and the name of
    // the one under the mouse, as a tip, where the mouse is, in the window's
    // pixels from its top left; kept for the toolbar to leave as it is.
    void DrawGroupPaths(Canvas *canvas, bool cached);
    void SetGroupPathHover(int ghost, int step, Point2d mp);
    std::string groupPathTip;
    double      groupPathTipX, groupPathTipY;

    // These parameters define the map from 2d screen coordinates to the
    // coordinates of the 3d sketch points. We will use an axonometric
    // projection.
    Vector  offset;
    Vector  projRight;
    Vector  projUp;
    double  scale;
    struct {
        bool    mouseDown;
        // The user's middle or right button held down, as to pan or turn.
        bool    middleOrRightDown;
        Vector  offset;
        Vector  projRight;
        Vector  projUp;
        Point2d mouse;
        Point2d mouseOnButtonDown;
        Vector  marqueePoint;
        bool    startedMoving;
    }       orig;
    // We need to detect when the projection is changed to invalidate
    // caches for drawn items: which view it is, counting each change of it,
    // so that the boxes round entities on the screen found for another are
    // seen to be out of date, without going through them all.
    struct {
        Vector   offset;
        Vector   projRight;
        Vector   projUp;
        double   scale;
        double   tangent;
        uint32_t view;
    }       cached;
    void NoteView();
    void ListedAt(hGroup hg, int *start, int *end);
    // Of each group whose entities are kept, the boxes round them on the
    // screen, as they're listed, for hovering (see HitTestMakeSelection): for
    // the view they were found for, and what the group's entities were made
    // from then. And, for testing, whether to try every entity anyway.
    struct PickBoxes {
        uint32_t            view;
        uint64_t            madeFrom;
        std::vector<BBox>   box;
    };
    std::map<uint32_t, PickBoxes> pickBoxes;
    bool pickWithoutCulling;
    // Of each group whose entities are kept, which of them are drawn as the
    // view changes, the normals and workplanes, as they're listed after the
    // group's first (see DrawEntities): for what the group's entities were
    // made from, and how many there were.
    struct ViewDrawn {
        uint64_t            madeFrom;
        int                 n;
        std::vector<int>    at;
    };
    std::map<uint32_t, ViewDrawn> viewDrawn;

    // Most recent mouse position, updated every time the mouse moves.
    Point2d currentMousePosition;

    // When the user is dragging a point, don't solve multiple times without
    // allowing a paint in between. The extra solves are wasted if they're
    // not displayed.
    bool    havePainted;

    // Some state for the context menu.
    struct {
        bool        active;
    }       context;

    Camera GetCamera() const;
    Lighting GetLighting() const;

    void NormalizeProjectionVectors();
    Point2d ProjectPoint(Vector p);
    Vector ProjectPoint3(Vector p);
    Vector ProjectPoint4(Vector p, double *w);
    Vector UnProjectPoint(Point2d p);
    Vector UnProjectPoint3(Vector p);

    Platform::TimerRef animateTimer;
    void AnimateOnto(Quaternion quatf, Vector offsetf);
    void AnimateOntoWorkplane();

    Vector VectorFromProjs(Vector rightUpForward);
    void HandlePointForZoomToFit(Vector p, Point2d *pmax, Point2d *pmin,
                                 double *wmin, bool usePerspective,
                                 const Camera &camera);
    void ZoomToMouse(double delta);
    void LoopOverPoints(const std::vector<Entity *> &entities,
                        const std::vector<Constraint *> &constraints,
                        const std::vector<hEntity> &faces,
                        Point2d *pmax, Point2d *pmin,
                        double *wmin, bool usePerspective, bool includeMesh,
                        const Camera &camera);
    void ZoomToFit(bool includingInvisibles = false, bool useSelection = false);
    double ZoomToFit(const Camera &camera,
                     bool includingInvisibles = false, bool useSelection = false);

    hGroup  activeGroup;
    void EnsureValidActives();
    bool LockedInWorkplane();
    void SetWorkplaneFreeIn3d();
    hEntity ActiveWorkplane();
    void ForceTextWindowShown();

    // Operations that must be completed by doing something with the mouse
    // are noted here.
    enum class Pending : uint32_t {
        NONE                        = 0,
        COMMAND                     = 1,
        DRAGGING_POINTS             = 2,
        DRAGGING_NEW_POINT          = 3,
        DRAGGING_NEW_LINE_POINT     = 4,
        DRAGGING_NEW_CUBIC_POINT    = 5,
        DRAGGING_NEW_ARC_POINT      = 6,
        DRAGGING_CONSTRAINT         = 7,
        DRAGGING_RADIUS             = 8,
        DRAGGING_NORMAL             = 9,
        DRAGGING_NEW_RADIUS         = 10,
        DRAGGING_MARQUEE            = 11,
        DRAGGING_ALONG_PATH         = 12,
        DRAGGING_PIN                = 13,
        DRAGGING_DIM_VALUE          = 14,
    };

    struct {
        Pending              operation;
        Command              command;

        hRequest             request;
        hEntity              point;
        List<hEntity>        points;
        List<hRequest>       requests;
        hEntity              circle;
        hEntity              normal;
        hConstraint          constraint;

        const char          *description;
        Platform::Path       filename;

        bool                 hasSuggestion;
        Constraint::Type     suggestion;

        // Dragging along the path that what's dragged takes between the
        // poses: where it is at each of the walk's steps along the moves.
        std::vector<Vector>  path;
        // Dragging a pin: how far its target is from where the mouse first
        // was, in the plane it's dragged in; and where that plane is, in 3d.
        Vector               pinOffset, pinThrough;
    } pending;
    void ClearPending(bool scheduleShowTW = true);
    bool StartDraggingAlongPath(hEntity he);
    double SAlongPath(Point2d mp, double sNow);
    bool IsFromPending(hRequest r);
    void AddToPending(hRequest r);
    void ReplacePending(hRequest before, hRequest after);

    // The constraint that is being edited with the on-screen textbox.
    hConstraint constraintBeingEdited;

    bool SuggestLineConstraint(hRequest lineSegment, ConstraintBase::Type *type);

    Vector SnapToGrid(Vector p);
    Vector SnapToEntityByScreenPoint(Point2d pp, hEntity he);
    bool ConstrainPointByHovered(hEntity pt, const Point2d *projected = NULL);
    void DeleteTaggedRequests();
    hRequest AddRequest(Request::Type type, bool rememberForUndo);
    hRequest AddRequest(Request::Type type);

    class ParametricCurve {
    public:
        bool isLine; // else circle
        Vector p0, p1;
        Vector u, v;
        double r, theta0, theta1, dtheta;

        void MakeFromEntity(hEntity he, bool reverse);
        Vector PointAt(double t);
        Vector TangentAt(double t);
        double LengthForAuto();

        void CreateRequestTrimmedTo(double t, bool reuseOrig,
            hEntity orig, hEntity arc, bool arcFinish, bool pointf);
        void ConstrainPointIfCoincident(hEntity hpt);
    };
    void MakeTangentArc();
    void SplitLinesOrCurves();
    hEntity SplitEntity(hEntity he, Vector pinter);
    hEntity SplitLine(hEntity he, Vector pinter);
    hEntity SplitCircle(hEntity he, Vector pinter);
    hEntity SplitCubic(hEntity he, Vector pinter);
    void ReplacePointInConstraints(hEntity oldpt, hEntity newpt);
    void RemoveConstraintsForPointBeingDeleted(hEntity hpt);
    void FixConstraintsForRequestBeingDeleted(hRequest hr);
    void FixConstraintsForPointBeingDeleted(hEntity hpt);
    void EditConstraint(hConstraint constraint);

    // A selected entity. Or picked from the envelope of a group's moves, one
    // of each body, as body says: the whole body that the entity, one of its
    // lines or curves, moves with, which it stands for; to be the side of an
    // overlap rule, as all of that, and nothing else that acts on what's
    // selected, as on the entity.
    class Selection {
    public:
        int         tag;

        hEntity     entity;
        hConstraint constraint;
        bool        emphasized;
        bool        body;

        void Draw(bool isHovered, Canvas *canvas);

        void Clear();
        bool IsEmpty();
        bool Equals(Selection *b);
        bool HasEndpoints();
    };

    // A hovered entity, with its location relative to the cursor.
    class Hover {
    public:
        int         zIndex;
        double      distance;
        double      depth;
        Selection   selection;
    };

    List<Hover> hoverList;
    Selection hover;
    bool hoverWasSelectedOnMousedown;
    List<Selection> selection;
    const unsigned MAX_SELECTABLE_FACES = 3u;

    Selection ChooseFromHoverToSelect();
    Selection ChooseFromHoverToDrag();
    // Of the envelope of the active group's moves, one of each body, as it's
    // shown, the body whose outline is nearest the mouse, within so many
    // pixels; or -1.
    int EnvelopeBodyAt(Point2d mp, double reach);
    // Of the active group's pins, drawn in pose mode: the one hovered, plus
    // one, or 0 for none; the one whose head is within so many pixels of the
    // mouse, or -1; and where one dragged is taken, from where the mouse is.
    int hoveredPin;
    // The grip beside a dimension's label, that its value is dragged by, as
    // the label's drag only moves where it's drawn: of the dimension hovered,
    // kept while the mouse is over the grip; and whether it is. The value is
    // taken as typed, so that what's held stays held, as when it's stepped.
    hConstraint gripOf;
    // The dimension the wheel last stepped, and when: the rest of that turn of
    // the wheel steps it too, wherever its label has gone, not zooms.
    hConstraint wheelOf;
    int64_t wheelAt = 0;
    bool hoveredGrip = false;
    struct {
        double  start;      // its value as typed, as the drag began
        double  taken;      // how far the mouse has taken it, as typed
    } dimDrag;
    bool GripShown(const Constraint *c);
    Point2d GripAt(const Constraint *c);
    bool GripHit(const Constraint *c, Point2d mp);
    void DrawDimGrip(Canvas *canvas);
    void DragDimValue(Point2d mp, bool fine);
    int PosePinAt(Point2d mp, double reach);
    Vector PinDraggedTo(Point2d mp);
    void DrawPosePins(Canvas *canvas);
    void DrawUncertainty(Canvas *canvas);
    void HitTestMakeSelection(Point2d mp);
    void ClearSelection();
    void ClearNonexistentSelectionItems();
    /// This structure is filled by a call to GroupSelection().
    struct {
        std::vector<hEntity>     point;
        std::vector<hEntity>     entity;
        std::vector<hEntity>     anyNormal;
        std::vector<hEntity>     vector;
        std::vector<hEntity>     face;
        std::vector<hConstraint> constraint;
        // And the bodies picked from the envelope, each as the line or curve
        // that stands for it; counted in n, but as nothing else.
        std::vector<hEntity>     body;
        int         bodies;
        int         points;
        int         entities;
        int         workplanes;
        int         faces;
        int         lineSegments;
        int         circlesOrArcs;
        int         arcs;
        int         cubics;
        int         periodicCubics;
        int         anyNormals;
        int         vectors;
        int         constraints;
        int         stylables;
        int         constraintLabels;
        int         withEndpoints;
        int         n;                 ///< Number of selected items
    } gs;
    void GroupSelection();
    bool IsSelected(Selection *s);
    bool IsSelected(hEntity he);
    void MakeSelected(hEntity he);
    void MakeSelected(hConstraint hc);
    void MakeSelected(Selection *s);
    void MakeUnselected(hEntity he, bool coincidentPointTrick);
    void MakeUnselected(Selection *s, bool coincidentPointTrick);
    void SelectByMarquee();
    void ClearSuper();

    // The toolbar, in toolbar.cpp
    bool ToolbarDrawOrHitTest(int x, int y, UiCanvas *canvas,
                              Command *hitCommand, int *hitX, int *hitY);
    void ToolbarDraw(UiCanvas *canvas);
    bool ToolbarMouseMoved(int x, int y);
    bool ToolbarMouseDown(int x, int y);
    Command toolbarHovered;


    // This sets what gets displayed.
    bool    showWorkplanes;
    bool    showNormals;
    bool    showPoints;
    bool    showConstruction;

    enum class ShowConstraintMode : unsigned { SCM_NOSHOW, SCM_SHOW_ALL, SCM_SHOW_DIM };
    ShowConstraintMode showConstraints;

    bool    showTextWindow;
    bool    showMotionWindow;
    bool    showShaded;
    bool    showEdges;
    bool    showOutlines;
    bool    showFaces;
    bool    showFacesDrawing;
    bool    showFacesNonDrawing;
    bool    showMesh;
    void ToggleBool(bool *v);

    enum class DrawOccludedAs : unsigned { INVISIBLE, STIPPLED, VISIBLE };
    DrawOccludedAs drawOccludedAs;

    bool    showSnapGrid;
    bool    dimSolidModel;
    void DrawSnapGrid(Canvas *canvas);

    void AddPointToDraggedList(hEntity hp);
    void StartDraggingByEntity(hEntity he);
    void StartDraggingBySelection();
    void UpdateDraggedNum(Vector *pos, double mx, double my);
    void UpdateDraggedPoint(hEntity hp, double mx, double my);

    void Invalidate(bool clearPersistent = false);
    // All the entities, or just the steady ones, or all but those.
    enum class Steady { ALL, ONLY, NOT };
    void DrawEntities(Canvas *canvas, bool persistent, Steady steady = Steady::ALL);
    void DrawPersistent(Canvas *canvas, Steady steady = Steady::ALL);
    void DrawPosePreview(Canvas *canvas, bool cached, PreviewPart part = PreviewPart::ALL);
    void RedrawPosePreview(BatchCanvas *still, BatchCanvas *edited);
    void DrawImageFit(Canvas *canvas);
    // Obstacles, over the sketch, as obstacles: shaded, how far clear of
    // them the moves keep, and which the moves break; and the push brush.
    void DrawObstacles(Canvas *canvas);
    void DrawClearances(Canvas *canvas);
    void Draw(Canvas *canvas);
    void Paint();

    // The push brush, in pose mode: an obstacle held at the mouse, a circle
    // of its radius, which pushes the moves as it's pressed and dragged into
    // them, as an obstacle dragged does; gone again when it's let go, unless
    // it's left, as a post, fixed there. Waiting to push while its command is
    // pending; pushing while its circle's there. Its radius in millimetres.
    struct {
        double      radius;
        hRequest    circle;
        bool        leave;
    } pushBrush;
    void StartPushBrush();
    // Pressed at a place: false if it can't push there, as out of pose mode.
    bool BeginBrushPush(Vector at);
    // Let go: gone, or left where it is.
    void EndBrushPush();
    // So many steps of the wheel bigger, or smaller.
    void SizePushBrush(double steps);
    // Where it is, at the mouse: in the active workplane, if any.
    Vector PushBrushAt(Point2d mouse);

    bool MouseEvent(Platform::MouseEvent event);
    void MouseMoved(double x, double y, bool leftDown, bool middleDown,
                    bool rightDown, bool shiftDown, bool ctrlDown);
    void MouseLeftDown(double x, double y, bool shiftDown, bool ctrlDown);
    void MouseLeftUp(double x, double y, bool shiftDown, bool ctrlDown);
    void MouseLeftDoubleClick(double x, double y);
    void MouseMiddleOrRightDown(double x, double y);
    void MouseRightUp(double x, double y);
    void MouseScroll(double delta);
    void MouseLeave();
    bool KeyboardEvent(Platform::KeyboardEvent event);
    void EditControlDone(const std::string &s);

    int64_t last6DofTime;
    hGroup last6DofGroup;
    void SixDofEvent(Platform::SixDofEvent event);
};

} // namespace SolveSpace

#endif
