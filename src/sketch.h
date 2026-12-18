//-----------------------------------------------------------------------------
// The parametric structure of our sketch, in multiple groups, that generate
// geometric entities and surfaces.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------

#ifndef SOLVESPACE_SKETCH_H
#define SOLVESPACE_SKETCH_H

#include <cstdint>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "dsc.h"
#include "param.h"
#include "polygon.h"
#include "platform/platform.h"
#include "platform/gui.h"
#include "srf/surface.h"
#include "render/render.h"

namespace SolveSpace {

class hConstraint;

class Expr;
class ExprVector;
class ExprQuaternion;

enum class SolveResult : uint32_t;

enum class PolyError : uint32_t {
    GOOD              = 0,
    NOT_CLOSED        = 1,
    NOT_COPLANAR      = 2,
    SELF_INTERSECTING = 3,
    ZERO_LEN_EDGE     = 4
};

enum class StipplePattern : uint32_t {
    CONTINUOUS     = 0,
    SHORT_DASH     = 1,
    DASH           = 2,
    LONG_DASH      = 3,
    DASH_DOT       = 4,
    DASH_DOT_DOT   = 5,
    DOT            = 6,
    FREEHAND       = 7,
    ZIGZAG         = 8,

    LAST           = ZIGZAG
};

const std::vector<double> &StipplePatternDashes(StipplePattern pattern);
double StipplePatternLength(StipplePattern pattern);

enum class Command : uint32_t;

// All of the hWhatever handles are a 32-bit ID, that is used to represent
// some data structure in the sketch.
class hEquation {
public:
    uint32_t v;

    inline bool isFromConstraint() const;
    inline hConstraint constraint() const;
};

template<>
struct IsHandleOracle<hEquation> : std::true_type {};

class hGroup {
public:
    // bits 15: 0   -- group index
    uint32_t v;

    inline hEntity entity(int i) const;
    inline hParam param(int i) const;
    inline hEquation equation(int i) const;
};

template<>
struct IsHandleOracle<hGroup> : std::true_type {};

class hRequest {
public:
    // bits 15: 0   -- request index
    uint32_t v;

    inline hEntity entity(int i) const;
    inline hParam param(int i) const;

    inline bool IsFromReferences() const;
};

template<>
struct IsHandleOracle<hRequest> : std::true_type {};

class hEntity {
public:
    // bits 15: 0   -- entity index
    //      31:16   -- request index
    uint32_t v;

    inline bool isFromRequest() const;
    inline hRequest request() const;
    inline hGroup group() const;
    inline hEquation equation(int i) const;
};

template<>
struct IsHandleOracle<hEntity> : std::true_type {};

class Equation {
public:
    int         tag;
    hEquation   h;

    Expr        *e;

    void Clear() {}
};

class hStyle {
public:
    uint32_t v;
};

template<>
struct IsHandleOracle<hStyle> : std::true_type {};

class Entity;
using EntityList = IdList<Entity,hEntity>;

struct EntityId {
    uint32_t v;     // entity ID, starting from 0
};

template<>
struct IsHandleOracle<EntityId> : std::true_type {};

struct EntityKey {
    hEntity     input;
    int         copyNumber;
    // (input, copyNumber) gets mapped to hGroup::entity(i)
};
struct EntityKeyHash {
    size_t operator()(const EntityKey &k) const {
        size_t h1 = std::hash<uint32_t>{}(k.input.v),
               h2 = std::hash<uint32_t>{}(k.copyNumber);
        return h1 ^ (h2 << 1);
    }
};
struct EntityKeyEqual {
    bool operator()(const EntityKey &a, const EntityKey &b) const {
        return std::tie(a.input, a.copyNumber) == std::tie(b.input, b.copyNumber);
    }
};
typedef std::unordered_map<EntityKey, EntityId, EntityKeyHash, EntityKeyEqual> EntityMap;

// A group's map of entities, shared by copies of the group, as an undo state
// is one, until one of them maps something more, or is cleared; so a copy of
// a large one costs nothing, and what's done to one isn't done to another.
class EntityRemap {
    std::shared_ptr<EntityMap> map;

    static const EntityMap &Empty() {
        static const EntityMap empty;
        return empty;
    }
    const EntityMap &Map() const { return map ? *map : Empty(); }

public:
    typedef EntityMap::const_iterator const_iterator;

    const_iterator begin() const { return Map().begin(); }
    const_iterator end() const { return Map().end(); }
    const_iterator find(const EntityKey &k) const { return Map().find(k); }
    size_t size() const { return map ? map->size() : 0; }
    // Whether it's what another is, not a copy.
    bool SharedWith(const EntityRemap &other) const { return map && map == other.map; }

    void clear() { map.reset(); }
    std::pair<const_iterator, bool> insert(const EntityMap::value_type &v) {
        if(!map) {
            map = std::make_shared<EntityMap>();
        } else if(map.use_count() > 1) {
            map = std::make_shared<EntityMap>(*map);
        }
        return map->insert(v);
    }
};

// A set of requests. Every request must have an associated group.
class Group {
public:
    static const hGroup     HGROUP_REFERENCES;

    int         tag;
    hGroup      h;

    enum class CopyAs {
        NUMERIC,
        N_TRANS,
        N_ROT_AA,
        N_ROT_TRANS,
        N_ROT_AXIS_TRANS,
    };

    enum class Type : uint32_t {
        DRAWING_3D                    = 5000,
        DRAWING_WORKPLANE             = 5001,
        EXTRUDE                       = 5100,
        LATHE                         = 5101,
        REVOLVE                       = 5102,
        HELIX                         = 5103,
        ROTATE                        = 5200,
        TRANSLATE                     = 5201,
        LINKED                        = 5300
    };
    Group::Type type;

    int order;

    hGroup      opA;
    hGroup      opB;
    bool        visible;
    bool        suppress;
    bool        relaxConstraints;
    bool        allowRedundant;
    bool        suppressDofCalculation;
    bool        allDimsReference;
    double      scale;
    // Of its own points, normals, construction and workplanes, which are
    // shown: as the toolbar has it, or always, or never, whatever the toolbar
    // has. Its workplanes, as by the toolbar, are only ever hidden while
    // another group is active. Ints, so they aren't saved unless they're set.
    enum { SHOW_AS_TOOLBAR = 0, SHOW_ALWAYS = 1, SHOW_NEVER = 2 };
    int         showPoints;
    int         showNormals;
    int         showConstruction;
    int         showWorkplanes;
    static bool Shows(int own, bool toolbar) {
        return (own == SHOW_AS_TOOLBAR) ? toolbar : (own == SHOW_ALWAYS);
    }
    // A drawing, as a large DXF, imported as a rigid body: linked, so that all
    // of it is placed by the group's position and rotation alone, which start
    // where it was drawn; and never made into loops, however much of it there
    // is, since it's only to draw and measure against.
    int         fixedDrawing;
    // Of what's linked in, as a rigid drawing's lines, the style each is
    // given here, by its handle here, instead of its own; without one, or
    // with its style deleted, it has its own again.
    std::map<uint32_t, uint32_t> linkedStyle;
    // Its three points of its own, written last: its origin, and a way along
    // each of its axes; or none, if it isn't one.
    hEntity DrawingDatum(int i);

    // A list of poses can be taught to a group, A, B, C and so on, each the
    // values of its dimensions. In pose mode, the group moves from each pose
    // to the next as poseS goes from 0 at A to 1 at B, 2 at C, and on, and
    // beyond the first and last too. Each move is made by the dimensions that
    // were chosen to drive the move to its pose, going in proportion from
    // their values in one pose to those in the next, while the others are
    // held at their own values, or free, only measuring, as chosen for the
    // move. S is a parameter: fixed at poseS, except while the group is
    // dragged, when it is solved for, so that dragging moves along the moves.
    // These are ints, not bools, so that they aren't saved unless they're set.
    int         poseMode;
    double      poseS;
    int         poseSteps;      // steps in each move, to play and preview it; 0 for the default
    int         posesTaught;    // a bit for each pose taught, from bit 0 for A
    int         poseHideOthers; // in pose mode, hide all but what drives the move
    int         hideUnaliased;  // hide all but what has an alias
    // Whose paths between the poses are drawn over the sketch, whether or not
    // it's the active group: none, those of the motion set it's in, or of
    // every set of it but those marked as tests. And the colour they're drawn
    // in, of those of the palette, plus one; 0 till first drawn.
    enum { PATHS_NONE = 0, PATHS_OWN_SET = 1, PATHS_EVERY_SET = 2 };
    int         pathsShown;
    int         pathColor;
    // 2 once a dimension that doesn't drive a move is held or free during it
    // as chosen for the move; 1 when as it's a reference or not; before, it
    // was free.
    int         poseVersion;
    // Not saved: which move to solve for, plus one, if not the one that S is
    // in; to look at both sides of a pose between two moves.
    int         poseSegmentOverride;
    // Not saved: the pose, plus one, if the group is to be solved as only
    // what defines it says, with what's held: to tell if that's enough.
    int         poseDefinitionCheck;
    // Not saved: whether S was left free in the last solve, for a drag; and
    // whether to hold it fixed anyway, where a drag has reached the first or
    // last pose, which it can't go beyond.
    bool        poseSFree;
    bool        poseHoldS;
    // Not saved: the pose being edited, plus one, if any; or POSE_NEXT, for
    // the next pose, not yet taught, which the group is being shaped into, as
    // it is after a pose is taught; and whether the last solve was for a drag
    // that shapes a pose, which frees the joints.
    int         poseEditing;
    bool        poseEditDrag;
    enum { MAX_POSES = 20, DEFAULT_POSE_STEPS = 20, POSE_NEXT = MAX_POSES + 1 };
    static const int POSE_S_PARAM = 64, POSE_S_EQUATION = 64;
    // For the move to each pose, its time, in seconds, or 0 to take as little
    // as its dimensions' limits allow; and of that, the time that it speeds up
    // for at the start, and slows down for at the end, as a fraction, or 0 for
    // the default. Each move starts and ends at rest.
    double      poseTime[MAX_POSES];
    double      poseAccel[MAX_POSES];
    // And how smoothly it speeds up and slows down: of the time that it does,
    // the fraction spent changing how hard, from 0, at once, a trapezoid, to
    // 1, all of it, an S-curve, so that its acceleration never jumps.
    double      poseJerk[MAX_POSES];
    // Or by which of the cam laws, each a shape of its own for the whole of
    // the move, as cams are made by, with nothing of how long it speeds up
    // for or how smoothly to set; or the trapezoid, or S-curve, as above.
    enum {
        LAW_TRAPEZOID = 0, LAW_CYCLOIDAL = 1, LAW_HARMONIC = 2, LAW_MODIFIED_SINE = 3,
        LAW_MODIFIED_TRAPEZOID = 4, LAW_345 = 5, LAW_4567 = 6, LAW_COUNT = 7
    };
    int         poseLaw[MAX_POSES];
    static const char *PoseLawName(int law);
    // The shape of the move to a pose, as said: its law, or for a trapezoid,
    // how smooth it is.
    std::string PoseShapeName(int to) const;
    // At each pose between two moves, how much the move from it starts before
    // the move to it has stopped, blending the two, as a fraction of the
    // shorter of the time the one slows down for and the other speeds up for;
    // 0 to stop there.
    double      poseBlend[MAX_POSES];
    // Each pose's own number, which stays the same as poses are inserted and
    // deleted before it, and isn't used again in the group; 0 for none yet.
    int         poseId[MAX_POSES];
    // For a pose that's linked to another, the same position used again, the
    // number of that one, the first of them, whose values it always has; or 0.
    int         poseLink[MAX_POSES];
    // A name of its own for a pose, as HOME; that of the first of those
    // linked, for all of them. Empty for none.
    std::string poseAlias[MAX_POSES];
    // Whether a pose is locked, so that a prod changes nothing at it: as
    // chosen for it, a bit in poseLockOn for locked, or in poseLockOff for
    // not; or if neither, by default, locked if it, or any pose linked with
    // it, is the first or the last, which the moves start and end at. Of a
    // pose linked to another, as chosen for the first of them.
    int         poseLockOn;
    int         poseLockOff;
    // As chosen: 1 for locked, 0 for not, -1 for neither.
    int PoseLockChosen(int i) const {
        if(i < 0 || i >= MAX_POSES) return -1;
        int bit = 1 << PoseRoot(i);
        if(poseLockOn & bit) return 1;
        if(poseLockOff & bit) return 0;
        return -1;
    }
    bool PoseLockedByDefault(int i) const {
        int n = PoseCount(), root = PoseRoot(i);
        for(int q = 0; q < n; q++) {
            if((q == 0 || q == n - 1) && PoseRoot(q) == root) return true;
        }
        return false;
    }
    bool PoseLocked(int i) const {
        int chosen = PoseLockChosen(i);
        return (chosen >= 0) ? (chosen == 1) : PoseLockedByDefault(i);
    }
    // Pins: at a pose, by its number, a point held where it's pinned, or a
    // line where it starts and the way it points, which a prod keeps it to,
    // and which, dragged, pulls the pose after it. Where the point is, or the
    // line's first; and the way the line points, from its first point to
    // its other, as a unit vector, or none for a point. Or a point held on a
    // line, anywhere along it, but not off it: the line through at, the way
    // dir points, as that line was where the point was pinned to it.
    struct PosePin {
        int     poseId;
        hEntity entity;
        Vector  at;
        Vector  dir;
        bool    onLine;
        hEntity line;
    };
    std::vector<PosePin> posePins;
    // What's tracked for its uncertainty, as the dimensions' ± make it, at
    // the pose the group's at: points, each a cloud; and rigid bodies, by
    // any of their lines or points, each where it may be. See uncertainty.cpp.
    std::vector<hEntity> uncTracked;
    // Not saved: the poses ticked, by their numbers, which what's typed into
    // a dimension, or stepped, is changed at, each; one linked with another
    // ticked with it. Those of the poses there are, at most one of each set
    // linked, in order.
    std::vector<int> poseTicked;
    bool PoseTicked(int index) const;
    void TickPose(int index, bool ticked);
    std::vector<int> TickedPoses() const;
    // Of that entity, at the pose at index, or one linked with it: its place
    // among the pins, or -1.
    int PosePinOf(hEntity he, int index) const;
    // Where pins are measured: in the group's workplane, if it has one, by
    // its origin, its two ways, and the way square to it, true; or in 3d.
    bool PosePinPlane(Vector *origin, Vector *u, Vector *v, Vector *n) const;
    // The pose that the group is at, exactly, or is being edited; or -1, as
    // between two, or shaping the next.
    int PoseHere() const;
    // Not saved: while held where two moves are blended, the pose between
    // them, and the time there, and the values that the joints are driven to.
    int         poseBlendAt;
    double      poseBlendTime;
    std::vector<std::pair<hConstraint, double>> poseBlendJoints;
    // Points whose motion is followed in the motion window, besides those
    // that two or more of the dimensions driving any move place; and limits
    // on how fast any of them goes itself, and speeds up, or 0 for none. A
    // point's slot is empty when it's none of those.
    enum { MAX_POINT_MOTIONS = 8 };
    struct PointMotion {
        hEntity     point;
        int         follow;
        double      maxSpeed;
        double      maxAccel;
    };
    PointMotion pointMotion[MAX_POINT_MOTIONS];
    const PointMotion *PointMotionOf(hEntity he) const;
    PointMotion *AddPointMotion(hEntity he);
    void TidyPointMotions();

    // Where the group's lines and points are, solved: its parameters, each by
    // its handle, and what it is.
    typedef std::vector<std::pair<uint32_t, double>> Config;
    void KeepConfig(Config *config) const;
    static void PutConfig(const Config &config, int pose = -1);
    // That at each pose, as it was taught or last shaped there: what the moves
    // start from, at the first, so that they're the same however the group
    // got to where it is; and what a pose is edited from. Of one linked to
    // another, the other's. Empty for one from before these were kept, until
    // the moves have been walked.
    Config      poseConfig[MAX_POSES];

    // Motion sets: several motions of the same mechanism, as the several
    // places a robot reaches into, each with poses of its own, their moves,
    // their timing, and the points followed; the mechanism, its dimensions'
    // own values and limits, is the same for all. One at a time is the
    // group's, in the fields above and in each of its dimensions; the others
    // are kept here, as they were when another was made the group's. With
    // fewer than two, there's just the group's, as there always was.
    struct MotionSetDimension {
        uint32_t    constraint;  // its handle, which is declared after this
        int         poseTaught, poseFree, poseHeld;
        double      poseValue[MAX_POSES];
        int         poseDefinesOn, poseDefinesOff;
        int         poseSoftOn, poseSoftOff;
    };
    struct MotionSet {
        std::string                     name;
        int                             posesTaught;
        double                          poseS;
        double                          poseTime[MAX_POSES], poseAccel[MAX_POSES];
        double                          poseJerk[MAX_POSES], poseBlend[MAX_POSES];
        int                             poseLaw[MAX_POSES], poseId[MAX_POSES];
        int                             poseLink[MAX_POSES];
        std::string                     poseAlias[MAX_POSES];
        int                             poseLockOn, poseLockOff;
        std::vector<PosePin>            posePins;
        PointMotion                     pointMotion[MAX_POINT_MOTIONS];
        std::vector<MotionSetDimension> dimensions;
        // And where the group's lines and points were, solved, as it was
        // left, with the values its dimensions had then, which those held
        // are held at: so that made the group's own again, it goes on from
        // there, whichever set it was before, for what the set leaves free.
        std::vector<std::pair<uint32_t, double>> params, values;
        // And at each of its poses.
        Config                          poseConfig[MAX_POSES];
        // And which way round each parallel, perpendicular or angle that's
        // kept so is, in this set: as one set can be another's mirror image.
        std::vector<std::pair<uint32_t, int>> senses;
        // And whether it's left out of the analysis exported, as one not
        // worth showing, like a throwaway.
        bool                            leftOut;
    };
    // All of them, the group's one, at activeMotionSet, as it was last kept.
    std::vector<MotionSet> motionSets;
    int                    activeMotionSet;
    enum { MAX_MOTION_SETS = 16 };
    int MotionSetCount() const { return std::max(1, (int)motionSets.size()); }
    std::string MotionSetName(int i) const;
    // The group's own motion, kept as a set; or made the group's own.
    void KeepMotionSet(MotionSet *ms) const;
    void UseMotionSet(const MotionSet &ms);

    // Drive sets: ways of driving the group, each complete, as by its joint
    // angles, or by where its tip is and the way its tool points. One drives
    // at a time, and the other sets' dimensions only measure, so that a switch
    // from one to another moves nothing; or none does, as the free set, which
    // there's only once there's a set, so that the group can be dragged. In
    // pose mode, one drives each move, and so the path it takes, as the move
    // has the sets' dimensions drive or be free. A dimension in none of them
    // is as it is. Each its name, and its dimensions, by their handles, which
    // are declared after this.
    struct DriveSet {
        std::string             name;
        std::vector<uint32_t>   dims;
    };
    std::vector<DriveSet> driveSets;
    // Which drives, plus one, or 0 for the free set; and which drove last,
    // plus one, which drives the moves taught while the free set does.
    int         activeDriveSet;
    int         lastDriveSet;
    enum { MAX_DRIVE_SETS = 16 };
    std::string DriveSetName(int i) const;
    bool DriveSetHas(int i, uint32_t hc) const {
        if(i < 0 || i >= (int)driveSets.size()) return false;
        for(uint32_t v : driveSets[i].dims) {
            if(v == hc) return true;
        }
        return false;
    }
    bool InDriveSets(uint32_t hc) const {
        for(int i = 0; i < (int)driveSets.size(); i++) {
            if(DriveSetHas(i, hc)) return true;
        }
        return false;
    }
    // The one that drives the moves taught now, plus one: the one that
    // drives, or else the one that drove last, or else the first; or 0, with
    // none.
    int DriveSetForMoves() const;
    // The one that its dimensions say drives, plus one, as they drive or only
    // measure: the one whose dimensions all drive, with the rest of the sets'
    // only measuring; or 0 if they all only measure, as the free set has
    // them; or -1 if neither.
    int DriveSetDriving() const;
    // And in pose mode, the one that drives the move to the pose at index,
    // and so the path it takes, plus one, as the move has the sets'
    // dimensions: the one whose dimensions all drive it, with the rest of
    // the sets' free in it; or 0 with all of them free, or -1 if neither.
    int MoveDriveSet(int to) const;

    bool        clean;
    // As it's after the active group, but not built on it, what it was last
    // solved from there (see SolveSpaceUI::GroupInputsKey); or 0, as it's
    // been solved since as usual, to be solved again.
    uint64_t    laterSolvedFrom;
    bool        dofCheckOk;
    hEntity     activeWorkplane;
    double      valA;
    double      valB;
    double      valC;
    RgbaColor   color;

    struct {
        SolveResult         how;
        int                 dof;
        int                 findToFixTimeout;
        bool                timeout;
        List<hConstraint>   remove;
    } solved;

    enum class Subtype : uint32_t {
        // For drawings in 2d
        WORKPLANE_BY_POINT_ORTHO   = 6000,
        WORKPLANE_BY_LINE_SEGMENTS = 6001,
        WORKPLANE_BY_POINT_NORMAL  = 6002,
        //WORKPLANE_BY_POINT_FACE    = 6003,
        //WORKPLANE_BY_FACE          = 6004,
        // For extrudes, translates, and rotates
        ONE_SIDED                  = 7000,
        TWO_SIDED                  = 7001,
        ONE_SKEWED                 = 7004,
        TWO_SKEWED                 = 7005
    };
    Group::Subtype subtype;

    bool skipFirst; // for step and repeat ops

    struct {
        Quaternion  q;
        hEntity     origin;
        hEntity     entityB;
        hEntity     entityC;
        bool        swapUV;
        bool        negateU;
        bool        negateV;
    } predef;

    SPolygon                polyLoops;
    SBezierLoopSetSet       bezierLoops;
    SBezierLoopSet          bezierOpens;

    struct {
        PolyError       how;
        SEdge           notClosedAt;
        Vector          errorPointAt;
    }               polyError;

    bool            booleanFailed;

    SShell          thisShell;
    SShell          runningShell;
    // What made the running shell: new each time it's made, or 0 if it's not
    // known; and if it's just the running shell of the group before, copied,
    // and merged or not, which that was then, so as not to do that again
    // while that's the same.
    uint64_t        runningShellMade;
    uint64_t        runningShellFrom;
    bool            runningShellMerged;

    SMesh           thisMesh;
    SMesh           runningMesh;

    bool            displayDirty;
    SMesh           displayMesh;
    SOutlineList    displayOutlines;
    // What's shown made: new each time it's made, or 0 if it's not known; and
    // if it's a copy of the group before's, of which, and with the outlines or
    // not; so as not to copy it again while that's the same.
    uint64_t        displayMade;
    uint64_t        displayFrom;
    bool            displayWithOutlines;

    enum class CombineAs : uint32_t {
        UNION           = 0,
        DIFFERENCE      = 1,
        ASSEMBLE        = 2,
        INTERSECTION    = 3
    };
    CombineAs meshCombine;

    bool forceToMesh;

    EntityRemap remap;
    // Its entities' handles are its own shifted up, and what they're mapped to
    // added; so they take as many groups' worth of handles, from its own on,
    // as they need, and no other group may have those. One, unless it has
    // more than 65,535, as a large drawing linked in can; and room for as many
    // as there are before the next group's.
    int EntityBlocks() const { return (int)(remap.size() >> 16) + 1; }
    int EntityBlocksRoom() const;

    Platform::Path linkFile;
    SMesh       impMesh;
    SShell      impShell;
    EntityList  impEntity;
    // Which load of the linked file impEntity is, counting all of them.
    uint32_t    impLoaded;
    // Linked, what its entities were last made from; so that while that's
    // so, and nothing before it is solved again, they're kept as they are,
    // with the curves they're drawn with, rather than made again, as each
    // frame of a move would; whether they were, the last time; and the box
    // round them, once it's known.
    uint64_t    madeFrom;
    bool        entitiesKept;
    bool        boxKnown;
    bool        boxFound;
    BBox        box;
    uint64_t    LinkedStamp();

    std::string     name;


    void Activate();
    std::string DescriptionString();
    void Clear();

    static void AddParam(ParamList *param, hParam hp, double v);
    void Generate(EntityList *entity, ParamList *param);
    bool IsSolvedOkay();
    int PoseCount() const {
        int n = 0;
        while(n < MAX_POSES && (posesTaught & (1 << n))) n++;
        return n;
    }
    bool PoseModeActive() const { return poseMode && PoseCount() >= 2; }
    // The pose being edited, or -1: then the group is held at it, and its
    // dimensions are its own, as out of pose mode, and are recorded in it.
    int PoseEditing() const {
        return (poseMode && poseEditing > 0 && poseEditing <= PoseCount()) ? poseEditing - 1 : -1;
    }
    // Whether it's being shaped into the next pose, not yet taught: as after a
    // pose is taught, so that what's done next goes into the next, not into
    // the one just taught; which is taught in turn.
    bool PoseNext() const { return poseMode && poseEditing == POSE_NEXT && PoseCount() < MAX_POSES; }
    // Whether it moves between its poses as S says; or, in pose mode, is
    // being shaped into a pose, so that drags turn its joints.
    bool PosesMove() const { return PoseModeActive() && PoseEditing() < 0 && !PoseNext(); }
    bool PoseShaping() const { return poseMode && !PosesMove(); }
    int PoseSteps() const { return poseSteps > 0 ? poseSteps : DEFAULT_POSE_STEPS; }
    hParam PoseSParam() const { return h.param(POSE_S_PARAM); }
    // The move that S is in, from pose k to pose k + 1: at a pose, the one
    // that arrives there, but at the first, the one that leaves it; and the
    // first or last beyond the poses.
    int PoseSegment(double s) const {
        if(poseSegmentOverride > 0) return poseSegmentOverride - 1;
        int k = (int)ceil(s - 1e-9) - 1, last = PoseCount() - 2;
        return (k < 0) ? 0 : (k > last ? last : k);
    }
    // The pose that the move goes to whose drivers can be chosen: the one that
    // S is in, or the pose being edited is at, whose drivers then hold it.
    int PoseDriversTo(double s) const {
        int editing = PoseEditing();
        return PoseSegment(editing >= 0 ? editing : s) + 1;
    }
    static char PoseName(int i) { return (char)('A' + i); }
    // The pose with that number, or -1. Here, as the solver's equations need
    // it, which libslvs has without the rest of the poses.
    int PoseIndexOfId(int id) const {
        if(id == 0) return -1;
        for(int i = 0; i < PoseCount(); i++) {
            if(poseId[i] == id) return i;
        }
        return -1;
    }
    // The first of those linked to the pose at i, whose values they have; i
    // itself, for one not linked.
    int PoseRoot(int i) const {
        if(i < 0 || i >= MAX_POSES) return i;
        int root = PoseIndexOfId(poseLink[i]);
        return (root >= 0) ? root : i;
    }
    // Those linked with it, it too, in order.
    std::vector<int> PoseLinked(int i) const;
    bool PoseIsLinked(int i) const { return PoseLinked(i).size() > 1; }
    // Its alias, which is that of the first of those linked with it.
    const std::string &PoseAliasOf(int i) const { return poseAlias[PoseRoot(i)]; }
    // How it's named short: its alias, or its letter.
    std::string PoseTitle(int i) const;
    // As it's listed: what it's named, beside its letter, and which it's the
    // same as, for one linked to another, as HOME =B.
    std::string PoseLabel(int i) const;
    // A move, from pose k to pose k + 1, named by them.
    std::string PoseMoveName(int k) const;
    // Gives every taught pose a number, those without one the next free.
    void EnsurePoseIds();
    void TransformImportedBy(Vector t, Quaternion q);
    bool IsTriangleMeshAssembly() const;
    bool IsForcedToMeshBySource() const;
    bool IsForcedToMesh() const;
    // When a request generates entities from entities, and the source
    // entities may have come from multiple requests, it's necessary to
    // remap the entity ID so that it's still unique. We do this with a
    // mapping list.
    enum {
        REMAP_LAST         = 1000,
        REMAP_TOP          = 1001,
        REMAP_BOTTOM       = 1002,
        REMAP_PT_TO_LINE   = 1003,
        REMAP_LINE_TO_FACE = 1004,
        REMAP_LATHE_START  = 1006,
        REMAP_LATHE_END    = 1007,
        REMAP_PT_TO_ARC    = 1008,
        REMAP_PT_TO_NORMAL = 1009,
        REMAP_LATHE_ARC_CENTER = 1010,
    };
    hEntity Remap(hEntity in, int copyNumber);
    void MakeExtrusionLines(EntityList *el, hEntity in);
    void MakeLatheCircles(EntityList *el, ParamList *param, hEntity in, Vector pt, Vector axis);
    void MakeLatheSurfacesSelectable(EntityList *el, hEntity in, Vector axis);
    void MakeRevolveEndFaces(EntityList *el, hEntity pt, int ai, int af);
    void MakeExtrusionTopBottomFaces(EntityList *el, hEntity pt);
    void CopyEntity(EntityList *el,
                    Entity *ep, int timesApplied, int remap,
                    hParam dx, hParam dy, hParam dz,
                    hParam qw, hParam qvx, hParam qvy, hParam qvz, hParam dist,
                    CopyAs as);

    void AddEq(IdList<Equation,hEquation> *l, Expr *expr, int index);
    void GenerateEquations(IdList<Equation,hEquation> *l);
    bool IsVisible();
    size_t GetNumConstraints();
    Vector ExtrusionGetVector();
    void ExtrusionForceVectorTo(const Vector &v);

    // Assembling the curves into loops, and into a piecewise linear polygon
    // at the same time.
    void AssembleLoops(bool *allClosed, bool *allCoplanar, bool *allNonZeroLen);
    void GenerateLoops();
    // And the mesh stuff
    Group *PreviousGroup() const;
    Group *RunningMeshGroup() const;
    bool IsMeshGroup();

    void GenerateShellAndMesh();
    template<class T> void GenerateForStepAndRepeat(T *steps, T *outs, Group::CombineAs forWhat);
    template<class T> void GenerateForBoolean(T *a, T *b, T *o, Group::CombineAs how);
    void GenerateDisplayItems();

    enum class DrawMeshAs { DEFAULT, HOVERED, SELECTED };
    void DrawMesh(DrawMeshAs how, Canvas *canvas);
    void Draw(Canvas *canvas);
    void DrawPolyError(Canvas *canvas);
    void DrawFilledPaths(Canvas *canvas);
    void DrawContourAreaLabels(Canvas *canvas);
    bool ShouldDrawExploded() const;

    SPolygon GetPolygon();

    static void MenuGroup(Command id);
    static void MenuGroup(Command id, Platform::Path linkFile);
};

// A user request for some primitive or derived operation; for example a
// line, or a step and repeat.
class Request {
public:
    // Some predefined requests, that are present in every sketch.
    static const hRequest   HREQUEST_REFERENCE_XY;
    static const hRequest   HREQUEST_REFERENCE_YZ;
    static const hRequest   HREQUEST_REFERENCE_ZX;

    int         tag;
    hRequest    h;

    // Types of requests
    enum class Type : uint32_t {
        WORKPLANE              = 100,
        DATUM_POINT            = 101,
        LINE_SEGMENT           = 200,
        CUBIC                  = 300,
        CUBIC_PERIODIC         = 301,
        CIRCLE                 = 400,
        ARC_OF_CIRCLE          = 500,
        TTF_TEXT               = 600,
        IMAGE                  = 700
    };

    Request::Type type;
    int         extraPoints;

    hEntity     workplane; // or Entity::FREE_IN_3D
    hGroup      group;
    hStyle      style;

    bool        construction;
    // Whether it's an obstacle: of what's round the mechanism, as a post or
    // a fixture, which everything that moves must keep out of; or a work
    // area, which everything that moves must keep inside. Either way not of
    // the mechanism, nor of any solid. And how far clear of it, or in from
    // its edge, the mechanism must keep: as configured when it was made one,
    // or as given since; kept with it, so that the file says it.
    enum { OBSTACLE = 1, WORK_AREA = 2 };
    int         obstacle;
    double      obstacleClearance;
    // And how far clear, or in, it's wanted, as a goal the moves are pushed
    // to, if asked, but not kept to: as a goal more than the clearance, or 0
    // for none.
    double      obstacleGoal;

    std::string str;
    std::string font;
    Platform::Path file;
    double      aspectRatio;
    int groupRequestIndex;

    static hParam AddParam(ParamList *param, hParam hp);
    void Generate(EntityList *entity, ParamList *param);

    std::string DescriptionString() const;
    int IndexOfPoint(hEntity he) const;

    void Clear() {}
};

#define MAX_POINTS_IN_ENTITY (12)
class EntityBase {
public:
    int         tag;
    hEntity     h;

    static const hEntity    FREE_IN_3D;
    static const hEntity    NO_ENTITY;

    enum class Type : uint32_t {
        POINT_IN_3D            =  2000,
        POINT_IN_2D            =  2001,
        POINT_N_TRANS          =  2010,
        POINT_N_ROT_TRANS      =  2011,
        POINT_N_COPY           =  2012,
        POINT_N_ROT_AA         =  2013,
        POINT_N_ROT_AXIS_TRANS =  2014,

        NORMAL_IN_3D           =  3000,
        NORMAL_IN_2D           =  3001,
        NORMAL_N_COPY          =  3010,
        NORMAL_N_ROT           =  3011,
        NORMAL_N_ROT_AA        =  3012,

        DISTANCE               =  4000,
        DISTANCE_N_COPY        =  4001,

        FACE_NORMAL_PT         =  5000,
        FACE_XPROD             =  5001,
        FACE_N_ROT_TRANS       =  5002,
        FACE_N_TRANS           =  5003,
        FACE_N_ROT_AA          =  5004,
        FACE_ROT_NORMAL_PT     =  5005,
        FACE_N_ROT_AXIS_TRANS  =  5006,

        WORKPLANE              = 10000,
        LINE_SEGMENT           = 11000,
        CUBIC                  = 12000,
        CUBIC_PERIODIC         = 12001,
        CIRCLE                 = 13000,
        ARC_OF_CIRCLE          = 14000,
        TTF_TEXT               = 15000,
        IMAGE                  = 16000
    };

    Type        type;

    hGroup      group;
    hEntity     workplane;   // or Entity::FREE_IN_3D

    // When it comes time to draw an entity, we look here to get the
    // defining variables.
    hEntity     point[MAX_POINTS_IN_ENTITY];
    int         extraPoints;
    hEntity     normal;
    hEntity     distance;
    // The only types that have their own params are points, normals,
    // and directions.
    hParam      param[8];

    // Transformed points/normals/distances have their numerical base
    Vector      numPoint;
    Quaternion  numNormal;
    double      numDistance;

    std::string str;
    std::string font;
    Platform::Path file;
    double      aspectRatio;

    // For entities that are derived by a transformation, the number of
    // times to apply the transformation.
    int timesApplied;

    Quaternion GetAxisAngleQuaternion(int param0) const;
    ExprQuaternion GetAxisAngleQuaternionExprs(int param0) const;

    bool IsCircle() const;
    Expr *CircleGetRadiusExpr() const;
    double CircleGetRadiusNum() const;
    void ArcGetAngles(double *thetaa, double *thetab, double *dtheta) const;

    bool HasVector() const;
    ExprVector VectorGetExprs() const;
    ExprVector VectorGetExprsInWorkplane(hEntity wrkpl) const;
    Vector VectorGetNum() const;
    Vector VectorGetRefPoint() const;
    Vector VectorGetStartPoint() const;

    // For distances
    bool IsDistance() const;
    double DistanceGetNum() const;
    Expr *DistanceGetExpr() const;
    void DistanceForceTo(double v);

    bool IsWorkplane() const;
    // The plane is points P such that P dot (xn, yn, zn) - d = 0
    void WorkplaneGetPlaneExprs(ExprVector *n, Expr **d) const;
    ExprVector WorkplaneGetOffsetExprs() const;
    Vector WorkplaneGetOffset() const;
    EntityBase *Normal() const;

    bool IsFace() const;
    ExprVector FaceGetNormalExprs() const;
    Vector FaceGetNormalNum() const;
    ExprVector FaceGetPointExprs() const;
    Vector FaceGetPointNum() const;

    bool IsPoint() const;
    // Applies for any of the point types
    Vector PointGetNum() const;
    ExprVector PointGetExprs() const;
    void PointGetExprsInWorkplane(hEntity wrkpl, Expr **u, Expr **v) const;
    ExprVector PointGetExprsInWorkplane(hEntity wrkpl) const;
    void PointForceTo(Vector v);
    void PointForceParamTo(Vector v);
    // These apply only the POINT_N_ROT_TRANS, which has an assoc rotation
    Quaternion PointGetQuaternion() const;
    void PointForceQuaternionTo(Quaternion q);

    bool IsNormal() const;
    // Applies for any of the normal types
    Quaternion NormalGetNum() const;
    ExprQuaternion NormalGetExprs() const;
    void NormalForceTo(Quaternion q);

    Vector NormalU() const;
    Vector NormalV() const;
    Vector NormalN() const;
    ExprVector NormalExprsU() const;
    ExprVector NormalExprsV() const;
    ExprVector NormalExprsN() const;

    Vector CubicGetStartNum() const;
    Vector CubicGetFinishNum() const;
    ExprVector CubicGetStartTangentExprs() const;
    ExprVector CubicGetFinishTangentExprs() const;
    Vector CubicGetStartTangentNum() const;
    Vector CubicGetFinishTangentNum() const;
    // Anywhere along a cubic spline, which is a chain of cubic Bezier
    // segments: how many, and of one, its four control points; and at t, from
    // 0 at the start, 1 at the end of the first segment, and on, which
    // segment that's in, and where the spline is there, or how fast that
    // changes along it, or how fast that does, as found for that segment,
    // and written in a workplane's coordinates, or in 3d. And the t where
    // it's nearest a point.
    int CubicSegments() const;
    int CubicSegmentAt(double t) const;
    void CubicSegmentExprs(int k, ExprVector q[4], hEntity wrkpl = FREE_IN_3D) const;
    void CubicSegmentNum(int k, Vector q[4]) const;
    ExprVector CubicAtExprs(Expr *t, int k, int derivative = 0,
                            hEntity wrkpl = FREE_IN_3D) const;
    Vector CubicAtNum(double t, int derivative = 0) const;
    double CubicNearestT(Vector p) const;

    bool HasEndpoints() const;
    Vector EndpointStart() const;
    Vector EndpointFinish() const;
    bool IsInPlane(Vector norm, double distance) const;

    void RectGetPointsExprs(ExprVector *eap, ExprVector *ebp) const;

    void AddEq(IdList<Equation,hEquation> *l, Expr *expr, int index) const;
    void GenerateEquations(IdList<Equation,hEquation> *l) const;

    void Clear() {}
};

class Entity : public EntityBase {
public:
    // Necessary for Entity e = {} to zero-initialize, since
    // classes with base classes are not aggregates and
    // the default constructor does not initialize members.
    //
    // Note EntityBase({}); without explicitly value-initializing
    // the base class, MSVC2013 will default-initialize it, leaving
    // POD members with indeterminate value.
    Entity() : EntityBase({}), forceHidden(), actPoint(), actNormal(),
        actDistance(), actVisible(), style(), construction(), obstacle(),
        beziers(), edges(), edgesChordTol(), screenBBox(), screenBBoxOf(), screenBBoxAhead() {};

    // A linked entity that was hidden in the source file ends up hidden
    // here too.
    bool        forceHidden;

    // All points/normals/distances have their numerical value; this is
    // a convenience, to simplify the link/assembly code, so that the
    // part is entirely described by the entities.
    Vector      actPoint;
    Quaternion  actNormal;
    double      actDistance;
    // and the shown state also gets saved here, for later import
    bool        actVisible;

    hStyle      style;
    bool        construction;
    // As its request is, an obstacle or a work area, or neither.
    int         obstacle;

    SBezierList beziers;
    SEdgeList   edges;
    double      edgesChordTol;
    // The box round it on the screen; the view it was found for, counting
    // each change of the view (see GraphicsWindow::NoteView), none if 0; and
    // whether all of it was in front of the eye, so that what's drawn of it
    // is within the box.
    BBox        screenBBox;
    uint32_t    screenBBoxOf;
    bool        screenBBoxAhead;

    bool IsStylable() const;
    bool IsVisible() const;
    bool CanBeDragged() const;

    enum class DrawAs { DEFAULT, OVERLAY, HIDDEN, HOVERED, SELECTED };
    void Draw(DrawAs how, Canvas *canvas);
    void GetReferencePoints(std::vector<Vector> *refs);
    int GetPositionOfPoint(const Camera &camera, Point2d p);

    void ComputeInterpolatingSpline(SBezierList *sbl, bool periodic) const;
    void GenerateBezierCurves(SBezierList *sbl) const;
    void GenerateEdges(SEdgeList *el);

    SBezierList *GetOrGenerateBezierCurves();
    SEdgeList *GetOrGenerateEdges();
    BBox GetOrGenerateScreenBBox(bool *hasBBox);

    void CalculateNumerical(bool forExport);

    std::string DescriptionString() const;

    void Clear() {
        beziers.l.Clear();
        edges.l.Clear();
    }

    bool ShouldDrawExploded() const;
    Vector ExplodeOffset() const;
    Vector PointGetDrawNum() const;
};

class EntReqTable {
public:
    static void GetRequestInfo(Request::Type req, int extraPoints,
                               EntityBase::Type *ent, int *pts, bool *hasNormal, bool *hasDistance);
    static bool GetEntityInfo(EntityBase::Type ent, int extraPoints,
                              Request::Type *req, int *pts, bool *hasNormal, bool *hasDistance);
    static Request::Type GetRequestForEntity(EntityBase::Type ent);
};

class hConstraint {
public:
    uint32_t v;

    inline hEquation equation(int i) const;
    inline hParam param(int i) const;
};

template<>
struct IsHandleOracle<hConstraint> : std::true_type {};

class ConstraintBase {
public:
    int         tag;
    hConstraint h;

    static const hConstraint NO_CONSTRAINT;

    enum class Type : uint32_t {
        POINTS_COINCIDENT      =  20,
        PT_PT_DISTANCE         =  30,
        PT_PLANE_DISTANCE      =  31,
        PT_LINE_DISTANCE       =  32,
        PT_FACE_DISTANCE       =  33,
        PROJ_PT_DISTANCE       =  34,
        PT_IN_PLANE            =  41,
        PT_ON_LINE             =  42,
        PT_ON_FACE             =  43,
        EQUAL_LENGTH_LINES     =  50,
        LENGTH_RATIO           =  51,
        EQ_LEN_PT_LINE_D       =  52,
        EQ_PT_LN_DISTANCES     =  53,
        EQUAL_ANGLE            =  54,
        EQUAL_LINE_ARC_LEN     =  55,
        LENGTH_DIFFERENCE      =  56,
        SYMMETRIC              =  60,
        SYMMETRIC_HORIZ        =  61,
        SYMMETRIC_VERT         =  62,
        SYMMETRIC_LINE         =  63,
        AT_MIDPOINT            =  70,
        HORIZONTAL             =  80,
        VERTICAL               =  81,
        DIAMETER               =  90,
        PT_ON_CIRCLE           = 100,
        SAME_ORIENTATION       = 110,
        ANGLE                  = 120,
        PARALLEL               = 121,
        PERPENDICULAR          = 122,
        ARC_LINE_TANGENT       = 123,
        CUBIC_LINE_TANGENT     = 124,
        CURVE_CURVE_TANGENT    = 125,
        EQUAL_RADIUS           = 130,
        WHERE_DRAGGED          = 200,
        ARC_ARC_LEN_RATIO      = 210,
        ARC_LINE_LEN_RATIO     = 211,
        ARC_ARC_DIFFERENCE     = 212,
        ARC_LINE_DIFFERENCE    = 213,
        // On a cubic spline anywhere along it, at the place its first
        // parameter says: a point; a line through it, tangent to it there, or
        // square to it; an arc or circle tangent to it; or another cubic, at
        // the place its second parameter says.
        PT_ON_CUBIC            = 220,
        CUBIC_LINE_TANGENT_AT  = 221,
        CUBIC_LINE_NORMAL      = 222,
        CUBIC_CIRCLE_TANGENT   = 223,
        CUBIC_CUBIC_TANGENT    = 224,
        // The least distance between two things, each a point, or a line,
        // circle, arc or cubic: what's left between them, nothing where they
        // touch or cross. It only measures.
        CLEARANCE              = 230,
        // Of a rigid body: where a point is in the body's own frame, from
        // its point ptB toward its point entityA, and in 3d, across toward its
        // point entityB; so that the body keeps its shape however it moves.
        // One for each of its points but ptB, each holding as many of its
        // coordinates as the body needs; see RigidCount.
        RIGID                  = 240,
        // Overlap rules between two things, entityA and entityB, each a point
        // or a curve, or what it's part of: a closed loop, filled, or a rigid
        // body, as other and other2 say, unless just that curve. The first
        // always all inside the second, by valA; overlapping it, at least
        // touching, or by valA; never overlapping it, by valA apart; or never
        // all inside it, by valA out. Held so where they'd be broken, as a
        // stop, in solving and dragging; and shown broken along the moves.
        OVERLAP_INSIDE         = 250,
        OVERLAP_OVERLAPS       = 251,
        OVERLAP_APART          = 252,
        OVERLAP_NOT_INSIDE     = 253,
        COMMENT                = 1000
    };

    Type        type;

    hGroup      group;
    hEntity     workplane;

    // These are the parameters for the constraint.
    double      valA;
    hParam      valP;
    hEntity     ptA;
    hEntity     ptB;
    hEntity     entityA;
    hEntity     entityB;
    hEntity     entityC;
    hEntity     entityD;
    bool        other;
    bool        other2;

    bool        reference;  // a ref dimension, that generates no eqs
    std::string comment;    // since comments are represented as constraints
    // A name of its own, shown wherever it's named instead of its handle and
    // kind; unique among the sketch's constraints. Empty for none.
    std::string alias;

    // Nonzero if an ANGLE is a joint angle: a signed angle, from entityA to
    // entityB, measured by the right-hand rule about the workplane normal
    // times jointAngle (+1 or -1), with no limit on its range, so that a value
    // of 450 is one turn and a further 90 degrees. The angle is a parameter,
    // valP, which the solver finds from the geometry and which keeps its value
    // from one solve to the next, so that it counts whole turns. The geometry
    // only depends on the angle modulo a turn, so a version without joint
    // angles still solves the same sketch as the plain angle between the same
    // two vectors.
    int         jointAngle;
    // Of a parallel, a perpendicular, or an angle that isn't a joint angle,
    // in a workplane: which way round it's kept, as its equation alone
    // doesn't say. From the vector of entityA (reversed if other) to that
    // of entityB about the workplane normal: for a parallel, +1 the same
    // way, -1 the opposite; for a perpendicular, +1 a quarter turn on, -1
    // back; for an angle, turned by valA, +1 on, -1 back. So that a solve
    // from far off, as a motion set is chosen, or a drag jumps, doesn't
    // leave it the other way, the mirror image, as either solves the
    // equation; which it now only does the way it's kept. Zero until it's
    // first solved, from the way it is then, or in a version without it.
    int         sense;
    // A dimension can follow a joint angle, jointLeader: its value is then
    // jointRatio times the leader's angle, in degrees, plus jointOffset, in the
    // dimension's own units, in place of valA, which is kept up to date with
    // it. A version without joint angles skips these, and keeps the dimension
    // at the value it had.
    hConstraint jointLeader;
    double      jointRatio;
    double      jointOffset;
    // Nonzero if it has stopped following for now, and holds its own value.
    int         jointPaused;
    // Its values in its group's taught poses, with a bit in poseTaught for
    // each one that it has a value in; a bit in poseFree for each pose that
    // it doesn't drive the move to; and of those, a bit in poseHeld for each
    // that it's held during, not free. Bit 0 of poseFree, for pose A, which
    // no move goes to, is always set, to tell these from files from before a
    // move could be made by some dimensions and not others.
    double      poseValue[Group::MAX_POSES];
    int         poseTaught;
    int         poseFree;
    int         poseHeld;
    // What it does in a move: set by S, held at its own value, or free.
    enum { POSE_DRIVES = 0, POSE_HELD = 1, POSE_FREE = 2 };
    // And whether its value at a pose is part of what that pose is, which the
    // moves are checked to arrive at: as chosen for the pose, a bit in
    // poseDefinesOn for yes, or in poseDefinesOff for no; or if neither, by
    // default, if it's a joint angle, or drives the move to the pose.
    int         poseDefinesOn;
    int         poseDefinesOff;
    // And whether a prod, an overlap rule that reshapes the poses, may change
    // its value at a pose, as soft, to keep the rule along the moves; or keeps
    // it as it is, as hard. As chosen for the pose, a bit in poseSoftOn for
    // soft, or in poseSoftOff for hard; or if neither, by default: hard at a
    // pose that's locked; else, of what drives a move to or from the pose, or
    // is held from it, soft if it's a joint angle, or isn't the same at every
    // pose, and hard if it is, as a link's length; and soft if it only
    // measures there.
    int         poseSoftOn;
    int         poseSoftOff;
    // Of an overlap rule, nonzero if it's a prod: kept along the moves by
    // changing the soft values of the poses, as it's dragged.
    int         reshapesPoses;
    // And of each side, the first and the second, nonzero if it counts as the
    // whole body that its curve moves with along the moves: every line and
    // curve that keeps its distances to it at every step, as the envelope
    // finds the bodies; not as other or other2 says. As what it's part of,
    // out of pose mode, or till that's known.
    int         wholeBody;
    int         wholeBody2;
    // Nonzero if it's what an obstacle keeps by itself, in a group in pose
    // mode, not made by hand: an overlap rule that everything that moves in
    // its group, as the first thing, keeps out of the obstacle, entityB, or
    // inside a work area, by its clearance; and a prod, so that dragged, the
    // obstacle pushes the poses. One for each line or curve of the obstacle,
    // of which just one, the first of a closed loop, counts. Made again from
    // the obstacles whenever they change, and so not saved, nor shown, nor
    // copied.
    int         obstacleRule;
    bool IsObstacleRule() const { return obstacleRule != 0; }
    // Whether it's locked against a drag that shapes a pose: kept as it is,
    // however it takes part in the moves, so that the drag changes the rest;
    // as a joint that drives the moves, which a drag would otherwise turn, or
    // where the tip is, which would otherwise only measure. Typing still
    // changes it. Not part of any motion set, nor of the moves.
    int         poseLocked;
    bool LockedWhileShaping() const;
    // Locked so, it's locked against prods too, which drag the poses: hard at
    // every pose, or with no value at each, as a plain angle, kept at each
    // where it only measures.
    bool LockedAgainstProds() const { return poseLocked && CanBeLockedWhileShaping(); }
    // Whether it was added to drive the moves from how the group was dragged
    // between its poses, rather than by hand. It drives every move, as a
    // joint angle does, from its value in one pose to that in the next, which
    // holds what doesn't move as it was; and so a drag that shapes a pose
    // leaves it free, as it does any that drives.
    int         poseAuto;
    // Of a RIGID, where its point is in its body's frame, past valA, which is
    // how far along: how far across, and in 3d, out of the body's plane; how
    // far apart the body's first two points are, which the frame is measured
    // by; in 3d, how far its third point is across from the first two, the
    // same; and for the end of an arc, the way the arc goes there, as an angle
    // in the frame, which was all that was held of where it is, the arc
    // keeping its distance from the centre, and is now kept only as files
    // have it, the end held as any other point is. And a RIGID for the
    // radius of a circle, entityC, with no point, has the radius as valA.
    enum { RIGID_ACROSS = 0, RIGID_OUT = 1, RIGID_SPAN = 2, RIGID_LIFT = 3, RIGID_TANGENT = 4 };
    double      rigid[5];
    // Whether a rigid body in its group holds all that it does, as any of
    // the body's own shape does, which it then only measures; and as it's
    // marked for each solve, not saved.
    bool        heldByRigid;
    static void MarkHeldByRigid(hGroup hg);
    // Whether it can be kept one way round, and is; and the way it is now, as
    // above. Before each solve, those that can be, and aren't yet, kept the
    // way they are.
    bool CanKeepSense() const;
    bool KeepsSense() const;
    int SenseNow() const;
    static void TakeSenses(hGroup hg);
    // In radians, within (-pi, pi]: how far the vector of entityB is turned
    // about the workplane normal from that of entityA, reversed if other;
    // and how far past where the way it's kept has it, turned by an angle
    // of cosine c and sine s. Zero only there, not half a turn round too.
    double TurnedNow() const;
    Expr *TurnedPast(Expr *c, Expr *s) const;
    void SenseVectors(ExprVector *a, ExprVector *b) const;
    // Whether it's of the same rigid body as another, and whether it would
    // be held by it, as a dimension of the body's own shape is.
    bool SameRigidBody(const ConstraintBase &c) const;
    // Of any RIGID that's tagged, all of its body tagged too.
    static void TagWholeRigidBodies();
    bool IsShapeInvariant() const;
    static int CurvePoints(const EntityBase *e);
    // How fast it may change, and how fast that may change, in the moves
    // between poses: per second, and per second per second, in its units,
    // millimetres or degrees; or 0 for no limit.
    double      maxSpeed;
    double      maxAccel;
    // The least and the most that it may be, as it's shown, in its units:
    // which typing it can't go past, and which a drag stops it at, if it only
    // measures; which of them it has, as LIMIT_MIN and LIMIT_MAX.
    enum { LIMIT_MIN = 1, LIMIT_MAX = 2 };
    int         limits;
    double      limitMin, limitMax;
    // Which it's held at, as against a stop, by the solve, since otherwise it
    // would go past it; for the solve, not saved.
    int         limitHeld;
    // Of an overlap rule, as the solve holds it, against a stop, where it
    // would otherwise be broken: at each place where the two things touch, a
    // place on each, on a curve where along it, and on a circle or arc which
    // way from its centre, held so far apart along the way across, as one
    // equation. For the solve, not saved; and like the rest of it.
    struct OverlapWitness {
        hEntity entity;
        double  t;
        Vector  dir;
    };
    // And whether the place on the second is held as where it is, a number,
    // as an obstacle's is: so that only the first, what moves, can be held
    // back by it, and the obstacle is never pushed.
    struct OverlapContact {
        OverlapWitness a, b;
        Vector         n;
        double         offset;
        bool           bFixed;
    };
    std::vector<OverlapContact> overlapContacts;
    // And whether it's broken now, as last measured, by how much; and where
    // it's shown, between the nearest places on the two, or where it's broken.
    bool        overlapBroken;
    double      overlapBy;
    Vector      overlapAt, overlapTo;
    bool IsOverlapRule() const {
        return type == Type::OVERLAP_INSIDE || type == Type::OVERLAP_OVERLAPS ||
               type == Type::OVERLAP_APART || type == Type::OVERLAP_NOT_INSIDE;
    }
    static ExprVector OverlapWitnessExprs(const OverlapWitness &w);
    static Vector OverlapWitnessNum(const OverlapWitness &w);
    // Whether it's watched through the moves between poses: listed and
    // plotted in the motion window, with how fast it changes, as what drives
    // them is, though it may only measure, as a clearance or a transmission
    // angle does; and shown where it goes past its limits.
    int         watched;
    bool CanBeWatched() const;
    // Whether it's a design variable: a dimension of the mechanism, as a
    // link's length, that the motion tools may vary, as a sweep does, to see
    // what the moves would be with it otherwise; within its limits, if it has
    // them, or else a fifth either way.
    int         designVar;
    bool CanBeDesignVariable() const;
    // Whether it can be in a drive set of its group: a dimension that can
    // drive the moves, but not one that follows a joint, nor a design
    // variable, nor what a rigid body holds, which drive or measure as they
    // are, whatever set drives; and whether it's in one.
    bool CanBeInDriveSet() const;
    bool InDriveSet() const;
    // PROTOTYPE (A1): a place on a spline whose curve parameter takes part in
    // the moves, taught at each pose, and driven by S as a dimension is.
    int         followsCurve;
    bool FollowsCurve() const { return type == Type::PT_ON_CUBIC && followsCurve != 0; }
    // PROTOTYPE (A1): driven so as to go evenly along the curve, by length.
    static bool curveByLength;
    // PROTOTYPE (A2): drivers go through the poses smoothly, by a Catmull-Rom
    // spline in S, not in a straight line from each to the next.
    static bool smoothThroughPoses;
    void DesignRange(double now, double *lo, double *hi) const;
    // Whether a signed distance, which can be negative, is shown and typed
    // with its sign, as a position along a rail is, through zero; rather than
    // as how much, keeping the sign it has, as one usually is.
    int         signedValue;
    bool IsSignedDistance() const;
    bool ShowsSign() const { return signedValue && IsSignedDistance(); }
    // How far the real one may be from its value, as a ± in its own units:
    // three standard deviations, or the bounds of an even spread. What
    // repeats on every move, as an encoder's error does; and what's fixed,
    // the same at every pose, as a link's length or a joint's zero is. And
    // whether it's an axis the robot drives, which holds the mechanism as
    // the pose has it while the uncertainty is found: as by default, a joint
    // angle that follows no other; or chosen, as a track is. See
    // uncertainty.cpp.
    enum { UNC_ACTUATED_DEFAULT = 0, UNC_ACTUATED_YES = 1, UNC_ACTUATED_NO = 2 };
    double      uncRepeat, uncFixed;
    int         uncUniform;
    int         uncActuated;
    bool CanHaveUncertainty() const;
    bool IsActuated() const;
    bool HasUncertainty() const { return uncRepeat > 0 || uncFixed > 0; }
    double UncertaintySigma() const;
    // The least distance between two things, as a clearance measures, and
    // the nearest places on each; not finite if either isn't a point or a
    // curve.
    static double ClearanceBetween(hEntity a, hEntity b, Vector *pa = NULL, Vector *pb = NULL);
    // What it does in the move to pose to, as the moves are timed: as chosen
    // for that move, if it takes part in the moves; or, watched only, free.
    int TimedStateIn(int to) const;

    // Whether it can have limits: a dimension; and whether a solve can hold
    // it at one: it has one, and doesn't follow a joint angle, which goes as
    // that does.
    bool CanBeLimited() const;
    bool CanBeHeldAtLimit() const;
    // As it's limited: with its sign, for what can be negative, as a signed
    // distance or a joint angle; or else as how much, as a length is.
    double AsLimited(double value) const;
    bool LimitsAllow(double value) const;
    // Whether it's past its most, as 1, or its least, as -1, as it is now; or
    // within them, as 0.
    int PastLimits() const;
    double LimitHeldValue() const;

    bool Equals(const ConstraintBase &c) const {
        for(int i = 0; i < Group::MAX_POSES; i++) {
            if(poseValue[i] != c.poseValue[i]) return false;
        }
        for(int i = 0; i < 5; i++) {
            if(rigid[i] != c.rigid[i]) return false;
        }
        return type == c.type && group == c.group && workplane == c.workplane &&
            valA == c.valA && valP == c.valP && ptA == c.ptA && ptB == c.ptB &&
            entityA == c.entityA && entityB == c.entityB &&
            entityC == c.entityC && entityD == c.entityD &&
            other == c.other && other2 == c.other2 && reference == c.reference &&
            comment == c.comment && jointAngle == c.jointAngle &&
            jointLeader == c.jointLeader && jointRatio == c.jointRatio &&
            jointOffset == c.jointOffset && jointPaused == c.jointPaused &&
            poseTaught == c.poseTaught && poseFree == c.poseFree && poseHeld == c.poseHeld &&
            poseDefinesOn == c.poseDefinesOn && poseDefinesOff == c.poseDefinesOff &&
            poseSoftOn == c.poseSoftOn && poseSoftOff == c.poseSoftOff &&
            reshapesPoses == c.reshapesPoses &&
            wholeBody == c.wholeBody && wholeBody2 == c.wholeBody2 &&
            obstacleRule == c.obstacleRule &&
            maxSpeed == c.maxSpeed && maxAccel == c.maxAccel && watched == c.watched &&
            designVar == c.designVar && signedValue == c.signedValue &&
            uncRepeat == c.uncRepeat && uncFixed == c.uncFixed &&
            uncUniform == c.uncUniform && uncActuated == c.uncActuated;
    }

    bool HasLabel() const;
    bool IsProjectible() const;

    void Generate(ParamList *param);

    void GenerateEquations(IdList<Equation,hEquation> *entity,
                           bool forReference = false) const;
    // One on a cubic spline anywhere along it has parameters of its own, one
    // after the other from the first, valP: how many, and each; and the first
    // values of them, from where everything else is, when they're new. And of
    // those, the ones for where along a spline, each with its spline; and a
    // parameter's value now.
    int ParamCount() const;
    hParam ParamAt(int i) const;
    void SeedParams();
    struct CurveParam {
        hParam  param;
        hEntity curve;
    };
    std::vector<CurveParam> CurveParams() const;
    double ParamValueNow(hParam hp, double otherwise) const;
    // The places on splines of a group's constraints, each with the segment
    // that its equations are written for, and where along the spline that
    // covers, before a solve; and after it, whether any went out of theirs,
    // and so must be solved for again. And how near the end of its segment a
    // place can be, and be in it.
    struct OnCurve {
        hConstraint constraint;
        hParam      param;
        hEntity     curve;
        int         segment;
        double      from, to;
    };
    static std::vector<OnCurve> PlacesOnCurves(hGroup hg);
    static bool PlacesWentOff(const std::vector<OnCurve> &along);
    static const double NEAR_SEGMENT_END;
    // Some helpers when generating symbolic constraint equations
    void ModifyToSatisfy();
    double JointAngleMeasured() const;
    bool IsJointAngle() const;
    bool JointAngleHasParam() const;
    double JointAngleValue() const;
    bool IsJointLeader() const;
    ConstraintBase *JointLeader() const;
    bool FollowsByOffset() const;
    double FollowedValue() const;
    Expr *ValueExpr() const;
    bool CanBePosed() const;
    bool CanBeLockedWhileShaping() const;
    bool IsPosed() const;
    bool DrivesAtPose(double s) const;
    bool IsPoseDriver() const;
    // A reference one held through the move that its group is in, which has
    // no value of its own to be held at, only what it measures: held at its
    // value in the pose that the move starts from.
    bool IsReferenceHeldAtPose() const;
    double HeldPoseValue() const;
    // Whether its value at the pose at index is part of what that pose is,
    // as chosen, or by default; of a pose linked to another, as chosen for
    // the other.
    bool DefinesPose(int index) const;
    bool DefinesPoseByDefault(int index) const;
    // Whether a prod may change its value at the pose at index, as chosen, or
    // by default; of a pose linked to another, as chosen for the other. And
    // whether that can be chosen. By default, as the pose's lock has it, or
    // with no lock.
    bool CanBeSoftAtPose(int index) const;
    bool ArrivesOnlyAt(int index) const;
    bool SoftAtPose(int index) const;
    bool SoftAtPoseUnchosen(int index) const;
    bool SoftAtPoseByDefault(int index) const;
    bool OnlyMeasuresAtPose(int index) const;
    bool InDefinitionCheck(int *index) const;
    bool HasAllPoses() const;
    int PoseDriversTo() const;
    bool CanChoosePoseDriver() const;
    bool DrivesChosenMove() const;
    int PoseStateIn(int to) const;
    int PoseStateInChosenMove() const;
    bool IsPoseEditable() const;
    bool FreeWhileShaping() const;
    bool ActsAsReference() const;
    bool ActsAsReferenceApartFromDrag() const;
    bool BlendDriven(double *value) const;
    double PoseSValue() const;
    double ValueAtPose(double s) const;
    void GenerateJointAngleEquation(IdList<Equation,hEquation> *l) const;
    void AddEq(IdList<Equation,hEquation> *l, Expr *expr, int index) const;
    void AddEq(IdList<Equation,hEquation> *l, const ExprVector &v, int baseIndex = 0) const;
    static Expr *DirectionCosine(hEntity wrkpl, ExprVector ae, ExprVector be);
    static Expr *Distance(hEntity workplane, hEntity pa, hEntity pb);
    static Expr *PointLineDistance(hEntity workplane, hEntity pt, hEntity ln);
    static Expr *PointPlaneDistance(ExprVector p, hEntity plane);
    static ExprVector VectorsParallel3d(ExprVector a, ExprVector b, hParam p);
    static ExprVector PointInThreeSpace(hEntity workplane, Expr *u, Expr *v);

    void Clear() {}
};

class Constraint : public ConstraintBase {
public:
    // See Entity::Entity().
    Constraint() : ConstraintBase({}), disp() {}

    // These define how the constraint is drawn on-screen.
    struct {
        Vector      offset;
        hStyle      style;
    } disp;

    bool IsVisible() const;
    bool IsStylable() const;
    hStyle GetStyle() const;
    bool HasLabel() const;
    std::string Label(bool marked = false) const;
    std::string ShownLabel() const;
    bool ValueIsDistance() const;
    bool ValueCanBeNegative() const;
    std::string EditValueString() const;
    void SetValueFromExpr(Expr *e);
    bool ApplyEditedValue(const std::string &typed);
    bool CanBeTyped() const;
    bool ValueTyped(Expr *e, double *value) const;
    double TypedValueNow(double *step) const;
    std::string TypedTextFor(double value) const;
    std::string NudgedText(double direction) const;
    bool CanNudge() const;
    // Whether it's held in every move between the poses, with the one value
    // in every pose, so that a new one is a new one everywhere.
    bool HeldInEveryPose() const;
    bool Nudge(double direction);
    bool JogsDrivers() const;
    double MeasuredValue() const;

    enum class DrawAs { DEFAULT, HOVERED, SELECTED };
    void Draw(DrawAs how, Canvas *canvas);
    void DrawAliasBeside(DrawAs how, Canvas *canvas);
    Vector GetLabelPos(const Camera &camera);
    void GetReferencePoints(const Camera &camera, std::vector<Vector> *refs);

    void DoLayout(DrawAs how, Canvas *canvas,
                  Vector *labelPos, std::vector<Vector> *refs);
    void DoLine(Canvas *canvas, Canvas::hStroke hcs, Vector a, Vector b);
    void DoStippledLine(Canvas *canvas, Canvas::hStroke hcs, Vector a, Vector b);
    bool DoLineExtend(Canvas *canvas, Canvas::hStroke hcs,
                      Vector p0, Vector p1, Vector pt, double salient);
    void DoArcForAngle(Canvas *canvas, Canvas::hStroke hcs,
                       Vector a0, Vector da, Vector b0, Vector db,
                       Vector offset, Vector *ref, bool trim, Vector explodeOffset);
    void DoArrow(Canvas *canvas, Canvas::hStroke hcs,
                 Vector p, Vector dir, Vector n, double width, double angle, double da);
    void DoJointAngle(Canvas *canvas, Canvas::hStroke hcs, Vector *ref);
    void DoLineWithArrows(Canvas *canvas, Canvas::hStroke hcs,
                          Vector ref, Vector a, Vector b, bool onlyOneExt);
    int  DoLineTrimmedAgainstBox(Canvas *canvas, Canvas::hStroke hcs,
                                 Vector ref, Vector a, Vector b, bool extend,
                                 Vector gr, Vector gu, double swidth, double sheight);
    int  DoLineTrimmedAgainstBox(Canvas *canvas, Canvas::hStroke hcs,
                                 Vector ref, Vector a, Vector b, bool extend = true);
    void DoLabel(Canvas *canvas, Canvas::hStroke hcs,
                 Vector ref, Vector *labelPos, Vector gr, Vector gu);
    void DoProjectedPoint(Canvas *canvas, Canvas::hStroke hcs, Vector *p);
    void DoProjectedPoint(Canvas *canvas, Canvas::hStroke hcs, Vector *p, Vector n, Vector o);
    void DoLetterAtCubic(Canvas *canvas, Canvas::hStroke hcs, const char *letter,
                         hEntity hcubic, hParam t, std::vector<Vector> *refs);

    void DoEqualLenTicks(Canvas *canvas, Canvas::hStroke hcs,
                         Vector a, Vector b, Vector gn, Vector *refp);
    void DoEqualRadiusTicks(Canvas *canvas, Canvas::hStroke hcs,
                            hEntity he, Vector *refp);

    std::string DescriptionString() const;
    // As c007-joint-angle, whatever its alias.
    std::string HandleDescription() const;
    // A value as its limits are shown and typed, in its units; and its limits,
    // as from 10 to 20.
    std::string LimitValueString(double value) const;
    std::string LimitsString() const;
    // Its alias, or else its handle, as c007: how it's named short.
    std::string Name() const;
    static std::string NameOf(hConstraint hc);
    // Whether this can be an alias; and if not, why, in *why.
    static bool IsValidAlias(const std::string &alias, std::string *why);

    bool ShouldDrawExploded() const;

    static hConstraint AddConstraint(Constraint *c, bool rememberForUndo = true);
    // Taken back just after it was added, with what it made of its own, as a
    // joint angle's parameter, whose handle the next added would have, and so
    // add again, which can't be.
    static void RemoveJustAdded(hConstraint hc);
    static void MenuConstrain(Command id);
    static void ToggleFollowing(hConstraint hc);
    static void DeleteAllConstraintsFor(Constraint::Type type, hEntity entityA, hEntity ptA);

    static hConstraint ConstrainCoincident(hEntity ptA, hEntity ptB);
    static hConstraint Constrain(Constraint::Type type, hEntity ptA, hEntity ptB, hEntity entityA,
                                 hEntity entityB = Entity::NO_ENTITY, bool other = false,
                                 bool other2 = false);
    static hConstraint TryConstrain(Constraint::Type type, hEntity ptA, hEntity ptB,
                                    hEntity entityA, hEntity entityB = Entity::NO_ENTITY,
                                    bool other = false, bool other2 = false);
    static bool ConstrainArcLineTangent(Constraint *c, Entity *line, Entity *arc,
                                        Entity *arcendpoint);
    static bool ConstrainCubicLineTangent(Constraint *c, Entity *line, Entity *cubic,
                                          Entity *curveendpoint);
    static bool ConstrainCurveCurveTangent(Constraint *c, Entity *eA, Entity *eB, Entity *p1,
                                           Entity *p2);
};

class Style {
public:
    int         tag;
    hStyle      h;

    enum {
        // If an entity has no style, then it will be colored according to
        // whether the group that it's in is active or not, whether it's
        // construction or not, and so on.
        NO_STYLE       = 0,

        ACTIVE_GRP     = 1,
        CONSTRUCTION   = 2,
        INACTIVE_GRP   = 3,
        DATUM          = 4,
        SOLID_EDGE     = 5,
        CONSTRAINT     = 6,
        SELECTED       = 7,
        HOVERED        = 8,
        CONTOUR_FILL   = 9,
        NORMALS        = 10,
        ANALYZE        = 11,
        DRAW_ERROR     = 12,
        DIM_SOLID      = 13,
        HIDDEN_EDGE    = 14,
        OUTLINE        = 15,
        OBSTACLE       = 16,
        WORK_AREA      = 17,

        FIRST_CUSTOM   = 0x100
    };

    std::string name;

    enum class UnitsAs : uint32_t {
        PIXELS   = 0,
        MM       = 1
    };
    double      width;
    UnitsAs     widthAs;
    double      textHeight;
    UnitsAs     textHeightAs;
    enum class TextOrigin : uint32_t {
        NONE    = 0x00,
        LEFT    = 0x01,
        RIGHT   = 0x02,
        BOT     = 0x04,
        TOP     = 0x08
    };
    TextOrigin  textOrigin;
    double      textAngle;
    RgbaColor   color;
    bool        filled;
    RgbaColor   fillColor;
    bool        visible;
    bool        exportable;
    StipplePattern stippleType;
    double      stippleScale;
    int         zIndex;

    // The default styles, for entities that don't have a style assigned yet,
    // and for datums and such.
    typedef struct {
        hStyle      h;
        const char *cnfPrefix;
        RgbaColor   color;
        double      width;
        int         zIndex;
        bool        exportable;
        StipplePattern stippleType;
    } Default;
    static const Default Defaults[];

    static std::string CnfColor(const std::string &prefix);
    static std::string CnfWidth(const std::string &prefix);
    static std::string CnfStippleType(const std::string &prefix);
    static std::string CnfStippleScale(const std::string &prefix);
    static std::string CnfTextHeight(const std::string &prefix);
    static std::string CnfPrefixToName(const std::string &prefix);
    static std::string CnfExportable(const std::string &prefix);

    static void CreateAllDefaultStyles();
    static void CreateDefaultStyle(hStyle h);
    static void FillDefaultStyle(Style *s, const Default *d = NULL, bool factory = false);
    static void FreezeDefaultStyles(Platform::SettingsRef settings);
    static void LoadFactoryDefaults();

    static void AssignSelectionToStyle(uint32_t v);
    static uint32_t CreateCustomStyle(bool rememberForUndo = true);

    static RgbaColor RewriteColor(RgbaColor rgb);

    static Style *Get(hStyle hs);
    static RgbaColor Color(hStyle hs, bool forExport=false);
    static RgbaColor Color(int hs, bool forExport=false);
    static RgbaColor FillColor(hStyle hs, bool forExport=false);
    static double Width(hStyle hs);
    static double Width(int hs);
    static double WidthMm(int hs);
    static double WidestStroke();
    static double TextHeight(hStyle hs);
    static double DefaultTextHeight();
    static Canvas::Stroke Stroke(hStyle hs);
    static Canvas::Stroke Stroke(int hs);
    static bool Exportable(int hs);
    static hStyle ForEntity(hEntity he);
    static StipplePattern PatternType(hStyle hs);
    static double StippleScale(hStyle hs);
    static double StippleScaleMm(hStyle hs);
    static std::string StipplePatternName(hStyle hs);
    static std::string StipplePatternName(StipplePattern stippleType);
    static StipplePattern StipplePatternFromString(std::string name);

    std::string DescriptionString() const;

    void Clear() {}
};


// Added, so that past 0xffff a group's entities go on into the handles of the
// groups after it, which it has, as Group::EntityBlocks says.
inline hEntity hGroup::entity(int i) const
    { hEntity r; r.v = 0x80000000 | ((v << 16) + (uint32_t)i); return r; }
inline hParam hGroup::param(int i) const
    { hParam r; r.v = 0x80000000 | (v << 16) | (uint32_t)i; return r; }
inline hEquation hGroup::equation(int i) const
    { hEquation r; r.v = (v << 16) | 0x80000000 | (uint32_t)i; return r; }

inline bool hRequest::IsFromReferences() const {
    if(*this == Request::HREQUEST_REFERENCE_XY) return true;
    if(*this == Request::HREQUEST_REFERENCE_YZ) return true;
    if(*this == Request::HREQUEST_REFERENCE_ZX) return true;
    return false;
}
inline hEntity hRequest::entity(int i) const
    { hEntity r; r.v = (v << 16) | (uint32_t)i; return r; }
inline hParam hRequest::param(int i) const
    { hParam r; r.v = (v << 16) | (uint32_t)i; return r; }

inline bool hEntity::isFromRequest() const
    { if(v & 0x80000000) return false; else return true; }
inline hRequest hEntity::request() const
    { hRequest r; r.v = (v >> 16); return r; }
inline hGroup hEntity::group() const
    { hGroup r; r.v = (v >> 16) & 0x3fff; return r; }
inline hEquation hEntity::equation(int i) const
    { hEquation r; r.v = v | 0x40000000 | (uint32_t)i; return r; }

inline hRequest hParam::request() const
    { hRequest r; r.v = (v >> 16); return r; }


inline hEquation hConstraint::equation(int i) const
    { hEquation r; r.v = (v << 16) | (uint32_t)i; return r; }
// A constraint's first parameter is as it always was, for those that have only
// one; the others, which may have more, have theirs numbered apart from those,
// eight to a constraint, one after the other, since the constraints themselves
// are numbered one after the other, and can't have the index added to their
// own.
inline hParam hConstraint::param(int i) const {
    hParam r;
    r.v = (i == 0) ? (v | 0x40000000) : (0x60000000 | (v << 3) | (uint32_t)(i - 1));
    return r;
}
// The constraint that a parameter is of, if any.
inline hConstraint ConstraintOfParam(hParam hp) {
    hConstraint r = {};
    if((hp.v & 0xe0000000) == 0x60000000) {
        r.v = (hp.v & 0x1fffffff) >> 3;
    } else if((hp.v & 0xc0000000) == 0x40000000) {
        r.v = hp.v & 0x3fffffff;
    }
    return r;
}

inline bool hEquation::isFromConstraint() const
    { if(v & 0xc0000000) return false; else return true; }
inline hConstraint hEquation::constraint() const
    { hConstraint r; r.v = (v >> 16); return r; }

// The format for entities stored on the clipboard.
class ClipboardRequest {
public:
    Request::Type type;
    int         extraPoints;
    hStyle      style;
    std::string str;
    std::string font;
    Platform::Path file;
    bool        construction;
    // And as an obstacle, as its request is.
    int         obstacle;
    double      obstacleClearance;
    double      obstacleGoal;

    Vector      point[MAX_POINTS_IN_ENTITY];
    double      distance;

    hEntity     oldEnt;
    hEntity     oldPointEnt[MAX_POINTS_IN_ENTITY];
    hRequest    newReq;
};

} // namespace SolveSpace

#endif
