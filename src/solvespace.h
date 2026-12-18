//-----------------------------------------------------------------------------
// All declarations not grouped specially elsewhere.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------

#ifndef SOLVESPACE_H
#define SOLVESPACE_H

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <unordered_map>
#include <functional>

#define EIGEN_NO_DEBUG
#undef Success
#include <Eigen/SparseCore>

#include "dsc.h"
#include "polygon.h"
#include "srf/surface.h"
#include "render/render.h"
#include "expr.h"
#include "sketch.h"
#include "imagefit.h"
#include "ttf.h"
#include "ui.h"

#include "platform/platform.h"

namespace SolveSpace {

using std::min;
using std::max;
using std::swap;
using std::fabs;

enum class Unit : uint32_t {
    MM = 0,
    INCHES,
    METERS,
    FEET_INCHES
};

class Pixmap;

enum class SolveResult : uint32_t {
    OKAY                     = 0,
    DIDNT_CONVERGE           = 10,
    REDUNDANT_OKAY           = 11,
    REDUNDANT_DIDNT_CONVERGE = 12,
    TOO_MANY_UNKNOWNS        = 20
};

// Utility functions that are provided in the platform-independent code.
class utf8_iterator {
    const char *p, *n;
public:
    using iterator_category = std::forward_iterator_tag;
    using value_type = char32_t;
    using difference_type = std::ptrdiff_t;
    using pointer = char32_t*;
    using reference = char32_t&;

    utf8_iterator(const char *p) : p(p), n(NULL) {}
    bool           operator==(const utf8_iterator &i) const { return p==i.p; }
    bool           operator!=(const utf8_iterator &i) const { return p!=i.p; }
    ptrdiff_t      operator- (const utf8_iterator &i) const { return p -i.p; }
    utf8_iterator& operator++()    { **this; p=n; n=NULL; return *this; }
    utf8_iterator  operator++(int) { utf8_iterator t(*this); operator++(); return t; }
    char32_t       operator*();
    const char*    ptr() const { return p; }
};
class ReadUTF8 {
    const std::string &str;
public:
    ReadUTF8(const std::string &str) : str(str) {}
    utf8_iterator begin() const { return utf8_iterator(&str[0]); }
    utf8_iterator end()   const { return utf8_iterator(&str[0] + str.length()); }
};

class System {
public:
    enum { MAX_UNKNOWNS = 2048 };

    EntityList                      entity;
    ParamList                       param;
    IdList<Equation,hEquation>      eq;

    // A list of parameters that are being dragged; these are the ones that
    // we should put as close as possible to their initial positions.
    ParamSet                        dragged;

    // The places on splines being solved for, each with the range of the
    // segment that its equations are written for: a solve stops when a step
    // takes one out of that, so that they can be written again for the one
    // that it's in. And whether it did.
    std::vector<ConstraintBase::OnCurve> segments;
    bool                            leftSegment;
    // Whether to go along them as far as each step says, not in parts.
    bool                            jumpAlongSplines;

    enum {
        // In general, the tag indicates the subsys that a variable/equation
        // has been assigned to; these are exceptions for variables:
        VAR_SUBSTITUTED      = 10000,
        VAR_DOF_TEST         = 10001,
        VAR_PLACED           = 10002,
        // and for equations:
        EQ_SUBSTITUTED       = 20000,
        EQ_PLACED            = 20001
    };

    // The system Jacobian matrix
    struct {
        // The corresponding equation for each row
        std::vector<Equation *> eq;

        // The corresponding parameter for each column
        std::vector<hParam>     param;

        // We're solving AX = B
        int m, n;
        struct {
            // This only observes the Expr - does not own them!
            Eigen::SparseMatrix<Expr *> sym;
            Eigen::SparseMatrix<double> num;
        } A;

        Eigen::VectorXd X;

        struct {
            // This only observes the Expr - does not own them!
            std::vector<Expr *> sym;
            Eigen::VectorXd     num;
        } B;
    } mat;

    static const double CONVERGE_TOLERANCE;
    int CalculateRank();
    int RankOfJacobian();
    bool TestRank(int *dof = NULL, int *rank = NULL);
    bool RedundantOnlyByLocks(Group *g);
    bool FindFreedoms(Group *g, std::vector<std::vector<double>> *ways);
    // How near the Jacobian was to losing rank, as the last rank test found
    // it, if asked to: from 1 down to 0, if it had lost some; or not a
    // number, if it wasn't tested.
    double                          conditioning = NAN;
    bool                            findConditioning = false;
    std::vector<double>             conditionVector;
    double FindConditioning(int rank);
    static bool SolveLinearSystem(const Eigen::SparseMatrix<double> &A,
                                  const Eigen::VectorXd &B, Eigen::VectorXd *X);
    bool SolveLeastSquares();

    bool WriteJacobian(int tag);
    void EvalJacobian();
    // For a test: each derivative also written out as PartialWrt then
    // FoldConstants would, and compared, node for node; how many were, and
    // how many weren't the same.
    static bool                     checkPartials;
    static long                     partialsChecked, partialsDiffered;

    void WriteEquationsExceptFor(hConstraint hc, Group *g);
    void FindWhichToRemoveToFixJacobian(Group *g, List<hConstraint> *bad,
                                        bool forceDofCheck);
    // As each is found by writing the whole system again without it, which
    // the quicker way still does for those it can't do otherwise: those that
    // change what's substituted, and the last, to end as that did.
    void FindWhichToRemoveByRebuilding(Group *g, List<hConstraint> *bad,
                                       bool forceDofCheck, hConstraint only = {});
    // Whether to find which to remove, and which parameters are free, only by
    // writing the system again for each, as before, rather than from its
    // Jacobian written once; to compare the two, which find the same.
    static bool                     findingByRebuilding;
    SubstitutionMap SolveBySubstitution();

    bool IsDragged(hParam p);

    bool NewtonSolve();

    void MarkParamsFree(bool findFree);
    void MarkParamsFreeByRebuilding(bool findFree);

    SolveResult Solve(Group *g, int *dof = NULL, List<hConstraint> *bad = NULL,
                      bool andFindBad = false, bool andFindFree = false,
                      bool forceDofCheck = false);

    SolveResult SolveRank(Group *g, int *rank = NULL, int *dof = NULL,
                          List<hConstraint> *bad = NULL,
                          bool andFindBad = false, bool andFindFree = false);

    // Solves again, by Newton's method from where the last solve ended, with
    // the equations, and their Jacobian, as it wrote them, and just the value
    // of one parameter changed, that has an equation of its own, as a group's
    // S: so far quicker, going along a move a step at a time. Only after a
    // solve that ended well; false if it can't, or doesn't converge, when
    // it's to be solved in full.
    bool SolveAgain(Group *g, hParam changed, hEquation alone, double value, int *dof);
    // Whether the last solve ended so that it can be solved again so, and
    // how it substituted parameters for others.
    bool                            canSolveAgain = false;
    SubstitutionMap                 lastSubstitution;
    // And where its parameters were solved for, the last three times, solved
    // again or not.
    std::vector<std::vector<double>> solvedAt;
    void RememberSolved();
    // And for each of its parameters, the one of the sketch's that's solved
    // for, and the one whose value that's given: itself, or the one it was
    // substituted by. The same all along a move.
    std::vector<Param *>            againTo;
    std::vector<const Param *>      againFrom;
    // The factorizations kept, of the least squares solve and the rank test.
    struct KeptQR;
    std::shared_ptr<KeptQR>         leastSquaresQR, rankQR, rankQRTransposed;
    // And how the least squares solve weights each parameter, for as long
    // as the Jacobian is as it was written.
    std::vector<double>             leastSquaresScale;
    // Solving again, the equations and their Jacobian as they were written,
    // on a tape, to evaluate them all at once; where each one's value is on
    // it, the Jacobian's in order; and whether it's evaluated where the
    // parameters are now.
    ExprTape                        tape;
    std::vector<int>                tapeB, tapeA;
    bool                            tapeWritten = false, onTape = false, tapeRan = false;
    void WriteTape();
    void EvalEquations();
    // Whether the Jacobian is found from the equations as they're evaluated,
    // rather than written out, as while the moves are walked.
    bool                            jacobianByAD = false;
    ExprJacobian                    adJacobian;
    std::vector<ExprJacobian::Entry> adEntries;

    // Whether each point that a rigid body places is taken out of the solve,
    // written in the equations as where the body's frame puts it, from the
    // two points that the frame is of, and found from them after: so that a
    // body of many points is solved for as its frame alone, the same, with
    // the same freedoms. As however the group is solved, dragged too, where
    // a free body's then moved as its frame is, rather than by all its
    // points, as though the heavier for each; but not as what's free is found,
    // which is of all of them.
    bool                            placeByRigid = false;
    struct Placed {
        Param   *param;
        Expr    *at;
    };
    std::vector<Placed>             placed;
    // Or where they would have been, when the bodies weren't in their shapes,
    // and so the points weren't placed; and whether, as solved, they now are,
    // to be solved again, placed.
    std::vector<Placed>             unshaped;
    bool                            placeAgain = false;
    void PlaceByRigidBodies(Group *g, const SubstitutionMap &subMap);
    static bool PlacedInShape(const std::vector<Placed> &points);
    void PutPlaced();

    void Clear();
};

class StepFileWriter {
public:
    bool HasCartesianPointAnAlias(int number, Vector v, int vertex,
                                  bool *vertex_has_alias = nullptr);
    int InsertPoint(int number);
    int InsertVertex(int number);
    bool HasBSplineCurveAnAlias(int number, std::vector<int> points);
    int InsertCurve(int number);
    bool HasEdgeCurveAnAlias(int number, int prevFinish, int thisFinish, int curveId,
                        bool *flip = nullptr);
    int InsertEdgeCurve(int number);
    bool HasOrientedEdgeAnAlias(int number, int edgeCurveId, bool flip);
    int InsertOrientedEdge(int number);
    void ExportSurfacesTo(const Platform::Path &filename);
    void WriteHeader();
    void WriteProductHeader();
    int ExportCurve(SBezier *sb);
    int ExportCurveLoop(SBezierLoop *loop, bool inner);
    void ExportSurface(SSurface *ss, SBezierList *sbl);
    void WriteWireframe();
    void WriteFooter();

    List<int> curves;
    List<int> advancedFaces;
    FILE *f;
    int id;

    // Structs to keep track of duplicated entities.
    // Basic alias.
    typedef struct {
        int reference;
        std::vector<int> aliases;
    } alias_t;

    // Cartesian points.
    typedef struct {
        alias_t alias;
        alias_t vertexAlias;
        Vector v;
    } pointAliases_t;

    // Curves.
    typedef struct {
        alias_t alias;
        std::vector<int> memberPoints;
        RgbaColor color;
    } curveAliases_t;

    // Edges.
    typedef struct {
        alias_t alias;
        int prevFinish;
        int thisFinish;
        int curveId;
        RgbaColor color;
    } edgeCurveAliases_t;

    // Edges.
    typedef struct {
        alias_t alias;
        int edgeCurveId;
        bool flip;
    } orientedEdgeAliases_t;

    std::vector<pointAliases_t> pointAliases;
    std::vector<edgeCurveAliases_t> edgeCurveAliases;
    std::vector<curveAliases_t> curveAliases;
    std::vector<orientedEdgeAliases_t> orientedEdgeAliases;
    bool exportParts = true;
    RgbaColor currentColor;
};

class VectorFileWriter {
protected:
    Vector u, v, n, origin;
    double cameraTan, scale;

public:
    FILE *f;
    Platform::Path filename;
    Vector ptMin, ptMax;

    static double MmToPts(double mm);

    static VectorFileWriter *ForFile(const Platform::Path &filename);

    void SetModelviewProjection(const Vector &u, const Vector &v, const Vector &n,
                                const Vector &origin, double cameraTan, double scale);
    Vector Transform(Vector &pos) const;

    void OutputLinesAndMesh(SBezierLoopSetSet *sblss, SMesh *sm);

    void BezierAsPwl(SBezier *sb);
    void BezierAsNonrationalCubic(SBezier *sb, int depth=0);

    virtual void StartPath(RgbaColor strokeRgb, double lineWidth,
                            bool filled, RgbaColor fillRgb, hStyle hs) = 0;
    virtual void FinishPath(RgbaColor strokeRgb, double lineWidth,
                            bool filled, RgbaColor fillRgb, hStyle hs, bool closed) = 0;
    virtual void Bezier(SBezier *sb) = 0;
    virtual void Triangle(STriangle *tr) = 0;
    virtual bool OutputConstraints(IdList<Constraint,hConstraint> *) { return false; }
    virtual void Background(RgbaColor color) = 0;
    virtual void StartFile() = 0;
    virtual void FinishAndCloseFile() = 0;
    virtual bool HasCanvasSize() const = 0;
    virtual bool CanOutputMesh() const = 0;
};
class DxfFileWriter : public VectorFileWriter {
public:
    struct BezierPath {
        std::vector<SBezier *> beziers;
    };

    std::vector<BezierPath>         paths;
    IdList<Constraint,hConstraint> *constraint;

    static const char *lineTypeName(StipplePattern stippleType);

    bool OutputConstraints(IdList<Constraint,hConstraint> *constraint) override;

    void StartPath( RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs) override;
    void FinishPath(RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs, bool closed) override;
    void Triangle(STriangle *tr) override;
    void Bezier(SBezier *sb) override;
    void Background(RgbaColor color) override;
    void StartFile() override;
    void FinishAndCloseFile() override;
    bool HasCanvasSize() const override { return false; }
    bool CanOutputMesh() const override { return false; }
    bool NeedToOutput(Constraint *c);
};
class EpsFileWriter : public VectorFileWriter {
public:
    Vector prevPt;
    void MaybeMoveTo(Vector s, Vector f);

    void StartPath( RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs) override;
    void FinishPath(RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs, bool closed) override;
    void Triangle(STriangle *tr) override;
    void Bezier(SBezier *sb) override;
    void Background(RgbaColor color) override;
    void StartFile() override;
    void FinishAndCloseFile() override;
    bool HasCanvasSize() const override { return true; }
    bool CanOutputMesh() const override { return true; }
};
class PdfFileWriter : public VectorFileWriter {
public:
    uint32_t xref[10];
    uint32_t bodyStart;
    Vector prevPt;
    void MaybeMoveTo(Vector s, Vector f);

    void StartPath( RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs) override;
    void FinishPath(RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs, bool closed) override;
    void Triangle(STriangle *tr) override;
    void Bezier(SBezier *sb) override;
    void Background(RgbaColor color) override;
    void StartFile() override;
    void FinishAndCloseFile() override;
    bool HasCanvasSize() const override { return true; }
    bool CanOutputMesh() const override { return true; }
};
class SvgFileWriter : public VectorFileWriter {
public:
    Vector prevPt;
    void MaybeMoveTo(Vector s, Vector f);

    void StartPath( RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs) override;
    void FinishPath(RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs, bool closed) override;
    void Triangle(STriangle *tr) override;
    void Bezier(SBezier *sb) override;
    void Background(RgbaColor color) override;
    void StartFile() override;
    void FinishAndCloseFile() override;
    bool HasCanvasSize() const override { return true; }
    bool CanOutputMesh() const override { return true; }
};
class HpglFileWriter : public VectorFileWriter {
public:
    static double MmToHpglUnits(double mm);
    void StartPath( RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs) override;
    void FinishPath(RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs, bool closed) override;
    void Triangle(STriangle *tr) override;
    void Bezier(SBezier *sb) override;
    void Background(RgbaColor color) override;
    void StartFile() override;
    void FinishAndCloseFile() override;
    bool HasCanvasSize() const override { return false; }
    bool CanOutputMesh() const override { return false; }
};
class Step2dFileWriter : public VectorFileWriter {
    StepFileWriter sfw;
    void StartPath( RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs) override;
    void FinishPath(RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs, bool closed) override;
    void Triangle(STriangle *tr) override;
    void Bezier(SBezier *sb) override;
    void Background(RgbaColor color) override;
    void StartFile() override;
    void FinishAndCloseFile() override;
    bool HasCanvasSize() const override { return false; }
    bool CanOutputMesh() const override { return false; }
};
class GCodeFileWriter : public VectorFileWriter {
public:
    SEdgeList sel;
    void StartPath( RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs) override;
    void FinishPath(RgbaColor strokeRgb, double lineWidth,
                    bool filled, RgbaColor fillRgb, hStyle hs, bool closed) override;
    void Triangle(STriangle *tr) override;
    void Bezier(SBezier *sb) override;
    void Background(RgbaColor color) override;
    void StartFile() override;
    void FinishAndCloseFile() override;
    bool HasCanvasSize() const override { return false; }
    bool CanOutputMesh() const override { return false; }
};

#ifdef LIBRARY
#   define ENTITY EntityBase
#   define CONSTRAINT ConstraintBase
#else
#   define ENTITY Entity
#   define CONSTRAINT Constraint
#endif
class Sketch {
public:
    // These are user-editable, and define the sketch.
    IdList<Group,hGroup>            group;
    List<hGroup>                    groupOrder;
    IdList<CONSTRAINT,hConstraint>  constraint;
    IdList<Request,hRequest>        request;
    IdList<Style,hStyle>            style;

    // These are generated from the above.
    IdList<ENTITY,hEntity>          entity;
    ParamList                       param;
    // The groups whose entities were kept from before, the last time they
    // were generated (see Group::entitiesKept): a short list, so that whether
    // an entity's among them is seen without looking up its group.
    std::vector<hGroup>             keptGroups;
    bool IsKept(hGroup h) const {
        for(hGroup k : keptGroups) {
            if(k == h) return true;
        }
        return false;
    }
    // The handles of those groups' entities, each from lo up to but not
    // including hi, as they're listed, together, after any request's.
    std::vector<std::pair<uint32_t, uint32_t>> KeptEntityHandles() {
        std::vector<std::pair<uint32_t, uint32_t>> kept;
        for(hGroup hg : keptGroups) {
            const Group *g = group.FindByIdNoOops(hg);
            uint32_t first = hg.entity(0).v;
            kept.push_back({ first, first + 0x10000 * (uint32_t)(g ? g->EntityBlocks() : 1) });
        }
        return kept;
    }

    inline CONSTRAINT *GetConstraint(hConstraint h)
        { return constraint.FindById(h); }
    inline ENTITY  *GetEntity (hEntity  h) { return entity. FindById(h); }
    inline Param   *GetParam  (hParam   h) { return param.  FindById(h); }
    inline Request *GetRequest(hRequest h) { return request.FindById(h); }
    inline Group   *GetGroup  (hGroup   h) { return group.  FindById(h); }
    // A group added with a handle after every group's, and after the handles
    // that the entities of one with more than a group's worth of them take.
    void AddGroupAndAssignId(Group *g);
    // Styles are handled a bit differently.

    void Clear();

    // Of all the entities, or all but those skipped, and those whose handles
    // are in the ranges passed over, each from lo up to but not including hi,
    // which aren't looked at; and whether there were any.
    BBox CalculateEntityBBox(bool includingInvisible,
                             const std::function<bool(const Entity &)> &skip = nullptr,
                             bool *found = NULL,
                             std::vector<std::pair<uint32_t, uint32_t>> passOver = {});
    Group *GetRunningMeshGroupFor(hGroup h);

    // Each of a group's entities, in order, as going through all of them and
    // passing by the rest would: those of each of its requests, whose handles
    // are a range of their own, and then those the group makes itself, which
    // are too; rather than through all of them, as many as a large drawing
    // linked in has. Through all of them, if there are so many requests that
    // the handles of their entities don't keep to their own ranges, or in the
    // library, whose entities have whatever handles they're given.
    template<class F> void ForEachEntityOf(hGroup hg, F f) {
        auto of = [&](ENTITY &e) {
            if(e.group == hg) f(e);
        };
#ifdef LIBRARY
        if(true) {
#else
        if(request.MaximumId() >= 0x8000) {
#endif
            for(ENTITY &e : entity) of(e);
            return;
        }
        for(const Request &r : request) {
            if(r.group == hg) entity.ForEachIn(r.h.v << 16, (r.h.v + 1) << 16, of);
        }
        uint32_t first = hg.entity(0).v;
        const Group *g = group.FindByIdNoOops(hg);
        entity.ForEachIn(first, first + 0x10000 * (g ? g->EntityBlocks() : 1), of);
    }
};
#undef ENTITY
#undef CONSTRAINT

// The dimensions that have aliases, streamed to any tool on this computer that
// connects to the port: a line of JSON, as {"jt1": 45.5, "jt2": -30.2}, each
// time any of them changes, once whatever changed them has been done; and
// while dragging, again every so often, changed or not. Nothing that's sent
// back is read; a tool that reads too slowly misses lines, but never holds
// up the sketch.
class DimensionStream {
public:
    static const int    DEFAULT_PORT   = 5555;
    static const int    DRAG_REPEAT_MS = 50;
    // As much as is kept to send to a tool that's behind, before the oldest
    // lines are dropped.
    static const size_t MOST_PENDING   = 64 * 1024;

    bool        enabled   = false;
    int         port      = DEFAULT_PORT;
    // The port listened on, as given, or as found when 0 is; 0 if none.
    int         listening = 0;
    // Why it couldn't listen, if it couldn't.
    std::string error;

    void Init();
    void Start();
    void Stop();
    // Stopped, and its timers let go of, as the windows they'd go off in are.
    void Close();
    // After anything's solved: what changed is sent once that's done.
    void Changed();
    // Takes any tool that has connected, drops any that's gone; and sends
    // what's changed, or while dragging, what's there again.
    void Poll();
    int Readers() const { return (int)readers.size(); }
    // The line as it would be sent now.
    static std::string Line();
    // The value as the dimension shows it: in degrees, or in the units of
    // lengths.
    static double ShownValue(const Constraint &c);
    // A line added to what's waiting to be sent to a tool; dropping, if
    // there's too much waiting, all but the rest of the line being sent.
    static void Queue(std::string *pending, const std::string &line, size_t most);

private:
    struct Reader {
        intptr_t    socket;
        std::string pending;
    };
    intptr_t            listener = -1;
    std::vector<Reader> readers;
    std::string         sent;
    int64_t             sentAt  = 0;
    bool                changed = false;
    Platform::TimerRef  tick;
    Platform::TimerRef  soon;

    void Send(Reader *r);
};

// Frames written one after another as a video, of the size and at the rate
// it's opened with: an MP4 of H.264, on Windows; or not, and why, if it can't.
// Each frame as rendered, bottom up.
class VideoWriter {
public:
    static std::unique_ptr<VideoWriter> Open(const Platform::Path &path, size_t width,
                                             size_t height, int fps, std::string *why);
    virtual bool Add(const Pixmap &frame) = 0;
    virtual bool Finish() = 0;
    virtual ~VideoWriter() {}
};

// What's open, seen and changed by a tool on this computer, as the user would
// see and change it: through a port, on 127.0.0.1, by a tool that's given the
// token that's written, with the port, where only the same user can read it.
// A request is a line, and its answer a line of JSON; see
// developer_docs/bridge-protocol.md. Requests are answered one at a time,
// between the user's own clicks and keys; and what would have been shown in a
// message box while doing one is answered with it instead.
class Bridge {
public:
    static const int DEFAULT_PORT = 5556;
    static const int POLL_MS      = 20;
    // With no tool connected for so long, nothing being let go of, and no
    // batch left, polled only so often: so as not to wake SolveSpace fifty
    // times a second while nothing will connect.
    static const int IDLE_POLL_MS  = 100;
    static const int IDLE_AFTER_MS = 5000;
    // As much as a tool may send in a line.
    static const size_t MOST_LINE = 1024 * 1024;
    // As much as is read from a tool each time it's polled.
    static const size_t MOST_READ = MOST_LINE + 4096;
    // As many tools as may be connected at once; and how long one has to say
    // hello, before it's let go.
    static const int    MOST_TOOLS = 16;
    static const int    HELLO_MS   = 5000;
    // How long a tool that's said all it will is kept, for what it asked to
    // be answered; and one refused, for what it's told to reach it.
    static const int    ENDED_MS   = 30000;
    static const int    LINGER_MS  = 2000;

    bool        enabled   = false;
    int         port      = DEFAULT_PORT;
    // Without a window, for solvespace-cli serve.
    bool        headless  = false;
    // The port listened on, as given, or as found when 0 is; 0 if none.
    int         listening = 0;
    // The port given, if it was in use and another was found instead, as it
    // is with a window; or 0.
    int         fellBackFrom = 0;
    // Why it couldn't listen, if it couldn't.
    std::string error;
    // Between a tool's batch-begin and batch-end: what's done is undone in
    // the one step remembered as it began. What's remembered in between is
    // remembered as usual, since what's done may itself undo a step, as Esc
    // does to the line a tool has begun; and forgotten as the batch ends.
    bool        batching  = false;
    int         batchUndo = 0;
    // Which tool began it, as Asking() says; only that one changes anything
    // till it's ended, as it is when that tool goes.
    unsigned    batchBy   = 0;
    // How many of the oldest steps the undo history, full, has let go of since
    // the batch began: if as many as were before it, the step remembered as
    // it began is gone too.
    int         batchLost = 0;
    // The steps counted as it began, after the one it remembered: the same
    // as it ends, if nothing's been done in it.
    uint64_t    batchSteps = 0;
    // The batch of a tool that's gone, or of the bridge stopped, while the
    // user was dragging or drawing: ended once they aren't, so that what
    // they're in the middle of isn't folded into it, half done.
    bool        batchLeft  = false;
    // Asked by a tool to stop, headless.
    bool        quit      = false;
    // When a tool last connected or sent anything.
    int64_t     lastHeard = 0;
    // When a tool was last connected, or one being let go of, or it started.
    int64_t     busyAt    = 0;

    // What a wait watches, and till when: answered by Poll once any of it
    // changes, or then; and what its tool asks after it, after it.
    enum { WATCH_SELECTION = 1, WATCH_SKETCH = 2, WATCH_VIEW = 4, WATCH_SCREEN = 8,
           WATCHES = 4 };
    struct Watch {
        unsigned    watched;
        int64_t     until;
        uint64_t    seen[WATCHES];
    };
    // Asked for by the request being answered, for Poll to keep.
    bool        parking   = false;
    Watch       parked    = {};

    void Init();
    void Start();
    void Stop();
    // Stopped, and its timer let go of, as the windows it'd go off in are;
    // a batch left, to be ended once the user's done, isn't.
    void Close();
    // Takes any tool that has connected, drops any that's gone, and answers
    // what's been asked.
    void Poll();
    // Headless: until a tool sends something or connects, or that long.
    void Wait(int milliseconds);
    // The tools that have said hello.
    int Tools() const;
    // How long till it's polled again, by its timer.
    int NextPollMs() const;
    // Which tool's request is being answered: a number for each connection,
    // and 0 for one asked by other than a tool, as by a test.
    unsigned Asking() const { return asking; }
    // Whether a request is being answered, a tool's or a test's.
    bool Answering() const { return answering; }
    // While a request is answered: a message, kept for the answer, rather
    // than shown; false when none is being answered.
    bool Capture(const std::string &text, bool isError, const std::string &code = "");
    // What's been remembered since the batch began forgotten, so that it's
    // undone in one step; how many steps that was, and whether the history
    // had let go of where the batch began, so that only the last of them are.
    int EndBatch(bool *overflowed = NULL);
    // The answer to a request, for a tool that's said hello.
    std::string Answer(const std::string &line);

private:
    struct Tool {
        intptr_t    socket;
        unsigned    serial;
        // When it connected.
        int64_t     since;
        std::string got;
        std::string pending;
        bool        greeted;
        // What its answer-next asked for, for its next request.
        std::vector<std::string> answersNext;
        // A wait it's asked for, and its id: until it's answered, what the
        // tool asks after it is kept, in got.
        bool        waiting;
        std::string waitId;
        Watch       wait;
        // What answer-next asked for before the wait, which it didn't take.
        std::vector<std::string> notTaken;
        // When it was found to have said all it will; or 0.
        int64_t     ended;
    };
    struct Captured {
        bool        isError;
        std::string text;
        std::string code;
    };
    intptr_t              listener  = -1;
    std::vector<Tool>     tools;
    std::string           token;
    Platform::Path        infoFile;
    // The file open as it was written, so that it's written again when
    // another is.
    std::string           infoFor;
    Platform::TimerRef    tick;
    bool                  answering = false;
    // Answering a tool's request, which may wait; not one from a test. And
    // the id of the one that's waiting, if it's to.
    bool                  fromTool  = false;
    std::string           parkedId;
    std::vector<std::string> parkedNotTaken;
    // Those refused, being let go of, and since when.
    std::vector<std::pair<intptr_t, int64_t>> closing;
    unsigned              asking    = 0;
    unsigned              serials   = 0;
    // Changed by each Start and Stop, so that Poll knows, once a request's
    // answered, whether the tools it was going through are still there.
    unsigned              generation = 0;
    std::vector<Captured> captured;
    // The undo history as last seen, for what it's let go of in a batch.
    int                   undoCnt   = 0;
    int                   undoWrite = 0;

    void WriteInfo();
    void NoteUndo();
    // The batch ended, as its tool's gone; or, while the user's dragging or
    // drawing, left to be ended once they aren't.
    void LeaveBatch();
    void LetGo(intptr_t s, int64_t now);
    // An answer, with what was captured while it was worked out.
    std::string Reply(const std::string &id, bool ok, const std::string &result,
                      std::string why);
    // A wait that's done: what changed, and the state; and what answer-next
    // asked for before it, not taken.
    std::string Waited(const std::string &id, unsigned changed,
                       const std::vector<std::string> &notTaken);
};

class SolveSpaceUI {
public:
    TextWindow                 *pTW;
    TextWindow                 &TW;
    MotionWindow               *pMW;
    MotionWindow               &MW;
    GraphicsWindow              GW;

    // The state for undo/redo
    typedef struct UndoState {
        IdList<Group,hGroup>            group;
        List<hGroup>                    groupOrder;
        IdList<Request,hRequest>        request;
        IdList<Constraint,hConstraint>  constraint;
        ParamList                       param;
        IdList<Style,hStyle>            style;
        hGroup                          activeGroup;
        // The groups' motion sets, kept apart from them, by their groups, in
        // order; each shared with any other state whose group has the same,
        // rather than copied.
        std::vector<std::pair<hGroup, std::shared_ptr<std::vector<Group::MotionSet>>>>
                                        motionSets;
        // The background as it was here, of a step that changed it; which is
        // a setting, not the sketch's, so put back only as such a step is
        // undone, or redone.
        bool                            backgroundSet;
        RgbaColor                       background;

        void Clear() {
            group.Clear();
            request.Clear();
            constraint.Clear();
            param.Clear();
            style.Clear();
            motionSets.clear();
        }
    } UndoState;
    enum { MAX_UNDO = 100 };
    typedef struct {
        UndoState   d[MAX_UNDO];
        int         cnt;
        int         write;
    } UndoStack;
    UndoStack   undo;
    UndoStack   redo;
    // Each step remembered, undone or redone, counted, since the sketch was
    // opened or made; as the history, once it's full, doesn't count them.
    uint64_t    undoSteps;
    // What could be redone as a tool's batch began, set aside, to be put
    // back if it ends with nothing done.
    UndoStack   redoAside;
    // What could be redone as the last step was remembered, set aside rather
    // than let go of, and whether the sketch was unsaved, and how many steps
    // were counted, then: all put back as they were, if that step's let go
    // of with nothing changed, as if it had never been remembered.
    UndoStack   redoRemembered;
    struct {
        bool        valid;
        int         cnt, write;
        uint64_t    steps;
        bool        unsaved;
    } lastRemembered;

    std::map<Platform::Path, std::shared_ptr<Pixmap>, Platform::PathLess> images;
    bool ReloadLinkedImage(const Platform::Path &saveFile, Platform::Path *filename,
                           bool canCancel);

    void UndoEnableMenus();
    void UndoRemember();
    void UndoForget();
    void UndoUnremember();
    void UndoRememberBackground();
    void PutBackground(RgbaColor rgb);
    void UndoUndo();
    void UndoCancel();
    void UndoRedo();
    void PushFromCurrentOnto(UndoStack *uk);
    void PopOntoCurrentFrom(UndoStack *uk);
    void UndoClearState(UndoState *ut);
    void UndoClearStack(UndoStack *uk);

    // Little bits of extra configuration state
    enum { MODEL_COLORS = 8 };
    RgbaColor modelColor[MODEL_COLORS];
    Vector   lightDir[2];
    double   lightIntensity[2];
    double   ambientIntensity;
    double   chordTol;
    double   chordTolCalculated;
    int      maxSegments;
    double   exportChordTol;
    int      exportMaxSegments;
    int      timeoutRedundantConstr; //milliseconds
    int      animationSpeed; //milliseconds
    double   cameraTangent;
    double   gridSpacing;
    // How far a dimension's spinners step it: angles, in degrees, and lengths.
    double   nudgeAngle;
    double   nudgeLength;
    // How far clear of an obstacle, or in from a work area's edge, the moves
    // keep, as one's made, in millimetres; kept then with it.
    double   obstacleClearance;
    double   exportScale;
    double   exportOffset;
    bool     arcDimDefaultDiameter;
    bool     showFullFilePath;
    bool     fixExportColors;
    bool     exportBackgroundColor;
    bool     drawBackFaces;
    bool     showContourAreas;
    bool     checkClosedContour;
    bool     cameraNav;
    bool     turntableNav;
    bool     immediatelyEditDimension;
    bool     automaticLineConstraints;
    bool     showToolbar;
    Platform::Path screenshotFile;
    RgbaColor backgroundColor;
    bool     exportShadedTriangles;
    bool     exportPwlCurves;
    bool     exportCanvasSizeAuto;
    bool     exportMode;
    struct {
        double  left;
        double  right;
        double  bottom;
        double  top;
    }        exportMargin;
    struct {
        double  width;
        double  height;
        double  dx;
        double  dy;
    }        exportCanvas;
    struct {
        double  depth;
        double  safeHeight;
        int     passes;
        double  feed;
        double  plungeFeed;
    }        gCode;

    Unit     viewUnits;
    int      afterDecimalMm;
    int      afterDecimalInch;
    int      afterDecimalDegree;
    bool     useSIPrefixes;
    int      autosaveInterval; // in minutes
    DimensionStream stream;
    Bridge          bridge;
    bool     explode;
    double   explodeDistance;

    std::string MmToString(double v, bool editable=false);
    std::string MmToStringSI(double v, int dim = 0);
    std::string DegreeToString(double v);
    double ExprToMm(Expr *e);
    double StringToMm(const std::string &s);
    const char *UnitName();
    double MmPerUnit();
    int UnitDigitsAfterDecimal();
    void SetUnitDigitsAfterDecimal(int v);
    double ChordTolMm();
    double ExportChordTolMm();
    int GetMaxSegments();
    bool usePerspectiveProj;
    double CameraTangent();

    // Some stuff relating to the tangent arcs created non-parametrically
    // as special requests.
    double tangentArcRadius;
    bool tangentArcManual;
    bool tangentArcModify;

    // The platform-dependent code calls this before entering the msg loop
    void Init();
    void Exit();
    // For reloading the program in place: the settings kept as Exit() keeps
    // them; all that's held let go, so that the DLL can be unloaded; and
    // whether it can be now, with nothing under way that it would cut short.
    void FreezeSettings();
    void Teardown();
    bool ReadyToReload();

    // A line of status by this name, shown along the graphics window's lower
    // edge till it's set again; and no longer, set to nothing. See status.cpp.
    void SetStatus(const std::string &key, const std::string &text);
    // What's set, in the order the keys were first set; and `stamp`, which
    // of the lines was set to something new last. The strip shows at most
    // STATUS_SHOWN of them, the latest changed.
    struct StatusLine {
        std::string key;
        std::string text;
        uint64_t    stamp;
    };
    enum { STATUS_SHOWN = 2 };
    std::vector<StatusLine> status;
    uint64_t                statusStamp = 0;
    std::vector<std::string> StatusShown() const;

    // File load/save routines, including the additional files that get
    // loaded when we have link groups.
    FILE        *fh;
    void AfterNewFile();
    void AddToRecentList(const Platform::Path &filename);
    Platform::Path saveFile;
    bool        fileLoadError;
    // And how many lines of the file it didn't know, as a newer version may
    // write, which it skipped.
    int         fileLoadUnknown;
    bool        unsaved;
    typedef struct {
        char        type;
        const char *desc;
        char        fmt;
        void       *ptr;
    } SaveTable;
    static const SaveTable SAVED[];
    // Onto the end of what's saved, as it's written in a file saved there; or
    // with paths as they are, if it's saved nowhere.
    void SaveUsingTable(std::string *out, const Platform::Path &filename, int type);
    // False if it doesn't know the key.
    bool LoadUsingTable(const Platform::Path &filename, char *key, char *val);
    // Of a key in the table, its format, as 'f' for a number; or 0 if it
    // isn't one. And of a number, whether one that's not in a file is
    // loaded as 0, as most are.
    static char SavedFormat(const char *key, bool *absentIsZero);
    struct {
        Group        g;
        Request      r;
        Entity       e;
        Param        p;
        Constraint   c;
        Style        s;
    } sv;
    static void MenuFile(Command id);
    void Autosave();
    // While an autosave's made, which happens by itself: what goes wrong is
    // said once a session for each thing it is, and not while something's
    // dragged, but only logged otherwise.
    bool                  autosaving;
    std::set<std::string> autosaveSaid;
    void RemoveAutosave();
    static constexpr size_t MAX_RECENT = 8;
    static constexpr const char *SKETCH_EXT = "slvs";
    static constexpr const char *BACKUP_EXT = "slvs~";
    std::vector<Platform::Path> recentFiles;
    static Platform::Path InFull(const Platform::Path &given);
    bool Load(const Platform::Path &filename);
    bool GetFilenameAndSave(bool saveAs);
    bool OkayToStartNewFile();
    hGroup CreateDefaultDrawingGroup();
    void UpdateWindowTitles();
    void ClearExisting();
    void NewFile();
    bool SaveToFile(const Platform::Path &filename, bool autosave = false);
    // What that writes, made in memory; or, saved nowhere, its paths as they
    // are, rather than relative to where it's saved.
    bool SaveToText(const Platform::Path &filename, bool autosave, std::string *text);
    bool LoadAutosaveFor(const Platform::Path &filename);
    std::function<void(const Platform::Path &filename, bool is_saveAs, bool is_autosave)> OnSaveFinished;
    bool LoadFromFile(const Platform::Path &filename, bool canCancel = false);
    // The whole session into a folder, and out of it into a fresh instance; for
    // reloading the program in place. See session.cpp.
    bool SaveSession(const Platform::Path &dir);
    bool RestoreSession(const Platform::Path &dir);
    void UpgradeLegacyData();
    bool LoadEntitiesFromFile(const Platform::Path &filename, EntityList *le,
                              SMesh *m, SShell *sh, std::vector<Style> *styles = NULL);
    bool LoadEntitiesFromSlvs(const Platform::Path &filename, EntityList *le,
                              SMesh *m, SShell *sh, std::vector<Style> *styles = NULL);
    bool ReloadAllLinked(const Platform::Path &filename, bool canCancel = false);
    // What was loaded of linked files, kept to load them again from, let go.
    void ForgetLinkedLoads();
    // And the various export options
    void ExportAsPngTo(const Platform::Path &filename);
    void ExportMeshTo(const Platform::Path &filename);
    void ExportMeshAsStlTo(FILE *f, SMesh *sm);
    void ExportMeshAsObjTo(FILE *fObj, FILE *fMtl, SMesh *sm);
    void ExportMeshAsThreeJsTo(FILE *f, const Platform::Path &filename,
                               SMesh *sm, SOutlineList *sol);
    void ExportMeshAsVrmlTo(FILE *f, const Platform::Path &filename, SMesh *sm);
    // And with the paths previewed, if asked, as they're drawn.
    void ExportViewOrWireframeTo(const Platform::Path &filename, bool exportWireframe,
                                 bool withPreview = false);
    void ExportSectionTo(const Platform::Path &filename);
    void ExportWireframeCurves(SEdgeList *sel, SBezierList *sbl,
                               VectorFileWriter *out);
    static void CleanUpEdgesForExport(SEdgeList *sel);
    void ExportLinesAndMesh(SEdgeList *sel, SBezierList *sbl, SMesh *sm,
                            Vector u, Vector v,
                            Vector n, Vector origin,
                            double cameraTan,
                            VectorFileWriter *out);

    static void MenuAnalyze(Command id);

    // Additional display stuff
    struct {
        SContour    path;
        hEntity     point;
    } traced;

    // Taught poses, and moving between them; see pose.cpp.
    void TeachPose(hGroup hg, int index);
    void InsertPose(hGroup hg, int after);
    void DeletePose(hGroup hg, int index);
    void SetPoseMode(hGroup hg, bool on);
    void EditPose(hGroup hg, int index, bool rememberForUndo = true);
    void StopPoseEdit(hGroup hg);
    bool RecordPose(hGroup hg, int index, int driversOf = 0);
    bool LearnNewPoseDimensions();
    // Teaching poses by dragging, a group not yet dimensioned to move; see
    // drivers.cpp. Where everything was along the drag that shapes the pose
    // being edited, from the pose before; and what's moved since then. And
    // the one before, to the pose just taught, kept as the next is begun.
    struct PoseTrail {
        hGroup                      group;
        int                         pose;
        std::vector<Group::Config>  frames;
        std::set<uint32_t>          moved;
    };
    PoseTrail poseTrail, poseTrailBefore;
    void RecordPoseTrail(hGroup hg);
    int AddPoseDrivers(hGroup hg, bool rememberForUndo, std::string *said);
    void FinishPoseShaping(hGroup hg, bool rememberForUndo);
    bool MovePoseTo(hGroup hg, double s);
    // Where the group was solved at the last two steps that moving S made,
    // and at what S, so that the next starts as far on again from there, as
    // the walk's steps do: and not from just where it is, which at a point
    // where a linkage could go either way, as a parallelogram through
    // straight, leaves it free to go the other.
    struct {
        hGroup                              group;
        std::vector<double>                 s;
        std::vector<std::vector<double>>    at;
    } poseMoveSolved;
    // And the points of its rigid bodies then put back in their shapes, by
    // their frames, which that bends a body that turns out of.
    static void PutRigidPointsInShape(hGroup hg);
    void StepPose(hGroup hg, int direction);
    void TogglePosePlay(hGroup hg);
    void StopPosePlay();
    void SetPoseState(hConstraint hc, int state);
    // Whether a dimension's value at a pose is part of what the pose is; and
    // how many are, of a pose.
    void SetPoseDefines(hConstraint hc, int index, bool defines);
    void SetPoseSoft(hConstraint hc, int index, bool soft);
    // Whether a prod may change anything at a pose, or it's locked.
    void SetPoseLocked(hGroup hg, int index, bool locked);
    void SetReshapesPoses(hConstraint hc, bool reshapes);
    int PoseDefiners(hGroup hg, int index);
    // Lock dimensions against a drag that shapes a pose, or not; false if
    // none of them could be.
    bool LockAgainstShaping(const std::vector<hConstraint> &hcs, bool locked);
    // Whether the moves arrive at each pose as it's defined, and as the next
    // leaves it; if not, where and how not, a line for each.
    bool PoseMovesArriveAsDefined(hGroup hg, std::string *why);
    void TogglePosePreview(hGroup hg);
    // With a time given, only for so long, with the rest put off.
    void UpdatePoseWalk(int64_t budget = 0);
    void UpdatePoseWalkAfterDrawing();
    int64_t PoseWalkSlice();
    // Whether something's being dragged, which the solver pulls toward the
    // mouse.
    static bool Dragging();
    // Walking the moves next time from the start, all of them.
    void ForgetPoseWalkCache();
    // And of what was found walking the moves, of another sketch, as one's
    // opened or made.
    void ForgetPoseWalk();
    // And if own, the group's own moves, as they are, whose results are kept:
    // not as another motion set's, or with things otherwise, as for the
    // motion tools.
    void WalkPoseMoves(int64_t budget = 0, bool own = false);
    void ClearPosePreview();
    int PoseDimensionsThatDiffer(hGroup hg);
    int PoseDrivers(hGroup hg, int to);
    struct {
        bool                playing;
        hGroup              group;
        int                 direction;
        bool                loop;
        Platform::TimerRef  timer;
        // Where it is, in seconds from the first pose; how much faster than
        // real time it plays, or 0 for real time; and when it was last moved.
        double              time;
        double              speed;
        int64_t             lastMillis;
    } posePlay;

    // Timing the moves between poses, and what the dimensions do in time;
    // see trajectory.cpp. For each move: its time, in seconds; the time it
    // speeds up for, and slows down for; what set that, if not typed; and of
    // the dimensions that drive any move, the fastest each changes in it, and
    // speeds up or slows down.
    // Or slowed, from that, for the speed or acceleration limit of what goes
    // past it in the blend at either end of it, at blendAt.
    enum {
        MOVE_TIME_TYPED = 0, MOVE_TIME_DEFAULT = 1, MOVE_TIME_SPEED = 2, MOVE_TIME_ACCEL = 3,
        MOVE_TIME_BLEND_SPEED = 4, MOVE_TIME_BLEND_ACCEL = 5
    };
    struct PoseMoveTiming {
        double              time;
        double              accel;
        double              jerk;
        int                 law;
        int                 why;
        hConstraint         limitedBy;
        hEntity             limitedByPoint;
        int                 blendAt;
        std::vector<double> peakSpeed;
        std::vector<double> peakAccel;
        std::vector<double> pointPeakSpeed;
        std::vector<double> pointPeakAccel;
        // And in the blends at either end of it, which it's part of: the most
        // that each goes, and speeds up, in either; zero where it isn't
        // blended, or the blend isn't solved.
        std::vector<double> blendPeakSpeed;
        std::vector<double> blendPeakAccel;
        std::vector<double> blendPointPeakSpeed;
        std::vector<double> blendPointPeakAccel;
    };
    // Where two moves are blended at a pose, as solved for: the joints along
    // each of the two moves through where they overlap, at even steps of S,
    // from one place along the move to another, to blend; and through the
    // blend itself, at even steps in time from t0, every h, each of the
    // dimensions that drive any move, and each of the points followed; and the
    // most that each goes, and speeds up, in the blend.
    // Not solved, if it couldn't be, as tried; or if it wasn't tried yet, as
    // when put off while dragging.
    struct PoseBlendWindow {
        bool                                solved;
        bool                                tried;
        double                              t0, h;
        double                              beforeFrom, beforeTo, afterFrom, afterTo;
        std::vector<std::vector<double>>    before, after;
        std::vector<std::vector<double>>    value;
        std::vector<std::vector<Vector>>    where;
        std::vector<double>                 peakSpeed, peakAccel;
        std::vector<double>                 pointPeakSpeed, pointPeakAccel;
        // Which of the joints are blended, driving, and which only measure
        // here, as they would follow the rest: as of a four-bar driven by its
        // crank into the pose and its rocker out, the one or the other, but
        // not both, which the loop can't take at once. All, if empty.
        std::vector<char>                   blended;
    };
    // Found with the walk: the moves' timing, and of the dimensions that drive
    // any move, the fastest each changes, and speeds up or slows down, in any;
    // and their values at each of the walk's steps, from the first pose to
    // the last, from which they're plotted. And likewise for the points that
    // two or more of those dimensions place, as x and y place the tip of an
    // arm, how fast each goes and speeds up, itself; with which place it, and
    // where it is at each step.
    struct {
        hGroup                              group;
        std::vector<PoseMoveTiming>         moves;
        std::vector<hConstraint>            dims;
        std::vector<double>                 peakSpeed;
        std::vector<double>                 peakAccel;
        int                                 steps;
        std::vector<std::vector<double>>    values;
        std::vector<hEntity>                points;
        std::vector<std::vector<hConstraint>> pointDims;
        std::vector<double>                 pointPeakSpeed;
        std::vector<double>                 pointPeakAccel;
        std::vector<std::vector<Vector>>    pointValues;
        // And the joints, which moves are blended in; when each move starts;
        // and at each pose, how long the moves either side overlap, blended,
        // and the most that each of the points misses the pose by there.
        std::vector<hConstraint>            joints;
        std::vector<double>                 start;
        std::vector<double>                 blend;
        std::vector<std::vector<double>>    blendMiss;
        std::vector<PoseBlendWindow>        blendWindows;
    } poseTiming;
    // Where the moves are at a time: in one, or where two overlap, blended,
    // the one before, and the one after, how far into each, and how far the
    // blend has gone from the one to the other, and how fast that changes,
    // and how fast that does; and S, as of the one that counts more there.
    struct PoseWhen {
        int     move;
        double  local;
        int     next;
        double  nextLocal;
        double  blend, blendRate, blendAccel;
        double  s;
    };
    void TimePoseBlends(Group *g);
    void ForgetStalePoseTiming();
    double PoseSAlong(int move, double local);
    // What the walk has each blend solved from: all that it found the steps
    // either side of the pose from, as numbers, to tell if that's changed; and
    // where everything was solved to at the pose, to start from, or NULL for
    // where everything is now.
    struct PoseBlendFrom {
        std::vector<double>                 key;
        // And the values of the poses either side, as they're recorded,
        // which a pose being edited records again, as near as it's solved.
        std::vector<double>                 values;
        const std::vector<double>           *start;
    };
    // And what was found of a blend, kept with all that it was found from,
    // to be used again while that's the same: the blend, the paths of those
    // previewed through it, if it got that far, and how far each point
    // misses the pose, if it was solved.
    struct PoseBlendSolved {
        std::vector<double>                 key;
        std::vector<double>                 found;
        PoseBlendWindow                     window;
        bool                                pathsAdded;
        std::vector<std::vector<Vector>>    paths;
        std::vector<double>                 miss;
        // And the overlap rules that it breaks, anywhere through it, an
        // obstacle's too, and what has limits that it goes past.
        std::vector<hConstraint>            broken;
    };
    std::vector<PoseBlendSolved> poseBlendsSolved;
    // Or, put off, as while dragging, any that would have to be solved again,
    // which isn't there till it is; returns whether any was.
    bool SolvePoseBlends(hGroup hg, const std::vector<hEntity> &previewed,
                         const std::vector<PoseBlendFrom> &from = {}, bool putOff = false);
    // And so, with the moves timed auto either side of a blend that goes past
    // a speed or acceleration limit slowed till it doesn't, as they're slowed
    // for their own; as SolvePoseBlends. What they were slowed by is kept, with
    // all that it was found from, to slow them by again at once while that's
    // the same, so that the blends found for that are found again.
    bool SolvePoseBlendsInLimits(hGroup hg, const std::vector<hEntity> &previewed,
                                 const std::vector<PoseBlendFrom> &from, bool putOff);
    // Each move, by how much its time is scaled, for what, as its why, by
    // which, at which blend.
    struct PoseMoveSlowed {
        double      scale;
        int         why;
        hConstraint by;
        hEntity     byPoint;
        int         blendAt;
    };
    bool SlowPoseMovesForBlends(Group *g, std::vector<PoseMoveSlowed> *slowed);
    void SlowPoseMove(int k, const PoseMoveSlowed &by);
    struct {
        std::vector<double>                 key;
        std::vector<double>                 found;
        std::vector<PoseMoveSlowed>         slowed;
    } poseBlendsSlowed;
    // Of a move, the most that the dimension at i of those timed goes, and
    // speeds up, in it or in the blend at either end of it, which it goes on
    // through; or of the point at i, if a point. As the motion window shows
    // it, and whether that's over a limit, red there.
    static void PoseMovePeaks(const PoseMoveTiming &m, size_t i, bool point, double *speed,
                              double *accel);
    static bool PosePeakOver(double v, double limit);
    // What goes over its speed or acceleration limit in a move, so: a
    // dimension, or a point, which, and how fast, against what limit.
    struct PoseRateOver {
        hConstraint dim;
        hEntity     point;
        bool        accel;
        double      peak, limit;
    };
    std::vector<PoseRateOver> PoseMoveRatesOver(hGroup hg, const PoseMoveTiming &m,
                                                const std::vector<hConstraint> &dims,
                                                const std::vector<hEntity> &points);
    // And of each pose that two moves are blended at, whether that's solved,
    // as its peaks are counted only if it is: 0 if it's solved, or not
    // blended; 1 if it couldn't be; 2 if it isn't yet.
    int PoseBlendUnsolved(int at);
    PoseWhen PoseWhenAt(hGroup hg, double t);
    bool PoseBlendedJoints(hGroup hg, const PoseWhen &w,
                           std::vector<std::pair<hConstraint, double>> *joints);
    bool MovePoseToTime(hGroup hg, double t);
    void HoldPoseBlended(hGroup hg, const PoseWhen &w, double t,
                         const std::vector<std::pair<hConstraint, double>> &joints);
    void StopPoseBlend(hGroup hg);
    double PoseTimeNow(hGroup hg);
    // What the dimensions that drive any move do through all of the moves,
    // sampled in time: their values, and how fast those change, and speed up.
    struct PoseTrajectory {
        std::vector<hConstraint>            dims;
        std::vector<double>                 time;
        std::vector<double>                 s;
        std::vector<int>                    move;
        std::vector<std::vector<double>>    value;
        std::vector<std::vector<double>>    speed;
        std::vector<std::vector<double>>    accel;
        // And for the points, how far each has gone along its path, and how
        // fast it goes, and speeds up, itself.
        std::vector<hEntity>                points;
        std::vector<std::vector<double>>    pointTravel;
        std::vector<std::vector<double>>    pointSpeed;
        std::vector<std::vector<double>>    pointAccel;
        // And where each of the points tracked, if any, is.
        std::vector<hEntity>                tracked;
        std::vector<std::vector<Vector>>    trackedWhere;
        bool                                solved;
    };
    std::vector<hConstraint> PoseCapturedDimensions(hGroup hg);
    std::vector<hEntity> PoseCapturedPoints(hGroup hg, const std::vector<hConstraint> &dims,
                                            std::vector<std::vector<hConstraint>> *placedBy);
    std::string PosePointName(hEntity he, const std::vector<hConstraint> &placedBy);
    void UpdatePoseTiming(hGroup hg, int steps, const std::vector<std::vector<double>> &values,
                          const std::vector<std::vector<Vector>> &pointValues);
    bool PosePeakCanBeSet(hGroup hg, int to, hConstraint hc);
    double PoseRampForPeak(hGroup hg, int to, hConstraint hc, bool accel, double want,
                           double *lo, double *hi);
    bool PosePointPeakCanBeSet(hGroup hg, int to, hEntity point);
    double PoseRampForPointPeak(hGroup hg, int to, hEntity point, bool accel, double want,
                                double *lo, double *hi);
    bool PoseTimingReady(hGroup hg);
    double PoseTimelineLength(hGroup hg);
    double PoseSAtTime(hGroup hg, double t, double *sDot = NULL, double *sDotDot = NULL);
    double PoseTimeAtS(hGroup hg, double s, bool walk = true);
    PoseTrajectory SamplePoseTrajectory(hGroup hg, double rate);
    PoseTrajectory SamplePoseTrajectoryEvery(hGroup hg, double dt,
                                             const std::vector<hEntity> &tracked);
    PoseTrajectory SolvePoseTrajectoryAt(hGroup hg, const std::vector<double> &times,
                                         const std::vector<hEntity> &tracked);
    PoseTrajectory PoseCurves(hGroup hg, const std::vector<double> &times);
    bool ExportPoseTrajectory(hGroup hg, const Platform::Path &csv, const Platform::Path &svg,
                              std::string *whyNot = NULL);
    // For analysis, of each motion set of the group, all at once, into the
    // folder of the page given, which shows it all: an image of the sketch at
    // each pose, as it's viewed, with the values of the dimensions that have
    // aliases, which are tabled too; the paths previewed, as an image and a
    // drawing; the trajectory and its plots; and what's wrong along the moves.
    bool ExportAnalysis(hGroup hg, const Platform::Path &page);
    // How far a long job like that has got, as a fraction, and what it's
    // doing: shown along the foot of the sketch, drawn again at once.
    struct {
        bool        shown;
        std::string what;
        double      done;
    } progress;
    void ShowProgress(const std::string &what, double done);
    void HideProgress();
    // What's wrong along the group's own moves, as last walked, line by line.
    std::vector<std::string> PoseWalkWarnings(hGroup hg);
    // The sketch as it's viewed, drawn into an image of its own.
    std::shared_ptr<Pixmap> RenderView();
    std::string ExportMovesVideo(hGroup hg, const Platform::Path &path,
                                 const std::string &setName, const std::string &driven,
                                 const std::function<void(double)> &progressed);
    // A dimension that defines a pose, which the moves arrive at otherwise:
    // what it arrives at, and what it's taught there.
    struct PoseOffDefinition {
        hConstraint h;
        double      arrived, defined;
    };
    // Of an obstacle's rule, of a part of everything that moves, where it's
    // nearest the obstacle, or of a work area, furthest out to its edge: the
    // place on the part, and on the obstacle, and the line or curve of each
    // that's at, if that's known; none of it of a part that's only bound.
    struct ObstacleNear {
        Vector  at, to;
        hEntity on, of;
    };
    // And at a step of the moves: how much it keeps to, as OverlapMargin has
    // it; whether that's only at least so much; and where. NaN where the step
    // can't be solved, or isn't walked yet.
    struct ObstacleNearAt {
        double          margin;
        bool            bound;
        ObstacleNear    near;
    };
    // What walking the active group along its moves found: for each move,
    // its degrees of freedom, and whether it could be solved all the way; and
    // for each pose, whether the group arrives there differently from how it
    // leaves. Walked again when anything but S has changed, unless held; and
    // while dragging, when the poses have, no sooner than the time given.
    struct {
        hGroup              group;
        std::vector<int>    segmentDof;
        std::vector<int>    segmentSolved;
        std::vector<int>    mismatch;
        // For each move, the dimensions that go past their limits in it.
        std::vector<std::vector<hConstraint>> pastLimits;
        // And for each move, of the obstacles' rules it breaks, which parts of
        // everything that moves break them, each once.
        std::vector<std::vector<std::pair<hConstraint, int>>> brokenParts;
        // How many steps the last walk solved at, rather than found again as
        // the walk before had them.
        int                 samplesSolved;
        // How many solves it did in full, writing the equations; the rest,
        // along a move from one of those, were only by Newton's method, unless
        // that's turned off, to compare.
        int                 solvedFully;
        // And how many of the blends between moves it solved through again,
        // rather than found as before.
        int                 blendsSolved;
        bool                quickly = true;
        // And whether the solves find the Jacobian from the equations as
        // they're evaluated, unless that's turned off, to compare; and each
        // rigid body as its frame, its points placed by it, the same.
        bool                byAD = true;
        bool                byRigid = true;
        bool                dirty;
        bool                hold;
        bool                posesChanged;
        bool                walking;
        int64_t             nextWalk;
        Platform::TimerRef  timer;
        // How long the last walk took; and, when that was long, whether the
        // next is put off till the sketch has been drawn as it now is.
        int64_t             took;
        bool                deferred;
        // Whether one has been put off part way, to go on with after the
        // sketch is drawn again.
        bool                inProgress;
        // Or at most so many steps at once, if not 0; and so long, even with
        // no window, if not 0: as for a test.
        int                 sliceSteps;
        int64_t             sliceMs;
        Platform::TimerRef  slice;
        // While dragging, of the steps to be solved again, only every so many
        // of each move, and those at its poses, the rest found once the drag
        // is done; or every one, if 1, as the walk now keeps up with a drag.
        int                 dragStride = 1;
        std::vector<hEntity>                points;
        std::vector<std::vector<Vector>>    pointsAt;
        // How near the solve was to losing rank at each step, from the first
        // pose to the last, as System::conditioning; what that usually is,
        // through the moves; and of each move, the least it is, against
        // that, and at which step. Below singularBelow of usual, or 0 for
        // never, the moves are near singular there.
        std::vector<double>                 conditionAt;
        double                              usualCondition;
        std::vector<double>                 leastCondition;
        std::vector<int>                    leastConditionAt;
        double                              singularBelow = 0.1;
        // Where the group's own walk found it is at S, as the moves have it
        // from the first pose, to be put there; empty for nowhere.
        Group::Config                       canonical;
        // At each pose, what defines it that the moves arrive at otherwise.
        std::vector<std::vector<PoseOffDefinition>> offDefined;
        // And what defines each, with what's held, solved alone: how many
        // degrees of freedom that leaves, which are as it was taught, or -1
        // if not found; and whether it agrees, or can't be solved.
        std::vector<int>                    definedFree;
        std::vector<char>                   definedAgree;
        // And whether, so solved, it's put together otherwise than the moves
        // arrive at it: as a four-bar crossed, where what drives the move
        // can't tell the two ways apart, or turns back on the way, as a
        // rocker does where the crank and coupler line up.
        std::vector<char>                   assembledOtherwise;
        // And of the group's own walk, if it has obstacles that count: of
        // each of their rules, each part of everything that moves, a body,
        // as which rule and part; and at each step from the first pose to the
        // last, how near it comes, exactly as far as nearBand. And a number
        // of its own for each walk that finds them, never the same twice.
        // Unless that's turned off, to compare.
        bool                                        measureNear = true;
        std::vector<std::pair<hConstraint, int>>    nearOf;
        std::vector<std::vector<ObstacleNearAt>>    nearAt;
        double                                      nearBand;
        uint64_t                                    nearWalk;
    } poseWalk;
    bool PoseNearSingularIn(int move);
    // The paths of some points as their group goes along its moves, a sample
    // at each step, each one OK, EXTRAPOLATED beyond the poses, FAILED to
    // solve, or at a pose where the group arrives differently from how it
    // leaves; or SKIPPED, not walked yet, as while dragging only some are.
    enum {
        POSE_SAMPLE_OK = 0, POSE_SAMPLE_EXTRAPOLATED = 1, POSE_SAMPLE_FAILED = 2,
        POSE_SAMPLE_MISMATCH = 3, POSE_SAMPLE_PAST_LIMIT = 4, POSE_SAMPLE_NEAR_SINGULAR = 5,
        POSE_SAMPLE_SKIPPED = 6
    };
    // And at each sample, the lines and curves of the group that move, as
    // pairs of the ends of short lines, to show the whole sketch as it goes.
    struct {
        hGroup                                              group;
        std::vector<hEntity>                                points;
        std::vector<std::vector<Vector>>                    paths;
        std::vector<int>                                    flags;
        std::vector<std::vector<std::pair<Vector, Vector>>> frames;
        // And of which solve at each step each was made, to make again only
        // those of the steps solved again.
        std::vector<uint64_t>                               frameSolve;
        // And how many of each step's pieces each of the lines and curves that
        // move is, in turn, to tell which piece is of which.
        std::vector<std::vector<int>>                       curvePieces;
        // Which those lines and curves are.
        std::vector<hEntity>                                curves;
        // And where moves are blended, the paths that the points take through
        // the blend instead, each solved for: for each point, one for each.
        std::vector<std::vector<Vector>>                    blendPaths;
        // Which step of the moves the first sample is at, of how many a move.
        int                                                 firstStep, steps;
    } posePreview;
    // And, if shown, the outline of all that those lines and curves sweep
    // through, from the first pose to the last: drawn bold, its outside, and
    // thinner, round any holes in it, where nothing ever goes. In the group's
    // workplane, or for one in 3d, the plane of the screen, as it's seen. Found
    // again whenever what it's found from changes, which key says. Or one of
    // each body, as perBody: of the lines and curves that move together, each
    // loop with which body it's of, in turn, as found, which colours it.
    struct {
        bool                                shown;
        bool                                perBody;
        uint64_t                            key;
        std::vector<std::vector<Vector>>    loops;
        std::vector<char>                   hole;
        std::vector<int>                    body;
        int                                 bodies;
        // And of each body, as perBody, which of those lines and curves it's
        // made of, in order.
        std::vector<std::vector<hEntity>>   bodyCurves;
    } poseEnvelope;
    void UpdatePoseEnvelope();
    // Which of those bodies a line or curve is of, or -1; and one of a body's
    // lines or curves, to stand for it, as picked: the first that's not for
    // construction, if any is, or else the first; or none.
    int PoseEnvelopeBodyOf(hEntity he);
    hEntity PoseEnvelopeStandIn(int body);
    // The bodies of a group, as its moves have them, for the sides of overlap
    // rules that count as the whole body a curve moves with: its lines and
    // curves, in order, each with the body it's of, as PreviewBodies numbers
    // them, from a walk of the moves, with its rigid bodies as defined; as the
    // per-body envelope finds them, but of all of them, those that don't move
    // too. Kept for as long as what they're found from, as key has it, is the
    // same: the moves, and how the sketch is made. Found again only where the
    // moves can be walked, not while they're being walked, nor while
    // dragging; till then as last found. Each time they're found otherwise
    // than before, a version never had before; and how many walks finding
    // them has taken, to tell that they're kept.
    struct PoseBodies {
        uint64_t                key;
        bool                    found;
        std::vector<hEntity>    curves;
        std::vector<int>        bodyOf;
        // And of each body, whether it moves, anywhere along the moves.
        std::vector<char>       moving;
        uint64_t                version;
    };
    std::map<uint32_t, PoseBodies> poseBodies;
    uint64_t                       poseBodiesVersion;
    int                            poseBodiesWalks;
    uint64_t PoseBodiesKey(hGroup hg);
    // Found again if what they're found from has changed, and they can be;
    // true if they're known then.
    bool FindPoseBodies(hGroup hg);
    // Those of the groups that a rule's sides that count so are of.
    void FindPoseBodiesFor(const Constraint &c);
    // The lines and curves of the body that he moves with, he too, as last
    // found, but those since deleted; or false if that isn't known, and why:
    // out of pose mode, with fewer than two poses, or with the moves not
    // walked since it was drawn, or unable to be. And as one number, the same
    // for as long as that body is, or 0 while it isn't known.
    bool PoseBodyOf(hEntity he, std::vector<hEntity> *curves, std::string *why = NULL);
    uint64_t PoseBodyStamp(hEntity he);
    // Which of the lines and curves that move, as the preview's frames are of
    // them, are of the same body: keeping their distances apart, wherever
    // they're solved and within the poses. Numbered in turn from the first;
    // returns how many. One whose pieces aren't as many at every step is a
    // body of its own. Those of a body made rigid, as defined says, which
    // has a number for each, or -1, are of that body, and no other's.
    static int PreviewBodies(const std::vector<std::vector<std::pair<Vector, Vector>>> &frames,
                             const std::vector<std::vector<int>> &curvePieces,
                             const std::vector<int> &flags, std::vector<int> *bodyOf,
                             const std::vector<int> *defined = NULL);
    // That outline, of the lines and curves at each sample, and what sweeps
    // between one sample and the next, where both are solved and within the
    // poses, laid flat in the plane through origin along u and v, and found
    // to about a cellsAcross'th of the size of the whole: each loop with what
    // it goes round on its left, and whether it's round a hole.
    static void SweptOutline(const std::vector<std::vector<std::pair<Vector, Vector>>> &frames,
                             const std::vector<int> &flags, Vector origin, Vector u, Vector v,
                             int cellsAcross, std::vector<std::vector<Vector>> *loops,
                             std::vector<char> *hole);
    bool PoseWalkOutOfDate();
    // Whether the preview's sample j is in a move into or out of the pose
    // being edited, which editing it changes.
    bool PoseSampleEdited(size_t j);
    // What the moves of the active group would be, were some dimensions
    // otherwise: with pose -1, each that value everywhere, at every pose too;
    // or with a pose given, its value there. All
    // that walking them finds, for each move, and of each of the group's
    // points, where it is at each step from the first pose to the last; and
    // as the moves would be timed, the dimensions timed, and their values at
    // each step, and how long the moves would take, all of them, blended.
    struct PoseOverride {
        hConstraint c;
        int         pose;
        double      value;
    };
    struct PoseWalkResult {
        bool                                    walked;
        bool                                    solved;
        int                                     steps;
        std::vector<int>                        segmentDof, segmentSolved, mismatch;
        std::vector<std::vector<hConstraint>>   pastLimits;
        // And of each move, what goes over its speed or acceleration limit.
        std::vector<std::vector<PoseRateOver>>  overRates;
        std::vector<hEntity>                    points;
        std::vector<std::vector<Vector>>        pointsAt;
        std::vector<hConstraint>                dims;
        std::vector<std::vector<double>>        values;
        std::vector<PoseMoveTiming>             moves;
        // The points that the moves are timed by, as the motion window has.
        std::vector<hEntity>                    timedPoints;
        double                                  time;
        std::vector<double>                     conditionAt, leastCondition;
        double                                  usualCondition;
        const std::vector<Vector> *PathOf(hEntity point) const;
        bool PastAnyLimit() const;
    };
    // Without changing the sketch, or what's shown of its moves; false if the
    // group can't be walked, or a dimension given isn't one of it. And if
    // asked, into the moves first from the sketch as it is, as going into pose
    // mode does, for moves it isn't now in; with those given held at S put at
    // their values there too.
    bool WalkPoseWith(hGroup hg, const std::vector<PoseOverride> &overrides,
                      PoseWalkResult *result, const std::vector<hConstraint> *approach = NULL);
    // At a pose between two moves driven otherwise, as one by the tip arriving
    // and one by the joints leaving: what drives the move to it but only
    // measures in the move from it, as the pose is with those values given,
    // solved in the move from it, from where it was taught; so that both moves
    // can be made to meet it at the one place. Without changing the sketch;
    // false if it can't be solved there.
    bool PoseAsLeft(hGroup hg, int pose, const std::vector<PoseOverride> &overrides,
                    std::vector<PoseOverride> *arriving);
    void GoIntoPoseMode(hGroup hg, const std::vector<hConstraint> &held = {});

    // The motion tools; see motiontools.cpp. A design variable given a value,
    // everywhere, as at every pose too.
    bool SetDesignValue(hConstraint hc, double value);
    // A design variable swept: the moves walked again with it at each of so
    // many values, evenly from one to another, one walk at a time, from a
    // timer, so as not to hold anything up; and the paths of the points
    // followed in each, drawn over the sketch, each walk in a colour of its
    // own, from blue to red.
    struct DesignSweepRun {
        double                              value;
        bool                                walked, solved, pastLimit;
        double                              time;
        std::vector<std::vector<Vector>>    paths;
    };
    struct {
        hGroup                      group;
        hConstraint                 var;
        double                      from, to;
        int                         count;
        std::vector<hEntity>        points;
        std::vector<DesignSweepRun> runs;
        bool                        running;
        std::string                 overlay;
        Platform::TimerRef          timer;
        // Or, for a group with motion sets, every one of them walked at each
        // value: which works only if all of them do; the paths of each, and
        // the time of all of them together.
        bool                        everySet;
    } designSweep;
    bool StartDesignSweep(hConstraint var, double from, double to, int count);
    // One walk more, if there are more to do; true if then there are still.
    bool StepDesignSweep();
    void StopDesignSweep();
    void ClearDesignSweep();
    void DrawDesignSweep();
    bool ApplyDesignSweep(size_t run);
    static RgbaColor SweepColor(size_t i, size_t count);
    // The points whose paths the tools follow: those previewed, or else
    // those that the moves are timed by.
    std::vector<hEntity> FollowedPoints(hGroup hg);
    // Their paths made into splines, in a sketch of their own after the group.
    bool MakePathsIntoSplines(hGroup hg);
    hGroup AddSketchGroupAfter(hGroup after, const std::string &name,
                               hEntity workplane = Entity::FREE_IN_3D);
    // A distance between two points made a signed one along the line that one
    // of them slides on, as a position along a rail, through zero; with that
    // line, or none if it can't be.
    hEntity RailOfDistance(hConstraint hc, hEntity line = Entity::NO_ENTITY);
    bool MakeDistanceSigned(hConstraint hc, hEntity line = Entity::NO_ENTITY);
    // A joint angle measured positive the other way round, the sketch where it
    // is: its values negated, wherever they're kept.
    bool FlipJointDirection(hConstraint hc);
    bool DimensionAsChain(hEntity base, hEntity reference = Entity::NO_ENTITY);
    // Overlap rules; see overlap.cpp. How one is now; whether it's broken, as
    // along the moves; each shown as it is, after a solve; and held, as a
    // stop, where a solve of the group breaks one. Where a group's last held,
    // to go back to while dragging, where it can't be. And what each side is.
    struct OverlapVerdict;
    // Of the sketch as it's made, if known; else found.
    OverlapVerdict JudgeOverlap(const Constraint &c, bool remember, bool dragging,
                                uint64_t stamp = 0);
    // Of the sketch as it's made, as one number, to give those that follow,
    // for as long as nothing's made or deleted, rather than each finding it.
    uint64_t OverlapStructureStamp();
    bool OverlapBrokenNow(const Constraint &c, uint64_t stamp = 0, double *margin = NULL);
    void UpdateOverlapRules();
    void EnforceOverlapRules(hGroup hg, bool andFindFree);
    std::map<uint32_t, std::vector<std::pair<hParam, double>>> overlapGood;
    static bool OverlapNeedsRegion(Constraint::Type type);
    std::string OverlapSideName(const Constraint &c, bool second);
    bool OverlapSideIsRegion(const Constraint &c, bool second);
    // The point, or the curves, that a side counts as, as it's found now.
    std::vector<hEntity> OverlapSideCurves(const Constraint &c, bool second);
    // Of a side that's to count as the whole body its curve moves with, why it
    // doesn't, in words, if it doesn't: as out of pose mode, when it counts as
    // what it's part of instead; or empty.
    std::string OverlapBodyFallback(const Constraint &c, bool second);
    void ForgetOverlapRule(hConstraint hc);
    void TagOverlapRulesOfDeleted();
    // Obstacles; see obstacle.cpp. Whether a request can be one: a line or a
    // curve. What each obstacle keeps by itself, made again as the obstacles
    // are now, true if that's changed. Lines and curves made obstacles of a
    // kind, or work areas, all of them, or else, if they all are already,
    // made not; false if none can be. An obstacle's clearance, all of its
    // loop's. The lines and curves of the obstacle a line or curve is of:
    // the closed loop of them it's in, or itself. And the rules that an
    // obstacle keeps, of each group, by the line or curve of it that counts.
    static bool CanBeObstacle(const Request *r);
    bool SyncObstacleRules();
    bool ToggleObstacles(const std::vector<hEntity> &entities, int kind);
    bool SetObstacleClearance(hEntity he, double clearance);
    void PushObstacleAfterEdit(hEntity he);
    std::vector<hEntity> ObstacleShapeOf(hEntity he, uint64_t stamp = 0);
    std::vector<hConstraint> ObstacleRulesOf(hEntity he);
    // Of an obstacle's rule, a line or curve of a part of everything that
    // moves, to name it by; or none.
    hEntity ObstaclePartStandIn(const Constraint &c, int part, uint64_t stamp = 0);
    // Clearances; see clearance.cpp. How far round each obstacle the walk
    // measures exactly how near everything that moves comes to it.
    double ClearanceBand(hGroup hg);
    // Of each body of everything that moves, how near it comes to an
    // obstacle: as how far apart, or of a work area, in from its edge, as
    // negative where it's crossed, or out, by so much; through the moves as
    // last walked, the least, at which step from the first pose, and where;
    // and where S is now. Each with whether it's only at least so much, as
    // far as it is; NaN where it isn't known.
    struct BodyClearance {
        int             part;
        hEntity         standIn;
        double          least;
        bool            leastBound;
        int             leastAt;
        ObstacleNear    leastNear;
        double          now;
        bool            nowBound;
        ObstacleNear    nowNear;
    };
    // Of each obstacle of the active group, by the first of its lines and
    // curves: its clearance and goal; whether it counts, and if not, why; and
    // its bodies, nearest first, and how near the nearest comes. Nearest
    // first, then those that don't count.
    struct ObstacleClearance {
        hConstraint                 rule;
        hEntity                     obstacle;
        bool                        area, counts;
        std::string                 why;
        double                      clearance, goal, least;
        std::vector<BodyClearance>  bodies;
    };
    struct {
        hGroup                          group;
        uint64_t                        key;
        std::vector<ObstacleClearance>  obstacles;
        // Whether they're drawn over the sketch; and of which obstacles the
        // bodies are listed in the motion window.
        bool                            shown;
        std::vector<hEntity>            expanded;
        // What the last push to the goals did, as said.
        std::string                     pushed;
    } clearances;
    const std::vector<ObstacleClearance> &ObstacleClearances();
    const ObstacleClearance *ObstacleClearanceOf(hEntity he);
    std::string ClearanceText(double gap, bool bound, bool area);
    std::string ObstacleName(hEntity he);
    std::string ClearanceBodyName(const BodyClearance &b);
    // A goal for an obstacle's clearance, all of its loop's; 0 for none.
    bool SetObstacleGoal(hEntity he, double goal);
    // The poses of the active group pushed so that each obstacle with a goal,
    // or the one given, is kept that clear all along the moves; true if that
    // could be done.
    bool PushToGoals(hGroup hg, hEntity only = Entity::NO_ENTITY);
    // Rigid bodies of a group, each as its RIGID constraints have it: its
    // frame's points, first, second, and in 3d, third; all its points, those
    // first; the circles whose radii it holds; its constraints, and the one
    // that's labelled.
    struct RigidBody {
        hEntity                     workplane;
        hEntity                     first, second, third;
        std::vector<hEntity>        points;
        std::vector<hEntity>        circles;
        std::vector<hConstraint>    constraints;
        hConstraint                 label;
    };
    static std::vector<RigidBody> RigidBodiesOf(hGroup hg);
    // All that a rigid body holds, by any of its RIGID constraints: its lines
    // and curves, and its points of none of them; and that selected, alone.
    static std::vector<hEntity> RigidBodyEntities(hConstraint hc);
    bool SelectRigidBodyOf(hConstraint hc);
    // What's selected that could be a body: points, and lines, arcs, circles
    // and cubics, as entities.
    std::vector<hEntity> SelectedBodyEntities();
    // The points and curves of some entities of the active group, as a body
    // of them would be: all in one workplane, which is then its own, or all
    // free in 3d. With any rigid bodies that they're of, if merged is given,
    // whose constraints it then has. Quietly, or saying what's wrong.
    struct BodyParts {
        hEntity                     workplane;
        std::vector<hEntity>        points, curves;
    };
    bool GatherBody(const std::vector<hEntity> &entities, BodyParts *parts,
                    std::vector<hConstraint> *merged, bool quiet);
    // Made rigid: a RIGID for each point but the first, as many coordinates
    // as it takes, held where they are, in a frame of the body's own; and
    // what the body holds anyway of its own shape only measures, while it's
    // rigid. Any bodies the entities are of already are made one with it.
    bool MakeRigid(const std::vector<hEntity> &entities);
    // The RIGID constraints that would hold those parts where they are, not
    // yet added; or why there can't be any.
    static bool RigidConstraintsFor(hGroup hg, const BodyParts &parts,
                                    std::vector<Constraint> *made, const char **why);
    // Those bodies that any of the entities or constraints are of, made
    // rigid no more; how many.
    int Unrigid(const std::vector<hEntity> &entities, const std::vector<hConstraint> &constraints);
    // How free the shape of the body that the entities would be is, by
    // their own constraints alone, as if nothing else held them: not
    // counting how it moves or turns as a whole. Or -1 if they can't be a
    // body.
    int ShapeFreedoms(const std::vector<hEntity> &entities);
    // Dimensioned till its shape is determined, by its own dimensions or by
    // what it's joined to: lengths of its lines, radii, angles where its
    // lines meet, then distances between its points, each only if it's not
    // redundant. How many were added, or -1 if it can't be.
    int FullyDimension(const std::vector<hEntity> &entities);
    // Branch flips; see flips.cpp. The other arrangements that the active
    // group's constraints allow it in, as an elbow bent the other way: each
    // where some of it hangs from two points of the rest, a and b, and is
    // mirrored across the line through them while the rest stays put; with
    // all the points that it moves, and the one of those that tells it, held
    // where it is, furthest from that line, and which side it was on as
    // found, +1 or -1, to tell which are flipped since. Of what's selected,
    // as found for it, those that move it; and how many more would have, but
    // that would mirror a rigid body, or are free to go round to the other
    // side anyway, or wouldn't solve; and whether it stopped looking, for
    // time, or with as many as can be gone through. And whether one made in
    // pose mode is made in every pose, along the moves.
    // And which flips it's within, which mirror it too.
    struct BranchFlip {
        hEntity                     a, b;
        std::vector<hEntity>        points;
        hEntity                     witness;
        int                         side;
        std::vector<int>            within;
    };
    struct {
        bool                        found;
        hGroup                      group;
        std::vector<hEntity>        selection;
        uint64_t                    key;
        std::vector<BranchFlip>     flips;
        int                         mirrored, free, failed;
        bool                        stopped;
        bool                        everyPose;
    } branchFlips;
    bool FindBranchFlips(const std::vector<hEntity> &selection, std::string *why);
    bool BranchFlipsFoundFor(const std::vector<hEntity> &selection);
    // Those found, as they're given, keyed to the sketch as it is: of
    // another session's, to be found in this one as they were in it.
    void KeyBranchFlips();
    int BranchFlipSide(const BranchFlip &f);
    // Which of them are flipped from as found, a bit for each.
    uint64_t BranchArrangement();
    bool MakeBranchFlip(size_t i);
    bool MakeBranchFlipAt(size_t i, bool remember, std::string *why, std::string *said);
    // To the next arrangement, or the one before, each one flip from the last.
    bool StepBranchArrangement(int direction);
    // The poses of the active group's motion set mirrored across the line: its
    // dimensions' values, at every pose, as the mirror would have them, and
    // its bodies placed by them as they are. False, changing nothing, if it
    // can't be; and in report, what was done, or why not. See flips.cpp.
    bool MirrorMotionSet(hGroup hg, hEntity line, std::string *report);

    // The uncertainty of the active group at the pose it's at, as the ± of
    // its dimensions make it: of each point tracked, an ellipse, as its
    // spread's principal semi-axes, each of one standard deviation; of each
    // rigid body tracked, the ways it most likely goes, each moved and
    // turned as far as one standard deviation takes it, about a point, for
    // its outline to be drawn so; and of each dimension that only measures,
    // a ±. With, of each, how much of it comes from each input. Found when
    // nothing's moving, and kept till anything it's found from changes. See
    // uncertainty.cpp.
    struct UncertaintyShare {
        hConstraint input;
        double      share;
    };
    struct UncertaintyPoint {
        hEntity                         point;
        Vector                          at;
        Vector                          axis[3];
        int                             axes;
        std::vector<UncertaintyShare>   shares;
    };
    struct UncertaintyMode {
        Vector  shift, turn;
    };
    struct UncertaintyBody {
        hEntity                                 tracked;
        hConstraint                             rigid;
        std::vector<std::pair<Vector, Vector>>  edges;
        Vector                                  about;
        double                                  reach99;
        std::vector<UncertaintyMode>            modes;
        std::vector<UncertaintyShare>           shares;
    };
    struct UncertaintyDim {
        hConstraint                     dim;
        double                          value, sigma;
        std::vector<UncertaintyShare>   shares;
    };
    struct {
        hGroup                          group;
        bool                            valid;
        std::string                     why;
        std::vector<UncertaintyPoint>   points;
        std::vector<UncertaintyBody>    bodies;
        std::vector<UncertaintyDim>     dims;
        std::vector<hConstraint>        inputs, aiming;
        double                          ms;
        // What it was found from; and what the active group's is now, as
        // found after each change, not each time the sketch is drawn.
        uint64_t                        key, keyNow;
        hGroup                          keyGroup;
        // What was released last, as only aiming the pose without being a
        // dimension.
        std::vector<hConstraint>        released;
        bool                            finding, hidden;
        // Whether it's shown as the sketch is drawn now, found as that's
        // begun, for each dimension's label not to find it again.
        bool                            current;
        uint64_t                        labelsDrawn;
        Platform::TimerRef              timer;
    } uncertainty;
    bool FindUncertainty(hGroup hg);
    // How many standard deviations out an ellipse, of so many axes, holds
    // 50, 90 or 99% of where it may be: level 0, 1 or 2.
    static double UncertaintyRadius(int axes, int level);
    bool UncertaintyWanted(hGroup hg);
    uint64_t UncertaintyKey(hGroup hg);
    bool UncertaintyShown();
    void ScheduleUncertainty();
    void UpdateUncertainty();
    bool SetConstraintUncertainty(hConstraint hc, bool fixed, const std::string &typed);
    void ToggleConstraintUncUniform(hConstraint hc);
    void ToggleConstraintActuated(hConstraint hc);
    bool TrackSelectedUncertainty();
    void UntrackUncertainty(hGroup hg, size_t index);
    std::string UncertaintyValueString(const Constraint &c, double v);
    // A dimension that measures, or is held, at a pose of the active group,
    // given the value want: what drives the pose changed as little as it can
    // be for it, counted in steps of the spinners, or as nearly as it can be,
    // which is said. PLAIN if it's just set, as one held that the rest can
    // follow is. Remembered for undo, unless it already was. See jog.cpp.
    enum class Jog { PLAIN, DONE, REFUSED };
    Jog JogDimension(hConstraint hc, double want, bool remembered = false);
    // Whether the last one given came as near as it could, not there; and
    // the one before, for steps of the spinners that go on past it.
    bool jogStalled = false;
    struct {
        hConstraint h = {};
        bool        stalled = false;
    } lastJog;
    // Whether a step of the spinners goes on from the last, for the same
    // dimension, held down or by the wheel: remembered for undo just once.
    bool nudgeContinues = false;
    // Messages from JogDimension, kept here to be said together, if not null.
    std::vector<std::string> *jogSaid = NULL;
    // A dimension changed at each of the poses ticked, rather than where the
    // group is: what's typed there, by textAt, at each, as typed. Refused,
    // with nothing changed, if any can't be; see jog.cpp.
    bool atTickedPoses = false;
    bool AppliesAtTickedPoses(const Constraint *c);
    bool ChangeAtTickedPoses(hConstraint hc,
                             const std::function<std::string(Constraint *)> &textAt);
    struct {
        hConstraint h = {};
        int64_t     at = 0;
    } lastNudge;
    // From the pose the group is at, or is being edited, to each of the poses
    // ticked: all of it, every value, if all; or else where a point is, and
    // with a line, the way that points, a line alone by its first point, as
    // near as each can be by what drives it there, keeping what's locked and
    // pinned there. Refused, with nothing changed, if any can't be. And what
    // the last said, of what's locked or pinned that it couldn't keep, or of
    // all, overwrote; or nothing.
    bool CopyPoseToTicked(hGroup hg, bool all, hEntity point, hEntity line);
    std::string poseCopySaid;
    // A copy of the group, just after it, with its poses and sets, and the
    // aliases of its dimensions with the suffix, active; or nothing, and why
    // shown, if it can't be. And the first suffix, as _2, that would do. See
    // duplicate.cpp.
    hGroup DuplicateGroup(hGroup hg, const std::string &suffix);
    std::string DuplicateSuffix(hGroup hg);
    // A flip made in every pose, by flip, which puts the group as flipped
    // from where it is, or false if it can't; side telling whether it has
    // been, as BranchFlipSide does. See pose.cpp.
    bool FlipInEveryPose(hGroup hg, const std::function<bool()> &flip,
                         const std::function<int()> &side, std::string *report);
    std::string HowToMakeSigned(hConstraint hc);
    // The guide to them, if it can be found, and opened.
    Platform::Path MotionToolsGuide();
    void OpenMotionToolsGuide();

    // Motion sets; see motionsets.cpp. A new one, empty or a copy of the
    // group's own, made the group's own; another made the group's own; and
    // so on. Each undoable.
    void KeepActiveMotionSet(Group *g);
    bool NewMotionSet(hGroup hg, bool copy);
    // Or, as the analysis goes through them and back, not undoably.
    bool SwitchMotionSet(hGroup hg, int i, bool rememberForUndo = true);
    bool RenameMotionSet(hGroup hg, int i, const std::string &name);
    bool DeleteMotionSet(hGroup hg, int i);
    // Set i walked, as it would be with some dimensions otherwise.
    bool WalkMotionSet(hGroup hg, int i, const std::vector<PoseOverride> &overrides,
                       PoseWalkResult *result);

    // The paths of groups between their poses, drawn over the sketch, as each
    // group says; see grouppaths.cpp. The active group's in the motion set
    // it's in is the preview, as walked and drawn as it goes; the rest, of
    // that group's other sets, and of the groups before it, each walked once,
    // and again only when what it's of changes, as a ghost: its lines and
    // curves at every step, faintly, in the colour of its group, a shade for
    // each set; and the paths of the points it follows.
    struct GroupPathLine {
        std::vector<Vector> points;
        int                 step;   // of its frame, or -1 for a point's path
    };
    struct GroupPath {
        hGroup                       group;
        int                          set;
        uint64_t                     key;
        bool                         walked;
        int                          steps, failedAt;
        std::vector<GroupPathLine>   lines;
        std::vector<Vector>          fails;
        Vector                       lo, hi;
        std::shared_ptr<BatchCanvas> batch;
        bool                         dirty, lit;
    };
    struct {
        std::vector<GroupPath>      ghosts;
        // Those still to walk, as last found, and how many there were.
        std::vector<std::pair<hGroup, int>> queue;
        int                         queued;
        hGroup                      walking;
        Platform::TimerRef          timer;
        bool                        armed;
        // Not drawn, nor walked, while an analysis is exported.
        int                         held;
        // The one under the mouse, if any, and the step of it.
        int                         hovered, hoveredStep;
    } groupPaths;
    static RgbaColor GroupPathColor(int color);
    // Of a group's paths, those of set i, in the shade they're drawn in.
    RgbaColor GroupPathShade(const Group *g, int set);
    // Which of a group's sets have their paths drawn: the one it's in, if it
    // can be walked, and if asked, the others with poses but tests.
    std::vector<int> GroupPathSets(const Group *g);
    // Which of its paths a group says are drawn, set undoably, with a colour
    // given it if it had none; false if that's as it was.
    bool SetGroupPathsShown(hGroup hg, int paths);
    // Whether a group's paths can be drawn, where it is in the groups; why
    // not, if not, in *why.
    bool GroupPathsDrawable(const Group *g, std::string *why = NULL);
    // The groups before it, with poses, that it's built on, whose S says where
    // its paths are drawn from.
    std::vector<hGroup> GroupPathsDrawnFrom(const Group *g);
    void ScheduleGroupPaths();
    // Walk one ghost that's out of date, or all of them; true if there's
    // more left to walk.
    bool RefreshGroupPaths(bool all);
    void SayGroupPathsWalking();
    void ClearGroupPaths();
    // The active group's preview, begun if it's to be drawn, and ended if
    // it's not, or of another group.
    void SyncPosePreview();
    // The ghost nearest the point on the screen, within reach, if any, and
    // the step of it there.
    int GroupPathAt(Point2d mp, double reach, int *step);
    std::string GroupPathName(int ghost, int step);
    // The preview begun, of the points given, without changing what the
    // group says is drawn.
    void StartPosePreview(hGroup hg, const std::vector<hEntity> &points);
    // What a group's solved from, but where its own lines and points are: so
    // as to solve it again, after the active group, only when that changes.
    uint64_t GroupInputsKey(hGroup hg);

    // The groups after the active one that aren't built on it, shown and
    // solved as they are while it's active, as the View menu says; see
    // latergroups.cpp. Each found again as the sketch is generated, and as
    // another group's activated.
    struct GroupBuiltOnIt {
        hGroup      group;
        std::string why;    // as "its constraint c012-distance is on it"
    };
    struct {
        bool                valid;
        hGroup              active;
        bool                on;
        std::vector<hGroup> shown;
    } laterGroups;
    bool showIndependentGroups = true;
    // What a group's built on in the groups before it, directly, and how.
    std::vector<GroupBuiltOnIt> GroupBuiltOn(const Group *g);
    void FindLaterGroups();
    // Whether a group after the active one is shown and solved while it's
    // active; not one before it, nor the active group.
    bool LaterGroupShown(hGroup hg);
    // Why a group after the active one isn't, or "" if it is.
    std::string WhyLaterGroupHidden(hGroup hg);

    // A group's degrees of freedom shown one after another, each by wiggling
    // what it moves a little either way about where it is, without solving,
    // and then everything put back as it was: of the group as it's solved, or
    // as one of its drive sets, driving, would leave it. Each freedom is a way
    // for its unknowns to move, scaled so that what moves most moves as far on
    // the screen as any other's; with what it moves, named.
    struct FreedomShown {
        std::vector<double> way;
        std::string         moves;
    };
    struct {
        bool                        shaking;
        // Regenerated by the shake itself, which leaves it shaking.
        bool                        framing;
        hGroup                      group;
        int                         driveSet;
        std::vector<hParam>         params;
        std::vector<double>         at;
        std::vector<FreedomShown>   freedoms;
        // The one wiggling now, or -1 between two.
        int                         shown;
        int64_t                     startMillis;
        Platform::TimerRef          timer;
    } freedomShake;
    static constexpr double SHAKE_PERIOD = 0.8, SHAKE_FOR = 1.6, SHAKE_GAP = 0.3,
                            SHAKE_PIXELS = 12;
    bool ShakeFreedoms(hGroup hg, int driveSet = -1);
    // Where everything is, so many seconds into the shake; false once it's
    // over, everything back as it was.
    bool ShakeFreedomsAt(double seconds);
    void StopShakingFreedoms();
    // Before anything else is done, everything put back as it was.
    void SettleFreedomShake();
    bool SaveEntitiesToFile(const Platform::Path &filename, const std::vector<Entity> &entities);
    void SaveMotionSets(std::string *out);
    // False if it can't be read; and if that's because it doesn't know what
    // the line is, as one a newer version writes, unknown is set.
    bool LoadMotionSetLine(const char *line, bool *unknown);
    // Where everything is at each group's poses, as the same.
    void SavePoseConfigs(std::string *out);
    bool LoadPoseConfigLine(const char *line, bool *unknown);
    void PruneMotionSets();

    // Drive sets; see drivesets.cpp. Whether a set, of these dimensions,
    // could drive the group where it is now, as a switch to it would have it:
    // completely, leaving it no freedom, and with nothing redundant; or with
    // freedom left; or with too many; or not here, where they don't each
    // take a freedom, as with an arm straight out, though they would near
    // here; or not at all, as a dimension that can't be in a set.
    enum class DriveSetFit : int {
        COMPLETE, FREEDOM_LEFT, TOO_MANY, SINGULAR_HERE, CANT_DRIVE
    };
    struct DriveSetCheck {
        DriveSetFit fit;
        int         dof;
        hConstraint cant;
    };
    // Of set i, with these dimensions, or of a new one, as -1, with the rest
    // of the sets as they are. In pose mode, as it would drive the move whose
    // drivers are chosen, where the group is in it.
    DriveSetCheck CheckDriveSet(hGroup hg, const std::vector<uint32_t> &dims, int i);
    // With these dimensions as set i's, or a new one's, as -1, driving, and the
    // rest of the sets' only measuring, while f is done; and then as they were.
    void TryDriveSet(hGroup hg, const std::vector<uint32_t> &dims, int i,
                     const std::function<void()> &f);
    // Of each of the group's sets, as last found while the group and where
    // it is were the same; not found again while it's dragged, walked, or
    // played. Nor while held, as while a sketch undone or done again isn't
    // yet made from what's restored, its lines and curves still as they were.
    struct {
        uint64_t                    key;
        hGroup                      group;
        std::vector<DriveSetCheck>  checks;
        bool                        hold;
    } driveSetChecks;
    const std::vector<DriveSetCheck> &DriveSetChecks(hGroup hg);
    std::string DriveSetCheckSays(hGroup hg, const DriveSetCheck &check);
    // The same in a few words, for a menu, as "singular here"; or none if
    // it's complete.
    std::string DriveSetCheckBrief(const DriveSetCheck &check);
    // For the menu of what's selected: why, in a few words, a drive set can't
    // be made of these dimensions, or none if it can; and the sets any of
    // them is in, each plus one, and the free set, as 0, out of pose mode,
    // with which drives the group, or in pose mode the move whose drivers are
    // chosen, and why, in a few words, each other can't, or none if it can.
    std::string NewDriveSetWhyNot(hGroup hg, const std::vector<hConstraint> &dims);
    struct DriveSetChoice {
        int         set;
        bool        driving;
        std::string whyNot;
    };
    std::vector<DriveSetChoice> DriveSetChoices(hGroup hg, const std::vector<hConstraint> &dims);
    // A new one, of the dimensions selected; one made to drive, as 1 plus its
    // index, or none, as 0, the free set; its dimensions made those selected;
    // and so on. Each undoable, moving nothing; false, saying why, if it
    // can't be. In pose mode, one made to drive drives the move whose drivers
    // are chosen, which changes the path it takes, but not its poses.
    bool NewDriveSet(hGroup hg, const std::vector<hConstraint> &dims);
    bool SwitchDriveSet(hGroup hg, int to);
    bool NextDriveSet(hGroup hg);
    bool SetDriveSetDimensions(hGroup hg, int i, const std::vector<hConstraint> &dims);
    bool RenameDriveSet(hGroup hg, int i, const std::string &name);
    bool DeleteDriveSet(hGroup hg, int i);
    // Whether which set drives says whether this dimension drives; if so,
    // it says so, for what would make it drive or only measure by itself.
    bool DriveSetsDecide(hConstraint hc);
    void SaveDriveSets(std::string *out);
    bool LoadDriveSetLine(const char *line, bool *unknown);
    // What's kept of the dimensions that have been deleted since.
    void PruneDriveSets();
    // Out of pose mode again, the set that its dimensions say drives, or if
    // none, the one that drove, if it can here, or else the free set; as sets
    // made or changed in pose mode, which drove only moves, leave them.
    void SettleDriveSetsOutOfPoseMode(hGroup hg);
    // The space a group sweeps through, all of its moves: its lines and curves,
    // as short lines, at each step of the walk, for one in pose mode; or as
    // they are, for one that isn't. Each with the step it's at, or -1 for one
    // that doesn't move. As the walk finds them, if it's to.
    struct SweptPiece {
        Vector a, b;
        int    step;
        // And of which motion set, if not just the group's own.
        int    set;
    };
    struct {
        bool                                                         on;
        std::vector<hEntity>                                         curves;
        std::vector<std::vector<std::vector<std::pair<Vector, Vector>>>> at;
    } sweepCollect;
    // And as asked, at each step from the first pose to the last: how much
    // each of those overlap rules keeps to more than it must, as negative if
    // it's broken, by so much, and the way to move its first thing to keep to
    // it more; and for a rule given a way across, its gap along that, and the
    // other way; and each of those dimensions' values, as they measure; and
    // where each of those points is. NaN where the step can't be solved. Of
    // an obstacle's rule, of the part of everything that moves given with it,
    // as OverlapMargin has it, exactly as far as band, if it's given; -1 for
    // any other, or for all of an obstacle's, the worst.
    struct {
        bool                                on;
        std::vector<hConstraint>            rules, dims;
        std::vector<int>                    parts;
        double                              band;
        std::vector<Vector>                 across;
        std::vector<std::vector<double>>    margin, gap, gapBack, value;
        std::vector<std::vector<Vector>>    way;
        std::vector<hEntity>                points;
        std::vector<std::vector<Vector>>    pointAt;
    } prodCollect;
    // Prods: see prod.cpp. The poses of the active group reshaped, by their
    // soft values, the least, to keep its prods, the overlap rules that
    // reshape the poses, all along the moves; and the rules that hold now,
    // held still, and what's hard where it only measures, kept.
    struct PoseReshape {
        // A value that may change: a dimension's at a pose, the first of
        // those linked; its least and most, as its limits allow; and how much
        // a change of it counts, against the rest, by its range.
        struct Soft {
            hConstraint c;
            int         pose;
            double      lo, hi, scale;
        };
        // A dimension that only measures at a pose, kept there.
        struct Hard {
            hConstraint c;
            int         pose;
            double      at;
        };
        hGroup                      group;
        std::vector<Soft>           soft;
        std::vector<Hard>           hard;
        // The prods, and the other rules, which are kept as they were; of an
        // obstacle's, one for each part of everything that moves, which is
        // given with it, as -1 is for any other.
        std::vector<hConstraint>    prods, kept;
        std::vector<int>            prodParts, keptParts;
        // How big what the group sweeps through is, as found at the start;
        // and how far the rules are measured exactly, all that's near
        // breaking and well beyond.
        double                      size, band;
        // A dimension's least or most, kept at each step where it only
        // measures.
        struct Limit {
            hConstraint c;
            int         which;
        };
        std::vector<Limit>          limits;
        // Of the prods, then the other rules, then the limits, as rows, at
        // each step, what each must keep to: a prod, a little more than just
        // what it must; another, the same, or if it didn't at the start,
        // what it did, so that it's no worse. And which steps are kept so,
        // no worse, which may be let go of while the prods are first pushed
        // clear, and then kept.
        std::vector<std::vector<double>> floor;
        std::vector<std::vector<char>>   relaxed;
        // The soft values as they were at the start, and as found last.
        std::vector<double>         from, now;
        // The steps of each rule, by its place in prods then kept, that are
        // held, as found near breaking, once.
        std::vector<std::vector<int>> held;
        // As found last: whether every rule's held all along the moves, and
        // if not, by how much the worst is broken; and how many walks and
        // rounds that took.
        bool                        cleared;
        double                      worst;
        int                         walks, rounds;
        // And if asked, how long it may take, at most, in milliseconds, or 0
        // for as long as it needs; and whether it stopped for that, before
        // it was done, rather than because it can't be.
        int64_t                     budget;
        bool                        late;
        // Of each of the group's pins, at the first of the poses linked with
        // its own, a row for each thing it holds, kept exactly, as what's
        // hard is: where its point is, along a way, of the workplane or of
        // 3d; and for a line, how much it points along a way square to the
        // way it's pinned to, which is to be none. Each of the points that
        // they're measured at, the line's first and then its other, by its
        // place among those; the way it's measured along; the way that the
        // line's pinned to, or none for a point; and what it's kept at.
        struct PinRow {
            int     pin, pose;
            int     a, b;
            Vector  along, dir;
            double  at;
        };
        std::vector<PinRow>         pinRows;
        std::vector<hEntity>        pinPoints;
        // As found last, if it's not all held: the moves where what's kept
        // is broken still, the poses where what's hard there is, and the pins
        // that are off.
        std::vector<int>            brokenMoves, brokenPoses, brokenPins;
    };
    // With focus NULL, every prod must be pushed clear; given focus, just the
    // prods in it, and every other rule, prods too, kept no worse. And given
    // beyond, of those of the focus in it, each kept so much more than it
    // must, as to a goal.
    bool StartPoseReshape(hGroup hg, PoseReshape *pr,
                          const std::vector<hConstraint> *focus = NULL,
                          const std::vector<std::pair<hConstraint, double>> *beyond = NULL);
    bool StepPoseReshape(PoseReshape *pr);
    void ApplyPoseReshape(const PoseReshape &pr, bool teach);
    // Its prods held all along the moves, or those of the focus, by
    // reshaping its poses, as one change, undone as one; false if they can't
    // all be.
    bool PushProdsClear(hGroup hg, const std::vector<hConstraint> *focus = NULL);
    // A prod dragged: the poses reshaped at each step of the drag, from the
    // drag's last, the least from where they were when it began, so that
    // dragged back, they go back; and where they can't be, the prod held
    // where they last could, as against a stop. Taught when it's let go.
    // How long each step may take, in milliseconds, or 0 for as long as it
    // needs; and whether the last step taken kept the prods.
    struct {
        bool                        active, stepping, cleared;
        int64_t                     budget;
        PoseReshape                 pr, goodPr;
        // Where everything was when the poses last kept the prods.
        std::vector<double>         good;
        // Which poses were changed, and of the prods, by how much, as said.
        std::string                 said;
    } prodDrag;
    void StartProdDrag(const std::vector<hEntity> &dragged);
    // Of the last push, by a drag or asked for, what it changed, as said.
    std::string prodPushed;
    std::string DescribePoseReshape(const PoseReshape &pr);
    void StepProdDrag();
    void EndProdDrag();
    // Whether what's dragged, a point or a curve, is part of either side of
    // any prod of the group; and which prods it is of.
    bool DraggedIsProd(hGroup hg, const std::vector<hEntity> &dragged);
    // Of an obstacle's, those whose obstacle it's of, not what moves, which
    // the poses move.
    std::vector<hConstraint> ProdsWith(hGroup hg, const std::vector<hEntity> &dragged);
    void PushProdsAfterEdit(hConstraint edited);
    // A pin dragged: its target where the mouse takes it, and its pose
    // reshaped after it at each step of the drag, as a prod drags them, the
    // least from where they were when it began; the rules, prods too, kept
    // no worse. Where it can't be held, back where it last could, as a prod
    // stops. Taught when it's let go.
    // How long each step may take, in milliseconds, or 0 for as long as it
    // needs; whether the last step taken held the pin; and where it last did.
    struct {
        bool                        active, stepping, cleared;
        int                         pin;
        int64_t                     budget;
        PoseReshape                 pr, good;
        Vector                      held;
    } pinDrag;
    bool StartPinDrag(int pin);
    void PinDragTo(Vector at);
    void EndPinDrag();
    // What last stopped a push, a prod dragged or a pin, from keeping what it
    // must: at the ends of the moves where that's broken, the poses that are
    // locked, or have nothing soft, or pins; which pins; and as said.
    struct {
        hGroup                      group;
        std::vector<int>            poses, pins;
        std::string                 said;
    } prodBlocked;
    void ProdBlockedBy(const PoseReshape &pr);
    // That, or else what the last push changed, said along the foot of the
    // sketch, as either changes.
    void SayProdResult();
    // Pins: see pins.cpp. One at the pose the group is at, or being edited,
    // of a point or a line of the active group, where it is; or if there's
    // one, none. Or with poses ticked, at each of those. With a line, the
    // point held on it. False, saying why, if it can't be.
    bool TogglePosePin(hEntity he, hEntity onLine = {});
    // The ways square to dir that a pin is measured by, as PosePinPlane has.
    std::vector<Vector> PinAcross(const Group *g, Vector dir);
    void RemovePosePin(hGroup hg, int i);
    std::string PosePinName(const Group::PosePin &pin);
    // Whether the pin is where it's pinned, with its group at its pose; and
    // if not, in how, how far off.
    bool PinHeldNow(const Group *g, const Group::PosePin &pin, std::string *how = NULL);
    // The poses where the moves are blended and a prod's broken in the blend,
    // which a prod doesn't push; as the moves are walked now.
    std::vector<int> BlendsBreakingProds(hGroup hg);
    // Of prods that can't be pushed clear: which of the group's branch flips,
    // made in every pose, as an elbow bent the other way, would let them be;
    // or -1 if none would. Nothing's changed, after. Of those of the focus,
    // if it's given, as PushProdsClear has it.
    int FlipThatLetsProdsClear(hGroup hg, const std::vector<hConstraint> *focus = NULL);
    // How much an overlap rule keeps to, as it is now, more than it must; as
    // negative if it's broken, by so much. NaN if it can't be measured.
    // And the way to move the first of its two things to keep to it more, if
    // that can be found. Of an obstacle's, everything that moves is measured
    // part by part, each of its bodies: so, of the part asked for, or the
    // worst; and given a band, of keeping apart, a part that keeps to more
    // than that, as near as its box is, said as that, the least it keeps to,
    // as bound, with no way out.
    double OverlapMargin(const Constraint &c, uint64_t stamp = 0, Vector *way = NULL,
                         int part = -1, double band = VERY_POSITIVE, bool *bound = NULL);
    // Of a rule, how many parts its first thing is measured in: of an
    // obstacle's, the bodies of everything that moves, or none if it doesn't
    // count (see ObstacleRuleCounts); 1 for any other.
    int OverlapParts(const Constraint &c, uint64_t stamp = 0);
    // Whether an obstacle's rule counts, and if not, why, in words: not if
    // another line or curve of the obstacle's loop counts for it, or the
    // obstacle moves with the mechanism, or nothing moves, or of a work area,
    // it has no inside.
    bool ObstacleRuleCounts(const Constraint &c, std::string *why = NULL, uint64_t stamp = 0);
    // Of an obstacle's rule, each part as OverlapMargin has it, with the way
    // out of each, if asked, and whether it's only bound; true if any's broken.
    // And if asked, where each is nearest the obstacle, or of a work area,
    // furthest out to its edge, as ObstacleNear.
    bool ObstaclePartsNow(const Constraint &c, uint64_t stamp, double band,
                          std::vector<double> *margins, std::vector<Vector> *ways = NULL,
                          std::vector<char> *bound = NULL,
                          std::vector<ObstacleNear> *nears = NULL);
    // Of keeping apart, how far all of the first is past all of the second
    // that way, as across a line between them square to it, more than it
    // must be; as negative, if it isn't. Of an obstacle's, of the part asked
    // for, or all of them.
    double OverlapGapAlong(const Constraint &c, Vector way, uint64_t stamp = 0, int part = -1);
    // Whether a point or a curve is part of one side of a rule: one of what
    // it counts, or a point of one.
    bool OverlapSideHas(const Constraint &c, bool second, hEntity he);
    // Between two steps of the moves: a rule's two things as they are, kept,
    // made again only if it's shared; and then, as they've moved from there,
    // the first sweeping through all that's between, as seen from the
    // second, if that's moved as a whole: how much it keeps to, all the way,
    // more than it must, as OverlapMargin, and the way to move the first to
    // keep to it more; whether that's broken; and of keeping apart, given a
    // way across, the gap that way, and the other, as OverlapGapAlong. Only
    // of keeping apart, or inside, which are of all the first comes to; and
    // not measured if it can't be, as if the second's changed shape, or
    // nothing's moved. Nor, given how much it keeps to as it is now, if all
    // that's asked is whether it's broken, and it can't be, not having moved
    // so far; or given a band too, if it keeps to more than that, which is
    // then said as at least so much, bound. Of an obstacle's, of one part of
    // everything that moves, which is kept. See overlap.cpp.
    struct OverlapKept;
    void OverlapKeep(const Constraint &c, uint64_t stamp, std::shared_ptr<OverlapKept> *kept,
                     int part = -1);
    struct OverlapSince {
        bool    measured;
        bool    broken;
        bool    bound;
        double  margin;
        Vector  way;
        double  gap, gapBack;
    };
    OverlapSince OverlapMeasureSince(const Constraint &c, const OverlapKept &was, uint64_t stamp,
                                     Vector across, double own = NAN, int part = -1,
                                     double band = NAN);
    static bool OverlapSweeps(Constraint::Type type);
    bool SweepOfGroup(hGroup hg, std::vector<SweptPiece> *pieces, int *steps, bool *moved,
                      int set = -1);
    // All of its motion sets' sweeps together, or as it is if it has none
    // that move.
    bool SweepOfEverySet(hGroup hg, std::vector<SweptPiece> *pieces, int *steps, bool *moved);
    // And the least gap between the space the active group sweeps through and
    // another's: how much, between which places on each, and when, as steps of
    // their walks. And if asked, the gap at the mouse: along the shortest line
    // from the one to the other through it, in the active group's workplane,
    // or the plane of the screen.
    struct {
        hGroup                  group, other;
        bool                    found, stale, myMoved, theirMoved;
        int                     mySteps, theirSteps;
        std::vector<SweptPiece> mine, theirs;
        double                  least;
        Vector                  at, to;
        int                     atStep, toStep;
        // Of every motion set of each group, if asked; and of which, there.
        bool                    everySet;
        int                     atSet, toSet;
        bool                    underMouse;
        bool                    hovering;
        Vector                  chordFrom, chordTo;
        double                  chord;
        std::string             overlay;
    } sweepGap;
    bool FindSweepGap(hGroup other);
    void ClearSweepGap();
    bool SweepGapThrough(Vector p, Vector *from, Vector *to, double *length);
    void UpdateSweepGapAtMouse(Point2d mouse);
    // The moves exported for a controller to play, sampled every dt: the
    // joints' positions, speeds and accelerations, as a ROS JointTrajectory,
    // in JSON; their positions as a table in a C header, for an Arduino; as a
    // URScript of servoj, for a UR arm; or the path of the first point
    // followed as G-code. The joints are the joint angles, if any drive the
    // moves, or else all that do. Empty, with why, if it can't be.
    enum class TrajectoryFormat { ROS_JSON, ARDUINO, URSCRIPT, GCODE };
    std::vector<hConstraint> PoseExportedJoints(hGroup hg);
    std::string PoseTrajectoryText(hGroup hg, TrajectoryFormat format, double dt,
                                   std::string *why = NULL);
    bool ExportPoseTrajectoryAs(hGroup hg, TrajectoryFormat format, double dt,
                                const Platform::Path &path);
    double exportEvery = 0.01;
    // Whether the analysis has a video of each motion set's moves, played in
    // time, at so many frames a second; and the frames it's made of, if made
    // by a test, rather than written.
    bool analysisVideo = true;
    int  analysisVideoFps = 60;
    std::vector<std::shared_ptr<Pixmap>> *analysisVideoFrames = NULL;
    // The last fit of an image to the sketch over it, shown in the text
    // window, and drawn over the sketch while it is.
    struct {
        hEntity                      image;
        std::vector<hEntity>         chosen;    // the features asked for, if any
        std::vector<ImageFitFeature> features;
        ImageFitResult               result;
        int                          freed;     // constraints taken off the image
        bool                         byPoints;
        bool                         keptTurn;  // fitted without turning it
        // When placing the image by two pairs of points: a point of the
        // sketch, then the same spot on the image, twice; on its workplane.
        std::vector<Point2d>         picked;
    } imageFit;
    // Whether fitting turns the image to match, as well as moving and scaling
    // it; asked when fitting from the menu, and kept in the settings. And for
    // tests, which can't show a dialog, the answer: 1 to turn it, 0 not, -1 to
    // cancel.
    bool fitImageRotates = true;
    std::function<int()> fitImageRotatesAnswer;
    bool AskFitImageRotates();
    int AskImportFixed();
    bool FitImageToSketch(hEntity image, const std::vector<hEntity> &chosen,
                          const ImagePlace *start = NULL);
    bool FittedImageLocked();
    void LockFittedImage(bool lock);
    void StartImageFitPicking();
    void PickImageFitPoint(Vector v, hEntity hovered);

    // Snapping what's drawn over an image onto the image's own lines,
    // circles and arcs, as each is drawn.
    bool snapToImage;
    struct {
        // The last request there was before this drawing began; what's
        // tied to anything from then or before is left where it is.
        uint32_t                 before;
        // The lines snapped so far in this drawing, by request, as two
        // points on each, in the workplane of the image; so that where the
        // next one meets one, the corner goes where the two cross.
        std::map<uint32_t, std::pair<Point2d, Point2d>> lines;
    } imageSnap;
    struct ImageSnapMove {
        hEntity                                     image;
        std::vector<std::pair<hEntity, Vector>>     points;
        std::vector<std::pair<hEntity, double>>     distances;
        std::vector<std::pair<hRequest, std::pair<Point2d, Point2d>>> lines;
        std::vector<ImageFitFeature>                ghosts;
    };
    // Gives a constraint an alias, or with "" none. If another constraint has
    // it already, it's moved from that one, when asked and told to. False if
    // it's not set.
    bool SetConstraintAlias(hConstraint hc, const std::string &alias);
    // A pose's alias, which those linked with it share; or with "" none. If
    // another has it, it's moved, when asked and told to. False if not set.
    bool SetPoseAlias(hGroup hg, int index, const std::string &alias);
    std::function<bool(int from, int to)> movePoseAliasAnswer;
    // Links the pose at index, and any linked to it, to the pose at target,
    // as the same position used again, which they then all have the values
    // of; or unlinks it, keeping its values.
    bool LinkPose(hGroup hg, int index, int target);
    void UnlinkPose(hGroup hg, int index);
    // The pose named so, by its letter or its alias; or -1.
    int FindPose(hGroup hg, const std::string &name);
    // Gives a dimension its least or its most value, LIMIT_MIN or LIMIT_MAX,
    // as typed; or with "" takes it away. False, with a message, if it's not
    // a value, or can't be a limit of that one.
    bool SetConstraintLimit(hConstraint hc, int which, const std::string &typed);
    // For tests, which can't show a dialog: the answer to whether to move an
    // alias from one constraint to another.
    std::function<bool(hConstraint from, hConstraint to)> moveAliasAnswer;
    void StartImageSnap();
    bool ImageSnapFor(const std::vector<hRequest> &drawn, ImageSnapMove *move);
    void SnapDrawnToImage(const std::vector<hRequest> &drawn);
    std::vector<hRequest> BeingDrawn();
    SEdgeList nakedEdges;
    struct {
        bool        draw;
        Vector      ptA;
        Vector      ptB;
    } extraLine;
    struct {
        bool        draw, showOrigin;
        Vector      pt, u, v;
    } justExportedInfo;
    struct {
        bool   draw;
        bool   dirty;
        Vector position;
    } centerOfMass;

    class Clipboard {
    public:
        List<ClipboardRequest>  r;
        List<Constraint>        c;

        void Clear();
        bool ContainsEntity(hEntity old);
        hEntity NewEntityFor(hEntity old);
    };
    Clipboard clipboard;

    void MarkGroupDirty(hGroup hg, bool onlyThis = false);
    void MarkGroupDirtyByEntity(hEntity he);

    // Consistency checking on the sketch: stuff with missing dependencies
    // will get deleted automatically.
    struct {
        int     requests;
        int     groups;
        int     constraints;
        int     nonTrivialConstraints;
    } deleted;
    bool GroupExists(hGroup hg);
    bool PruneOrphans();
    bool EntityExists(hEntity he);
    bool GroupsInOrder(hGroup before, hGroup after);
    bool PruneGroups(hGroup hg);
    bool PruneRequestsAndConstraints(hGroup hg);
    static void ShowNakedEdges(bool reportOnlyWhenNotOkay);

    enum class Generate : uint32_t {
        DIRTY,
        ALL,
        REGEN,
        UNTIL_ACTIVE,
    };

    void GenerateAll(Generate type = Generate::DIRTY, bool andFindFree = false,
                     bool genForBBox = false);
    void SolveGroup(hGroup hg, bool andFindFree);
    void SolveGroupOnce(hGroup hg, bool andFindFree);
    void SolveGroupLimited(hGroup hg, bool andFindFree);
    void SolveGroupFreely(hGroup hg, bool andFindFree);
    bool SolveGroupPasses(hGroup hg, bool andFindFree, std::vector<double> *start);
    bool SolveGroupAgain(hGroup hg, double s);
    void SolveGroupAndReport(hGroup hg, bool andFindFree);
    SolveResult TestRankForGroup(hGroup hg, int *rank = NULL);
    void WriteEqSystemForGroup(hGroup hg);
    void MarkDraggedParams();
    void ForceReferences();
    void UpdateCenterOfMass();

    bool ActiveGroupsOkay();
    void SayHowSolved();

    // The system to be solved.
    System     *pSys;
    System     &sys;

    // All the TrueType fonts in memory
    TtfFontList fonts;

    // Everything has been pruned, so we know there's no dangling references
    // to entities that don't exist. Before that, we mustn't try to display
    // the sketch!
    bool allConsistent;

    bool scheduledGenerateAll;
    bool scheduledShowTW;
    bool scheduledShowMW;
    bool refreshScheduled;
    Platform::TimerRef refreshTimer;
    Platform::TimerRef autosaveTimer;
    void Refresh();
    void ScheduleRefresh();
    void ScheduleShowTW();
    void ScheduleShowMW();
    void ScheduleGenerateAll();
    void ScheduleAutosave();

    static void MenuHelp(Command id);

    void Clear();

    // We allocate TW and sys on the heap to work around an MSVC problem
    // where it puts zero-initialized global data in the binary (~30M of zeroes)
    // in release builds.
    SolveSpaceUI()
        : pTW(new TextWindow()), TW(*pTW),
          pMW(new MotionWindow()), MW(*pMW),
          pSys(new System()), sys(*pSys) {}

    ~SolveSpaceUI() {
        delete pTW;
        delete pMW;
        delete pSys;
    }
};

// As a rigid drawing, if asked: linked, as a part is, in a group of its own
// just before the active group.
void ImportDxf(const Platform::Path &file, bool rigid = false);
void ImportDwg(const Platform::Path &file, bool rigid = false);
bool LinkIDF(const Platform::Path &filename, EntityList *le, SMesh *m, SShell *sh);
bool LinkStl(const Platform::Path &filename, EntityList *le, SMesh *m, SShell *sh);

// Whether two lists of values are the same, each equal, as == has them, or
// both not numbers: so that one that isn't a number, which is never equal
// even to itself, is the same as it was, and what was found from them can be
// told to be as it was.
inline bool SameValues(const std::vector<double> &a, const std::vector<double> &b) {
    if(a.size() != b.size()) return false;
    for(size_t i = 0; i < a.size(); i++) {
        if(a[i] != b[i] && !(std::isnan(a[i]) && std::isnan(b[i]))) return false;
    }
    return true;
}
// Or but for how closely they're solved.
inline bool NearlySameValues(const std::vector<double> &a, const std::vector<double> &b) {
    if(a.size() != b.size()) return false;
    for(size_t i = 0; i < a.size(); i++) {
        if(std::isnan(a[i]) || std::isnan(b[i])) {
            if(std::isnan(a[i]) != std::isnan(b[i])) return false;
            continue;
        }
        if(fabs(a[i] - b[i]) > 1e-6 * std::max(1.0, fabs(a[i]))) return false;
    }
    return true;
}

extern SolveSpaceUI SS;
extern Sketch SK;

} // namespace SolveSpace

#endif
