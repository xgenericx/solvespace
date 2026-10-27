//-----------------------------------------------------------------------------
// The geometry that overlap rules are measured with: each side as pieces of
// its curves, points, lines, arcs and cubic segments, in a frame of its own,
// flat on a workplane, as x and y, or in 3d; in a tree of boxes round them, to
// find what's near anything quickly; and the measures, exactly where they can
// be, as on lines and arcs, and closely where they can't, as on cubics. Just
// numbers, nothing of the sketch: so quick, and safe on many threads at once.
//-----------------------------------------------------------------------------
#ifndef SOLVESPACE_OVERLAPGEOM_H
#define SOLVESPACE_OVERLAPGEOM_H

namespace SolveSpace {
namespace OverlapGeom {

// A piece of a curve, from t0 to t1 of the curve's own parameter: a point; a
// line, its ends; an arc, its centre, radius and axes, by angle; or a cubic
// segment, its control points, from t0 to t1 as it goes from 0 to 1.
struct Piece {
    enum class Kind : uint8_t { POINT, SEGMENT, ARC, BEZIER };
    Kind    kind = Kind::POINT;
    // Which of the side's curves it's of; and which of its loops, if any, and
    // whether that goes round the way the curve does, as 1, or not, as -1.
    int     curve = 0;
    int     loop = -1;
    int     along = 1;
    // Round a region, which way is out of it: to its right, along it, as 1,
    // or its left, as -1; or 0, if it isn't round one.
    int     outward = 0;
    double  t0 = 0, t1 = 0;
    Vector  p[4];
    Vector  c, u, v;
    double  r = 0;
    Vector  lo, hi;
    // Round a region, where it starts and ends, as one place with the piece
    // it meets there: so a line from anywhere crosses where they meet once,
    // or not at all, never once for each, though their ends differ a little.
    Vector  j0, j1;

    Vector At(double t) const;
    Vector Tangent(double t) const;
    void   MakeBox();
    // Whether an angle's on an arc, as the angle it's there, if so.
    bool   OnArc(double theta, double *at) const;
};

// The nearest place on a piece to p, as the curve's parameter there.
double NearestOn(const Piece &pc, Vector p, Vector *at);

// A place on a piece: which, where along its curve, where, and how far from
// what it was found for.
struct Hit {
    int    piece = -1;
    double t = 0;
    Vector at;
    double d = VERY_POSITIVE;
};

class Geometry {
public:
    bool                flat = false;
    // What's closed is filled, even-odd; round it, the pieces with outward;
    // and whether that's all of them.
    bool                region = false;
    bool                allEdge = false;
    int                 loops = 0;
    // Or what's in any of its loops, each filled on its own, even-odd, is in
    // it, none a hole in another: as what each piece of something sweeps
    // through, which may overlap.
    bool                anyLoop = false;
    std::vector<Piece>  pieces;

    // The tree: each node a box, either round two others, or round pieces.
    struct Node {
        Vector lo, hi;
        int    first = 0, count = 0;
        int    left = -1, right = -1;
    };
    std::vector<Node>   nodes;

    // The tree, from scratch, putting the pieces in its order; and the order
    // they were given in, for each, to put them in again as they move.
    void   Build(std::vector<int> *order = NULL);
    // The boxes again, the pieces having moved, the tree as it was; or just
    // the tree's, round the pieces' boxes as they are.
    void   Refit();
    void   FitNodes();
    // Which way out of what's closed each piece is, as the loops are now.
    void   FindOutward();

    Vector Lo() const { return nodes.empty() ? Vector::From(0, 0, 0) : nodes[0].lo; }
    Vector Hi() const { return nodes.empty() ? Vector::From(0, 0, 0) : nodes[0].hi; }
    double Size() const;

    // The nearest place on any piece to p, or on just those round the region.
    Hit    Nearest(Vector p, bool edge = false) const;
    // Whether p is in the region, by how many times a line from it crosses
    // its edge; and of each loop, whether it's in that, as 1 or 0.
    bool   Inside(Vector p, std::vector<char> *inLoop = NULL) const;
    // The way out of the region at a place on its edge.
    Vector OutwardAt(const Hit &h) const;
    // How far p is outside the region, or as negative, inside; with the
    // nearest place on its edge, and the way out there.
    double SignedGap(Vector p, Hit *edge, Vector *out) const;
    // The pieces whose boxes come within d of the box lo to hi.
    void   Within(Vector lo, Vector hi, double d, bool edge, std::vector<int> *found) const;
};

// The nearest places on two, of any of their pieces, or just round B's
// region; stopping as soon as they're found closer than stopBelow.
struct PairHit {
    Hit    a, b;
    double d = VERY_POSITIVE;
};
PairHit NearestPair(const Geometry &A, const Geometry &B, bool bEdge, double stopBelow = 0);

// Of A, the place furthest out of B's region, or deepest in it: how far, as
// SignedGap, where, the nearest place on B's edge, and the way across there,
// from B's edge toward A, as it's out, or away, as it's in.
struct Extreme {
    bool   found = false;
    Hit    at, edge;
    double gap = 0;
    Vector out;
};
// The nearest places on A and B, if they're known already, saves finding them
// again, where all of B is round its region.
Extreme ExtremeGap(const Geometry &A, const Geometry &B, bool outermost, double tol,
                   const PairHit *known = NULL);

}
}

#endif
