//-----------------------------------------------------------------------------
// Fitting an image to the sketch drawn over it: finding the sketch's lines,
// circles and arcs among the edges in the image's pixels, then moving,
// turning and scaling the image, by least squares, so that they line up.
//-----------------------------------------------------------------------------

#ifndef SOLVESPACE_IMAGEFIT_H
#define SOLVESPACE_IMAGEFIT_H

namespace SolveSpace {

// Where an image sits on its workplane. The point of the workplane, in the
// workplane's own coordinates, at pixel coordinates (x, y) is
//     (a x + b y + tx,  b x - a y + ty),
// with x counting right from the image's left edge and y down from its top
// edge, so that pixel (i, j) covers x from i to i + 1, and y from j to j + 1.
// An image can only be moved, turned, and scaled the same both ways, which is
// why four numbers say where it is.
struct ImagePlace {
    double a, b, tx, ty;

    Point2d At(Point2d px) const;
    Point2d PixelOf(Point2d p) const;
    // A direction on the workplane, as a direction in pixels; unit length.
    Point2d PixelDirection(Point2d d) const;
    // The length on the workplane of one pixel.
    double Scale() const;

    // The place that puts pixel px1 at p1 and pixel px2 at p2.
    static ImagePlace Through(Point2d px1, Point2d p1, Point2d px2, Point2d p2);
    // Or, turned as the place given is, as near as it can be to doing that:
    // only moved and scaled.
    static ImagePlace ThroughTurnedAs(Point2d px1, Point2d p1, Point2d px2, Point2d p2,
                                      const ImagePlace &turnedAs);
};

// One line, circle or arc of the sketch, in the image's workplane.
struct ImageFitFeature {
    enum class Kind : uint32_t { LINE, CIRCLE, ARC };

    hEntity     entity;
    Kind        kind;
    Point2d     a, b;           // a line's ends
    Point2d     center;         // a circle's or an arc's
    double      radius;
    double      from, sweep;    // an arc's start angle, and its anticlockwise sweep
};

struct ImageFitFeatureResult {
    enum class Found : uint32_t {
        MATCHED,        // in the image where the fit puts it; used in the fit
        OFF,            // in the image, but not where the fit puts it
        NOT_FOUND,      // not in the image anywhere near where it should be
        OUTSIDE,        // falls outside the image, or nearly
        TOO_SMALL       // too few pixels across to find
    };

    Found       found;
    // How far the feature is from the edges that it matches. For a line, the
    // farther of its two ends from the matched edge; for a circle or arc, how
    // far apart the centers are plus how much the radii differ. Workplane
    // lengths.
    double      miss;
    double      centerMiss, radiusMiss;
};

struct ImageFitResult {
    bool        ok;
    std::string why;            // when not ok

    ImagePlace  place;
    std::vector<ImageFitFeatureResult> features;
    int         matched;
    double      typical, worst; // misses, over the matched features

    // When the matched features don't spread far enough, or in enough
    // directions, to pin the image down, what is left uncertain.
    bool        unsure;
    std::string unsureOf;

    double      milliseconds;
};

// The image placed so that the features line up with it; unless keepTurn,
// turned as well as moved and scaled, and with it, turned as it starts.
ImageFitResult FitImage(const std::shared_ptr<Pixmap> &pixmap,
                        const std::vector<ImageFitFeature> &features,
                        const ImagePlace &start, bool keepTurn = false);

// The edges found in an image are kept for as long as the image is loaded,
// so that fitting the same image again is quick.
void ForgetImageEdges();

// Snapping something drawn over an image onto the image's own line, circle
// or arc that it nearly follows, within band pixels of it: false if there's
// none such. A line can be kept turned the way it's drawn, and only shifted.
bool SnapToImage(const std::shared_ptr<Pixmap> &pixmap, const ImagePlace &place,
                 const ImageFitFeature &drawn, double band, bool keepTurn,
                 ImageFitFeature *snapped);
// Where, within band pixels of end, a stroke of the image that runs along a
// line stops; the line runs on from end the way inward points.
bool ImageStrokeEnd(const std::shared_ptr<Pixmap> &pixmap, const ImagePlace &place,
                    Point2d end, Point2d inward, double band, Point2d *found);

// Where an image entity is now, and putting it somewhere else.
ImagePlace ImagePlaceOf(const Entity *image);
void PlaceImage(const Entity *image, const ImagePlace &place);
// A point in 3d, in the coordinates of the image's workplane, and back.
Point2d InImagePlane(const Entity *image, Vector p);
Vector FromImagePlane(const Entity *image, Point2d p);
// The sketch's lines, circles and arcs that lie in the image's plane, as
// features to fit the image to: those chosen, or else every one that's
// shown, isn't construction, and is in the active group or before it.
std::vector<ImageFitFeature> ImageFitFeaturesFor(const Entity *image,
                                                 const std::vector<hEntity> &chosen);

}

#endif
