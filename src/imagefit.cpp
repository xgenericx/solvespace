//-----------------------------------------------------------------------------
// Fitting an image to the sketch drawn over it.
//
// The image's edges are found once: the pixels where the brightness changes
// fastest, across the change, to a fraction of a pixel. Then each line,
// circle and arc of the sketch is looked for among them, at samples along
// it, each sample looking either way along the feature's normal for the
// nearest drawn stroke. A first rough search tries a spread of scales and
// turns about where the image already is, each sample voting for the shifts
// that would put it on a stroke. Least squares then moves, turns and scales
// the image so that the samples land on what they found, looking again
// closer in as the fit improves, and giving no weight to what plainly
// doesn't belong. Last, each feature is judged on its own: whether it is
// where the fit puts it, somewhere near that, or not to be found.
//-----------------------------------------------------------------------------
#include <chrono>
#include <climits>

#include "solvespace.h"

namespace SolveSpace {

Point2d ImagePlace::At(Point2d px) const {
    return Point2d::From(a*px.x + b*px.y + tx, b*px.x - a*px.y + ty);
}

Point2d ImagePlace::PixelOf(Point2d p) const {
    double dx = p.x - tx, dy = p.y - ty, ss = a*a + b*b;
    return Point2d::From((a*dx + b*dy)/ss, (b*dx - a*dy)/ss);
}

Point2d ImagePlace::PixelDirection(Point2d d) const {
    return Point2d::From(a*d.x + b*d.y, b*d.x - a*d.y).WithMagnitude(1);
}

double ImagePlace::Scale() const {
    return sqrt(a*a + b*b);
}

ImagePlace ImagePlace::Through(Point2d px1, Point2d p1, Point2d px2, Point2d p2) {
    Point2d dx = px2.Minus(px1), dp = p2.Minus(p1);
    double dd = dx.MagSquared();
    ImagePlace pl = {};
    pl.a = (dp.x*dx.x - dp.y*dx.y)/dd;
    pl.b = (dp.x*dx.y + dp.y*dx.x)/dd;
    pl.tx = p1.x - (pl.a*px1.x + pl.b*px1.y);
    pl.ty = p1.y - (pl.b*px1.x - pl.a*px1.y);
    return pl;
}

// With the turn fixed, the place is s times the unit one, plus a shift; the
// least squares s and shift, for the two pairs.
ImagePlace ImagePlace::ThroughTurnedAs(Point2d px1, Point2d p1, Point2d px2, Point2d p2,
                                       const ImagePlace &turnedAs) {
    double s0 = turnedAs.Scale();
    ImagePlace unit = { turnedAs.a/s0, turnedAs.b/s0, 0, 0 };
    Point2d q1 = unit.At(px1), q2 = unit.At(px2);
    Point2d qm = q1.Plus(q2).ScaledBy(0.5), pm = p1.Plus(p2).ScaledBy(0.5);
    Point2d dq = q2.Minus(q1), dp = p2.Minus(p1);
    double s = dq.Dot(dp)/dq.MagSquared();
    ImagePlace pl = { unit.a*s, unit.b*s, pm.x - s*qm.x, pm.y - s*qm.y };
    return pl;
}

namespace {

// Edges are kept in square cells of this many pixels, to find the ones near
// a point quickly.
const int    CELL       = 8;
// An edge counts toward a line or a curve only when it runs within about
// twenty degrees of it.
const double ALIGNED    = 0.94;
// How far either side of a sample, along the feature, edges are looked for.
const double SLAB       = 0.75;
// The widest that a drawn stroke can be and still be found by its middle,
// rather than by its two sides, in pixels.
const double MAX_STROKE = 8;
// The fewest pixels that a feature must span to be looked for.
const double SMALLEST   = 8;
// The most samples, over all the features together.
const size_t MOST_SAMPLES = 30000;

struct Edge {
    float x, y;
    // The unit direction in which the image gets brighter.
    float nx, ny;
};

struct ImageEdges {
    int                   width, height;
    // Whether the strokes are darker than what they are drawn on.
    bool                  darkStrokes;
    int                   cellsX, cellsY;
    std::vector<uint32_t> cellStart;
    std::vector<Edge>     edges;
};

// How bright each pixel is, from 0 to 1, with anything transparent taken as
// drawn on white.
void GrayOf(const Pixmap &pm, std::vector<float> *gray) {
    size_t w = pm.width, h = pm.height, bpp = pm.GetBytesPerPixel();
    gray->resize(w*h);
    for(size_t j = 0; j < h; j++) {
        const uint8_t *row = &pm.data[j*pm.stride];
        float *out = &(*gray)[j*w];
        for(size_t i = 0; i < w; i++) {
            const uint8_t *p = row + i*bpp;
            float r = 0, g = 0, b = 0, a = 1;
            switch(pm.format) {
                case Pixmap::Format::RGBA: a = p[3]/255.0f; // fall through
                case Pixmap::Format::RGB:  r = p[0]; g = p[1]; b = p[2]; break;
                case Pixmap::Format::BGRA: a = p[3]/255.0f; // fall through
                case Pixmap::Format::BGR:  r = p[2]; g = p[1]; b = p[0]; break;
                case Pixmap::Format::A:    a = p[0]/255.0f; break;
            }
            float lum = (0.299f*r + 0.587f*g + 0.114f*b)/255.0f;
            out[i] = a*lum + (1 - a);
        }
    }
}

std::shared_ptr<ImageEdges> FindEdges(const Pixmap &pm) {
    auto e = std::make_shared<ImageEdges>();
    int w = (int)pm.width, h = (int)pm.height;
    e->width  = w;
    e->height = h;
    e->cellsX = (w + CELL - 1)/CELL;
    e->cellsY = (h + CELL - 1)/CELL;
    e->cellStart.assign((size_t)e->cellsX*e->cellsY + 1, 0);
    e->darkStrokes = true;
    if(w < 3 || h < 3) return e;

    std::vector<float> gray;
    GrayOf(pm, &gray);

    // Most of a drawing is what it's drawn on, so the median brightness says
    // which way the strokes go.
    std::vector<size_t> levels(256, 0);
    for(float g : gray) levels[std::min(255, std::max(0, (int)(g*255.0f + 0.5f)))]++;
    size_t below = 0, half = gray.size()/2;
    int median = 0;
    for(; median < 255; median++) {
        below += levels[median];
        if(below > half) break;
    }
    e->darkStrokes = (median >= 128);

    // How steeply the brightness changes, by the Sobel operator, scaled so
    // that a step from black to white measures a half.
    std::vector<float> mag((size_t)w*h, 0.0f);
    const int   BINS = 1024;
    const float TOP  = 0.75f;
    std::vector<size_t> spread(BINS, 0);
    for(int j = 1; j < h - 1; j++) {
        for(int i = 1; i < w - 1; i++) {
            const float *u = &gray[(size_t)(j - 1)*w + i], *m = u + w, *d = m + w;
            float gx = (u[1] + 2*m[1] + d[1] - u[-1] - 2*m[-1] - d[-1])/8;
            float gy = (d[-1] + 2*d[0] + d[1] - u[-1] - 2*u[0] - u[1])/8;
            float g = sqrtf(gx*gx + gy*gy);
            mag[(size_t)j*w + i] = g;
            if(g > 0.01f) spread[std::min(BINS - 1, (int)(g/TOP*BINS))]++;
        }
    }

    // Keep what is at least a fifth as steep as the steepest edges, leaving
    // out the steepest half percent in case of a few odd pixels; and never
    // anything as faint as the noise of a compressed screenshot.
    size_t total = 0;
    for(size_t c : spread) total += c;
    size_t upTo = 0, target = (size_t)(0.995*(double)total);
    int top = 0;
    for(; top < BINS - 1; top++) {
        upTo += spread[top];
        if(upTo >= target) break;
    }
    float strong    = (top + 0.5f)*TOP/BINS;
    float threshold = std::max(0.025f, 0.2f*strong);

    // An edge is where the steepness is greatest across the edge, which is
    // along the gradient, to the nearest of the eight directions. Its place
    // across is refined to a fraction of a pixel, by the parabola through
    // the steepness there and either side.
    std::vector<Edge>     found;
    std::vector<uint32_t> cellOf;
    for(int j = 1; j < h - 1; j++) {
        for(int i = 1; i < w - 1; i++) {
            float g = mag[(size_t)j*w + i];
            if(g < threshold) continue;

            const float *u = &gray[(size_t)(j - 1)*w + i], *m = u + w, *d = m + w;
            float gx = (u[1] + 2*m[1] + d[1] - u[-1] - 2*m[-1] - d[-1])/8;
            float gy = (d[-1] + 2*d[0] + d[1] - u[-1] - 2*u[0] - u[1])/8;
            float ax = fabsf(gx), ay = fabsf(gy);
            int dx, dy;
            if(ay <= 0.4142f*ax) {
                dx = 1; dy = 0;
            } else if(ax <= 0.4142f*ay) {
                dx = 0; dy = 1;
            } else {
                dx = 1; dy = (gx*gy > 0) ? 1 : -1;
            }
            float gm = mag[(size_t)(j - dy)*w + (i - dx)];
            float gp = mag[(size_t)(j + dy)*w + (i + dx)];
            if(!((g > gm && g >= gp) || (g >= gm && g > gp))) continue;

            float den = gm - 2*g + gp;
            float off = (den < 0) ? 0.5f*(gm - gp)/den : 0.0f;
            off = std::max(-0.5f, std::min(0.5f, off));

            Edge ed;
            ed.x  = i + 0.5f + off*dx;
            ed.y  = j + 0.5f + off*dy;
            ed.nx = gx/g;
            ed.ny = gy/g;
            int cx = std::min(e->cellsX - 1, (int)(ed.x/CELL));
            int cy = std::min(e->cellsY - 1, (int)(ed.y/CELL));
            found.push_back(ed);
            cellOf.push_back((uint32_t)(cy*e->cellsX + cx));
        }
    }

    // Sort them into their cells.
    for(uint32_t c : cellOf) e->cellStart[c + 1]++;
    for(size_t c = 1; c < e->cellStart.size(); c++) {
        e->cellStart[c] += e->cellStart[c - 1];
    }
    std::vector<uint32_t> next(e->cellStart.begin(), e->cellStart.end() - 1);
    e->edges.resize(found.size());
    for(size_t k = 0; k < found.size(); k++) {
        e->edges[next[cellOf[k]]++] = found[k];
    }
    return e;
}

struct CachedEdges {
    std::weak_ptr<Pixmap>       pixmap;
    std::shared_ptr<ImageEdges> edges;
};
std::vector<CachedEdges> edgeCache;

std::shared_ptr<ImageEdges> EdgesOf(const std::shared_ptr<Pixmap> &pm) {
    edgeCache.erase(std::remove_if(edgeCache.begin(), edgeCache.end(),
                                   [](const CachedEdges &c) { return c.pixmap.expired(); }),
                    edgeCache.end());
    for(const CachedEdges &c : edgeCache) {
        if(c.pixmap.lock() == pm) return c.edges;
    }
    CachedEdges c;
    c.pixmap = pm;
    c.edges  = FindEdges(*pm);
    edgeCache.push_back(c);
    return c.edges;
}

// An edge crossed when looking along a normal: how far along, and whether
// the image gets brighter that way (+1) or darker (-1).
struct Crossing {
    float  d;
    int    polarity;
};

// The edges that run along a feature, crossed between band pixels before
// and after point s, looking along the unit normal n.
void Across(const ImageEdges &e, Point2d s, Point2d n, double band,
            std::vector<Crossing> *out) {
    out->clear();
    auto scan = [&](int cx, int cy) {
        uint32_t c = (uint32_t)(cy*e.cellsX + cx);
        for(uint32_t k = e.cellStart[c]; k < e.cellStart[c + 1]; k++) {
            const Edge &g = e.edges[k];
            double dx = g.x - s.x, dy = g.y - s.y;
            double d = dx*n.x + dy*n.y;
            if(fabs(d) > band) continue;
            if(fabs(dy*n.x - dx*n.y) > SLAB) continue;
            double along = g.nx*n.x + g.ny*n.y;
            if(fabs(along) < ALIGNED) continue;
            out->push_back({ (float)d, along > 0 ? 1 : -1 });
        }
    };
    auto cellsOf = [&](double x0, double y0, double x1, double y1,
                       int *cx0, int *cy0, int *cx1, int *cy1) {
        *cx0 = std::max(0, (int)floor(x0/CELL));
        *cx1 = std::min(e.cellsX - 1, (int)floor(x1/CELL));
        *cy0 = std::max(0, (int)floor(y0/CELL));
        *cy1 = std::min(e.cellsY - 1, (int)floor(y1/CELL));
    };

    double margin = SLAB + 1;
    if(band <= CELL) {
        // Short enough to look in every cell of the box around it.
        double x0 = s.x - band*fabs(n.x) - margin, x1 = s.x + band*fabs(n.x) + margin;
        double y0 = s.y - band*fabs(n.y) - margin, y1 = s.y + band*fabs(n.y) + margin;
        int cx0, cy0, cx1, cy1;
        cellsOf(x0, y0, x1, y1, &cx0, &cy0, &cx1, &cy1);
        for(int cy = cy0; cy <= cy1; cy++) {
            for(int cx = cx0; cx <= cx1; cx++) scan(cx, cy);
        }
        return;
    }

    // Otherwise only in the cells along it, stepping half a cell at a time,
    // each step looking in the cells around it; a cell seen in the last few
    // steps isn't looked in again.
    const int RECENT = 16;
    int recent[RECENT], nRecent = 0, next = 0;
    double step = CELL/2.0, reach = margin + step/2;
    int steps = (int)ceil(2*band/step);
    for(int i = 0; i <= steps; i++) {
        double d = -band + 2*band*i/steps;
        double px = s.x + d*n.x, py = s.y + d*n.y;
        int cx0, cy0, cx1, cy1;
        cellsOf(px - reach, py - reach, px + reach, py + reach, &cx0, &cy0, &cx1, &cy1);
        for(int cy = cy0; cy <= cy1; cy++) {
            for(int cx = cx0; cx <= cx1; cx++) {
                int c = cy*e.cellsX + cx;
                bool seen = false;
                for(int r = 0; r < nRecent; r++) {
                    if(recent[r] == c) {
                        seen = true;
                        break;
                    }
                }
                if(seen) continue;
                recent[next] = c;
                next = (next + 1) % RECENT;
                nRecent = std::min(RECENT, nRecent + 1);
                scan(cx, cy);
            }
        }
    }
}

// Where along the normal a drawn line could be: the middle of each stroke,
// and each edge that isn't a side of a stroke, such as the edge of something
// filled in.
void Hypotheses(std::vector<Crossing> *c, bool darkStrokes, std::vector<float> *out) {
    out->clear();
    std::sort(c->begin(), c->end(),
              [](const Crossing &p, const Crossing &q) { return p.d < q.d; });

    // An edge can be seen twice, from pixels either side of the slab's
    // middle.
    size_t n = 0;
    for(size_t k = 0; k < c->size(); k++) {
        if(n > 0 && (*c)[n - 1].polarity == (*c)[k].polarity &&
           (*c)[k].d - (*c)[n - 1].d < SLAB) {
            (*c)[n - 1].d = 0.5f*((*c)[n - 1].d + (*c)[k].d);
        } else {
            (*c)[n++] = (*c)[k];
        }
    }

    // Going into a dark stroke the image gets darker, then coming out of it
    // brighter again.
    int into = darkStrokes ? -1 : 1;
    for(size_t k = 0; k < n; k++) {
        if(k + 1 < n && (*c)[k].polarity == into && (*c)[k + 1].polarity == -into &&
           (*c)[k + 1].d - (*c)[k].d <= MAX_STROKE) {
            out->push_back(0.5f*((*c)[k].d + (*c)[k + 1].d));
            k++;
        } else {
            out->push_back((*c)[k].d);
        }
    }
}

// Solves A x = b for a 4 by 4 A, scaling it first so that its diagonal is
// all ones; and nudging that diagonal, so that a direction the data doesn't
// pin down at all stays put rather than flying off. False when singular.
bool Solve4(const double A[4][4], const double b[4], double x[4]) {
    double scale[4], M[4][5];
    for(int i = 0; i < 4; i++) {
        scale[i] = (A[i][i] > 0) ? sqrt(A[i][i]) : 1;
    }
    for(int i = 0; i < 4; i++) {
        for(int j = 0; j < 4; j++) M[i][j] = A[i][j]/(scale[i]*scale[j]);
        M[i][i] += 1e-9;
        M[i][4] = b[i]/scale[i];
    }
    for(int col = 0; col < 4; col++) {
        int pivot = col;
        for(int r = col + 1; r < 4; r++) {
            if(fabs(M[r][col]) > fabs(M[pivot][col])) pivot = r;
        }
        if(fabs(M[pivot][col]) < 1e-14) return false;
        for(int j = 0; j < 5; j++) std::swap(M[col][j], M[pivot][j]);
        for(int r = col + 1; r < 4; r++) {
            double f = M[r][col]/M[col][col];
            for(int j = col; j < 5; j++) M[r][j] -= f*M[col][j];
        }
    }
    for(int i = 3; i >= 0; i--) {
        double v = M[i][4];
        for(int j = i + 1; j < 4; j++) v -= M[i][j]*x[j];
        x[i] = v/M[i][i];
    }
    for(int i = 0; i < 4; i++) x[i] /= scale[i];
    return true;
}

double Median(std::vector<double> v) {
    if(v.empty()) return 0;
    size_t mid = v.size()/2;
    std::nth_element(v.begin(), v.begin() + mid, v.end());
    return v[mid];
}

double Tukey(double r, double c) {
    if(fabs(r) >= c) return 0;
    double u = r/c;
    return (1 - u*u)*(1 - u*u);
}

struct Sample {
    int     feature;
    Point2d p, n;   // on the feature, and its unit normal there; workplane
};

class Fitter {
public:
    const ImageEdges                   &edges;
    const std::vector<ImageFitFeature> &features;
    ImagePlace                          place;

    std::vector<Sample>  samples;
    std::vector<size_t>  firstSample;   // per feature, and one past the last
    std::vector<bool>    use;           // per feature
    std::vector<bool>    tooSmall;      // per feature

    // The place is solved for as a, b and the point of the workplane at
    // this pixel, which keeps the four unknowns from depending on each other
    // much more than they must.
    Point2d              center;
    double               extent;        // pixels from there to the farthest sample

    std::vector<Point2d> measured;      // per sample, in pixels
    std::vector<bool>    hit;           // per sample
    double               sigma;         // spread of the residuals; workplane
    double               normal[4][4];  // of the last step, weighted

    std::vector<Crossing> crossings;
    std::vector<float>    hypotheses;
    // Whether the image is to stay turned as it starts, only moved and
    // scaled; then the scale is solved for along the way a and b point.
    bool                  keepTurn = false;

    Fitter(const ImageEdges &e, const std::vector<ImageFitFeature> &f, const ImagePlace &start)
        : edges(e), features(f), place(start), center(), extent(1), sigma(0), normal() {}

    bool Inside(Point2d px) const {
        return px.x >= 1 && px.y >= 1 && px.x <= edges.width - 1 && px.y <= edges.height - 1;
    }

    // The nearest place, within band pixels along n from px, where a stroke
    // runs along the feature; false if there is none. The edges are looked
    // for farther out than that, so as not to see only one side of a stroke
    // whose middle is within the band.
    bool Nearest(Point2d px, Point2d n, double band, double *found) {
        Across(edges, px, n, band + MAX_STROKE, &crossings);
        Hypotheses(&crossings, edges.darkStrokes, &hypotheses);
        bool any = false;
        for(float h : hypotheses) {
            if(fabs(h) <= band && (!any || fabs(h) < fabs(*found))) {
                *found = h;
                any = true;
            }
        }
        return any;
    }

    void MakeSamples() {
        double s = place.Scale();
        size_t n = features.size();
        use.assign(n, true);
        tooSmall.assign(n, false);

        // How many samples each feature wants, about one every two pixels;
        // then fewer all round if that's too many.
        std::vector<double> want(n, 0);
        double total = 0;
        for(size_t k = 0; k < n; k++) {
            const ImageFitFeature &f = features[k];
            double span;
            if(f.kind == ImageFitFeature::Kind::LINE) {
                span = f.b.Minus(f.a).Magnitude()/s;
            } else {
                double sweep = (f.kind == ImageFitFeature::Kind::CIRCLE) ? 2*PI : f.sweep;
                span = (f.radius/s < 3) ? 0 : f.radius*sweep/s;
            }
            if(span < SMALLEST) {
                tooSmall[k] = true;
                use[k] = false;
                continue;
            }
            want[k] = std::min(360.0, span/2);
            total += want[k];
        }
        double fewer = (total > MOST_SAMPLES) ? MOST_SAMPLES/total : 1;

        firstSample.assign(n + 1, 0);
        for(size_t k = 0; k < n; k++) {
            firstSample[k] = samples.size();
            if(tooSmall[k]) continue;
            const ImageFitFeature &f = features[k];
            if(f.kind == ImageFitFeature::Kind::LINE) {
                // Not right at the ends, where it meets whatever it meets.
                Point2d d = f.b.Minus(f.a);
                double len = d.Magnitude();
                Point2d dir = d.ScaledBy(1/len), nrm = Point2d::From(-dir.y, dir.x);
                double margin = std::min(0.3*len, std::max(0.04*len, 3*s));
                int count = std::max(4, (int)(want[k]*fewer*(len - 2*margin)/len));
                for(int i = 0; i < count; i++) {
                    double t = margin + (len - 2*margin)*(i + 0.5)/count;
                    samples.push_back({ (int)k, f.a.Plus(dir.ScaledBy(t)), nrm });
                }
            } else {
                bool arc = (f.kind == ImageFitFeature::Kind::ARC);
                double from  = arc ? f.from : 0;
                double sweep = arc ? f.sweep : 2*PI;
                double margin = arc ? std::min(0.3*sweep, std::max(0.04*sweep, 3*s/f.radius)) : 0;
                int count = std::max(arc ? 6 : 16,
                                     (int)(want[k]*fewer*(sweep - 2*margin)/sweep));
                for(int i = 0; i < count; i++) {
                    double th = from + margin + (sweep - 2*margin)*(i + 0.5)/count;
                    Point2d nrm = Point2d::From(cos(th), sin(th));
                    samples.push_back({ (int)k, f.center.Plus(nrm.ScaledBy(f.radius)), nrm });
                }
            }
        }
        firstSample[n] = samples.size();
        measured.assign(samples.size(), Point2d::From(0, 0));
        hit.assign(samples.size(), false);

        center = Point2d::From(0, 0);
        for(const Sample &sm : samples) center = center.Plus(place.PixelOf(sm.p));
        if(!samples.empty()) center = center.ScaledBy(1.0/samples.size());
        extent = 1;
        for(const Sample &sm : samples) {
            extent = std::max(extent, place.PixelOf(sm.p).DistanceTo(center));
        }
    }

    // The rough search. Each sample looks a long way either side for strokes
    // that run its way; then, for each of a spread of scales and turns about
    // the middle of the features, each sample votes for the shifts that would
    // put it on one of them, and the most popular shift wins.
    void Coarse(double band) {
        struct Seen {
            Point2d px, n;
            std::vector<float> h;
        };
        size_t stride = std::max((size_t)1, samples.size()/400);
        double dScale = std::max(0.003, std::min(0.02, 3/extent));
        double dTurn  = std::max(0.002, std::min(0.02, 3/extent));
        int scales = std::min(20, (int)ceil(0.06/dScale));
        int turns  = keepTurn ? 0 : std::min(12, (int)ceil(0.035/dTurn));
        double reach = 1.5*band + extent*std::max(scales*dScale, turns*dTurn);

        std::vector<Seen> seen;
        for(size_t k = 0; k < samples.size(); k += stride) {
            if(!use[samples[k].feature]) continue;
            Seen sn;
            sn.px = place.PixelOf(samples[k].p);
            sn.n  = place.PixelDirection(samples[k].n);
            if(!Inside(sn.px)) continue;
            Across(edges, sn.px, sn.n, reach + MAX_STROKE, &crossings);
            Hypotheses(&crossings, edges.darkStrokes, &hypotheses);
            std::sort(hypotheses.begin(), hypotheses.end(),
                      [](float p, float q) { return fabs(p) < fabs(q); });
            if(hypotheses.size() > 8) hypotheses.resize(8);
            if(hypotheses.empty()) continue;
            sn.h = hypotheses;
            seen.push_back(sn);
        }
        if(seen.size() < 3) return;

        const double CELLS = 2;
        int half = (int)ceil(band/CELLS), size = 2*half + 1;
        std::vector<float> votes((size_t)size*size), blurred((size_t)size*size);

        auto vote = [&](double scale, double turn, Point2d *shift) {
            std::fill(votes.begin(), votes.end(), 0.0f);
            double c = cos(turn), s = sin(turn);
            for(const Seen &sn : seen) {
                Point2d r = sn.px.Minus(center);
                Point2d moved = Point2d::From(center.x + scale*(c*r.x - s*r.y),
                                              center.y + scale*(s*r.x + c*r.y));
                double along = sn.n.Dot(moved.Minus(sn.px));
                float w = 1.0f/sn.h.size();
                for(float h : sn.h) {
                    // The shifts t with n.t = h - along.
                    // Stepping along whichever of x and y it runs more
                    // along, by one cell, moves the other by slope cells.
                    double rhs = (h - along)/CELLS;
                    bool steep = fabs(sn.n.x) >= fabs(sn.n.y);
                    double major = steep ? sn.n.x : sn.n.y, minor = steep ? sn.n.y : sn.n.x;
                    double slope = minor/major, other = rhs/major + slope*half + half + 0.5;
                    for(int i = 0; i < size; i++, other -= slope) {
                        int j = (int)floor(other);
                        if(j < 0 || j >= size) continue;
                        votes[steep ? (size_t)i*size + j : (size_t)j*size + i] += w;
                    }
                }
            }
            float best = -1;
            for(int iy = 1; iy < size - 1; iy++) {
                for(int ix = 1; ix < size - 1; ix++) {
                    float sum = 0;
                    for(int dy = -1; dy <= 1; dy++) {
                        for(int dx = -1; dx <= 1; dx++) {
                            sum += votes[(size_t)(iy + dy)*size + ix + dx];
                        }
                    }
                    // Nearer the middle wins a tie.
                    if(sum > best + 1e-4f ||
                       (fabs(sum - best) <= 1e-4f &&
                        (ix - half)*(ix - half) + (iy - half)*(iy - half) <
                        shift->MagSquared()/(CELLS*CELLS))) {
                        best = sum;
                        *shift = Point2d::From((ix - half)*CELLS, (iy - half)*CELLS);
                    }
                }
            }
            return best;
        };

        struct Tried {
            double scale, turn, score;
            Point2d shift;
        };
        std::vector<Tried> tried;
        for(int i = 0; i <= 2*scales; i++) {
            // From the scale it has now outward, so the nearer one wins a tie.
            int k = (i % 2 == 0) ? i/2 : -(i + 1)/2;
            Tried t = { 1 + k*dScale, 0, 0, Point2d::From(0, 0) };
            t.score = vote(t.scale, t.turn, &t.shift);
            tried.push_back(t);
        }
        std::stable_sort(tried.begin(), tried.end(),
                         [](const Tried &p, const Tried &q) { return p.score > q.score; });
        std::vector<Tried> turned;
        for(size_t i = 0; i < std::min((size_t)3, tried.size()); i++) {
            for(int j = 1; j <= 2*turns; j++) {
                int k = (j % 2 == 0) ? j/2 : -(j + 1)/2;
                Tried t = { tried[i].scale, k*dTurn, 0, Point2d::From(0, 0) };
                t.score = vote(t.scale, t.turn, &t.shift);
                turned.push_back(t);
            }
        }
        Tried best = tried[0];
        for(const Tried &t : turned) {
            if(t.score > best.score + 1e-4) best = t;
        }

        // That maps where the image now has each feature to where it really
        // has it; so a point of the image belongs at the place of the pixel
        // that maps to it.
        auto back = [&](Point2d q) {
            Point2d r = q.Minus(best.shift).Minus(center);
            double c = cos(-best.turn), s = sin(-best.turn);
            return Point2d::From(center.x + (c*r.x - s*r.y)/best.scale,
                                 center.y + (s*r.x + c*r.y)/best.scale);
        };
        Point2d px1 = center, px2 = center.Plus(Point2d::From(extent, 0));
        place = ImagePlace::Through(px1, place.At(back(px1)), px2, place.At(back(px2)));
    }

    void Measure(double band) {
        for(size_t k = 0; k < samples.size(); k++) {
            hit[k] = false;
            const Sample &sm = samples[k];
            if(!use[sm.feature]) continue;
            Point2d px = place.PixelOf(sm.p);
            if(!Inside(px)) continue;
            Point2d n = place.PixelDirection(sm.n);
            double h = 0;
            if(Nearest(px, n, band, &h)) {
                measured[k] = px.Plus(n.ScaledBy(h));
                hit[k] = true;
            }
        }
    }

    // How far a sample's measured point is from its feature, on the
    // workplane, under place pl; and that residual's derivatives by a, b,
    // and the point at the center.
    double Residual(size_t k, const ImagePlace &pl, double J[4]) const {
        const Sample &sm = samples[k];
        const ImageFitFeature &f = features[sm.feature];
        Point2d px = measured[k], p = pl.At(px), g;
        double r;
        if(f.kind == ImageFitFeature::Kind::LINE) {
            g = sm.n;
            r = g.Dot(p.Minus(sm.p));
        } else {
            Point2d d = p.Minus(f.center);
            double len = d.Magnitude();
            g = (len > 0) ? d.ScaledBy(1/len) : sm.n;
            r = len - f.radius;
        }
        double x = px.x - center.x, y = px.y - center.y;
        J[0] = g.x*x - g.y*y;
        J[1] = g.x*y + g.y*x;
        J[2] = g.x;
        J[3] = g.y;
        return r;
    }

    // Least squares, reweighted each time round so that samples far off
    // count for less, and those very far off not at all.
    bool Solve(int iterations, double *moved) {
        *moved = 0;
        std::vector<double> r(samples.size(), 0), absr;
        double J[4];
        for(int it = 0; it < iterations; it++) {
            absr.clear();
            for(size_t k = 0; k < samples.size(); k++) {
                if(!hit[k]) continue;
                r[k] = Residual(k, place, J);
                absr.push_back(fabs(r[k]));
            }
            if(absr.size() < 4) return false;
            sigma = std::max(1.4826*Median(absr), 0.05*place.Scale());
            double c = 4.685*sigma;

            double A[4][4] = {}, g[4] = {};
            double weight = 0;
            // Kept turned, a and b only change together, in proportion, so
            // as the scale along the way they point; the second unknown isn't
            // one, and stays put.
            double ua = 0, ub = 0;
            if(keepTurn) {
                ua = place.a/place.Scale();
                ub = place.b/place.Scale();
                A[1][1] = 1;
            }
            for(size_t k = 0; k < samples.size(); k++) {
                if(!hit[k]) continue;
                double w = Tukey(r[k], c);
                if(w == 0) continue;
                Residual(k, place, J);
                if(keepTurn) {
                    J[0] = J[0]*ua + J[1]*ub;
                    J[1] = 0;
                }
                for(int i = 0; i < 4; i++) {
                    for(int j = 0; j < 4; j++) A[i][j] += w*J[i]*J[j];
                    g[i] -= w*J[i]*r[k];
                }
                weight += w;
            }
            if(weight < 4) return false;
            memcpy(normal, A, sizeof(A));

            double d[4];
            if(!Solve4(A, g, d)) return false;

            // The point at the center moves by d[2], d[3]; and the turn and
            // scale, by d[0], d[1], move the samples farthest out by up to
            // this much more.
            Point2d at = place.At(center);
            if(keepTurn) {
                place.a += d[0]*ua;
                place.b += d[0]*ub;
                d[1] = 0;
            } else {
                place.a += d[0];
                place.b += d[1];
            }
            at = at.Plus(Point2d::From(d[2], d[3]));
            place.tx = at.x - (place.a*center.x + place.b*center.y);
            place.ty = at.y - (place.b*center.x - place.a*center.y);

            double step = (hypot(d[2], d[3]) + extent*hypot(d[0], d[1]))/place.Scale();
            *moved += step;
            if(step < 0.002) break;
        }
        return true;
    }

    // Least squares, starting from a band so many pixels wide, and
    // narrowing it as the fit improves.
    bool Refine(double band) {
        bool any = false;
        for(int round = 0; round < 12; round++) {
            Measure(band);
            double moved;
            if(!Solve(6, &moved)) return any;
            any = true;
            double next = std::max(2.5, std::min(band, 4*sigma/place.Scale() + moved));
            if(moved < 0.01 && next >= band - 1e-6) break;
            band = next;
        }
        return any;
    }

    // Looks for one feature on its own, allowing it to be somewhat off from
    // where the fit puts it: a line may be shifted and turned, a circle or
    // arc may be shifted and have another radius. Says what fraction of its
    // samples within the image land on a stroke, and how far it is off; and,
    // if asked, the feature where it was found. A line can be kept turned
    // the way it is, and only shifted.
    double Alone(size_t k, double band, double tolerance, ImageFitFeatureResult *res,
                 bool keepTurn = false, ImageFitFeature *found = NULL) {
        const ImageFitFeature &f = features[k];
        double s = place.Scale();
        struct Seen { Point2d px, n; double t, h; bool hit; };
        std::vector<Seen> seen;
        for(size_t i = firstSample[k]; i < firstSample[k + 1]; i++) {
            Point2d px = place.PixelOf(samples[i].p);
            if(!Inside(px)) continue;
            seen.push_back({ px, place.PixelDirection(samples[i].n), 0, 0, false });
        }
        if(seen.empty()) return 0;

        double spread = 0.3;
        if(f.kind == ImageFitFeature::Kind::LINE) {
            // Offsets along the normal, as c0 + c1 t, with t along the line
            // in pixels from its middle.
            Point2d a = place.PixelOf(f.a), b = place.PixelOf(f.b);
            Point2d mid = a.Plus(b).ScaledBy(0.5), dir = b.Minus(a).WithMagnitude(1);
            double halfLen = a.DistanceTo(b)/2;
            for(Seen &sn : seen) sn.t = sn.px.Minus(mid).Dot(dir);
            double c0 = 0, c1 = 0;
            for(int round = 0; round < 3; round++) {
                double look = (round == 0) ? band : std::max(2.5, 3*spread);
                for(Seen &sn : seen) {
                    double model = c0 + c1*sn.t, h = 0;
                    sn.hit = Nearest(sn.px.Plus(sn.n.ScaledBy(model)), sn.n, look, &h);
                    sn.h = model + h;
                }
                for(int it = 0; it < 4; it++) {
                    std::vector<double> absr;
                    for(Seen &sn : seen) if(sn.hit) absr.push_back(fabs(sn.h - c0 - c1*sn.t));
                    if(absr.size() < 3) return 0;
                    spread = std::max(0.3, 1.4826*Median(absr));
                    double S = 0, St = 0, Stt = 0, Sh = 0, Sth = 0;
                    for(Seen &sn : seen) {
                        if(!sn.hit) continue;
                        double w = Tukey(sn.h - c0 - c1*sn.t, 4.685*spread);
                        S += w; St += w*sn.t; Stt += w*sn.t*sn.t;
                        Sh += w*sn.h; Sth += w*sn.t*sn.h;
                    }
                    if(keepTurn) {
                        if(S < 2) break;
                        c0 = Sh/S;
                        continue;
                    }
                    double det = S*Stt - St*St;
                    if(S < 2 || fabs(det) < 1e-12) break;
                    c0 = (Stt*Sh - St*Sth)/det;
                    c1 = (S*Sth - St*Sh)/det;
                }
            }
            int on = 0;
            for(Seen &sn : seen) {
                if(sn.hit && fabs(sn.h - c0 - c1*sn.t) <= tolerance) on++;
            }
            res->centerMiss = res->radiusMiss = 0;
            res->miss = (fabs(c0) + fabs(c1)*halfLen)*s;
            if(found) {
                Point2d n = seen[0].n;
                *found = f;
                found->a = place.At(a.Plus(n.ScaledBy(c0 - c1*halfLen)));
                found->b = place.At(b.Plus(n.ScaledBy(c0 + c1*halfLen)));
            }
            return (double)on/seen.size();
        }

        // A circle, by Gauss-Newton on the distances of the measured points
        // from it.
        Point2d c0 = place.PixelOf(f.center), c = c0;
        double r0 = f.radius/s, r = r0;
        std::vector<Point2d> pts(seen.size());
        for(int round = 0; round < 3; round++) {
            double look = (round == 0) ? band : std::max(2.5, 3*spread);
            for(size_t i = 0; i < seen.size(); i++) {
                Seen &sn = seen[i];
                Point2d along = c.Plus(sn.n.ScaledBy(r));
                double h = 0;
                sn.hit = Nearest(along, sn.n, look, &h);
                pts[i] = along.Plus(sn.n.ScaledBy(h));
            }
            for(int it = 0; it < 6; it++) {
                std::vector<double> absr;
                for(size_t i = 0; i < seen.size(); i++) {
                    if(seen[i].hit) absr.push_back(fabs(pts[i].DistanceTo(c) - r));
                }
                if(absr.size() < 4) return 0;
                spread = std::max(0.3, 1.4826*Median(absr));
                double A[3][3] = {}, g[3] = {};
                for(size_t i = 0; i < seen.size(); i++) {
                    if(!seen[i].hit) continue;
                    Point2d d = pts[i].Minus(c);
                    double len = d.Magnitude();
                    if(len <= 0) continue;
                    double e = len - r, w = Tukey(e, 4.685*spread);
                    double J[3] = { -d.x/len, -d.y/len, -1 };
                    for(int p = 0; p < 3; p++) {
                        for(int q = 0; q < 3; q++) A[p][q] += w*J[p]*J[q];
                        g[p] -= w*J[p]*e;
                    }
                }
                // Three by three, by Cramer's rule.
                double det = A[0][0]*(A[1][1]*A[2][2] - A[1][2]*A[2][1])
                           - A[0][1]*(A[1][0]*A[2][2] - A[1][2]*A[2][0])
                           + A[0][2]*(A[1][0]*A[2][1] - A[1][1]*A[2][0]);
                if(fabs(det) < 1e-12) break;
                double x[3];
                for(int col = 0; col < 3; col++) {
                    double M[3][3];
                    memcpy(M, A, sizeof(M));
                    for(int p = 0; p < 3; p++) M[p][col] = g[p];
                    x[col] = (M[0][0]*(M[1][1]*M[2][2] - M[1][2]*M[2][1])
                            - M[0][1]*(M[1][0]*M[2][2] - M[1][2]*M[2][0])
                            + M[0][2]*(M[1][0]*M[2][1] - M[1][1]*M[2][0]))/det;
                }
                c = c.Plus(Point2d::From(x[0], x[1]));
                r += x[2];
                if(r <= 0) return 0;
                if(hypot(x[0], x[1]) + fabs(x[2]) < 1e-3) break;
            }
        }
        int on = 0;
        for(size_t i = 0; i < seen.size(); i++) {
            if(seen[i].hit && fabs(pts[i].DistanceTo(c) - r) <= tolerance) on++;
        }
        res->centerMiss = c.DistanceTo(c0)*s;
        res->radiusMiss = fabs(r - r0)*s;
        if(f.kind == ImageFitFeature::Kind::CIRCLE) {
            res->miss = res->centerMiss + res->radiusMiss;
        } else {
            // Over only part of a circle, a shift of the center and a change
            // of radius can nearly cancel; what counts is how far apart the
            // two arcs get, over the arc.
            res->miss = 0;
            for(const Seen &sn : seen) {
                double apart = c.Minus(c0).Dot(sn.n) + (r - r0);
                res->miss = std::max(res->miss, fabs(apart)*s);
            }
        }
        if(found) {
            *found = f;
            found->center = place.At(c);
            found->radius = r*s;
        }
        return (double)on/seen.size();
    }

    // Judges each feature; true if which ones the fit should use changed.
    bool Judge(std::vector<ImageFitFeatureResult> *results, double wide) {
        double sigmaPx = std::max(0.3, sigma/place.Scale());
        double narrow = std::max(2.5, 3*sigmaPx), tolerance = std::max(1.5, 2.5*sigmaPx);
        bool changed = false;
        for(size_t k = 0; k < features.size(); k++) {
            ImageFitFeatureResult &res = (*results)[k];
            res = {};
            if(tooSmall[k]) {
                res.found = ImageFitFeatureResult::Found::TOO_SMALL;
                continue;
            }
            size_t inside = 0, count = firstSample[k + 1] - firstSample[k];
            for(size_t i = firstSample[k]; i < firstSample[k + 1]; i++) {
                if(Inside(place.PixelOf(samples[i].p))) inside++;
            }
            bool usable = false;
            if(2*inside < count) {
                res.found = ImageFitFeatureResult::Found::OUTSIDE;
            } else if(Alone(k, narrow, tolerance, &res) >= 0.6) {
                res.found = ImageFitFeatureResult::Found::MATCHED;
                usable = true;
            } else if(Alone(k, wide, tolerance, &res) >= 0.6) {
                res.found = ImageFitFeatureResult::Found::OFF;
            } else {
                res.found = ImageFitFeatureResult::Found::NOT_FOUND;
                res.miss = res.centerMiss = res.radiusMiss = 0;
            }
            if(usable != use[k]) changed = true;
            use[k] = usable;
        }
        return changed;
    }

    // How well the matched features pin the image down: how far, in pixels,
    // its position could be off, and how far the turn and scale could move
    // the farthest features; from the inverse of the last normal equations.
    void Uncertainty(double *position, double *turnAndScale) const {
        double cov[4][4];
        for(int col = 0; col < 4; col++) {
            double e[4] = {}, x[4] = {};
            e[col] = 1;
            if(!Solve4(normal, e, x)) {
                *position = *turnAndScale = 1e30;
                return;
            }
            for(int row = 0; row < 4; row++) cov[row][col] = x[row];
        }
        double s = place.Scale(), var = sigma*sigma;
        *position     = sqrt(std::max(0.0, var*(cov[2][2] + cov[3][3])))/s;
        // Kept turned, only the scale.
        double spread = keepTurn ? cov[0][0] : cov[0][0] + cov[1][1];
        *turnAndScale = extent*sqrt(std::max(0.0, var*spread))/s;
    }
};

} // namespace

void ForgetImageEdges() {
    edgeCache.clear();
}

bool SnapToImage(const std::shared_ptr<Pixmap> &pixmap, const ImagePlace &place,
                 const ImageFitFeature &drawn, double band, bool keepTurn,
                 ImageFitFeature *snapped) {
    if(!pixmap || pixmap->width < 3 || pixmap->height < 3 || !(place.Scale() > 0)) {
        return false;
    }
    std::shared_ptr<ImageEdges> edges = EdgesOf(pixmap);
    std::vector<ImageFitFeature> one = { drawn };
    Fitter fit(*edges, one, place);
    fit.MakeSamples();
    if(fit.tooSmall[0]) return false;

    // Most of what's drawn must be over the image, and most of that must
    // land on a stroke, as when fitting the image.
    size_t inside = 0, count = fit.samples.size();
    for(const Sample &sm : fit.samples) {
        if(fit.Inside(place.PixelOf(sm.p))) inside++;
    }
    if(count == 0 || 2*inside < count) return false;
    ImageFitFeatureResult res = {};
    return fit.Alone(0, band, /*tolerance=*/1.5, &res, keepTurn, snapped) >= 0.6;
}

bool ImageStrokeEnd(const std::shared_ptr<Pixmap> &pixmap, const ImagePlace &place,
                    Point2d end, Point2d inward, double band, Point2d *found) {
    if(!pixmap || pixmap->width < 3 || pixmap->height < 3 || !(place.Scale() > 0)) {
        return false;
    }
    std::shared_ptr<ImageEdges> edges = EdgesOf(pixmap);
    std::vector<ImageFitFeature> none;
    Fitter fit(*edges, none, place);

    // Along the line, in half pixels from the end, outward; whether the
    // stroke is there, at each.
    Point2d at = place.PixelOf(end), out = place.PixelDirection(inward).ScaledBy(-1);
    Point2d n = Point2d::From(-out.y, out.x);
    const double STEP = 0.5;
    int steps = (int)ceil(band/STEP);
    std::vector<bool> there(2*steps + 1);
    for(int i = -steps; i <= steps; i++) {
        Point2d p = at.Plus(out.ScaledBy(i*STEP));
        double h;
        there[i + steps] = fit.Inside(p) && fit.Nearest(p, n, 1.5, &h);
    }

    // Where it stops: there for a pixel and a half before, and not for two
    // after; the nearest such place to the end.
    const int BEFORE = 3, AFTER = 4;
    int best = INT_MAX;
    for(int i = BEFORE - 1; i + AFTER < (int)there.size(); i++) {
        bool stops = true;
        for(int j = 0; j < BEFORE && stops; j++) stops = there[i - j];
        for(int j = 1; j <= AFTER && stops; j++) stops = !there[i + j];
        if(stops && abs(i - steps) < abs(best - steps)) best = i;
    }
    if(best == INT_MAX) return false;
    *found = place.At(at.Plus(out.ScaledBy((best - steps + 0.5)*STEP)));
    return true;
}

ImageFitResult FitImage(const std::shared_ptr<Pixmap> &pixmap,
                        const std::vector<ImageFitFeature> &features,
                        const ImagePlace &start, bool keepTurn) {
    auto began = std::chrono::steady_clock::now();
    ImageFitResult result = {};
    result.place = start;
    result.features.resize(features.size());
    auto finish = [&]() {
        result.milliseconds = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - began).count();
        return result;
    };

    if(!pixmap || pixmap->width < 3 || pixmap->height < 3) {
        result.why = "the image's file isn't loaded";
        return finish();
    }
    if(!(start.Scale() > 0)) {
        result.why = "the image has no size";
        return finish();
    }

    std::shared_ptr<ImageEdges> edges = EdgesOf(pixmap);
    Fitter fit(*edges, features, start);
    fit.keepTurn = keepTurn;
    fit.MakeSamples();
    if(fit.samples.empty()) {
        for(size_t k = 0; k < features.size(); k++) {
            result.features[k].found = ImageFitFeatureResult::Found::TOO_SMALL;
        }
        result.why = "there are no lines, circles or arcs big enough to look for";
        return finish();
    }

    // A rough placement can be off by a few percent of the image's size.
    double wide = std::max(12.0, std::min(100.0,
                    0.04*std::max(edges->width, edges->height)));
    fit.Coarse(wide);
    bool solved = fit.Refine(std::max(6.0, 4 + 0.5*fit.extent*0.003));

    // Fit to just the features that are where the fit puts them, and judge
    // again, until that settles.
    bool judged = false;
    for(int round = 0; solved && round < 4; round++) {
        judged = true;
        if(!fit.Judge(&result.features, wide)) break;
        int using_ = 0;
        for(bool u : fit.use) using_ += u ? 1 : 0;
        if(using_ < 2) break;
        solved = fit.Refine(2.5 + 4*fit.sigma/fit.place.Scale());
        judged = false;
    }
    if(solved && !judged) fit.Judge(&result.features, wide);
    if(!solved) {
        fit.place = start;
        fit.Judge(&result.features, wide);
    }

    std::vector<double> misses;
    for(const ImageFitFeatureResult &res : result.features) {
        if(res.found == ImageFitFeatureResult::Found::MATCHED) misses.push_back(res.miss);
    }
    result.matched = (int)misses.size();
    if(!solved || result.matched < 2) {
        result.place = start;
        result.why = ssprintf("only %d of the sketch's features could be found in the image",
                              result.matched);
        return finish();
    }

    result.ok      = true;
    result.place   = fit.place;
    result.typical = Median(misses);
    result.worst   = *std::max_element(misses.begin(), misses.end());

    double position, turnAndScale;
    fit.Uncertainty(&position, &turnAndScale);
    if(position > 1 && turnAndScale > 1) {
        result.unsure   = true;
        result.unsureOf = "its position, turn or scale";
    } else if(position > 1) {
        result.unsure   = true;
        result.unsureOf = "its position";
    } else if(turnAndScale > 1) {
        result.unsure   = true;
        result.unsureOf = keepTurn ? "its scale" : "its turn or scale";
    }
    return finish();
}

}
