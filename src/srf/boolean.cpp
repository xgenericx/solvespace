//-----------------------------------------------------------------------------
// Top-level functions to compute the Boolean union, difference or intersection
// between two shells of rational polynomial surfaces.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

static int I;

void SShell::MakeFromUnionOf(SShell *a, SShell *b) {
    MakeFromBoolean(a, b, SSurface::CombineAs::UNION);
}

void SShell::MakeFromDifferenceOf(SShell *a, SShell *b) {
    MakeFromBoolean(a, b, SSurface::CombineAs::DIFFERENCE);
}

void SShell::MakeFromIntersectionOf(SShell *a, SShell *b) {
    MakeFromBoolean(a, b, SSurface::CombineAs::INTERSECTION);
}

// Boxes apart by more than this can't be found to meet by any test of the
// boxes, which are all to within LENGTH_EPS.
static const double BOX_APART = 100 * LENGTH_EPS;

static bool BoxesApart(Vector amax, Vector amin, Vector bmax, Vector bmin,
                       double apart = BOX_APART) {
    return amax.x < bmin.x - apart || amin.x > bmax.x + apart ||
           amax.y < bmin.y - apart || amin.y > bmax.y + apart ||
           amax.z < bmin.z - apart || amin.z > bmax.z + apart;
}

static bool Finite(Vector v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// Whether the line through p, along d, could come within apart of the box: by
// where along it it's within apart of each pair of its sides, if anywhere.
static bool LineMayMeet(Vector bmax, Vector bmin, Vector p, Vector d, double apart) {
    double t0 = -VERY_POSITIVE, t1 = VERY_POSITIVE;
    for(int i = 0; i < 3; i++) {
        double lo = bmin.Element(i) - apart, hi = bmax.Element(i) + apart,
               pi = p.Element(i), di = d.Element(i);
        if(di == 0) {
            if(pi < lo || pi > hi) return false;
            continue;
        }
        double ta = (lo - pi) / di, tb = (hi - pi) / di;
        if(ta > tb) std::swap(ta, tb);
        t0 = std::max(t0, ta);
        t1 = std::min(t1, tb);
        if(t0 > t1) return false;
    }
    return true;
}

void SBoxTree::Clear() {
    nodes.clear();
    order.clear();
}

void SBoxTree::Build(const std::vector<Vector> &max, const std::vector<Vector> &min) {
    Clear();
    int n = (int)max.size();
    if(n == 0) return;
    for(int i = 0; i < n; i++) order.push_back(i);
    std::vector<Vector> mid(n);
    for(int i = 0; i < n; i++) {
        mid[i] = (max[i].Plus(min[i])).ScaledBy(0.5);
        if(!Finite(mid[i])) mid[i] = Vector::From(0, 0, 0);
    }
    // Each node of those from first, as many as count: the box round them all,
    // and below it, the half nearer the least of them across the way their
    // middles spread most, and the half nearer the most; down to a few.
    std::function<int(int, int)> build = [&](int first, int count) {
        Node nd = {};
        nd.max = Vector::From(VERY_NEGATIVE, VERY_NEGATIVE, VERY_NEGATIVE);
        nd.min = Vector::From(VERY_POSITIVE, VERY_POSITIVE, VERY_POSITIVE);
        Vector mmax = nd.max, mmin = nd.min;
        for(int k = first; k < first + count; k++) {
            int i = order[k];
            nd.max = Vector::From(std::max(nd.max.x, max[i].x), std::max(nd.max.y, max[i].y),
                                  std::max(nd.max.z, max[i].z));
            nd.min = Vector::From(std::min(nd.min.x, min[i].x), std::min(nd.min.y, min[i].y),
                                  std::min(nd.min.z, min[i].z));
            mid[i].MakeMaxMin(&mmax, &mmin);
        }
        int at = (int)nodes.size();
        nodes.push_back(nd);
        if(count <= 4) {
            nodes[at].first = first;
            nodes[at].count = count;
            return at;
        }
        Vector spread = mmax.Minus(mmin);
        int axis = (spread.x >= spread.y && spread.x >= spread.z) ? 0 :
                   (spread.y >= spread.z) ? 1 : 2;
        int half = count / 2;
        std::nth_element(order.begin() + first, order.begin() + first + half,
                         order.begin() + first + count, [&](int i, int j) {
            return mid[i].Element(axis) < mid[j].Element(axis);
        });
        int below0 = build(first, half);
        int below1 = build(first + half, count - half);
        nodes[at].count = 0;
        nodes[at].below[0] = below0;
        nodes[at].below[1] = below1;
        return at;
    };
    build(0, n);
}

void SBoxTree::NearBox(Vector max, Vector min, double apart, std::vector<int> *near) const {
    near->clear();
    if(nodes.empty()) return;
    std::vector<int> stack = { 0 };
    while(!stack.empty()) {
        const Node &nd = nodes[stack.back()];
        stack.pop_back();
        if(BoxesApart(nd.max, nd.min, max, min, apart)) continue;
        if(nd.count > 0) {
            near->insert(near->end(), order.begin() + nd.first,
                         order.begin() + nd.first + nd.count);
        } else {
            stack.push_back(nd.below[0]);
            stack.push_back(nd.below[1]);
        }
    }
    std::sort(near->begin(), near->end());
}

void SBoxTree::NearLine(Vector a, Vector b, double apart, std::vector<int> *near) const {
    near->clear();
    Vector d = b.Minus(a);
    if(!Finite(a) || !Finite(d) || !(d.Magnitude() > 1e-100)) {
        *near = order;
        std::sort(near->begin(), near->end());
        return;
    }
    if(nodes.empty()) return;
    std::vector<int> stack = { 0 };
    while(!stack.empty()) {
        const Node &nd = nodes[stack.back()];
        stack.pop_back();
        if(!LineMayMeet(nd.max, nd.min, a, d, apart)) continue;
        if(nd.count > 0) {
            near->insert(near->end(), order.begin() + nd.first,
                         order.begin() + nd.first + nd.count);
        } else {
            stack.push_back(nd.below[0]);
            stack.push_back(nd.below[1]);
        }
    }
    std::sort(near->begin(), near->end());
}

void SShell::FindBoundingBoxes() {
    boxMax.assign(surface.n, Vector{});
    boxMin.assign(surface.n, Vector{});
    trimEnds.clear();
    for(int i = 0; i < surface.n; i++) {
        const SSurface &ss = surface[i];
        ss.GetAxisAlignedBounding(&boxMax[i], &boxMin[i]);
        for(const STrimBy &stb : ss.trim) {
            trimEnds.push_back(stb.start);
            trimEnds.push_back(stb.finish);
        }
    }
    boxTree.Build(boxMax, boxMin);
    trimTree.Build(trimEnds, trimEnds);
}

void SShell::ForgetBoundingBoxes() {
    boxMax.clear();
    boxMin.clear();
    trimEnds.clear();
    boxTree.Clear();
    trimTree.Clear();
}

bool SShell::HasBoundingBoxes() const {
    return surface.n > 0 && boxMax.size() == (size_t)surface.n;
}

static void AllOf(int n, std::vector<int> *near) {
    near->clear();
    for(int i = 0; i < n; i++) near->push_back(i);
}

void SShell::SurfacesNearBox(Vector max, Vector min, std::vector<int> *near) {
    if(HasBoundingBoxes()) {
        boxTree.NearBox(max, min, BOX_APART, near);
        return;
    }
    near->clear();
    for(int i = 0; i < surface.n; i++) {
        Vector smax, smin;
        surface[i].GetAxisAlignedBounding(&smax, &smin);
        if(BoxesApart(smax, smin, max, min)) continue;
        near->push_back(i);
    }
}

void SShell::TrimEndsNearBox(Vector max, Vector min, std::vector<int> *near) {
    trimTree.NearBox(max, min, BOX_APART, near);
}

void SShell::SurfacesNearLine(Vector a, Vector b, bool asSegment, std::vector<int> *near) {
    // A segment, or a line, that's not all somewhere, or that has no length,
    // could be found to meet any of them.
    if(!HasBoundingBoxes() || !Finite(a) || !Finite(b) ||
       !((b.Minus(a)).Magnitude() > 1e-100)) {
        AllOf(surface.n, near);
        return;
    }
    if(asSegment) {
        Vector smax = a, smin = a;
        b.MakeMaxMin(&smax, &smin);
        boxTree.NearBox(smax, smin, BOX_APART, near);
    } else {
        boxTree.NearLine(a, b, BOX_APART, near);
    }
}

// Each exact curve made since this was last done, by where it starts, to be
// looked for by that; as must be done before the curves are looked for from
// many threads at once, which then only look.
void SShell::FileExactCurves() {
    for(; exactFiled < curve.n; exactFiled++) {
        const SCurve &sc = curve[exactFiled];
        if(sc.isExact) exactStarts.Add(sc.exact.ctrl[0], exactFiled);
    }
}

// The first exact curve made so far, in order, that is the given one, either
// way round; as looking through all of them in order would find.
SCurve *SShell::ExactCurveLike(SBezier *sb, bool *backwards) {
    FileExactCurves();
    SBezier sbrev = *sb;
    sbrev.Reverse();
    auto like = [&](int i) {
        SCurve *se = &curve[i];
        return se->isExact && (sb->Equals(&(se->exact)) || sbrev.Equals(&(se->exact)));
    };
    int i = exactStarts.First(sb->ctrl[0], 0, like),
        j = exactStarts.First(sbrev.ctrl[0], 0, like);
    int k = (i < 0) ? j : (j < 0) ? i : std::min(i, j);
    if(k < 0) return NULL;
    SCurve *se = &curve[k];
    *backwards = !sb->Equals(&(se->exact));
    return se;
}

void SCurve::GetAxisAlignedBounding(Vector *ptMax, Vector *ptMin) const {
    *ptMax = {VERY_NEGATIVE, VERY_NEGATIVE, VERY_NEGATIVE};
    *ptMin = {VERY_POSITIVE, VERY_POSITIVE, VERY_POSITIVE};

    for(int i = 0; i <= exact.deg; i++) {
        exact.ctrl[i].MakeMaxMin(ptMax, ptMin);
    }
}

// We will be inserting other curve vertices into our curves to split them.
// This is helpful when curved surfaces become tangent along a trim and the
// usual tests for curve-surface intersection don't split the curve at a vertex.
// This is faster than the previous version that split at surface corners and
// handles more buggy cases. It's not clear this is the best way but it works ok.
static void FindVertsOnCurve(List<SInter> *l, const SCurve *curve, SShell *sh) {

    Vector amax, amin;
    curve->GetAxisAlignedBounding(&amax, &amin);

    // The vertices of the shell are the endpoints of its trims, not the
    // endpoints of its curves: an exact intersection curve may extend past
    // the real geometry on both sides (e.g. out to the padded bounds of a
    // surface that got enlarged by SShell::MergeCoincidentSurfaces()), and
    // splitting some other curve at such a phantom point--which is not a
    // vertex of the trims adjacent across that other curve--produces
    // T-junctions and naked edges in the triangulated shell (issue #1452).
    auto look = [&](Vector pt) {
        if(pt.OutsideAndNotOn(amax, amin)) return;

        double t;
        curve->exact.ClosestPointTo(pt, &t, /*mustConverge=*/false);
        double d = pt.Minus(curve->exact.PointAt(t)).Magnitude();
        if((t > LENGTH_EPS) && (t < (1.0 - LENGTH_EPS)) && (d < LENGTH_EPS)) {
            SInter inter = {};
            inter.p = pt;
            l->Add(&inter);
        }
    };
    if(sh->HasBoundingBoxes()) {
        // In the same order, but only those near the curve's box, which are
        // all that aren't outside it.
        std::vector<int> near;
        sh->TrimEndsNearBox(amax, amin, &near);
        for(int k : near) look(sh->trimEnds[k]);
        return;
    }
    for(const SSurface &ss : sh->surface) {
        for(const STrimBy &stb : ss.trim) {
            look(stb.start);
            look(stb.finish);
        }
    }
}

//-----------------------------------------------------------------------------
// Take our original pwl curve. Wherever an edge intersects a surface within
// either agnstA or agnstB, split the piecewise linear element. Then refine
// the intersection so that it lies on all three relevant surfaces: the
// intersecting surface, srfA, and srfB. (So the pwl curve should lie at
// the intersection of srfA and srfB.) Return a new pwl curve with everything
// split.
//-----------------------------------------------------------------------------
SCurve SCurve::MakeCopySplitAgainst(SShell *agnstA, SShell *agnstB,
                                    SSurface *srfA, SSurface *srfB) const
{
    SCurve ret;
    ret = *this;
    ret.pts = {};

    // First find any vertex that lies on our curve.
    List<SInter> vertpts = {};
    if(isExact) {
        if(agnstA)
            FindVertsOnCurve(&vertpts, this, agnstA);
        if(agnstB)
            FindVertsOnCurve(&vertpts, this, agnstB);
    }
    
    // The surfaces of each shell that a piece of the curve could meet: those
    // whose boxes come near the curve's box, found once for all its pieces;
    // a piece that has no length, or no place, could meet any.
    Vector cmax = {VERY_NEGATIVE, VERY_NEGATIVE, VERY_NEGATIVE},
           cmin = {VERY_POSITIVE, VERY_POSITIVE, VERY_POSITIVE};
    bool finite = true;
    for(const SCurvePt &pt : pts) {
        finite = finite && std::isfinite(pt.p.x) && std::isfinite(pt.p.y) &&
                           std::isfinite(pt.p.z);
        pt.p.MakeMaxMin(&cmax, &cmin);
    }
    std::vector<int> nearA, nearB;
    if(finite) {
        if(agnstA) agnstA->SurfacesNearBox(cmax, cmin, &nearA);
        if(agnstB) agnstB->SurfacesNearBox(cmax, cmin, &nearB);
    }

    const SCurvePt *p = pts.First();
    ssassert(p != NULL, "Cannot split an empty curve");
    SCurvePt prev = *p;
    ret.pts.Add(p);
    p = pts.NextAfter(p);

    for(; p; p = pts.NextAfter(p)) {
        List<SInter> il = {};

        // Find all the intersections with the two passed shells
        bool cull = finite && ((p->p).Minus(prev.p)).Magnitude() > 1e-100;
        if(agnstA)
            agnstA->AllPointsIntersecting(prev.p, p->p, &il,
                /*asSegment=*/true, /*trimmed=*/false, /*inclTangent=*/true,
                cull ? &nearA : NULL);
        if(agnstB)
            agnstB->AllPointsIntersecting(prev.p, p->p, &il,
                /*asSegment=*/true, /*trimmed=*/false, /*inclTangent=*/true,
                cull ? &nearB : NULL);

        if(!il.IsEmpty()) {
            // The intersections were generated by intersecting the pwl
            // edge against a surface; so they must be refined to lie
            // exactly on the original curve.
            il.ClearTags();
            SInter *pi;
            for(pi = il.First(); pi; pi = il.NextAfter(pi)) {
                if(pi->srf == srfA || pi->srf == srfB) {
                    // The edge certainly intersects the surfaces that it
                    // trims (at its endpoints), but those ones don't count.
                    // They are culled later, but no sense calculating them
                    // and they will cause numerical problems (since two
                    // of the three surfaces they're refined to lie on will
                    // be identical, so the matrix will be singular).
                    pi->tag = 1;
                    continue;
                }

                Point2d puv;
                (pi->srf)->ClosestPointTo(pi->p, &puv, /*mustConverge=*/false);

                // Split the edge if the intersection lies within the surface's
                // trim curves, or within the chord tol of the trim curve; want
                // some slop if points are close to edge and pwl is too coarse,
                // and it doesn't hurt to split unnecessarily.
                Point2d dummy = { 0, 0 };
                SBspUv::Class c = (pi->srf->bsp) ? pi->srf->bsp->ClassifyPoint(puv, dummy, pi->srf) : SBspUv::Class::OUTSIDE;
                if(c == SBspUv::Class::OUTSIDE) {
                    double d = VERY_POSITIVE;
                    if(pi->srf->bsp) d = pi->srf->bsp->MinimumDistanceToEdge(puv, pi->srf);
                    if(d > SS.ChordTolMm()) {
                        pi->tag = 1;
                        continue;
                    }
                }

                // We're keeping the intersection, so actually refine it. Finding the intersection
                // to within EPS is important to match the ends of different chopped trim curves.
                // The general 3-surface intersection fails to refine for trims where surfaces
                // are tangent at the curve, but those trims are usually exact, so…
                if(isExact) {
                    (pi->srf)->PointOnCurve(&exact, &(puv.x), &(puv.y));
                } else {
                    (pi->srf)->PointOnSurfaces(srfA, srfB, &(puv.x), &(puv.y));
                }
                pi->p = (pi->srf)->PointAt(puv);
            }
            il.RemoveTagged();
        }
        // Now add any vertex that is on this segment
        const Vector lineStart     = prev.p;
        const Vector lineDirection = (p->p).Minus(prev.p);
        for(const auto &vtx : vertpts) {
            double t = (vtx.p.Minus(lineStart)).DivProjected(lineDirection);
            if((0.0 < t) && (t < 1.0)) {
                il.Add(&vtx);
            }
        }
        if(!il.IsEmpty()) {
            SInter *pi;

            // And now sort them in order along the line. Note that we must
            // do that after refining, in case the refining would make two
            // points switch places.
            std::sort(il.begin(), il.end(), [&](const SInter &a, const SInter &b) {
                double ta = (a.p.Minus(lineStart)).DivProjected(lineDirection);
                double tb = (b.p.Minus(lineStart)).DivProjected(lineDirection);

                return (ta < tb);
            });

            // And now uses the intersections to generate our split pwl edge(s)
            Vector prev = {VERY_POSITIVE, 0, 0};
            for(pi = il.First(); pi; pi = il.NextAfter(pi)) {
                // On-edge intersection will generate same split point for
                // both surfaces, so don't create zero-length edge.
                if(!prev.Equals(pi->p)) {
                    SCurvePt scpt;
                    scpt.tag    = 0;
                    scpt.p      = pi->p;
                    scpt.vertex = true;
                    ret.pts.Add(&scpt);
                }
                prev = pi->p;
            }
        }

        il.Clear();
        ret.pts.Add(p);
        prev = *p;
    }
    vertpts.Clear();
    return ret;
}

void SShell::CopyCurvesSplitAgainst(bool opA, SShell *agnst, SShell *into) {
    // Split all at once, then added in order, so that each has the ID it
    // would have had split one after another.
    std::vector<SCurve> split(curve.n);
#pragma omp parallel for schedule(dynamic)
    for(int i=0; i<curve.n; i++) {
        SCurve *sc = &curve[i];
        SeedsOfThisPass seeds;
        split[i] = sc->MakeCopySplitAgainst(agnst, NULL,
                                surface.FindById(sc->surfA),
                                surface.FindById(sc->surfB));
        split[i].source = opA ? SCurve::Source::A : SCurve::Source::B;
    }
    for(int i=0; i<curve.n; i++) {
        hSCurve hsc = into->curve.AddAndAssignId(&split[i]);
        // And note the new ID so that we can rewrite the trims appropriately
        curve[i].newH = hsc;
    }
}

void SSurface::TrimFromEdgeList(SEdgeList *el, bool asUv) {
    el->l.ClearTags();

    STrimBy stb = {};
    for(;;) {
        // Find an edge, any edge; we'll start from there.
        SEdge *se;
        for(se = el->l.First(); se; se = el->l.NextAfter(se)) {
            if(se->tag) continue;
            break;
        }
        if(!se) break;
        se->tag = 1;
        stb.start = se->a;
        stb.finish = se->b;
        stb.curve.v = se->auxA;
        stb.backwards = se->auxB ? true : false;

        // Find adjoining edges from the same curve; those should be
        // merged into a single trim.
        bool merged;
        do {
            merged = false;
            for(se = el->l.First(); se; se = el->l.NextAfter(se)) {
                if(se->tag)                         continue;
                if(se->auxA != (int)stb.curve.v)    continue;
                if(( se->auxB && !stb.backwards) ||
                   (!se->auxB &&  stb.backwards))   continue;

                if((se->a).Equals(stb.finish)) {
                    stb.finish = se->b;
                    se->tag = 1;
                    merged = true;
                } else if((se->b).Equals(stb.start)) {
                    stb.start = se->a;
                    se->tag = 1;
                    merged = true;
                }
            }
        } while(merged);

        if(asUv) {
            stb.start  = PointAt(stb.start.x,  stb.start.y);
            stb.finish = PointAt(stb.finish.x, stb.finish.y);
        }

        // And add the merged trim, with xyz (not uv like the polygon) pts
        trim.Add(&stb);
    }
}

static bool KeepRegion(SSurface::CombineAs type, bool opA, SShell::Class shell, SShell::Class orig)
{
    bool inShell = (shell == SShell::Class::SURF_INSIDE),
         outSide = (shell == SShell::Class::SURF_OUTSIDE),
         coincSame  = (shell == SShell::Class::SURF_COINC_SAME),
         coincOpp  = (shell == SShell::Class::SURF_COINC_OPP),
         inOrig  = (orig == SShell::Class::SURF_INSIDE);

    // This one line is not really part of this functions logic
    if(!inOrig) return false;

    switch(type) {
        case SSurface::CombineAs::UNION:
            if(opA) {
                return outSide;
            } else {
                return outSide || coincSame;
            }

        case SSurface::CombineAs::DIFFERENCE:
            if(opA) {
                return outSide || coincOpp;
            } else {
                return inShell;
            }

        case SSurface::CombineAs::INTERSECTION:
            if(opA) {
                return inShell;
            } else {
                return inShell || coincSame;
            }

        default: ssassert(false, "Unexpected combine type");
    }
}
static bool KeepEdge(SSurface::CombineAs type, bool opA,
                     SShell::Class indir_shell, SShell::Class outdir_shell,
                     SShell::Class indir_orig, SShell::Class outdir_orig)
{
    bool keepIn  = KeepRegion(type, opA, indir_shell,  indir_orig),
         keepOut = KeepRegion(type, opA, outdir_shell, outdir_orig);

    // If the regions to the left and right of this edge are both in or both
    // out, then this edge is not useful and should be discarded.
    if(keepIn && !keepOut) return true;
    return false;
}

static void TagByClassifiedEdge(SBspUv::Class bspclass, SShell::Class *indir, SShell::Class *outdir)
{
    switch(bspclass) {
        case SBspUv::Class::INSIDE:
            *indir  = SShell::Class::SURF_INSIDE;
            *outdir = SShell::Class::SURF_INSIDE;
            break;

        case SBspUv::Class::OUTSIDE:
            *indir  = SShell::Class::SURF_OUTSIDE;
            *outdir = SShell::Class::SURF_OUTSIDE;
            break;

        case SBspUv::Class::EDGE_PARALLEL:
            *indir  = SShell::Class::SURF_INSIDE;
            *outdir = SShell::Class::SURF_OUTSIDE;
            break;

        case SBspUv::Class::EDGE_ANTIPARALLEL:
            *indir  = SShell::Class::SURF_OUTSIDE;
            *outdir = SShell::Class::SURF_INSIDE;
            break;

        default:
            dbp("TagByClassifiedEdge: fail!");
            *indir  = SShell::Class::SURF_OUTSIDE;
            *outdir = SShell::Class::SURF_OUTSIDE;
            break;
    }
}

static void DEBUGEDGELIST(SEdgeList *sel, SSurface *surf) {
    dbp("print %d edges", sel->l.n);
    SEdge *se;
    for(se = sel->l.First(); se; se = sel->l.NextAfter(se)) {
        Vector mid = (se->a).Plus(se->b).ScaledBy(0.5);
        Vector arrow = (se->b).Minus(se->a);
        swap(arrow.x, arrow.y);
        arrow.x *= -1;
        arrow = arrow.WithMagnitude(0.01);
        arrow = arrow.Plus(mid);

        SS.nakedEdges.AddEdge(surf->PointAt(se->a.x, se->a.y),
                              surf->PointAt(se->b.x, se->b.y));
        SS.nakedEdges.AddEdge(surf->PointAt(mid.x, mid.y),
                              surf->PointAt(arrow.x, arrow.y));
    }
}

//-----------------------------------------------------------------------------
// We are given src, and avoid, a list of points to avoid. We return chains of
// edges (that share endpoints), such that no point within the avoid list ever
// occurs in the middle of a chain, until all of src is in one, which leaves it
// empty. Each chain starts from the first edge left, and then grows by passes
// through the edges left, in order, each joined at its start or its finish as
// it's come to; with the edges filed by their ends, so that each next edge
// that joins is found without looking through all of them.
//-----------------------------------------------------------------------------
void SSurface::FindChainsAvoiding(SEdgeList *src, SPointList *avoid,
                                  std::vector<SEdgeList> *chains) {
    List<SEdge> &l = src->l;
    SPointHash starts = {}, finishes = {};
    for(int i = 0; i < l.n; i++) {
        starts.Add(l[i].a, i);
        finishes.Add(l[i].b, i);
    }
    l.ClearTags();
    auto take = [&](int i) {
        l[i].tag = 1;
        starts.Remove(l[i].a, i);
        finishes.Remove(l[i].b, i);
    };
    int firstLeft = 0;
    for(;;) {
        // Starting from the first edge that's left.
        while(firstLeft < l.n && l[firstLeft].tag) firstLeft++;
        if(firstLeft >= l.n) break;
        chains->emplace_back();
        SEdgeList *dest = &chains->back();
        dest->l.Add(&l[firstLeft]);
        take(firstLeft);

        bool added;
        do {
            added = false;
            Vector s = dest->l.First()->a,
                   f = dest->l.Last()->b;
            bool startOkay  = !avoid->ContainsPoint(s),
                 finishOkay = !avoid->ContainsPoint(f);
            // Each time, the next edge in order, after the last taken in this
            // pass through them, that joins at the start or the finish as
            // they are then; the start first, as the pass checks it first.
            int from = 0;
            for(;;) {
                int i = -1, j = -1;
                if(startOkay) {
                    i = finishes.First(s, from, [&](int k) { return s.Equals(l[k].b); });
                }
                if(finishOkay) {
                    j = starts.First(f, from, [&](int k) { return f.Equals(l[k].a); });
                }
                if(i < 0 && j < 0) break;
                int k = (j < 0 || (i >= 0 && i <= j)) ? i : j;
                SEdge *se = &l[k];
                if(startOkay && s.Equals(se->b)) {
                    dest->l.AddToBeginning(se);
                    s = se->a;
                    startOkay = !avoid->ContainsPoint(s);
                } else {
                    dest->l.Add(se);
                    f = se->b;
                    finishOkay = !avoid->ContainsPoint(f);
                }
                take(k);
                added = true;
                from = k + 1;
            }
        } while(added);
    }
    l.Clear();
}

void SSurface::EdgeNormalsWithinSurface(Point2d auv, Point2d buv,
                                        Vector *pt,
                                        Vector *enin, Vector *enout,
                                        Vector *surfn,
                                        uint32_t auxA,
                                        SShell *shell, SShell *sha, SShell *shb)
{
    // the midpoint of the edge
    Point2d muv  = (auv.Plus(buv)).ScaledBy(0.5);

    *pt    = PointAt(muv);

    // If this edge just approximates a curve, then refine our midpoint so
    // so that it actually lies on that curve too. Otherwise stuff like
    // point-on-face tests will fail, since the point won't actually lie
    // on the other face.
    hSCurve hc = { auxA };
    SCurve *sc = shell->curve.FindById(hc);
    if(sc->isExact && sc->exact.deg != 1) {
        double t;
        sc->exact.ClosestPointTo(*pt, &t, /*mustConverge=*/false);
        *pt = sc->exact.PointAt(t);
    } else if(!sc->isExact) {
        SSurface *trimmedA = sc->GetSurfaceA(sha, shb),
                       *trimmedB = sc->GetSurfaceB(sha, shb);
        *pt = trimmedA->ClosestPointOnThisAndSurface(trimmedB, *pt);
    }
    ClosestPointTo(*pt, &muv);

    *surfn = NormalAt(muv.x, muv.y);

    // Compute the edge's inner normal in xyz space. Use the configured
    // chord tolerance as the probe distance, but never more than a
    // fraction of this edge's own length: the classification must probe
    // the surfaces close to the edge, and a coarse tolerance on a small
    // model would otherwise evaluate them far away, or even extrapolate
    // them outside their domain, and misclassify.
    Vector ab    = (PointAt(auv)).Minus(PointAt(buv)),
           enxyz = (ab.Cross(*surfn)).WithMagnitude(
                        min(SS.ChordTolMm(), ab.Magnitude() / 10));
    // And based on that, compute the edge's inner normal in uv space. This
    // vector is perpendicular to the edge in xyz, but not necessarily in uv.
    Vector tu, tv, tx, ty;
    TangentsAt(muv.x, muv.y, &tu, &tv);
    Vector n = tu.Cross(tv);
    // since tu and tv may not be orthogonal, use y in place of v, x in place of u.
    // |y| = |v|sin(theta) where theta is the angle between tu and tv.
    ty = n.Cross(tu).ScaledBy(1.0/tu.MagSquared());
    tx = tv.Cross(n).ScaledBy(1.0/tv.MagSquared());

    Point2d enuv;
    enuv.x = enxyz.Dot(tx) / tx.MagSquared();
    enuv.y = enxyz.Dot(ty) / ty.MagSquared();

    // Compute the inner and outer normals of this edge (within the srf),
    // in xyz space. These are not necessarily antiparallel, if the
    // surface is curved.
    Vector pin   = PointAt(muv.Minus(enuv)),
           pout  = PointAt(muv.Plus(enuv));
    *enin  = pin.Minus(*pt),
    *enout = pout.Minus(*pt);
// ideally this should work (fail screwdriver file)    
//    *enin = enxyz.ScaledBy(-1.0);
//    *enout = enxyz;
}

//-----------------------------------------------------------------------------
// Trim this surface against the specified shell, in the way that's appropriate
// for the specified Boolean operation type (and which operand we are). We
// also need a pointer to the shell that contains our own surface, since that
// contains our original trim curves.
//-----------------------------------------------------------------------------
SSurface SSurface::MakeCopyTrimAgainst(SShell *parent,
                                       SShell *sha, SShell *shb,
                                       SShell *into,
                                       SSurface::CombineAs type,
                                       int dbg_index,
                                       const std::vector<int> *inters)
{
    bool opA = (parent == sha);
    SShell *agnst = opA ? shb : sha;

    SSurface ret;
    // The returned surface is identical, just the trim curves change
    ret = *this;
    ret.trim = {};

    // First, build a list of the existing trim curves; update them to use
    // the split curves.
    STrimBy *stb;
    for(stb = trim.First(); stb; stb = trim.NextAfter(stb)) {
        STrimBy stn = *stb;
        stn.curve = (parent->curve.FindById(stn.curve))->newH;
        ret.trim.Add(&stn);
    }

    if(type == SSurface::CombineAs::DIFFERENCE && !opA) {
        // The second operand of a Boolean difference gets turned inside out
        ret.Reverse();
    }

    // Build up our original trim polygon; remember the coordinates could
    // be changed if we just flipped the surface normal, and we are using
    // the split curves (not the original curves).
    SEdgeList orig = {};
    ret.MakeEdgesInto(into, &orig, MakeAs::UV);
    ret.trim.Clear();
    // which means that we can't necessarily use the old BSP...
    SBspUv *origBsp = SBspUv::From(&orig, &ret);

    // And now intersect the other shell against us
    SEdgeList inter = {};

    // Of the curves, all of them, or only those given.
    SSurface *ss;
    int curves = inters ? (int)inters->size() : into->curve.n;
    for(int k = 0; k < curves; k++) {
        SCurve &sc = into->curve[inters ? (*inters)[k] : k];
        if(sc.source != SCurve::Source::INTERSECTION) continue;
        if(opA) {
            if(sc.surfA != h) continue;
            ss = shb->surface.FindById(sc.surfB);
        } else {
            if(sc.surfB != h) continue;
            ss = sha->surface.FindById(sc.surfA);
        }
        int i;
        for(i = 1; i < sc.pts.n; i++) {
            Vector a = sc.pts[i-1].p,
                   b = sc.pts[i].p;

            Point2d auv, buv;
            ss->ClosestPointTo(a, &(auv.x), &(auv.y));
            ss->ClosestPointTo(b, &(buv.x), &(buv.y));

            SBspUv::Class c = (ss->bsp) ? ss->bsp->ClassifyEdge(auv, buv, ss) : SBspUv::Class::OUTSIDE;
            if(c != SBspUv::Class::OUTSIDE) {
                Vector ta = {};
                Vector tb = {};
                ret.ClosestPointTo(a, &(ta.x), &(ta.y));
                ret.ClosestPointTo(b, &(tb.x), &(tb.y));

                Vector tn = ret.NormalAt(ta.x, ta.y);
                Vector sn = ss->NormalAt(auv.x, auv.y);

                // We are subtracting the portion of our surface that
                // lies in the shell, so the in-plane edge normal should
                // point opposite to the surface normal.
                Vector tnxd = tn.Cross(b.Minus(a));
                double dot = tnxd.Dot(sn);
                if(fabs(dot) < SShell::DOTP_TOL*tnxd.Magnitude()*sn.Magnitude()) {
                    // The surfaces are tangent along this curve, so their
                    // normals give no orientation for it. Add the edge in
                    // both directions; the classification against the
                    // shells keeps the correctly oriented one and
                    // discards the other.
                    inter.AddEdge(ta, tb, sc.h.v, 0);
                    inter.AddEdge(tb, ta, sc.h.v, 1);
                    continue;
                }
                bool bkwds = true;
                if(dot < 0) bkwds = !bkwds;
                if((type == SSurface::CombineAs::DIFFERENCE && !opA) ||
                   (type == SSurface::CombineAs::INTERSECTION)) { // Invert all newly created edges for intersection
                    bkwds = !bkwds;
                }
                if(bkwds) {
                    inter.AddEdge(tb, ta, sc.h.v, 1);
                } else {
                    inter.AddEdge(ta, tb, sc.h.v, 0);
                }
            }
        }
    }

    // Record all the points where more than two edges join, which I will call
    // the choosing points. If two edges join at a non-choosing point, then
    // they must either both be kept or both be discarded (since that would
    // otherwise create an open contour).
    SPointList choosing = {};
    // As IncrementTagFor does, but with the points filed by where they are.
    SPointHash filed = {};
    auto increment = [&](Vector pt) {
        int i = filed.First(pt, 0, [&](int k) { return pt.Equals(choosing.l[k].p); });
        if(i >= 0) {
            choosing.l[i].tag++;
            return;
        }
        SPoint pa;
        pa.p = pt;
        pa.tag = 1;
        choosing.l.Add(&pa);
        filed.Add(pt, choosing.l.n - 1);
    };
    SEdge *se;
    for(se = orig.l.First(); se; se = orig.l.NextAfter(se)) {
        increment(se->a);
        increment(se->b);
    }
    for(se = inter.l.First(); se; se = inter.l.NextAfter(se)) {
        increment(se->a);
        increment(se->b);
    }
    SPoint *sp;
    for(sp = choosing.l.First(); sp; sp = choosing.l.NextAfter(sp)) {
        if(sp->tag == 2) {
            sp->tag = 1;
        } else {
            sp->tag = 0;
        }
    }
    choosing.l.RemoveTagged();

    // The list of edges to trim our new surface, a combination of edges from
    // our original and intersecting edge lists.
    SEdgeList final = {};

    std::vector<SEdgeList> chains;
    FindChainsAvoiding(&orig, &choosing, &chains);
    for(SEdgeList &chain : chains) {

        // Arbitrarily choose an edge within the chain to classify; they
        // should all be the same, though.
        se = &(chain.l[chain.l.n/2]);

        Point2d auv  = (se->a).ProjectXy(),
                buv  = (se->b).ProjectXy();

        Vector pt, enin, enout, surfn;
        ret.EdgeNormalsWithinSurface(auv, buv, &pt, &enin, &enout, &surfn,
                                        se->auxA, into, sha, shb);

        // Initialize to a deterministic (if arbitrary) guess, so that if the
        // classification fails we don't use values from uninitialized stack.
        SShell::Class indir_shell  = SShell::Class::SURF_OUTSIDE,
                      outdir_shell = SShell::Class::SURF_OUTSIDE,
                      indir_orig, outdir_orig;

        indir_orig  = SShell::Class::SURF_INSIDE;
        outdir_orig = SShell::Class::SURF_OUTSIDE;

        if(!agnst->ClassifyEdge(&indir_shell, &outdir_shell,
                                ret.PointAt(auv), ret.PointAt(buv), pt,
                                enin, enout, surfn))
        {
            dbp("MakeCopyTrimAgainst: failed to classify orig edge (I=%d)", I+dbg_index);
        }

        if(KeepEdge(type, opA, indir_shell, outdir_shell,
                               indir_orig,  outdir_orig))
        {
            for(se = chain.l.First(); se; se = chain.l.NextAfter(se)) {
                final.AddEdge(se->a, se->b, se->auxA, se->auxB);
            }
        }
        chain.Clear();
    }

    chains.clear();
    FindChainsAvoiding(&inter, &choosing, &chains);
    for(SEdgeList &chain : chains) {

        // Any edge in the chain, same as above.
        se = &(chain.l[chain.l.n/2]);

        Point2d auv = (se->a).ProjectXy(),
                buv = (se->b).ProjectXy();

        Vector pt, enin, enout, surfn;
        ret.EdgeNormalsWithinSurface(auv, buv, &pt, &enin, &enout, &surfn,
                                        se->auxA, into, sha, shb);

        // Initialize to a deterministic (if arbitrary) guess, so that if the
        // classification fails we don't use values from uninitialized stack.
        SShell::Class indir_shell  = SShell::Class::SURF_OUTSIDE,
                      outdir_shell = SShell::Class::SURF_OUTSIDE,
                      indir_orig, outdir_orig;

        SBspUv::Class c_this = (origBsp) ? origBsp->ClassifyEdge(auv, buv, &ret) : SBspUv::Class::OUTSIDE;

        if(c_this == SBspUv::Class::EDGE_PARALLEL) {
            // The intersection edge lies exactly along an edge of our
            // original trim polygon, in the same direction. Whatever trim
            // is required there, the original edge (which the loop above
            // classifies identically, since for both edges the decision
            // reduces to keeping iff the region on the in-side of the shared
            // line is kept) already provides it, so this edge is redundant.
            // Keeping it would at best duplicate the original edge exactly
            // (and get culled below), but if the two copies are split at
            // different interior points the duplicates survive the cull and
            // the trim polygon fails to assemble, which shows as a missing
            // face when several coplanar faces join edge-on-edge across
            // multiple union steps (issue #1452). Discard it instead.
            chain.Clear();
            continue;
        }

        TagByClassifiedEdge(c_this, &indir_orig, &outdir_orig);

        if(!agnst->ClassifyEdge(&indir_shell, &outdir_shell,
                                ret.PointAt(auv), ret.PointAt(buv), pt,
                                enin, enout, surfn))
        {
            dbp("MakeCopyTrimAgainst: failed to classify inter edge (I=%d)", I+dbg_index);
        }

        if(KeepEdge(type, opA, indir_shell, outdir_shell,
                               indir_orig,  outdir_orig))
        {
            for(se = chain.l.First(); se; se = chain.l.NextAfter(se)) {
                final.AddEdge(se->a, se->b, se->auxA, se->auxB);
            }
        }
        chain.Clear();
    }

    // Cull extraneous edges; duplicates or anti-parallel pairs. In particular,
    // we can get duplicate edges if our surface intersects the other shell
    // at an edge, so that both surfaces intersect coincident (and both
    // generate an intersection edge).
    final.CullExtraneousEdges(/*both=*/true);

    // Use our reassembled edges to trim the new surface.
    ret.TrimFromEdgeList(&final, /*asUv=*/true);

    SPolygon poly = {};
    final.l.ClearTags();
    if(!final.AssemblePolygon(&poly, NULL, /*keepDir=*/true))
#pragma omp critical(nakedEdges)
    {
        into->booleanFailed = true;
        dbp("failed: I=%d, avoid=%d", I+dbg_index, choosing.l.n);
        DEBUGEDGELIST(&final, &ret);
    }
    poly.Clear();

    choosing.Clear();
    final.Clear();
    inter.Clear();
    orig.Clear();
    return ret;
}

void SShell::CopySurfacesTrimAgainst(SShell *sha, SShell *shb, SShell *into, SSurface::CombineAs type) {
    std::vector <SSurface> ssn(surface.n);
    // The curves of intersection that each of our surfaces is trimmed by, in
    // order; so that each isn't looked for among all of them.
    bool opA = (this == sha);
    std::unordered_map<uint32_t, std::vector<int>> inters;
    for(int k = 0; k < into->curve.n; k++) {
        const SCurve &sc = into->curve[k];
        if(sc.source != SCurve::Source::INTERSECTION) continue;
        inters[(opA ? sc.surfA : sc.surfB).v].push_back(k);
    }
    const std::vector<int> none;
#pragma omp parallel for schedule(dynamic)
    for (int i = 0; i < surface.n; i++)
    {
        SSurface *ss = &surface[i];
        SeedsOfThisPass seeds;
        auto it = inters.find(ss->h.v);
        ssn[i] = ss->MakeCopyTrimAgainst(this, sha, shb, into, type, i,
                                         (it != inters.end()) ? &(it->second) : &none);
    }

    for (int i = 0; i < surface.n; i++)
    {
        surface[i].newH = into->surface.AddAndAssignId(&ssn[i]);
    }
    I += surface.n;
}

void SShell::MakeIntersectionCurvesAgainst(SShell *agnst, SShell *into) {
    bool boxed = HasBoundingBoxes() && agnst->HasBoundingBoxes();
    // Each surface's found all at once, against the curves as they are now,
    // which are then only looked at; and added after, surface by surface, in
    // order, as they would have been found one by one.
    into->FileExactCurves();
    std::vector<std::vector<SFoundCurve>> found(surface.n);
#pragma omp parallel for schedule(dynamic)
    for(int i = 0; i< surface.n; i++) {
        SSurface *sa = &surface[i];
        SeedsOfThisPass seeds;

        // Not those whose boxes are well apart, which IntersectAgainst
        // would find don't meet.
        std::vector<int> near;
        if(boxed) {
            agnst->SurfacesNearBox(boxMax[i], boxMin[i], &near);
        } else {
            AllOf(agnst->surface.n, &near);
        }
        for(int j : near) {
            // Intersect every surface from our shell against every surface
            // from agnst; this will add zero or more curves to the curve
            // list for into.
            sa->IntersectAgainst(&(agnst->surface[j]), this, agnst, into, &found[i]);
        }
    }
    for(int i = 0; i < surface.n; i++) {
        into->AddFoundCurves(&found[i], this, agnst);
    }
}

// What a surface found, added, in the order found: and each exact one followed
// along the first curve like it, if there is one now, as it would have been
// had they been found one by one; or as split when found, since then there was
// none like it, nor is there now.
void SShell::AddFoundCurves(std::vector<SFoundCurve> *found, SShell *agnstA, SShell *agnstB) {
    for(SFoundCurve &f : *found) {
        if(!f.isExact) {
            curve.AddAndAssignId(&f.split);
            continue;
        }
        bool backwards = false;
        SCurve *existing = ExactCurveLike(&f.exact, &backwards);
        SCurve split = {};
        bool within;
        if(existing) {
            SCurve sc = {};
            sc.surfA = f.srfA->h;
            sc.surfB = f.srfB->h;
            sc.exact = f.exact;
            sc.isExact = true;
            for(SCurvePt *v = existing->pts.First(); v; v = existing->pts.NextAfter(v)) {
                sc.pts.Add(v);
            }
            if(backwards) sc.pts.Reverse();
            split = sc;
            within = f.srfA->CurveWithin(split, f.srfB);
            f.split.Clear();
        } else if(f.follows) {
            // Like one before these were found, which is still there; so
            // never, but split now if it were.
            SCurve sc = {};
            sc.surfA = f.srfA->h;
            sc.surfB = f.srfB->h;
            sc.exact = f.exact;
            sc.isExact = true;
            f.exact.MakePwlInto(&(sc.pts));
            split = sc.MakeCopySplitAgainst(agnstA, agnstB, f.srfA, f.srfB);
            sc.Clear();
            within = f.srfA->CurveWithin(split, f.srfB);
        } else {
            split = f.split;
            within = f.within;
        }
        if(!within) {
            // Entirely outside one of the surfaces, so it's fake.
            split.Clear();
            continue;
        }
        ssassert(!(f.exact.Start()).Equals(f.exact.Finish()),
                 "Unexpected zero-length edge");
        split.source = SCurve::Source::INTERSECTION;
        curve.AddAndAssignId(&split);
    }
    found->clear();
}

void SShell::CleanupAfterBoolean() {
    for(SSurface &ss : surface) {
        ss.edges.Clear();
    }
}

//-----------------------------------------------------------------------------
// All curves contain handles to the two surfaces that they trim. After a
// Boolean or assembly, we must rewrite those handles to refer to the curves
// by their new IDs.
//-----------------------------------------------------------------------------
void SShell::RewriteSurfaceHandlesForCurves(SShell *a, SShell *b) {
    for(SCurve &sc : curve) {
        sc.surfA = sc.GetSurfaceA(a, b)->newH,
        sc.surfB = sc.GetSurfaceB(a, b)->newH;
    }
}

//-----------------------------------------------------------------------------
// Copy all the surfaces and curves from two different shells into a single
// shell. The only difficulty is to rewrite all of their handles; we don't
// look for any surface intersections, so if two objects interfere then the
// result is just self-intersecting. This is used for assembly, since it's
// much faster than merging as union.
//-----------------------------------------------------------------------------
void SShell::MakeFromAssemblyOf(SShell *a, SShell *b) {
    booleanFailed = false;

    Vector t = {};
    Quaternion q = Quaternion::IDENTITY;
    int i = 0;
    SShell *ab;

    // First, copy over all the curves. Note which shell (a or b) each curve
    // came from, but assign it a new ID.
    curve.ReserveMore(a->curve.n + b->curve.n);
    SCurve cn;
    for(i = 0; i < 2; i++) {
        ab = (i == 0) ? a : b;
        for(SCurve &c : ab->curve) {
            cn = SCurve::FromTransformationOf(&c, t, q, 1.0);
            cn.source = (i == 0) ? SCurve::Source::A : SCurve::Source::B;
            // surfA and surfB are wrong now, and we can't fix them until
            // we've assigned IDs to the surfaces. So we'll get that later.
            c.newH = curve.AddAndAssignId(&cn);
        }
    }

    // Likewise copy over all the surfaces.
    surface.ReserveMore(a->surface.n + b->surface.n);
    SSurface sn;
    for(i = 0; i < 2; i++) {
        ab = (i == 0) ? a : b;
        for(SSurface &s : ab->surface) {
            sn = SSurface::FromTransformationOf(&s, t, q, 1.0, /*includingTrims=*/true);
            // All the trim curve IDs get rewritten; we know the new handles
            // to the curves since we recorded them in the previous step.
            STrimBy *stb;
            for(stb = sn.trim.First(); stb; stb = sn.trim.NextAfter(stb)) {
                stb->curve = ab->curve.FindById(stb->curve)->newH;
            }
            s.newH = surface.AddAndAssignId(&sn);
        }
    }

    // Finally, rewrite the surfaces associated with each curve to use the
    // new handles.
    RewriteSurfaceHandlesForCurves(a, b);
}

void SShell::MakeFromBoolean(SShell *a, SShell *b, SSurface::CombineAs type) {
    booleanFailed = false;
    a->FindBoundingBoxes();
    b->FindBoundingBoxes();
    exactStarts = {};
    exactFiled = 0;

    a->MakeClassifyingBsps(NULL);
    b->MakeClassifyingBsps(NULL);

    // Copy over all the original curves, splitting them so that a
    // piecewise linear segment never crosses a surface from the other
    // shell.
    a->CopyCurvesSplitAgainst(/*opA=*/true,  b, this);
    b->CopyCurvesSplitAgainst(/*opA=*/false, a, this);

    // Generate the intersection curves for each surface in A against all
    // the surfaces in B (which is all of the intersection curves).
    a->MakeIntersectionCurvesAgainst(b, this);

    for(SCurve &sc : curve) {
        SSurface *srfA = sc.GetSurfaceA(a, b),
                 *srfB = sc.GetSurfaceB(a, b);

        sc.RemoveShortSegments(srfA, srfB);
    }

    // And clean up the piecewise linear things we made as a calculation aid
    a->CleanupAfterBoolean();
    b->CleanupAfterBoolean();
    // Remake the classifying BSPs with the split (and short-segment-removed)
    // curves
    a->MakeClassifyingBsps(this);
    b->MakeClassifyingBsps(this);

    if(b->surface.IsEmpty() || a->surface.IsEmpty()) {
        I = 1000000;
    } else {
        I = 0;
    }
    // Then trim and copy the surfaces
    a->CopySurfacesTrimAgainst(a, b, this, type);
    b->CopySurfacesTrimAgainst(a, b, this, type);

    // Now that we've copied the surfaces, we know their new hSurfaces, so
    // rewrite the curves to refer to the surfaces by their handles in the
    // result.
    RewriteSurfaceHandlesForCurves(a, b);

    // And clean up the piecewise linear things we made as a calculation aid
    a->CleanupAfterBoolean();
    b->CleanupAfterBoolean();
    a->ForgetBoundingBoxes();
    b->ForgetBoundingBoxes();
    exactStarts = {};
    exactFiled = 0;
}

//-----------------------------------------------------------------------------
// All of the BSP routines that we use to perform and accelerate polygon ops.
//-----------------------------------------------------------------------------
void SShell::MakeClassifyingBsps(SShell *useCurvesFrom) {
#pragma omp parallel for schedule(dynamic)
    for(int i = 0; i<surface.n; i++) {
        SeedsOfThisPass seeds;
        surface[i].MakeClassifyingBsp(this, useCurvesFrom);
    }
}

void SSurface::MakeClassifyingBsp(SShell *shell, SShell *useCurvesFrom) {
    SEdgeList el = {};

    MakeEdgesInto(shell, &el, MakeAs::UV, useCurvesFrom);
    bsp = SBspUv::From(&el, this);
    el.Clear();

    edges = {};
    MakeEdgesInto(shell, &edges, MakeAs::XYZ, useCurvesFrom);
}

SBspUv *SBspUv::Alloc() {
    return (SBspUv *)Platform::AllocTemporary(sizeof(SBspUv));
}

SBspUv *SBspUv::From(SEdgeList *el, SSurface *srf) {
    SEdgeList work = {};

    SEdge *se;
    for(se = el->l.First(); se; se = el->l.NextAfter(se)) {
        work.AddEdge(se->a, se->b, se->auxA, se->auxB);
    }
    std::sort(work.l.begin(), work.l.end(), [](SEdge const &a, SEdge const &b) {
        double la = (a.a).Minus(a.b).Magnitude(), lb = (b.a).Minus(b.b).Magnitude();
        // Sort in descending order, longest first. This improves numerical
        // stability for the normals.
        return la > lb;
    });
    SBspUv *bsp = NULL;
    for(se = work.l.First(); se; se = work.l.NextAfter(se)) {
        bsp = InsertOrCreateEdge(bsp, (se->a).ProjectXy(), (se->b).ProjectXy(), srf);
    }

    work.Clear();
    return bsp;
}

//-----------------------------------------------------------------------------
// The points in this BSP are in uv space, but we want to apply our tolerances
// consistently in xyz (i.e., we want to say a point is on-edge if its xyz
// distance to that edge is less than LENGTH_EPS, irrespective of its distance
// in uv). So we linearize the surface about the point we're considering and
// then do the test. That preserves point-on-line relationships, and the only
// time we care about exact correctness is when we're very close to the line,
// which is when the linearization is accurate.
//-----------------------------------------------------------------------------

void SBspUv::ScalePoints(Point2d *pt, Point2d *a, Point2d *b, SSurface *srf) const {
    Vector tu, tv;
    srf->TangentsAt(pt->x, pt->y, &tu, &tv);
    double mu = tu.Magnitude(), mv = tv.Magnitude();

    pt->x *= mu; pt->y *= mv;
    a ->x *= mu; a ->y *= mv;
    b ->x *= mu; b ->y *= mv;
}

double SBspUv::ScaledSignedDistanceToLine(Point2d pt, Point2d a, Point2d b,
                                          SSurface *srf) const
{
    ScalePoints(&pt, &a, &b, srf);

    Point2d n = ((b.Minus(a)).Normal()).WithMagnitude(1);
    double d = a.Dot(n);

    return pt.Dot(n) - d;
}

double SBspUv::ScaledDistanceToLine(Point2d pt, Point2d a, Point2d b, bool asSegment,
                                    SSurface *srf) const
{
    ScalePoints(&pt, &a, &b, srf);

    return pt.DistanceToLine(a, b, asSegment);
}

SBspUv *SBspUv::InsertOrCreateEdge(SBspUv *where, Point2d ea, Point2d eb, SSurface *srf) {
    if(where == NULL) {
        SBspUv *ret = Alloc();
        ret->a = ea;
        ret->b = eb;
        return ret;
    }
    where->InsertEdge(ea, eb, srf);
    return where;
}

void SBspUv::InsertEdge(Point2d ea, Point2d eb, SSurface *srf) {
    InsertScaledEdge(ea, eb, ScaleAt(ea, srf), ScaleAt(eb, srf), srf);
}

Point2d SBspUv::ScaleAt(Point2d p, SSurface *srf) {
    Vector tu, tv;
    srf->TangentsAt(p.x, p.y, &tu, &tv);
    return Point2d::From(tu.Magnitude(), tv.Magnitude());
}

// As ScaledSignedDistanceToLine, but scaled as given.
static double SignedDistanceScaledBy(Point2d pt, Point2d a, Point2d b, Point2d s) {
    pt.x *= s.x; pt.y *= s.y;
    a .x *= s.x; a .y *= s.y;
    b .x *= s.x; b .y *= s.y;

    Point2d n = ((b.Minus(a)).Normal()).WithMagnitude(1);
    double d = a.Dot(n);

    return pt.Dot(n) - d;
}

SBspUv *SBspUv::InsertOrCreateScaledEdge(SBspUv *where, Point2d ea, Point2d eb,
                                         Point2d sa, Point2d sb, SSurface *srf) {
    if(where == NULL) {
        SBspUv *ret = Alloc();
        ret->a = ea;
        ret->b = eb;
        return ret;
    }
    where->InsertScaledEdge(ea, eb, sa, sb, srf);
    return where;
}

// The scale at each end is the same at every node an edge goes through, so
// it's found once, not at each.
void SBspUv::InsertScaledEdge(Point2d ea, Point2d eb, Point2d sa, Point2d sb,
                              SSurface *srf) {
    double dea = SignedDistanceScaledBy(ea, a, b, sa),
           deb = SignedDistanceScaledBy(eb, a, b, sb);

    if(fabs(dea) < LENGTH_EPS && fabs(deb) < LENGTH_EPS) {
        // Line segment is coincident with this one, store in same node
        SBspUv *m = Alloc();
        m->a = ea;
        m->b = eb;
        m->more = more;
        more = m;
    } else if(fabs(dea) < LENGTH_EPS) {
        // Point A lies on this line, but point B does not
        if(deb > 0) {
            pos = InsertOrCreateScaledEdge(pos, ea, eb, sa, sb, srf);
        } else {
            neg = InsertOrCreateScaledEdge(neg, ea, eb, sa, sb, srf);
        }
    } else if(fabs(deb) < LENGTH_EPS) {
        // Point B lies on this line, but point A does not
        if(dea > 0) {
            pos = InsertOrCreateScaledEdge(pos, ea, eb, sa, sb, srf);
        } else {
            neg = InsertOrCreateScaledEdge(neg, ea, eb, sa, sb, srf);
        }
    } else if(dea > 0 && deb > 0) {
        pos = InsertOrCreateScaledEdge(pos, ea, eb, sa, sb, srf);
    } else if(dea < 0 && deb < 0) {
        neg = InsertOrCreateScaledEdge(neg, ea, eb, sa, sb, srf);
    } else {
        // New edge crosses this one; we need to split.
        Point2d n = ((b.Minus(a)).Normal()).WithMagnitude(1);
        double d = a.Dot(n);
        double t = (d - n.Dot(ea)) / (n.Dot(eb.Minus(ea)));
        Point2d pi = ea.Plus((eb.Minus(ea)).ScaledBy(t));
        Point2d si = ScaleAt(pi, srf);
        if(dea > 0) {
            pos = InsertOrCreateScaledEdge(pos, ea, pi, sa, si, srf);
            neg = InsertOrCreateScaledEdge(neg, pi, eb, si, sb, srf);
        } else {
            neg = InsertOrCreateScaledEdge(neg, ea, pi, sa, si, srf);
            pos = InsertOrCreateScaledEdge(pos, pi, eb, si, sb, srf);
        }
    }
    return;
}

SBspUv::Class SBspUv::ClassifyPoint(Point2d p, Point2d eb, SSurface *srf) const {
    double dp = ScaledSignedDistanceToLine(p, a, b, srf);

    if(fabs(dp) < LENGTH_EPS) {
        const SBspUv *f = this;
        while(f) {
            Point2d ba = (f->b).Minus(f->a);
            if(ScaledDistanceToLine(p, f->a, ba, /*asSegment=*/true, srf) < LENGTH_EPS) {
                if(ScaledDistanceToLine(eb, f->a, ba, /*asSegment=*/false, srf) < LENGTH_EPS){
                    if(ba.Dot(eb.Minus(p)) > 0) {
                        return Class::EDGE_PARALLEL;
                    } else {
                        return Class::EDGE_ANTIPARALLEL;
                    }
                } else {
                    return Class::EDGE_OTHER;
                }
            }
            f = f->more;
        }
        // Pick arbitrarily which side to send it down, doesn't matter
        Class c1 =  neg ? neg->ClassifyPoint(p, eb, srf) : Class::OUTSIDE;
        Class c2 =  pos ? pos->ClassifyPoint(p, eb, srf) : Class::INSIDE;
        if(c1 != c2) {
            dbp("MISMATCH: %d %d %08x %08x", c1, c2, neg, pos);
        }
        return c1;
    } else if(dp > 0) {
        return pos ? pos->ClassifyPoint(p, eb, srf) : Class::INSIDE;
    } else {
        return neg ? neg->ClassifyPoint(p, eb, srf) : Class::OUTSIDE;
    }
}

SBspUv::Class SBspUv::ClassifyEdge(Point2d ea, Point2d eb, SSurface *srf) const {
    SBspUv::Class ret = ClassifyPoint((ea.Plus(eb)).ScaledBy(0.5), eb, srf);
    if(ret == Class::EDGE_OTHER) {
        // Perhaps the edge is tangent at its midpoint (and we screwed up
        // somewhere earlier and failed to split it); try a different
        // point on the edge.
        ret = ClassifyPoint(ea.Plus((eb.Minus(ea)).ScaledBy(0.294)), eb, srf);
    }
    return ret;
}

double SBspUv::MinimumDistanceToEdge(Point2d p, SSurface *srf) const {
    // Scaled as ScalePoints does, by the surface's tangents at p; which are
    // the same at every node, so found just once.
    Vector tu, tv;
    srf->TangentsAt(p.x, p.y, &tu, &tv);
    return MinimumScaledDistanceToEdge(p, tu.Magnitude(), tv.Magnitude());
}

double SBspUv::MinimumScaledDistanceToEdge(Point2d p, double mu, double mv) const {
    double dn = (neg) ? neg->MinimumScaledDistanceToEdge(p, mu, mv) : VERY_POSITIVE;
    double dp = (pos) ? pos->MinimumScaledDistanceToEdge(p, mu, mv) : VERY_POSITIVE;

    Point2d ps = p, as = a, bs = b;
    ps.x *= mu; ps.y *= mv;
    as.x *= mu; as.y *= mv;
    bs.x *= mu; bs.y *= mv;
    double d = ps.DistanceToLine(as, bs.Minus(as), /*asSegment=*/true);

    return min(d, min(dn, dp));
}

} // namespace SolveSpace
