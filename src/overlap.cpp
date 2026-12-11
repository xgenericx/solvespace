//-----------------------------------------------------------------------------
// Overlap rules: between two things, each a point or a curve, or what it's
// part of, a closed loop, filled, or a rigid body; that the first is always
// all inside the second, always overlaps it, never overlaps it, or is never
// all inside it. Measured from the curves as they are, as pieces, exactly
// where they can be (see overlapgeom.h); and where a solve breaks one, held
// where the two touch, as a stop, as a limit is: there, the place on each,
// held so far apart along the way across, as an equation, and solved again;
// till none is broken, or it can't be.
//
// What each side is, which curves, joined how, is found once, and kept till
// the sketch is made of something else; and its pieces, made again only when
// what they're made from has changed, the tree round them refitted, not
// built again.
//
// Along the moves between poses, a rule is measured at each step; and kept
// apart, or inside, all the way between two steps too, as the first thing
// sweeps through what's between where it was and where it is: each piece of
// it at both, and the trails of its ends between, closed round, filled. Seen
// from the second, if that moves too, as a whole; not if it changes shape.
// Overlapping, or not all inside, is said of the two at each time, not of
// all the places the first comes to, so only the steps can tell it.
//-----------------------------------------------------------------------------
#include <tuple>
#include "solvespace.h"
#include "overlapgeom.h"

namespace SolveSpace {

using OverlapGeom::Piece;
using OverlapGeom::Hit;
using OverlapGeom::Geometry;
using OverlapGeom::PairHit;
using OverlapGeom::Extreme;

namespace {

// What it's all measured in: a workplane, as x and y across it, where what's
// closed is filled; or 3d, where nothing is.
struct Frame {
    bool   flat = false;
    Vector o, n, u, v;
    Vector In(Vector p) const {
        if(!flat) return p;
        Vector d = p.Minus(o);
        return Vector::From(d.Dot(u), d.Dot(v), 0);
    }
    Vector InWay(Vector d) const {
        return flat ? Vector::From(d.Dot(u), d.Dot(v), 0) : d;
    }
    Vector Out(Vector p) const {
        return flat ? o.Plus(u.ScaledBy(p.x)).Plus(v.ScaledBy(p.y)) : p;
    }
    Vector OutWay(Vector d) const {
        return flat ? u.ScaledBy(d.x).Plus(v.ScaledBy(d.y)) : d;
    }
    bool Same(const Frame &f) const {
        auto same = [](Vector a, Vector b) { return a.x == b.x && a.y == b.y && a.z == b.z; };
        return flat == f.flat && (!flat || (same(o, f.o) && same(n, f.n) &&
                                            same(u, f.u) && same(v, f.v)));
    }
};

Frame FrameOf(const Constraint &c) {
    Frame f;
    Entity *w = SK.entity.FindByIdNoOops(c.workplane);
    if(w && w->IsWorkplane()) {
        f.flat = true;
        f.o = w->WorkplaneGetOffset();
        f.n = w->Normal()->NormalN();
        f.u = w->Normal()->NormalU();
        f.v = w->Normal()->NormalV();
    }
    return f;
}

bool IsCurveType(const Entity *e) {
    switch(e->type) {
        case Entity::Type::LINE_SEGMENT:
        case Entity::Type::CIRCLE:
        case Entity::Type::ARC_OF_CIRCLE:
        case Entity::Type::CUBIC:
        case Entity::Type::CUBIC_PERIODIC:
            return true;
        default:
            return false;
    }
}

// What the sketch is made of, as one number: what's drawn, what's held
// rigid, the groups; not where any of it is. The same, a side found in it is
// still what it was.
uint64_t StructureStamp() {
    uint64_t h = 1469598103934665603ULL;
    auto mix = [&](uint64_t x) {
        h ^= x;
        h *= 1099511628211ULL;
    };
    mix(SK.entity.n);
    mix(SK.request.n);
    for(const Request &r : SK.request) {
        mix(r.h.v);
        mix((uint64_t)r.type);
        mix(r.construction);
        mix((uint64_t)r.obstacle);
        mix(r.group.v);
        mix(r.workplane.v);
        mix((uint64_t)r.extraPoints);
    }
    for(const Constraint &c : SK.constraint) {
        if(c.type != Constraint::Type::RIGID) continue;
        mix(c.h.v);
        mix(c.ptA.v);
        mix(c.ptB.v);
        mix(c.entityA.v);
        mix(c.entityB.v);
        mix(c.entityC.v);
    }
    for(const Group &g : SK.group) {
        mix(g.h.v);
        mix((uint64_t)g.type);
        mix(g.impEntity.n);
        mix(g.fixedDrawing);
    }
    return h;
}

// The curves of a group, and where their ends are, to find those joined end
// to end into loops.
struct Ends {
    hEntity h;
    bool    closed;
    Vector  a, b;
};
bool EndsOf(const Entity *e, Ends *ends) {
    ends->h = e->h;
    ends->closed = false;
    switch(e->type) {
        case Entity::Type::LINE_SEGMENT:
            ends->a = SK.GetEntity(e->point[0])->PointGetNum();
            ends->b = SK.GetEntity(e->point[1])->PointGetNum();
            return true;
        case Entity::Type::ARC_OF_CIRCLE:
            ends->a = SK.GetEntity(e->point[1])->PointGetNum();
            ends->b = SK.GetEntity(e->point[2])->PointGetNum();
            return true;
        case Entity::Type::CUBIC:
            ends->a = e->CubicAtNum(0, 0);
            ends->b = e->CubicAtNum(e->CubicSegments(), 0);
            return true;
        case Entity::Type::CIRCLE:
        case Entity::Type::CUBIC_PERIODIC:
            ends->closed = true;
            return true;
        default:
            return false;
    }
}

const double JOIN = 1e3 * LENGTH_EPS;

// Grid cells round where ends are, to find those that meet quickly.
struct EndGrid {
    std::map<std::tuple<long long, long long, long long>, std::vector<int>> cells;
    std::tuple<long long, long long, long long> Cell(Vector p) const {
        return std::make_tuple((long long)floor(p.x / JOIN), (long long)floor(p.y / JOIN),
                               (long long)floor(p.z / JOIN));
    }
    void Add(Vector p, int i) { cells[Cell(p)].push_back(i); }
    template<class F>
    void Near(Vector p, const F &f) const {
        auto c = Cell(p);
        for(long long dx = -1; dx <= 1; dx++) for(long long dy = -1; dy <= 1; dy++)
        for(long long dz = -1; dz <= 1; dz++) {
            auto it = cells.find(std::make_tuple(std::get<0>(c) + dx, std::get<1>(c) + dy,
                                                 std::get<2>(c) + dz));
            if(it == cells.end()) continue;
            for(int j : it->second) f(j);
        }
    }
};

bool Meet(Vector p, Vector q) {
    return p.Minus(q).MagSquared() < JOIN * JOIN;
}

// The open curves of the kind of e, for construction, or an obstacle, as it
// is, in its group; and where their ends are, gridded, to find those that meet.
struct LoopIndex {
    std::vector<Ends> all;
    EndGrid           grid;

    explicit LoopIndex(const Entity *e) {
        for(const Entity &o : SK.entity) {
            if(o.group != e->group || o.construction != e->construction) continue;
            if(o.obstacle != e->obstacle) continue;
            Ends ends;
            if(!EndsOf(&o, &ends) || ends.closed) continue;
            all.push_back(ends);
        }
        for(size_t i = 0; i < all.size(); i++) {
            grid.Add(all[i].a, (int)i);
            grid.Add(all[i].b, (int)i);
        }
    }
    int IndexOf(hEntity he) const {
        int first = -1;
        for(size_t i = 0; i < all.size(); i++) if(all[i].h == he) first = (int)i;
        return first;
    }
    std::vector<int> Meeting(Vector p, int not_) const {
        std::vector<int> found;
        grid.Near(p, [&](int j) {
            if(j == not_ || std::find(found.begin(), found.end(), j) != found.end()) return;
            if(Meet(all[j].a, p) || Meet(all[j].b, p)) found.push_back(j);
        });
        return found;
    }
};

// Round from the curve first, from its end, each meeting just one other, back
// to its start: the loop; or none. And which were come to on the way, in
// order, it first, and of each whether at its start; and whether it stopped
// where an end met other than just one.
struct LoopWalk {
    std::vector<hEntity> loop;
    std::vector<int>     came;
    std::vector<char>    atStart;
    bool                 branched = false;
};

LoopWalk WalkRound(const LoopIndex &ix, int first) {
    LoopWalk w;
    w.came.push_back(first);
    w.atStart.push_back(1);
    std::vector<hEntity> loop = { ix.all[first].h };
    int at = first;
    Vector end = ix.all[first].b;
    for(size_t steps = 0; steps < ix.all.size(); steps++) {
        std::vector<int> next = ix.Meeting(end, at);
        if(next.size() != 1) {
            w.branched = true;
            return w;
        }
        int j = next[0];
        if(j == first) {
            if(Meet(end, ix.all[first].a)) w.loop = std::move(loop);
            return w;
        }
        loop.push_back(ix.all[j].h);
        bool start = Meet(ix.all[j].a, end);
        end = start ? ix.all[j].b : ix.all[j].a;
        w.came.push_back(j);
        w.atStart.push_back(start);
        at = j;
    }
    return w;
}

// The open curves joined end to end with he, if they make a closed loop, all
// of them, each end meeting just one other; or none. Only those of the same
// kind, for construction, or an obstacle, as it is.
std::vector<hEntity> LoopThrough(hEntity he) {
    LoopIndex ix(SK.GetEntity(he));
    int first = ix.IndexOf(he);
    if(first < 0) return {};
    return WalkRound(ix, first).loop;
}

// A side of a rule, as it's found: which curves; of those, which are joined
// round into loops, each going whichever way along each; what they're made
// from, and so its pieces, as they were last made; and in what. And whether
// it was to be the whole body its curve moves with, that body as it was
// found then, and whether it is.
struct Side {
    struct Part {
        int  curve;
        bool forward;
    };
    uint64_t                        stamp = 0;
    hEntity                         from;
    bool                            curveOnly = false;
    bool                            wholeBody = false;
    uint64_t                        body = 0;
    bool                            ofBody = false;
    bool                            flat = false;
    std::vector<hEntity>            curves;
    std::vector<std::vector<Part>>  loops;
    bool                            region = false;

    // What the pieces are made from: parameters, and the numbers of points,
    // normals and distances copied from elsewhere.
    std::vector<hParam>             params;
    std::vector<hEntity>            copied;
    std::vector<double>             values;
    Frame                           frame;
    bool                            made = false;
    Geometry                        geom;
    // Where each piece, in the order they're made in, is in the tree's.
    std::vector<int>                order;
    // Which time the pieces were made, counted over all the sides, so never
    // the same twice; and the pieces in the order they're made in, as of
    // which time, if they've been asked for since, kept to be shared.
    uint64_t                        making = 0;
    uint64_t                        inOrderOf = 0;
    std::shared_ptr<const std::vector<Piece>> inOrder;
};

uint64_t makings = 0;

// The loops of the curves, each closed curve, and each run of open ones
// joined end to end round to where it started; as they are now.
void FindLoops(Side *s) {
    s->loops.clear();
    std::vector<Ends> ends(s->curves.size());
    std::vector<char> open(s->curves.size(), 0);
    EndGrid grid;
    for(size_t i = 0; i < s->curves.size(); i++) {
        Entity *e = SK.GetEntity(s->curves[i]);
        if(e->IsPoint() || !EndsOf(e, &ends[i])) continue;
        if(ends[i].closed) {
            s->loops.push_back({ { (int)i, true } });
            continue;
        }
        open[i] = 1;
        grid.Add(ends[i].a, (int)i);
        grid.Add(ends[i].b, (int)i);
    }
    std::vector<char> used(s->curves.size(), 0);
    for(size_t start = 0; start < s->curves.size(); start++) {
        if(!open[start] || used[start]) continue;
        std::vector<Side::Part> loop = { { (int)start, true } };
        std::vector<char> taken(s->curves.size(), 0);
        taken[start] = 1;
        Vector begin = ends[start].a, end = ends[start].b;
        bool closed = false;
        for(size_t steps = 0; steps < s->curves.size(); steps++) {
            if(loop.size() > 1 && Meet(end, begin)) {
                closed = true;
                break;
            }
            int next = -1;
            bool forward = true;
            grid.Near(end, [&](int j) {
                if(next >= 0 || used[j] || taken[j]) return;
                if(Meet(ends[j].a, end)) {
                    next = j;
                    forward = true;
                } else if(Meet(ends[j].b, end)) {
                    next = j;
                    forward = false;
                }
            });
            if(next < 0) break;
            taken[next] = 1;
            loop.push_back({ next, forward });
            end = forward ? ends[next].b : ends[next].a;
        }
        // One curve that comes round to where it starts is a loop too.
        if(!closed && loop.size() == 1 && Meet(end, begin)) closed = true;
        if(!closed) continue;
        for(const Side::Part &p : loop) used[p.curve] = 1;
        s->loops.push_back(loop);
    }
    s->region = s->flat && !s->loops.empty();
}

// Each of a list of handles, once.
template<class H>
void Once(std::vector<H> *list) {
    std::sort(list->begin(), list->end(), [](const H &a, const H &b) { return a.v < b.v; });
    list->erase(std::unique(list->begin(), list->end()), list->end());
}

void CollectMadeFrom(Side *s);

// What a thing is to a rule: the point; or the curve, just it, if asked; or
// the whole body it moves with, if asked, and that's known: all the lines and
// curves that move with it, but those for construction, and obstacles; or
// else what it's part of: the rigid body it's of, all its curves but those
// for construction; or the closed loop of curves joined end to end that it's
// in; and what's closed of those filled, in a workplane.
bool ResolveSide(hEntity he, bool curveOnly, bool wholeBody, bool flat, Side *s) {
    s->from = he;
    s->curveOnly = curveOnly;
    s->wholeBody = wholeBody;
    s->body = 0;
    s->ofBody = false;
    s->flat = flat;
    s->curves.clear();
    s->loops.clear();
    s->region = false;
    s->made = false;
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(!e || !(e->IsPoint() || IsCurveType(e))) return false;
    s->curves = { he };
    std::vector<hEntity> movesWith;
    if(!e->IsPoint() && !curveOnly && wholeBody && SS.PoseBodyOf(he, &movesWith)) {
        s->body = SS.PoseBodyStamp(he);
        s->ofBody = true;
        for(hEntity h : movesWith) {
            Entity *o = SK.entity.FindByIdNoOops(h);
            if(h == he || !o || !IsCurveType(o) || o->construction || o->obstacle) continue;
            s->curves.push_back(h);
        }
        Once(&s->curves);
    }
    if(!e->IsPoint() && !curveOnly && !s->ofBody) {
        bool inBody = false;
        // An obstacle is never of a rigid body, which is of the mechanism.
        if(e->group.v != 0 && !e->obstacle) {
            for(const SolveSpaceUI::RigidBody &body : SolveSpaceUI::RigidBodiesOf(e->group)) {
                auto ofBody = [&](const Entity *x) {
                    int n = ConstraintBase::CurvePoints(x);
                    if(n <= 0) return false;
                    for(int i = 0; i < n; i++) {
                        if(std::find(body.points.begin(), body.points.end(), x->point[i]) ==
                           body.points.end()) {
                            return false;
                        }
                    }
                    return true;
                };
                if(!ofBody(e)) continue;
                s->curves.clear();
                for(const Entity &o : SK.entity) {
                    if(o.group != e->group || !IsCurveType(&o) || !ofBody(&o)) continue;
                    if((o.construction && o.h != he) || o.obstacle) continue;
                    s->curves.push_back(o.h);
                }
                inBody = true;
                break;
            }
        }
        if(!inBody && e->type != Entity::Type::CIRCLE &&
           e->type != Entity::Type::CUBIC_PERIODIC) {
            std::vector<hEntity> loop = LoopThrough(he);
            if(!loop.empty()) s->curves = loop;
        }
    }
    if(!curveOnly) FindLoops(s);
    CollectMadeFrom(s);
    return true;
}

// What a side's pieces will be made from, all of it, once each.
void CollectMadeFrom(Side *s) {
    s->params.clear();
    s->copied.clear();
    std::function<void(hEntity, int)> from = [&](hEntity h, int depth) {
        Entity *x = SK.entity.FindByIdNoOops(h);
        if(!x || depth > 4) return;
        for(int i = 0; i < 8; i++) if(x->param[i].v) s->params.push_back(x->param[i]);
        switch(x->type) {
            case Entity::Type::POINT_N_TRANS:
            case Entity::Type::POINT_N_ROT_TRANS:
            case Entity::Type::POINT_N_COPY:
            case Entity::Type::POINT_N_ROT_AA:
            case Entity::Type::POINT_N_ROT_AXIS_TRANS:
            case Entity::Type::NORMAL_N_COPY:
            case Entity::Type::NORMAL_N_ROT:
            case Entity::Type::NORMAL_N_ROT_AA:
            case Entity::Type::DISTANCE_N_COPY:
                s->copied.push_back(h);
                break;
            default:
                break;
        }
        for(int i = 0; i < MAX_POINTS_IN_ENTITY; i++) if(x->point[i].v) from(x->point[i], depth + 1);
        if(x->normal.v) from(x->normal, depth + 1);
        if(x->distance.v) from(x->distance, depth + 1);
        if(x->workplane.v && x->workplane != Entity::FREE_IN_3D) from(x->workplane, depth + 1);
    };
    for(hEntity h : s->curves) from(h, 0);
    Once(&s->params);
    Once(&s->copied);
}

// A side that's just these lines and curves, as a body of them: what's
// closed of them filled, in a workplane, if asked.
void ResolveCurves(const std::vector<hEntity> &curves, bool flat, Side *s, bool fill = true) {
    s->curves = curves;
    Once(&s->curves);
    s->from = s->curves.empty() ? Entity::NO_ENTITY : s->curves[0];
    s->curveOnly = false;
    s->wholeBody = false;
    s->body = 0;
    s->ofBody = true;
    s->flat = flat;
    s->loops.clear();
    s->region = false;
    s->made = false;
    if(fill) FindLoops(s);
    CollectMadeFrom(s);
}

// Of a list kept in order, those with these handles, also in order, each as
// found, or NULL: one by one, if they're few; or else all along the list at
// once, which is quicker for many.
template<class T, class H, class F>
void EachOf(IdList<T, H> &list, const std::vector<H> &handles, const F &f) {
    size_t many = (size_t)list.n / 16;
    if(handles.size() <= many) {
        for(H h : handles) f(list.FindByIdNoOops(h));
        return;
    }
    auto it = list.begin();
    for(H h : handles) {
        while(it != list.end() && it->h.v < h.v) ++it;
        f((it != list.end() && it->h.v == h.v) ? &*it : (T *)NULL);
    }
}

// The numbers the pieces are made from, as they are now.
void ValuesNow(const Side &s, std::vector<double> *values) {
    values->clear();
    values->reserve(s.params.size() + 9 * s.copied.size());
    EachOf(SK.param, s.params, [&](Param *p) { values->push_back(p ? p->val : 0); });
    EachOf(SK.entity, s.copied, [&](Entity *e) {
        if(!e) {
            values->push_back(0);
            return;
        }
        Vector p = e->numPoint;
        Quaternion q = e->numNormal;
        for(double x : { p.x, p.y, p.z, q.w, q.vx, q.vy, q.vz, e->numDistance,
                         (double)e->timesApplied }) {
            values->push_back(x);
        }
    });
}

// The pieces of a curve, as they are now, in the frame.
void PiecesOf(const Side &s, int curve, const Frame &f, std::vector<Piece> *out) {
    Entity *e = SK.GetEntity(s.curves[curve]);
    Piece pc;
    pc.curve = curve;
    if(e->IsPoint()) {
        pc.kind = Piece::Kind::POINT;
        pc.p[0] = f.In(e->PointGetNum());
        out->push_back(pc);
        return;
    }
    switch(e->type) {
        case Entity::Type::LINE_SEGMENT:
            pc.kind = Piece::Kind::SEGMENT;
            pc.p[0] = f.In(SK.GetEntity(e->point[0])->PointGetNum());
            pc.p[1] = f.In(SK.GetEntity(e->point[1])->PointGetNum());
            pc.t0 = 0;
            pc.t1 = 1;
            out->push_back(pc);
            return;
        case Entity::Type::CIRCLE:
        case Entity::Type::ARC_OF_CIRCLE: {
            Quaternion q = e->Normal()->NormalGetNum();
            Vector c = SK.GetEntity(e->point[0])->PointGetNum(),
                   u = q.RotationU(), v = q.RotationV();
            double r = e->CircleGetRadiusNum(), t0 = 0, span = 2 * PI;
            if(e->type == Entity::Type::ARC_OF_CIRCLE) {
                double tb;
                e->ArcGetAngles(&t0, &tb, &span);
            }
            if(!f.flat || fabs(q.RotationN().Dot(f.n)) > 1 - 1e-9) {
                pc.kind = Piece::Kind::ARC;
                pc.c = f.In(c);
                pc.u = f.InWay(u);
                pc.v = f.InWay(v);
                pc.r = r;
                pc.t0 = t0;
                pc.t1 = t0 + span;
                out->push_back(pc);
                return;
            }
            // Tilted to the workplane, flattened, it's not round: as lines,
            // finely, still by angle.
            int n = max(4, (int)ceil(96 * span / (2 * PI)));
            for(int i = 0; i < n; i++) {
                double a = t0 + span * i / n, b = t0 + span * (i + 1) / n;
                pc.kind = Piece::Kind::SEGMENT;
                pc.p[0] = f.In(c.Plus(u.ScaledBy(r * cos(a))).Plus(v.ScaledBy(r * sin(a))));
                pc.p[1] = f.In(c.Plus(u.ScaledBy(r * cos(b))).Plus(v.ScaledBy(r * sin(b))));
                pc.t0 = a;
                pc.t1 = b;
                out->push_back(pc);
            }
            return;
        }
        case Entity::Type::CUBIC:
        case Entity::Type::CUBIC_PERIODIC:
            for(int k = 0; k < e->CubicSegments(); k++) {
                Vector q[4];
                e->CubicSegmentNum(k, q);
                pc.kind = Piece::Kind::BEZIER;
                for(int i = 0; i < 4; i++) pc.p[i] = f.In(q[i]);
                pc.t0 = k;
                pc.t1 = k + 1;
                out->push_back(pc);
            }
            return;
        default:
            return;
    }
}

// Whether the loops still go round, each curve's end where the next starts.
bool LoopsClosed(const Side &s, const std::vector<Piece> &pieces) {
    std::vector<int> first(s.curves.size(), -1), last(s.curves.size(), -1);
    for(int i = 0; i < (int)pieces.size(); i++) {
        if(first[pieces[i].curve] < 0) first[pieces[i].curve] = i;
        last[pieces[i].curve] = i;
    }
    auto startOf = [&](const Side::Part &p) {
        return p.forward ? pieces[first[p.curve]].At(pieces[first[p.curve]].t0)
                         : pieces[last[p.curve]].At(pieces[last[p.curve]].t1);
    };
    auto endOf = [&](const Side::Part &p) {
        return p.forward ? pieces[last[p.curve]].At(pieces[last[p.curve]].t1)
                         : pieces[first[p.curve]].At(pieces[first[p.curve]].t0);
    };
    for(const std::vector<Side::Part> &loop : s.loops) {
        for(size_t i = 0; i < loop.size(); i++) {
            if(first[loop[i].curve] < 0) return false;
            if(!Meet(endOf(loop[i]), startOf(loop[(i + 1) % loop.size()]))) return false;
        }
    }
    return true;
}

// Its pieces, as it is now: as they were, if nothing they're made from has
// changed; or made again, in the tree as it was, refitted, if they're the
// same pieces; or the tree built again, if not. False if what it was found
// to be isn't so any more, as a loop that's come open.
bool MakeGeometry(Side *s, const Frame &f) {
    // Kept, rather than made for each, as it's asked for so often.
    static std::vector<double> now;
    ValuesNow(*s, &now);
    if(s->made && s->frame.Same(f) && now == s->values) return true;
    std::vector<Piece> pieces;
    for(int i = 0; i < (int)s->curves.size(); i++) PiecesOf(*s, i, f, &pieces);
    if(pieces.empty()) return false;
    if(!LoopsClosed(*s, pieces)) return false;
    std::vector<int> loopOf(s->curves.size(), -1), along(s->curves.size(), 1);
    for(int l = 0; l < (int)s->loops.size(); l++) {
        for(const Side::Part &p : s->loops[l]) {
            loopOf[p.curve] = l;
            along[p.curve] = p.forward ? 1 : -1;
        }
    }
    for(Piece &pc : pieces) {
        pc.loop = s->region ? loopOf[pc.curve] : -1;
        pc.along = along[pc.curve];
    }
    Geometry &g = s->geom;
    if(s->made && pieces.size() == g.pieces.size() && s->order.size() == pieces.size() &&
       g.flat == f.flat) {
        for(size_t i = 0; i < pieces.size(); i++) g.pieces[s->order[i]] = pieces[i];
        g.Refit();
    } else {
        g.flat = f.flat;
        g.loops = s->region ? (int)s->loops.size() : 0;
        g.pieces = pieces;
        g.Build(&s->order);
    }
    // Which way's out, which can change, as a loop's turned over.
    g.FindOutward();
    s->values = now;
    s->frame = f;
    s->made = true;
    s->making = ++makings;
    return true;
}

std::map<std::pair<uint32_t, int>, Side> sides;

// A side of a rule, found and made as it is now; or none, if it's of
// nothing that can be. Found again if the body it's to be, if it is, isn't
// the one it was found to be, or is now known, or no longer.
Side *SideOf(const Constraint &c, bool second, const Frame &f, uint64_t stamp) {
    Side &s = sides[{ c.h.v, second ? 1 : 0 }];
    hEntity he = second ? c.entityB : c.entityA;
    bool curveOnly = second ? c.other2 : c.other;
    bool wholeBody = !curveOnly && (second ? c.wholeBody2 : c.wholeBody) != 0;
    uint64_t body = wholeBody ? SS.PoseBodyStamp(he) : 0;
    for(int attempt = 0; attempt < 2; attempt++) {
        if(attempt > 0 || s.stamp != stamp || s.from != he || s.curveOnly != curveOnly ||
           s.wholeBody != wholeBody || s.body != body || s.flat != f.flat) {
            s.stamp = 0;
            if(!ResolveSide(he, curveOnly, wholeBody, f.flat, &s)) return NULL;
            s.stamp = stamp;
        }
        if(MakeGeometry(&s, f)) return &s;
    }
    s.stamp = 0;
    return NULL;
}

// Everything that moves in a group, as the first thing of its obstacles'
// rules: each of its bodies that moves, as the moves have them, a part of its
// own, measured on its own, all its lines and curves but those for
// construction, and obstacles; or, while the bodies aren't known, all of the
// group's own, as one. Found once for all of a group's obstacles, in a frame,
// and found again when how the sketch is made changes, or the bodies do; its
// parts each made only as they're asked for. And the lines and curves that
// move, in order, to tell an obstacle that moves with them.
struct Everything {
    uint64_t                stamp = 0;
    uint64_t                bodies = 0;
    bool                    flat = false;
    std::vector<Side>       parts;
    std::vector<hEntity>    moving;
    // Which finding of any of it this is, never the same twice.
    uint64_t                resolvedAs = 0;
};
std::map<std::pair<uint32_t, uint32_t>, Everything> everything;
// How many times any of it has been found again.
uint64_t everythingResolves = 0;

// Which bodies a group's are, as last found, as one number; 0 if not known.
uint64_t BodiesKeyOf(hGroup hg) {
    auto it = SS.poseBodies.find(hg.v);
    return (it != SS.poseBodies.end() && it->second.found) ? it->second.version : 0;
}

void ResolveEverything(hGroup hg, bool flat, Everything *ev) {
    ev->resolvedAs = ++everythingResolves;
    ev->parts.clear();
    ev->moving.clear();
    auto counts = [](const Entity *e) {
        return e && IsCurveType(e) && !e->construction && !e->obstacle;
    };
    std::vector<std::vector<hEntity>> of;
    auto it = SS.poseBodies.find(hg.v);
    if(it != SS.poseBodies.end() && it->second.found) {
        const SolveSpaceUI::PoseBodies &pb = it->second;
        for(size_t i = 0; i < pb.curves.size() && i < pb.bodyOf.size(); i++) {
            int b = pb.bodyOf[i];
            if(b < 0 || b >= (int)pb.moving.size() || !pb.moving[b]) continue;
            ev->moving.push_back(pb.curves[i]);
            if(!counts(SK.entity.FindByIdNoOops(pb.curves[i]))) continue;
            if((int)of.size() <= b) of.resize(b + 1);
            of[b].push_back(pb.curves[i]);
        }
    } else {
        // Not what's held where it is, all of its points, as a base; and
        // nothing filled, since what's closed round of them all, as a
        // four-bar's links, is no one thing's inside.
        std::vector<hEntity> fixed;
        for(const Constraint &c : SK.constraint) {
            if(c.group == hg && c.type == Constraint::Type::WHERE_DRAGGED) fixed.push_back(c.ptA);
        }
        of.resize(1);
        SK.ForEachEntityOf(hg, [&](const Entity &e) {
            if(!counts(&e)) return;
            int n = ConstraintBase::CurvePoints(&e);
            bool held = n > 0;
            for(int i = 0; i < n && held; i++) {
                held = std::find(fixed.begin(), fixed.end(), e.point[i]) != fixed.end();
            }
            if(!held) of[0].push_back(e.h);
        });
    }
    Once(&ev->moving);
    bool known = (it != SS.poseBodies.end() && it->second.found);
    for(const std::vector<hEntity> &curves : of) {
        if(curves.empty()) continue;
        ev->parts.emplace_back();
        ResolveCurves(curves, flat, &ev->parts.back(), /*fill=*/known);
    }
}

// Found as it is now, its parts not yet made.
Everything *EverythingOf(const Constraint &c, const Frame &f, uint64_t stamp) {
    Everything &ev = everything[{ c.group.v, c.workplane.v }];
    uint64_t bodies = BodiesKeyOf(c.group);
    if(ev.stamp != stamp || ev.bodies != bodies || ev.flat != f.flat) {
        ResolveEverything(c.group, f.flat, &ev);
        ev.stamp = stamp;
        ev.bodies = bodies;
        ev.flat = f.flat;
    }
    return &ev;
}

// One of its parts, made as it is now; found all again, once, if it can't
// be, as where a loop's come open; or none.
Side *PartOf(Everything *ev, int p, hGroup hg, const Frame &f) {
    for(int attempt = 0; attempt < 2; attempt++) {
        if(p < 0 || p >= (int)ev->parts.size()) return NULL;
        if(MakeGeometry(&ev->parts[p], f)) return &ev->parts[p];
        ResolveEverything(hg, f.flat, ev);
    }
    return NULL;
}

// Whether an obstacle's rule counts: only that of the first of the lines and
// curves of its loop, as each has one; and not while the obstacle moves with
// the mechanism, which then can't be kept out of it; nor, of a work area,
// one that's not closed round, which has no inside to keep to.
bool ObstacleCounts(const Constraint &c, const Side &B, const Everything &ev) {
    if(c.type == Constraint::Type::OVERLAP_INSIDE && !B.region) return false;
    for(hEntity h : B.curves) {
        if(h.v < c.entityB.v) return false;
        if(std::binary_search(ev.moving.begin(), ev.moving.end(), h,
                              [](hEntity a, hEntity b) { return a.v < b.v; })) {
            return false;
        }
    }
    return !B.curves.empty();
}

// Of each obstacle's line or curve, the lines and curves of the obstacle it's
// of, as the sketch was made when that was found; and of each obstacle's
// rule, whether its curve is the first of those, as only then it counts.
// Found once for each making of the sketch, before any of a rule's sides is,
// as most of a loop's rules don't count, and needn't be made at all.
std::map<uint32_t, std::pair<uint64_t, std::vector<hEntity>>> shapes;
std::map<uint32_t, std::pair<uint64_t, bool>> firstOfLoop;

bool FirstOfItsLoop(const Constraint &c, uint64_t stamp) {
    auto &first = firstOfLoop[c.h.v];
    if(first.first != stamp) {
        std::vector<hEntity> shape = SS.ObstacleShapeOf(c.entityB, stamp);
        first = { stamp, !shape.empty() && shape[0] == c.entityB };
    }
    return first.second;
}

// How far apart two boxes are, in a frame: none where they overlap.
double BoxGap(Vector alo, Vector ahi, Vector blo, Vector bhi) {
    double dx = max(0.0, max(alo.x - bhi.x, blo.x - ahi.x)),
           dy = max(0.0, max(alo.y - bhi.y, blo.y - ahi.y)),
           dz = max(0.0, max(alo.z - bhi.z, blo.z - ahi.z));
    return sqrt(dx * dx + dy * dy + dz * dz);
}

// The place on a side, as the curve, and where along it, that a rule's held
// at: on a circle or an arc, the way from its centre, too.
ConstraintBase::OverlapWitness WitnessOf(const Side &s, const Hit &h) {
    ConstraintBase::OverlapWitness w = {};
    const Piece &pc = s.geom.pieces[h.piece];
    w.entity = s.curves[pc.curve];
    w.t = h.t;
    Entity *e = SK.GetEntity(w.entity);
    if(e->type == Entity::Type::CIRCLE || e->type == Entity::Type::ARC_OF_CIRCLE) {
        Quaternion q = e->Normal()->NormalGetNum();
        w.dir = q.RotationU().ScaledBy(cos(h.t)).Plus(q.RotationV().ScaledBy(sin(h.t)));
    }
    return w;
}

// Where it was last held, unbroken, by the nearest places on the two, for a
// rule that they stay apart: to tell where they've crossed since, and to
// hold them apart there again.
struct Remembered {
    ConstraintBase::OverlapWitness a, b;
    Vector                         n, rel;
};
// By the rule, and of an obstacle's, which part; -1 for any other.
std::map<std::pair<uint32_t, int>, Remembered> remembered;

}

// How it is now: whether it's broken, by how much, where it's shown; and if
// it's broken, where to hold the two, as touching, to mend it.
struct SolveSpaceUI::OverlapVerdict {
    bool                            measured = false;
    bool                            broken = false;
    double                          by = 0;
    Vector                          at, to;
    bool                            hold = false;
    ConstraintBase::OverlapContact  contact = {};
    // Whether it's held with the place on the second thing first.
    bool                            secondFirst = false;
    // And, unbroken, how much more it keeps to than it must, held where it's
    // nearest to being broken: where a curve curves away from where it was
    // held, as when sliding round it, to be held again there.
    double                          slack = 0;
};

bool SolveSpaceUI::OverlapNeedsRegion(Constraint::Type type) {
    return type == Constraint::Type::OVERLAP_INSIDE || type == Constraint::Type::OVERLAP_NOT_INSIDE;
}

// What a side of a rule is, in words.
std::string SolveSpaceUI::OverlapSideName(const Constraint &c, bool second) {
    if(c.IsObstacleRule() && !second) {
        Everything *ev = EverythingOf(c, FrameOf(c), StructureStamp());
        int n = (int)ev->parts.size();
        if(BodiesKeyOf(c.group) == 0) return "everything of the group's own";
        return ssprintf("everything that moves, %d bod%s", n, n == 1 ? "y" : "ies");
    }
    Side *s = SideOf(c, second, FrameOf(c), StructureStamp());
    if(!s) return "(missing)";
    Entity *e = SK.GetEntity(second ? c.entityB : c.entityA);
    if(e->IsPoint()) return ssprintf("the point %s", e->DescriptionString().c_str());
    std::string closed = s->region ? ssprintf(", %d closed, filled", (int)s->loops.size()) : "";
    if(s->ofBody) {
        return ssprintf("the body %s moves with, %d curve%s%s", e->DescriptionString().c_str(),
                        (int)s->curves.size(), s->curves.size() == 1 ? "" : "s", closed.c_str());
    }
    if(s->curves.size() == 1) {
        return ssprintf("%s%s", e->DescriptionString().c_str(), s->region ? ", filled" : "");
    }
    return ssprintf("%d curves with %s%s", (int)s->curves.size(),
                    e->DescriptionString().c_str(), closed.c_str());
}

bool SolveSpaceUI::OverlapSideIsRegion(const Constraint &c, bool second) {
    if(c.IsObstacleRule() && !second) {
        Everything *ev = EverythingOf(c, FrameOf(c), StructureStamp());
        for(const Side &s : ev->parts) {
            if(s.region) return true;
        }
        return false;
    }
    Side *s = SideOf(c, second, FrameOf(c), StructureStamp());
    return s && s->region;
}

std::vector<hEntity> SolveSpaceUI::OverlapSideCurves(const Constraint &c, bool second) {
    if(c.IsObstacleRule() && !second) {
        Everything *ev = EverythingOf(c, FrameOf(c), StructureStamp());
        std::vector<hEntity> all;
        for(const Side &s : ev->parts) all.insert(all.end(), s.curves.begin(), s.curves.end());
        Once(&all);
        return all;
    }
    Side *s = SideOf(c, second, FrameOf(c), StructureStamp());
    return s ? s->curves : std::vector<hEntity>();
}

std::string SolveSpaceUI::OverlapBodyFallback(const Constraint &c, bool second) {
    if(c.IsObstacleRule()) return "";
    if((second ? c.other2 : c.other) || !(second ? c.wholeBody2 : c.wholeBody)) return "";
    hEntity he = second ? c.entityB : c.entityA;
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(e && e->IsPoint()) return "a point is only itself";
    std::string why;
    if(PoseBodyOf(he, NULL, &why)) return "";
    return why + ", so counted as what it's part of";
}

namespace {
// The groups of the curves of a rule's sides that count as the whole bodies
// they move with, each once.
void BodyGroupsOf(const Constraint &c, std::vector<hGroup> *groups) {
    if(!c.IsOverlapRule()) return;
    // And of an obstacle's, its own, of which everything that moves is.
    if(c.IsObstacleRule() &&
       std::find(groups->begin(), groups->end(), c.group) == groups->end()) {
        groups->push_back(c.group);
    }
    for(bool second : { false, true }) {
        if((second ? c.other2 : c.other) || !(second ? c.wholeBody2 : c.wholeBody)) continue;
        Entity *e = SK.entity.FindByIdNoOops(second ? c.entityB : c.entityA);
        if(!e || e->IsPoint()) continue;
        if(std::find(groups->begin(), groups->end(), e->group) == groups->end()) {
            groups->push_back(e->group);
        }
    }
}
}

void SolveSpaceUI::FindPoseBodiesFor(const Constraint &c) {
    std::vector<hGroup> groups;
    BodyGroupsOf(c, &groups);
    for(hGroup hg : groups) FindPoseBodies(hg);
}

void SolveSpaceUI::ForgetOverlapRule(hConstraint hc) {
    remembered.erase(remembered.lower_bound({ hc.v, INT_MIN }),
                     remembered.upper_bound({ hc.v, INT_MAX }));
    sides.erase({ hc.v, 0 });
    sides.erase({ hc.v, 1 });
}

// Each rule that what's tagged to be deleted takes either of its sides away
// from, tagged too: a loop, or a curve, by any of it; a body, rigid or as it
// moves, by all of it, or a rigid one by its label, but not by a line or two
// of it, which leaves the body. Not an obstacle's, which goes with it, made
// again from what's left.
void SolveSpaceUI::TagOverlapRulesOfDeleted() {
    auto deleted = [](hEntity he) {
        if(!he.isFromRequest()) return false;
        Request *r = SK.request.FindByIdNoOops(he.request());
        return r && r->tag != 0;
    };
    for(Constraint &c : SK.constraint) {
        if(!c.IsOverlapRule() || c.IsObstacleRule() || c.tag) continue;
        for(int second = 0; second < 2 && !c.tag; second++) {
            hEntity he = second ? c.entityB : c.entityA;
            bool curveOnly = second ? c.other2 : c.other;
            bool wholeBody = !curveOnly && (second ? c.wholeBody2 : c.wholeBody) != 0;
            Side s;
            if(!ResolveSide(he, curveOnly, wholeBody, FrameOf(c).flat, &s)) continue;
            Entity *e = SK.entity.FindByIdNoOops(he);
            const RigidBody *rigid = NULL;
            std::vector<RigidBody> bodies;
            if(e && !e->IsPoint() && !curveOnly && !s.ofBody && e->group.v != 0 && !e->obstacle) {
                bodies = RigidBodiesOf(e->group);
                for(const RigidBody &body : bodies) {
                    int n = ConstraintBase::CurvePoints(e);
                    bool of = n > 0;
                    for(int i = 0; i < n && of; i++) {
                        of = std::find(body.points.begin(), body.points.end(), e->point[i]) !=
                             body.points.end();
                    }
                    if(of) {
                        rigid = &body;
                        break;
                    }
                }
            }
            bool gone;
            if(s.ofBody || rigid) {
                gone = !s.curves.empty();
                for(hEntity h : s.curves) gone = gone && deleted(h);
                for(size_t i = 0; rigid && i < rigid->constraints.size() && !gone; i++) {
                    Constraint *k = SK.constraint.FindByIdNoOops(rigid->constraints[i]);
                    gone = k && k->tag != 0;
                }
                if(rigid && rigid->label.v) {
                    Constraint *k = SK.constraint.FindByIdNoOops(rigid->label);
                    gone = gone || (k && k->tag != 0);
                }
            } else {
                gone = deleted(he);
                for(hEntity h : s.curves) gone = gone || deleted(h);
            }
            if(gone) c.tag = 1;
        }
    }
}

// The verdict of a rule between two sides, as they're made; of an obstacle's,
// the first being one part of everything that moves, and remembered as that
// part, as held apart.
static SolveSpaceUI::OverlapVerdict JudgePair(const Constraint &c, const Side &A, const Side &B,
                                              const Frame &f, bool remember, bool dragging,
                                              int part) {
    SolveSpaceUI::OverlapVerdict v;
    const Geometry &GA = A.geom, &GB = B.geom;
    PairHit pair = OverlapGeom::NearestPair(GA, GB, /*bEdge=*/false), swapped;
    if(pair.a.piece < 0 || pair.b.piece < 0) return v;
    swapped.a = pair.b;
    swapped.b = pair.a;
    swapped.d = pair.d;
    v.measured = true;
    const double tol = 1e2 * LENGTH_EPS;
    double g = max(0.0, c.valA);
    auto contact = [&](const Side &S1, const Hit &w1, const Side &S2, const Hit &w2,
                       Vector n, double offset) {
        v.hold = n.Magnitude() > 0.5;
        v.secondFirst = (&S1 == &B);
        v.contact.a = WitnessOf(S1, w1);
        v.contact.b = WitnessOf(S2, w2);
        v.contact.n = f.OutWay(n);
        v.contact.offset = offset;
    };
    v.at = f.Out(pair.a.at);
    v.to = f.Out(pair.b.at);

    switch(c.type) {
        case Constraint::Type::OVERLAP_APART: {
            Extreme ab, ba;
            if(B.region) ab = OverlapGeom::ExtremeGap(GA, GB, /*outermost=*/false, tol, &pair);
            if(A.region) ba = OverlapGeom::ExtremeGap(GB, GA, /*outermost=*/false, tol, &swapped);
            bool abIn = ab.found && ab.gap < -tol,
                 baIn = ba.found && ba.gap < -tol;
            bool crossing = pair.d < tol;
            // Apart at least just, since touching is overlapping.
            g = max(g, 10 * tol);
            v.broken = crossing || pair.d < g - tol || abIn || baIn;
            v.by = (abIn || baIn) ? g + max(abIn ? -ab.gap : 0.0, baIn ? -ba.gap : 0.0)
                                  : g - pair.d;
            // Where they've crossed since they were last held apart, there,
            // as they were.
            auto it = remembered.find({ c.h.v, part });
            bool known = it != remembered.end() &&
                         SK.entity.FindByIdNoOops(it->second.a.entity) &&
                         SK.entity.FindByIdNoOops(it->second.b.entity);
            if(known) {
                const Remembered &r = it->second;
                Vector a1 = f.In(ConstraintBase::OverlapWitnessNum(r.a)),
                       b1 = f.In(ConstraintBase::OverlapWitnessNum(r.b)),
                       n = f.InWay(r.n);
                double s = a1.Minus(b1).Dot(n);
                // Dragged through, though it's apart again: where it went,
                // as B sees it, crosses B; which a point has nothing to.
                bool through = false;
                if(dragging && !v.broken && s < -tol && GB.pieces[0].kind != Piece::Kind::POINT) {
                    Geometry path;
                    path.flat = f.flat;
                    Piece step;
                    step.kind = Piece::Kind::SEGMENT;
                    step.p[0] = b1.Plus(f.InWay(r.rel));
                    step.p[1] = a1;
                    step.t1 = 1;
                    path.pieces = { step };
                    path.Build();
                    through = OverlapGeom::NearestPair(path, GB, /*bEdge=*/false, tol).d < tol;
                }
                if(through) {
                    v.broken = true;
                    v.by = g - s;
                }
                // Held as they were apart, only where how they are now can't
                // tell which way to part them: gone through, or crossing.
                if((through || (crossing && !abIn && !baIn)) && s < g - tol) {
                    v.hold = true;
                    v.contact.a = r.a;
                    v.contact.b = r.b;
                    v.contact.n = r.n;
                    v.contact.offset = g;
                    break;
                }
            }
            if(!v.broken) {
                // Where they're nearest, as it would be held there, and how much
                // further apart than they must be.
                if(!crossing) {
                    contact(A, pair.a, B, pair.b, pair.a.at.Minus(pair.b.at).WithMagnitude(1), g);
                    v.slack = pair.d - g;
                }
                break;
            }
            if(abIn && (!baIn || -ab.gap >= -ba.gap)) {
                contact(A, ab.at, B, ab.edge, ab.out, g);
                v.at = f.Out(ab.at.at);
                v.to = f.Out(ab.edge.at);
            } else if(baIn) {
                contact(B, ba.at, A, ba.edge, ba.out, g);
                v.at = f.Out(ba.edge.at);
                v.to = f.Out(ba.at.at);
            } else if(!crossing) {
                contact(A, pair.a, B, pair.b, pair.a.at.Minus(pair.b.at).WithMagnitude(1), g);
            } else if(f.flat) {
                // Crossing, with nothing to go by: square to the second there,
                // toward the first, as most of it is.
                Vector t = GB.pieces[pair.b.piece].Tangent(pair.b.t),
                       n = Vector::From(t.y, -t.x, 0);
                if(n.Magnitude() > 1e-30) {
                    n = n.WithMagnitude(1);
                    Vector mid = GA.Lo().Plus(GA.Hi()).ScaledBy(0.5);
                    if(mid.Minus(pair.b.at).Dot(n) < 0) n = n.ScaledBy(-1);
                    contact(A, pair.a, B, pair.b, n, g);
                }
            }
            break;
        }

        case Constraint::Type::OVERLAP_OVERLAPS: {
            bool touching = pair.d <= tol;
            Extreme ab, ba;
            if(B.region) ab = OverlapGeom::ExtremeGap(GA, GB, /*outermost=*/false, tol, &pair);
            if(A.region) ba = OverlapGeom::ExtremeGap(GB, GA, /*outermost=*/false, tol, &swapped);
            double depth = 0;
            if(ab.found) depth = max(depth, -ab.gap);
            if(ba.found) depth = max(depth, -ba.gap);
            bool regions = A.region || B.region;
            if(g <= tol || !regions) {
                v.broken = !(touching || depth > tol);
                v.by = pair.d;
            } else {
                v.broken = depth < g - tol;
                v.by = g - depth;
            }
            if(!v.broken) break;
            if(!touching && depth <= tol) {
                if(B.region) {
                    contact(A, pair.a, B, pair.b, GB.OutwardAt(pair.b), regions ? -g : 0);
                } else if(A.region) {
                    contact(B, pair.b, A, pair.a, GA.OutwardAt(pair.a), -g);
                } else {
                    contact(A, pair.a, B, pair.b, pair.a.at.Minus(pair.b.at).WithMagnitude(1), 0);
                }
            } else if(ab.found) {
                contact(A, ab.at, B, ab.edge, ab.out, -g);
                v.at = f.Out(ab.at.at);
                v.to = f.Out(ab.edge.at);
            } else if(ba.found) {
                contact(B, ba.at, A, ba.edge, ba.out, -g);
                v.at = f.Out(ba.edge.at);
                v.to = f.Out(ba.at.at);
            }
            break;
        }

        case Constraint::Type::OVERLAP_INSIDE:
        case Constraint::Type::OVERLAP_NOT_INSIDE: {
            if(!B.region) {
                v.measured = false;
                break;
            }
            Extreme out = OverlapGeom::ExtremeGap(GA, GB, /*outermost=*/true, tol, &pair);
            if(!out.found) break;
            v.at = f.Out(out.at.at);
            v.to = f.Out(out.edge.at);
            // Held where it's furthest out, either way; with how much more
            // it keeps to, unbroken, than it must.
            if(c.type == Constraint::Type::OVERLAP_INSIDE) {
                v.broken = out.gap > -g + tol;
                v.by = out.gap + g;
                v.slack = -g - out.gap;
                contact(A, out.at, B, out.edge, out.out, -g);
            } else {
                v.broken = out.gap < g - tol;
                v.by = g - out.gap;
                v.slack = out.gap - g;
                contact(A, out.at, B, out.edge, out.out, g);
            }
            break;
        }

        default:
            v.measured = false;
            break;
    }
    // Remembered as held apart, as the nearest places, for when they cross.
    if(remember && c.type == Constraint::Type::OVERLAP_APART && !v.broken && pair.d > tol) {
        Remembered r;
        r.a = WitnessOf(A, pair.a);
        r.b = WitnessOf(B, pair.b);
        r.n = f.OutWay(pair.a.at.Minus(pair.b.at).WithMagnitude(1));
        r.rel = f.OutWay(pair.a.at.Minus(pair.b.at));
        remembered[{ c.h.v, part }] = r;
    }
    // What it would hold must be where the places are, or it's not held.
    if(v.hold) {
        Vector a = ConstraintBase::OverlapWitnessNum(v.contact.a),
               b = ConstraintBase::OverlapWitnessNum(v.contact.b);
        if(!std::isfinite(a.x + a.y + a.z + b.x + b.y + b.z) ||
           !std::isfinite(v.contact.n.x + v.contact.n.y + v.contact.n.z)) {
            v.hold = false;
        }
    }
    return v;
}

namespace {
// Of each part asked for, or all of them, made as they are now; false if
// any can't be. Found again once, at most, if what they're of has changed.
bool MakeParts(Everything *ev, int part, hGroup hg, const Frame &f) {
    for(int attempt = 0; attempt < 2; attempt++) {
        uint64_t was = everythingResolves;
        int count = (int)ev->parts.size();
        if(part >= count) return false;
        for(int p = (part >= 0) ? part : 0; p < ((part >= 0) ? part + 1 : count); p++) {
            if(!PartOf(ev, p, hg, f)) return false;
        }
        if(everythingResolves == was) return true;
    }
    return false;
}
}

// Of an obstacle's rule, everything that moves, part by part, each against
// the obstacle: the worst of them, or the one part asked for. Of keeping
// apart, those whose boxes are so far from the obstacle's that they can't be
// worse than the worst so far aren't measured; nor, given a band, those that
// must keep to more than that, as far as their boxes are, which is then said,
// as the least that they keep to, and bound.
static SolveSpaceUI::OverlapVerdict JudgeObstacle(const Constraint &c, bool remember,
                                                  bool dragging, uint64_t stamp, int part,
                                                  double band, bool *bound) {
    SolveSpaceUI::OverlapVerdict v;
    if(bound) *bound = false;
    if(!FirstOfItsLoop(c, stamp)) return v;
    Frame f = FrameOf(c);
    Side *sb = SideOf(c, true, f, stamp);
    if(!sb) return v;
    Everything *ev = EverythingOf(c, f, stamp);
    if(!ObstacleCounts(c, *sb, *ev) || !MakeParts(ev, part, c.group, f)) return v;
    const double tol = 1e2 * LENGTH_EPS;
    const bool apart = (c.type == Constraint::Type::OVERLAP_APART);
    // As much apart as it must be, as JudgePair has it.
    const double g = apart ? max(max(0.0, c.valA), 10 * tol) : max(0.0, c.valA);
    Vector blo = sb->geom.Lo(), bhi = sb->geom.Hi();
    std::vector<std::pair<double, int>> near;
    int count = (int)ev->parts.size();
    for(int p = (part >= 0) ? part : 0; p < ((part >= 0) ? part + 1 : count); p++) {
        const Geometry &ga = ev->parts[p].geom;
        near.push_back({ BoxGap(ga.Lo(), ga.Hi(), blo, bhi), p });
    }
    std::sort(near.begin(), near.end());
    for(const auto &pn : near) {
        if(apart && pn.first > 0) {
            // The most it can be broken by, as near as its box is, apart from
            // the obstacle's; and so of every one after it. Not where the
            // boxes meet, as then it may be in the obstacle, by any depth;
            // nor, to remember each as held apart, at all.
            double most = g - pn.first;
            if(v.measured && !remember && most <= v.by) break;
            if(-most > band) {
                if(!v.measured || most > v.by) {
                    v = SolveSpaceUI::OverlapVerdict();
                    v.measured = true;
                    v.by = most;
                    if(bound) *bound = true;
                }
                break;
            }
        }
        SolveSpaceUI::OverlapVerdict pv =
            JudgePair(c, ev->parts[pn.second], *sb, f, remember, dragging, pn.second);
        if(pv.measured && (!v.measured || pv.by > v.by)) {
            v = pv;
            if(bound) *bound = false;
        }
    }
    return v;
}

SolveSpaceUI::OverlapVerdict SolveSpaceUI::JudgeOverlap(const Constraint &c, bool remember,
                                                        bool dragging, uint64_t stamp) {
    if(stamp == 0) stamp = StructureStamp();
    if(c.IsObstacleRule()) {
        return JudgeObstacle(c, remember, dragging, stamp, -1, VERY_POSITIVE, NULL);
    }
    Frame f = FrameOf(c);
    Side *sa = SideOf(c, false, f, stamp), *sb = SideOf(c, true, f, stamp);
    if(!sa || !sb) return OverlapVerdict();
    return JudgePair(c, *sa, *sb, f, remember, dragging, -1);
}

// Shown as each is now, for every rule; after it's all solved, when the moves
// can be walked, to find the bodies that sides count as. And what's kept of
// rules that are gone, let go.
void SolveSpaceUI::UpdateOverlapRules() {
    // The bodies that any of their sides count as, found again first, if
    // what they're found from has changed, and they can be.
    std::vector<hGroup> bodiesOf;
    for(const Constraint &c : SK.constraint) BodyGroupsOf(c, &bodiesOf);
    for(hGroup hg : bodiesOf) FindPoseBodies(hg);
    // Found only if there are any.
    uint64_t stamp = 0;
    for(Constraint &c : SK.constraint) {
        if(!c.IsOverlapRule()) continue;
        if(stamp == 0) stamp = StructureStamp();
        OverlapVerdict v = JudgeOverlap(c, /*remember=*/true, /*dragging=*/false, stamp);
        c.overlapBroken = v.measured && v.broken;
        c.overlapBy = v.by;
        c.overlapAt = v.at;
        c.overlapTo = v.to;
    }
    for(auto it = sides.begin(); it != sides.end();) {
        Constraint *c = SK.constraint.FindByIdNoOops(hConstraint{ it->first.first });
        if(!c || !c->IsOverlapRule()) {
            it = sides.erase(it);
        } else {
            ++it;
        }
    }
    // And what's kept of obstacles' shapes, as the sketch was made before.
    if(!shapes.empty() || !firstOfLoop.empty()) {
        if(stamp == 0) stamp = StructureStamp();
        for(auto it = shapes.begin(); it != shapes.end();) {
            it = (it->second.first != stamp) ? shapes.erase(it) : std::next(it);
        }
        for(auto it = firstOfLoop.begin(); it != firstOfLoop.end();) {
            it = (it->second.first != stamp) ? firstOfLoop.erase(it) : std::next(it);
        }
    }
    // And everything that moves, of a group that's gone, or that has no
    // obstacles now.
    for(auto it = everything.begin(); it != everything.end();) {
        bool used = false;
        for(const Constraint &c : SK.constraint) {
            used = used || (c.IsObstacleRule() && c.group.v == it->first.first &&
                            c.workplane.v == it->first.second);
        }
        if(!used) {
            it = everything.erase(it);
        } else {
            ++it;
        }
    }
}

uint64_t SolveSpaceUI::OverlapStructureStamp() {
    return StructureStamp();
}

int SolveSpaceUI::OverlapParts(const Constraint &c, uint64_t stamp) {
    if(!c.IsObstacleRule()) return 1;
    if(stamp == 0) stamp = StructureStamp();
    if(!FirstOfItsLoop(c, stamp)) return 0;
    Frame f = FrameOf(c);
    Side *sb = SideOf(c, true, f, stamp);
    if(!sb) return 0;
    Everything *ev = EverythingOf(c, f, stamp);
    return ObstacleCounts(c, *sb, *ev) ? (int)ev->parts.size() : 0;
}

bool SolveSpaceUI::ObstacleRuleCounts(const Constraint &c, std::string *why, uint64_t stamp) {
    if(why) why->clear();
    if(!c.IsObstacleRule()) return true;
    if(stamp == 0) stamp = StructureStamp();
    if(!FirstOfItsLoop(c, stamp)) {
        if(why) *why = "another of its loop's counts for it";
        return false;
    }
    Frame f = FrameOf(c);
    Side *sb = SideOf(c, true, f, stamp);
    if(!sb) {
        if(why) *why = "it can't be measured";
        return false;
    }
    if(c.type == Constraint::Type::OVERLAP_INSIDE && !sb->region) {
        if(why) *why = f.flat ? "it isn't closed round, so has no inside"
                              : "in 3d nothing's filled, so it has no inside";
        return false;
    }
    Everything *ev = EverythingOf(c, f, stamp);
    if(!ObstacleCounts(c, *sb, *ev)) {
        if(why) *why = "it moves with the mechanism, so can't be kept out of";
        return false;
    }
    if(ev->parts.empty()) {
        if(why) *why = "nothing moves";
        return false;
    }
    return true;
}

double SolveSpaceUI::OverlapMargin(const Constraint &c, uint64_t stamp, Vector *way, int part,
                                   double band, bool *bound) {
    if(stamp == 0) stamp = StructureStamp();
    if(bound) *bound = false;
    OverlapVerdict v = c.IsObstacleRule()
                           ? JudgeObstacle(c, /*remember=*/false, /*dragging=*/false, stamp, part,
                                           band, bound)
                           : JudgeOverlap(c, /*remember=*/false, /*dragging=*/false, stamp);
    if(way) {
        *way = Vector::From(0, 0, 0);
        if(v.measured && v.hold) {
            // Held as how far the place on the one is past the other's along
            // the way across: apart, or not all inside, kept to more as that's
            // more; inside, or overlapping, as it's less; and moving the first
            // thing moves the second's place the other way, if that's first.
            bool more = c.type == Constraint::Type::OVERLAP_APART ||
                        c.type == Constraint::Type::OVERLAP_NOT_INSIDE;
            *way = v.contact.n.ScaledBy((more != v.secondFirst) ? 1 : -1);
        }
    }
    return v.measured ? -v.by : NAN;
}

std::vector<hEntity> SolveSpaceUI::ObstacleShapeOf(hEntity he, uint64_t stamp) {
    Entity *e = SK.entity.FindByIdNoOops(he);
    if(!e || !e->obstacle || !IsCurveType(e)) return {};
    if(stamp == 0) stamp = StructureStamp();
    auto &kept = shapes[he.v];
    if(kept.first == stamp) return kept.second;
    std::vector<hEntity> shape = { he };
    if(e->type == Entity::Type::CIRCLE || e->type == Entity::Type::CUBIC_PERIODIC) {
        kept = { stamp, shape };
        return shape;
    }
    // And with it, what the others it comes to are of, just as each would be
    // found on its own, which is round from its end, and so the same as from
    // here, of each come to at its start: so that a loop of many lines is
    // walked round once or twice, not once for each, each through the sketch.
    LoopIndex ix(e);
    int first = ix.IndexOf(he);
    if(first < 0) {
        kept = { stamp, shape };
        return shape;
    }
    std::vector<char> known(ix.all.size(), 0);
    auto keep = [&](int i, const std::vector<hEntity> &of) {
        known[i] = 1;
        if(i == first) return;
        auto &k = shapes[ix.all[i].h.v];
        if(k.first != stamp) k = { stamp, of };
    };
    std::vector<int> from = { first };
    for(size_t f = 0; f < from.size(); f++) {
        int i = from[f];
        if(known[i]) continue;
        LoopWalk w = WalkRound(ix, i);
        std::vector<hEntity> of = w.loop.empty() ? std::vector<hEntity>{ ix.all[i].h } : w.loop;
        Once(&of);
        if(i == first) shape = of;
        keep(i, of);
        // Come to at its start, and not again: round, the loop the same; and
        // where it stopped, stopped the same, if not come to after.
        std::map<int, int> times, last;
        for(size_t p = 0; p < w.came.size(); p++) {
            times[w.came[p]]++;
            last[w.came[p]] = (int)p;
        }
        for(size_t p = 1; p < w.came.size(); p++) {
            int m = w.came[p];
            if(!w.atStart[p] || known[m]) continue;
            if(!w.loop.empty() && times[m] == 1) {
                keep(m, of);
            } else if(w.branched && last[m] == (int)p) {
                keep(m, { ix.all[m].h });
            }
        }
        // Round a loop, each of it not yet known walked from too.
        if(f == 0 && !w.loop.empty()) {
            for(int m : w.came) if(!known[m]) from.push_back(m);
        }
    }
    kept = { stamp, shape };
    return shape;
}

hEntity SolveSpaceUI::ObstaclePartStandIn(const Constraint &c, int part, uint64_t stamp) {
    if(!c.IsObstacleRule()) return Entity::NO_ENTITY;
    if(stamp == 0) stamp = StructureStamp();
    Everything *ev = EverythingOf(c, FrameOf(c), stamp);
    if(part < 0 || part >= (int)ev->parts.size() || ev->parts[part].curves.empty()) {
        return Entity::NO_ENTITY;
    }
    return ev->parts[part].curves[0];
}

std::vector<hConstraint> SolveSpaceUI::ObstacleRulesOf(hEntity he) {
    std::vector<hConstraint> rules;
    std::vector<hEntity> shape = ObstacleShapeOf(he);
    if(shape.empty()) return rules;
    // Of the first of them, which counts for all.
    for(const Constraint &c : SK.constraint) {
        if(c.IsObstacleRule() && c.entityB == shape[0]) rules.push_back(c.h);
    }
    return rules;
}

bool SolveSpaceUI::OverlapSideHas(const Constraint &c, bool second, hEntity he) {
    std::vector<hEntity> curves = OverlapSideCurves(c, second);
    for(hEntity h : curves) {
        if(h == he) return true;
        Entity *e = SK.entity.FindByIdNoOops(h);
        if(!e || e->IsPoint()) continue;
        for(int i = 0; i < ConstraintBase::CurvePoints(e); i++) {
            if(e->point[i] == he) return true;
        }
    }
    return false;
}

// The least and the most of a piece, along d: of a point, a line or an arc,
// exactly; of a cubic, of its control points, which it's all within.
static void ExtentAlong(const Piece &pc, Vector d, double *lo, double *hi) {
    auto take = [&](Vector p) {
        double x = p.Dot(d);
        *lo = min(*lo, x);
        *hi = max(*hi, x);
    };
    switch(pc.kind) {
        case Piece::Kind::POINT:
            take(pc.p[0]);
            break;
        case Piece::Kind::SEGMENT:
            take(pc.p[0]);
            take(pc.p[1]);
            break;
        case Piece::Kind::ARC: {
            take(pc.At(pc.t0));
            take(pc.At(pc.t1));
            double theta = atan2(pc.v.Dot(d), pc.u.Dot(d)), at;
            for(double th : { theta, theta + PI }) {
                if(pc.OnArc(th, &at)) take(pc.At(at));
            }
            break;
        }
        case Piece::Kind::BEZIER:
            for(int i = 0; i < 4; i++) take(pc.p[i]);
            break;
    }
}

double SolveSpaceUI::OverlapGapAlong(const Constraint &c, Vector way, uint64_t stamp, int part) {
    if(c.type != Constraint::Type::OVERLAP_APART) return NAN;
    Frame f = FrameOf(c);
    if(stamp == 0) stamp = StructureStamp();
    if(c.IsObstacleRule() && !FirstOfItsLoop(c, stamp)) return NAN;
    Side *sb = SideOf(c, true, f, stamp);
    if(!sb || sb->geom.pieces.empty()) return NAN;
    // The first thing's pieces; of an obstacle's, of the part asked for, or
    // all of them.
    std::vector<const Geometry *> as;
    if(c.IsObstacleRule()) {
        Everything *ev = EverythingOf(c, f, stamp);
        if(!ObstacleCounts(c, *sb, *ev) || !MakeParts(ev, part, c.group, f)) return NAN;
        for(int p = 0; p < (int)ev->parts.size(); p++) {
            if(part < 0 || p == part) as.push_back(&ev->parts[p].geom);
        }
    } else {
        Side *sa = SideOf(c, false, f, stamp);
        if(!sa) return NAN;
        as.push_back(&sa->geom);
    }
    Vector d = f.InWay(way);
    if(d.Magnitude() < 1e-12) return NAN;
    d = d.WithMagnitude(1);
    double aLo = VERY_POSITIVE, aHi = -VERY_POSITIVE, bLo = VERY_POSITIVE, bHi = -VERY_POSITIVE;
    for(const Geometry *ga : as) {
        for(const Piece &pc : ga->pieces) ExtentAlong(pc, d, &aLo, &aHi);
    }
    if(aLo > aHi) return NAN;
    for(const Piece &pc : sb->geom.pieces) ExtentAlong(pc, d, &bLo, &bHi);
    // As much apart as it must be, as JudgeOverlap has it.
    double g = max(max(0.0, c.valA), 10 * 1e2 * LENGTH_EPS);
    return aLo - bHi - g;
}

// Whether a rule is broken as it is now, along the moves; and how much it
// keeps to, as OverlapMargin, if asked.
bool SolveSpaceUI::OverlapBrokenNow(const Constraint &c, uint64_t stamp, double *margin) {
    OverlapVerdict v = JudgeOverlap(c, /*remember=*/false, /*dragging=*/false, stamp);
    if(margin) *margin = v.measured ? -v.by : NAN;
    return v.measured && v.broken;
}

// Of an obstacle's rule, part by part: whether it's broken now, by as much
// as each part keeps to, or at least so much where that's more than band, as
// OverlapMargin has it; and the way out of each, if asked, as OverlapMargin
// has it, none where that's only at least. The verdict of the whole is the
// worst, but for those that only say they're no worse than band.
bool SolveSpaceUI::ObstaclePartsNow(const Constraint &c, uint64_t stamp, double band,
                                    std::vector<double> *margins, std::vector<Vector> *ways,
                                    std::vector<char> *bound, std::vector<ObstacleNear> *nears) {
    margins->clear();
    if(ways) ways->clear();
    if(bound) bound->clear();
    if(nears) nears->clear();
    if(stamp == 0) stamp = StructureStamp();
    // The obstacle, and everything that moves, found once, all of its parts
    // made; then each part on its own.
    if(!FirstOfItsLoop(c, stamp)) return false;
    Frame f = FrameOf(c);
    Side *sb = SideOf(c, true, f, stamp);
    if(!sb) return false;
    Everything *ev = EverythingOf(c, f, stamp);
    if(!ObstacleCounts(c, *sb, *ev) || !MakeParts(ev, -1, c.group, f)) return false;
    const double tol = 1e2 * LENGTH_EPS;
    const bool apart = (c.type == Constraint::Type::OVERLAP_APART);
    const double g = apart ? max(max(0.0, c.valA), 10 * tol) : max(0.0, c.valA);
    Vector blo = sb->geom.Lo(), bhi = sb->geom.Hi();
    bool broken = false;
    for(size_t p = 0; p < ev->parts.size(); p++) {
        const Side &part = ev->parts[p];
        double m = NAN;
        Vector way = Vector::From(0, 0, 0);
        ObstacleNear where = {};
        bool b = false;
        double near = BoxGap(part.geom.Lo(), part.geom.Hi(), blo, bhi);
        if(apart && near - g > band) {
            // Keeps to more than band, as far as its box is: said so.
            m = near - g;
            b = true;
        } else {
            OverlapVerdict v = JudgePair(c, part, *sb, f, /*remember=*/false, /*dragging=*/false,
                                         (int)p);
            if(v.measured) {
                m = -v.by;
                // Where they're nearest, or furthest in, and on what of each,
                // as it would be held there.
                where.at = v.at;
                where.to = v.to;
                if(v.hold) {
                    where.on = v.secondFirst ? v.contact.b.entity : v.contact.a.entity;
                    where.of = v.secondFirst ? v.contact.a.entity : v.contact.b.entity;
                }
                if(ways && v.hold) {
                    // As OverlapMargin has it.
                    bool more = c.type == Constraint::Type::OVERLAP_APART ||
                                c.type == Constraint::Type::OVERLAP_NOT_INSIDE;
                    way = v.contact.n.ScaledBy((more != v.secondFirst) ? 1 : -1);
                }
            }
        }
        margins->push_back(m);
        if(ways) ways->push_back(way);
        if(bound) bound->push_back(b ? 1 : 0);
        if(nears) nears->push_back(where);
        broken = broken || (std::isfinite(m) && m < -tol);
    }
    return broken;
}

namespace {

// A side's pieces in the order they're made in, the same at every step, so
// that those at one are matched with those at the next: as they're made
// now, kept, to be shared, till they're made again.
std::shared_ptr<const std::vector<Piece>> InOrder(Side *s) {
    if(!s->inOrder || s->inOrderOf != s->making) {
        std::shared_ptr<std::vector<Piece>> pieces = std::make_shared<std::vector<Piece>>();
        pieces->resize(s->order.size());
        for(size_t i = 0; i < s->order.size(); i++) (*pieces)[i] = s->geom.pieces[s->order[i]];
        s->inOrder = pieces;
        s->inOrderOf = s->making;
    }
    return s->inOrder;
}

// Where a piece is, as places: its ends, or its control points; an arc's
// centre and ends; but a whole circle just by its centre, since turned round
// it, it's where it was.
void PlacesOf(const Piece &pc, std::vector<Vector> *places) {
    switch(pc.kind) {
        case Piece::Kind::POINT:
            places->push_back(pc.p[0]);
            break;
        case Piece::Kind::SEGMENT:
            places->push_back(pc.p[0]);
            places->push_back(pc.p[1]);
            break;
        case Piece::Kind::ARC:
            places->push_back(pc.c);
            if(pc.t1 - pc.t0 < 2 * PI - 1e-12) {
                places->push_back(pc.At(pc.t0));
                places->push_back(pc.At(pc.t1));
            }
            break;
        case Piece::Kind::BEZIER:
            for(int i = 0; i < 4; i++) places->push_back(pc.p[i]);
            break;
    }
}

// Each of two lists of pieces, the places of each, as long as they're the
// same kinds of pieces, and circles and arcs of the same radii.
bool PlacesOfBoth(const std::vector<Piece> &was, const std::vector<Piece> &now, double tol,
                  std::vector<Vector> *p, std::vector<Vector> *q) {
    p->clear();
    q->clear();
    if(was.size() != now.size()) return false;
    for(size_t i = 0; i < was.size(); i++) {
        if(was[i].kind != now[i].kind) return false;
        if(was[i].kind == Piece::Kind::ARC && fabs(was[i].r - now[i].r) > tol) return false;
        PlacesOf(was[i], p);
        PlacesOf(now[i], q);
    }
    return p->size() == q->size();
}

// Whether each of the pieces is where it was, as near as matters.
bool Unmoved(const std::vector<Piece> &was, const std::vector<Piece> &now, double tol) {
    std::vector<Vector> p, q;
    if(!PlacesOfBoth(was, now, tol, &p, &q)) return false;
    for(size_t i = 0; i < p.size(); i++) {
        if(p[i].Minus(q[i]).Magnitude() > tol) return false;
    }
    return true;
}

// The most that anywhere on any of the pieces has moved, or a little more:
// of a line or a cubic, as much as its ends or control points did, each
// place on it being as much of each of those; of an arc, its centre, and
// the way round it, as far out as it is.
double MostMoved(const std::vector<Piece> &was, const std::vector<Piece> &now) {
    double most = 0;
    for(size_t i = 0; i < was.size() && i < now.size(); i++) {
        const Piece &a = was[i], &b = now[i];
        switch(a.kind) {
            case Piece::Kind::POINT:
                most = max(most, b.p[0].Minus(a.p[0]).Magnitude());
                break;
            case Piece::Kind::SEGMENT:
                for(int k = 0; k < 2; k++) most = max(most, b.p[k].Minus(a.p[k]).Magnitude());
                break;
            case Piece::Kind::BEZIER:
                for(int k = 0; k < 4; k++) most = max(most, b.p[k].Minus(a.p[k]).Magnitude());
                break;
            case Piece::Kind::ARC:
                most = max(most, b.c.Minus(a.c).Magnitude() +
                                 a.r * (b.u.Minus(a.u).Magnitude() + b.v.Minus(a.v).Magnitude()));
                break;
        }
    }
    return most;
}

// A move in the workplane, as a whole: turned round from, by so much, then
// put at to.
struct Motion {
    double cs = 1, sn = 0;
    Vector from, to;
    Vector Way(Vector d) const {
        return Vector::From(cs * d.x - sn * d.y, sn * d.x + cs * d.y, d.z);
    }
    Vector Place(Vector p) const { return to.Plus(Way(p.Minus(from))); }
    Piece Moved(const Piece &pc) const {
        Piece m = pc;
        for(int i = 0; i < 4; i++) m.p[i] = Place(pc.p[i]);
        m.c = Place(pc.c);
        m.u = Way(pc.u);
        m.v = Way(pc.v);
        return m;
    }
};

// How pieces moved as a whole, from where they were to where they are, in a
// workplane: from the middle of their places to the middle, turned as they
// most nearly are round it; false if that doesn't put every place where it
// is, as they've changed shape.
bool MotionBetween(const std::vector<Piece> &was, const std::vector<Piece> &now, double tol,
                   Motion *m) {
    std::vector<Vector> p, q;
    if(!PlacesOfBoth(was, now, tol, &p, &q) || p.empty()) return false;
    Vector cp = Vector::From(0, 0, 0), cq = cp;
    for(size_t i = 0; i < p.size(); i++) {
        cp = cp.Plus(p[i]);
        cq = cq.Plus(q[i]);
    }
    cp = cp.ScaledBy(1.0 / p.size());
    cq = cq.ScaledBy(1.0 / q.size());
    double dot = 0, cross = 0;
    for(size_t i = 0; i < p.size(); i++) {
        Vector a = p[i].Minus(cp), b = q[i].Minus(cq);
        dot += a.x * b.x + a.y * b.y;
        cross += a.x * b.y - a.y * b.x;
    }
    double turn = (fabs(dot) + fabs(cross) > 1e-30) ? atan2(cross, dot) : 0;
    m->cs = cos(turn);
    m->sn = sin(turn);
    m->from = cp;
    m->to = cq;
    for(size_t i = 0; i < p.size(); i++) {
        if(m->Place(p[i]).Minus(q[i]).Magnitude() > tol) return false;
    }
    return true;
}

// Of a cubic segment, the part from s0 to s1 of the way along it.
Piece PartOf(const Piece &pc, double s0, double s1) {
    Piece q = pc;
    double w = pc.t1 - pc.t0;
    q.t0 = pc.t0 + s0 * w;
    q.t1 = pc.t0 + s1 * w;
    if(pc.kind != Piece::Kind::BEZIER) return q;
    auto lerp = [](Vector a, Vector b, double s) { return a.Plus(b.Minus(a).ScaledBy(s)); };
    // Up to s1, then of that, from s0.
    Vector a[4], b[4];
    {
        Vector p01 = lerp(pc.p[0], pc.p[1], s1), p12 = lerp(pc.p[1], pc.p[2], s1),
               p23 = lerp(pc.p[2], pc.p[3], s1), p012 = lerp(p01, p12, s1),
               p123 = lerp(p12, p23, s1);
        a[0] = pc.p[0];
        a[1] = p01;
        a[2] = p012;
        a[3] = lerp(p012, p123, s1);
    }
    double s = (s1 > 1e-12) ? s0 / s1 : 0;
    Vector p01 = lerp(a[0], a[1], s), p12 = lerp(a[1], a[2], s), p23 = lerp(a[2], a[3], s),
           p012 = lerp(p01, p12, s), p123 = lerp(p12, p23, s);
    b[0] = lerp(p012, p123, s);
    b[1] = p123;
    b[2] = p23;
    b[3] = a[3];
    for(int i = 0; i < 4; i++) q.p[i] = b[i];
    return q;
}

// A piece as it was and as it is, cut where it goes along the way that it
// moves, as that's told by how its centre or its control points did: there,
// where it's furthest across that way, the trails between where it was and
// is bound what it sweeps through, as those of its ends don't. Each the same
// part of both, by how far along it is. So a circle moved across, as its two
// sides.
void CutForSweep(const Piece &a, const Piece &b, bool flat,
                 std::vector<std::pair<Piece, Piece>> *parts) {
    parts->clear();
    std::vector<double> at;
    if(a.kind == Piece::Kind::ARC) {
        Vector d = b.c.Minus(a.c);
        double along = d.Dot(a.u), across = d.Dot(a.v);
        if(along * along + across * across > 1e-24) {
            double theta = atan2(-along, across), on;
            for(double th : { theta, theta + PI }) {
                if(!a.OnArc(th, &on)) continue;
                double s = (on - a.t0) / (a.t1 - a.t0);
                if(s > 1e-9 && s < 1 - 1e-9) at.push_back(s);
            }
        }
    } else if(a.kind == Piece::Kind::BEZIER && flat) {
        // Where its tangent goes the way it moved, as a quadratic.
        Vector d = Vector::From(0, 0, 0);
        for(int i = 0; i < 4; i++) d = d.Plus(b.p[i].Minus(a.p[i]).ScaledBy(0.25));
        auto cross = [&](Vector x) { return x.x * d.y - x.y * d.x; };
        double q0 = cross(a.p[1].Minus(a.p[0])), q1 = cross(a.p[2].Minus(a.p[1])),
               q2 = cross(a.p[3].Minus(a.p[2]));
        double qa = q0 - 2 * q1 + q2, qb = 2 * (q1 - q0), qc = q0;
        std::vector<double> roots;
        if(fabs(qa) > 1e-30) {
            double disc = qb * qb - 4 * qa * qc;
            if(disc >= 0) {
                double r = sqrt(disc);
                roots.push_back((-qb - r) / (2 * qa));
                roots.push_back((-qb + r) / (2 * qa));
            }
        } else if(fabs(qb) > 1e-30) {
            roots.push_back(-qc / qb);
        }
        for(double s : roots) if(s > 1e-9 && s < 1 - 1e-9) at.push_back(s);
    }
    std::sort(at.begin(), at.end());
    at.push_back(1);
    double from = 0;
    for(double s : at) {
        if(s - from < 1e-9) continue;
        parts->push_back({ PartOf(a, from, s), PartOf(b, from, s) });
        from = s;
    }
}

// What the first of a rule sweeps through, between two steps: each piece as
// it was and as it is, and the trails of its ends between; in a workplane,
// each piece's own closed round, as a loop of its own, filled, what's in any
// of them in it. Of a point, its trail. The trails straight, as the moves are
// drawn swept.
void MakeSwept(const std::vector<Piece> &was, const std::vector<Piece> &now, bool flat,
               Geometry *g) {
    g->pieces.clear();
    g->flat = flat;
    g->anyLoop = true;
    int loops = 0;
    auto trail = [&](Vector p, Vector q, int loop, int along) {
        Piece t;
        t.kind = Piece::Kind::SEGMENT;
        t.p[0] = p;
        t.p[1] = q;
        t.t0 = 0;
        t.t1 = 1;
        t.loop = loop;
        t.along = along;
        g->pieces.push_back(t);
    };
    std::vector<std::pair<Piece, Piece>> parts;
    for(size_t i = 0; i < now.size(); i++) {
        if(now[i].kind == Piece::Kind::POINT) {
            trail(was[i].p[0], now[i].p[0], -1, 1);
            continue;
        }
        CutForSweep(was[i], now[i], flat, &parts);
        for(const auto &ab : parts) {
            Piece a = ab.first, b = ab.second;
            int loop = flat ? loops++ : -1;
            a.loop = b.loop = loop;
            a.along = 1;
            b.along = -1;
            g->pieces.push_back(a);
            g->pieces.push_back(b);
            trail(a.At(a.t1), b.At(b.t1), loop, 1);
            trail(a.At(a.t0), b.At(b.t0), loop, -1);
        }
    }
    g->loops = loops;
    g->Build();
    g->FindOutward();
}

// Whether any of B is in what's swept, S, by more than tol: where B doesn't
// cross S's edge, each part of it is all in, or all out, which a place on
// each of its pieces near tells, of those in S's box. Then the deepest of it
// in S, if that's found to be in, or else the deepest of those places.
bool InSwept(const Geometry &S, const Geometry &B, double tol, Extreme *ex) {
    *ex = Extreme();
    if(!S.region) return false;
    std::vector<int> near;
    Vector lo = S.Lo(), hi = S.Hi();
    B.Within(lo, hi, 0, /*edge=*/false, &near);
    for(int k : near) {
        const Piece &pc = B.pieces[k];
        Vector p = pc.At(pc.t0);
        if(p.x < lo.x || p.x > hi.x || p.y < lo.y || p.y > hi.y) continue;
        Hit e;
        Vector out;
        double gap = S.SignedGap(p, &e, &out);
        if(gap >= -tol || (ex->found && gap >= ex->gap)) continue;
        ex->found = true;
        ex->at.piece = k;
        ex->at.t = pc.t0;
        ex->at.at = p;
        ex->edge = e;
        ex->gap = gap;
        Vector d = e.at.Minus(p);
        ex->out = (d.Magnitude() > 1e-12) ? d.WithMagnitude(1) : out;
    }
    if(!ex->found) return false;
    Extreme deepest = OverlapGeom::ExtremeGap(B, S, /*outermost=*/false, tol);
    if(deepest.found && deepest.gap < ex->gap) *ex = deepest;
    return true;
}

}

// A rule's two things, as their pieces, at a step; and which making of them,
// to tell that one hasn't been made again since, so hasn't moved.
struct SolveSpaceUI::OverlapKept {
    bool                                        ok = false;
    uint64_t                                    stamp = 0;
    Frame                                       frame;
    // Of an obstacle's rule, the part of everything that moves that's kept;
    // and of everything that moves, which finding of it that's of.
    int                                         part = -1;
    uint64_t                                    resolved = 0;
    std::shared_ptr<const std::vector<Piece>>   a, b;
    uint64_t                                    aMaking = 0, bMaking = 0;
};

bool SolveSpaceUI::OverlapSweeps(Constraint::Type type) {
    return type == Constraint::Type::OVERLAP_APART || type == Constraint::Type::OVERLAP_INSIDE;
}

namespace {
// A rule's two sides as they're made now, the first of an obstacle's being
// the part asked for; or false. And of everything that moves, which finding
// of it that's of.
bool SidesNow(const Constraint &c, int part, const Frame &f, uint64_t stamp, Side **sa,
              Side **sb, uint64_t *resolved) {
    *sa = *sb = NULL;
    *resolved = 0;
    if(c.IsObstacleRule() && !FirstOfItsLoop(c, stamp)) return false;
    *sb = SideOf(c, true, f, stamp);
    if(!*sb) return false;
    if(!c.IsObstacleRule()) {
        *sa = SideOf(c, false, f, stamp);
        return *sa != NULL;
    }
    Everything *ev = EverythingOf(c, f, stamp);
    if(part < 0 || !ObstacleCounts(c, **sb, *ev) || !MakeParts(ev, part, c.group, f)) {
        return false;
    }
    *sa = &ev->parts[part];
    *resolved = ev->resolvedAs;
    return true;
}
}

void SolveSpaceUI::OverlapKeep(const Constraint &c, uint64_t stamp,
                               std::shared_ptr<OverlapKept> *kept, int part) {
    if(!*kept || kept->use_count() > 1) *kept = std::make_shared<OverlapKept>();
    OverlapKept &k = **kept;
    k.ok = false;
    if(!OverlapSweeps(c.type)) return;
    Frame f = FrameOf(c);
    if(stamp == 0) stamp = StructureStamp();
    Side *sa, *sb;
    if(!SidesNow(c, part, f, stamp, &sa, &sb, &k.resolved)) return;
    k.part = c.IsObstacleRule() ? part : -1;
    k.a = InOrder(sa);
    k.b = InOrder(sb);
    k.aMaking = sa->making;
    k.bMaking = sb->making;
    k.frame = f;
    k.stamp = stamp;
    k.ok = true;
}

SolveSpaceUI::OverlapSince SolveSpaceUI::OverlapMeasureSince(const Constraint &c,
                                                             const OverlapKept &was,
                                                             uint64_t stamp, Vector across,
                                                             double own, int part,
                                                             double band) {
    OverlapSince r = {};
    r.margin = r.gap = r.gapBack = NAN;
    r.way = Vector::From(0, 0, 0);
    if(!was.ok || !OverlapSweeps(c.type)) return r;
    Frame f = FrameOf(c);
    if(stamp == 0) stamp = StructureStamp();
    if(was.stamp != stamp || !was.frame.Same(f)) return r;
    if(c.IsObstacleRule() && was.part != part) return r;
    Side *sa, *sb;
    uint64_t resolved;
    if(!SidesNow(c, part, f, stamp, &sa, &sb, &resolved)) return r;
    // Of everything that moves, found again since, its parts aren't what
    // they were.
    if(c.IsObstacleRule() && resolved != was.resolved) return r;
    // Neither made again since, nothing's moved.
    bool bSame = (sb->making == was.bMaking);
    if(sa->making == was.aMaking && bSame) return r;
    std::shared_ptr<const std::vector<Piece>> aNowOf = InOrder(sa), bNowOf = InOrder(sb);
    const std::vector<Piece> &aNow = *aNowOf, &bNow = *bNowOf, *aWas = was.a.get();
    if(aNow.size() != aWas->size() || bNow.size() != was.b->size()) return r;
    for(size_t i = 0; i < aNow.size(); i++) {
        if(aNow[i].kind != (*aWas)[i].kind) return r;
    }
    const double tol = 1e2 * LENGTH_EPS;
    // Seen from the second: where the first was, as the second is now, if
    // the second's moved as a whole, in a workplane; not if it's changed
    // shape, as then nothing's where it was to it, or moved in 3d. Kept,
    // rather than made for each, as it's done at every step.
    static std::vector<Piece> aMoved;
    static Geometry S;
    if(!bSame && !Unmoved(*was.b, bNow, tol)) {
        Motion m;
        if(!f.flat || !MotionBetween(*was.b, bNow, tol, &m)) return r;
        aMoved.resize(aWas->size());
        for(size_t i = 0; i < aWas->size(); i++) aMoved[i] = m.Moved((*aWas)[i]);
        aWas = &aMoved;
    }
    // Nor, if the first hasn't moved, so seen, anything but the steps. And
    // all of what it sweeps through is as near what it is now as it moved,
    // so keeps to as much as it does now, but that: if that's still more than
    // it must, and it's only asked whether it's broken, it isn't.
    double moved = MostMoved(*aWas, aNow);
    if(moved <= tol) return r;
    if(std::isnan(band)) {
        if(std::isfinite(own) && own - moved > tol) return r;
    } else if(std::isfinite(own) && own - moved > band) {
        // Asked how much it keeps to, which is at least that: said so.
        r.measured = true;
        r.bound = true;
        r.margin = own - moved;
        return r;
    }
    const Geometry &GB = sb->geom;
    if(GB.nodes.empty()) return r;
    MakeSwept(*aWas, aNow, f.flat, &S);
    if(S.nodes.empty()) return r;

    double g = max(0.0, c.valA), by;
    Vector way = Vector::From(0, 0, 0);
    if(c.type == Constraint::Type::OVERLAP_APART) {
        // As JudgeOverlap has it, of what's swept: crossing, or nearer than
        // it must be, or in the second; or the second, or some of it, in it.
        PairHit pair = OverlapGeom::NearestPair(S, GB, /*bEdge=*/false);
        if(pair.a.piece < 0 || pair.b.piece < 0) return r;
        g = max(g, 10 * tol);
        bool crossing = pair.d < tol;
        Extreme ab, ba;
        if(GB.region) ab = OverlapGeom::ExtremeGap(S, GB, /*outermost=*/false, tol, &pair);
        bool abIn = ab.found && ab.gap < -tol,
             baIn = !crossing && InSwept(S, GB, tol, &ba);
        r.broken = crossing || pair.d < g - tol || abIn || baIn;
        by = (abIn || baIn) ? g + max(abIn ? -ab.gap : 0.0, baIn ? -ba.gap : 0.0) : g - pair.d;
        // And the way out: of the second, for what's swept in it; for the
        // second in what's swept, the way that the edge of that comes to it
        // and past it; or from the second to the nearest of what's swept.
        if(abIn && (!baIn || -ab.gap >= -ba.gap)) {
            way = ab.out;
        } else if(baIn) {
            way = ba.out.ScaledBy(-1);
        } else if(!crossing) {
            way = pair.a.at.Minus(pair.b.at).WithMagnitude(1);
        } else if(f.flat) {
            // Crossing, with nothing to go by: square to the second there,
            // toward what's swept, as most of it is.
            Vector t = GB.pieces[pair.b.piece].Tangent(pair.b.t),
                   n = Vector::From(t.y, -t.x, 0);
            if(n.Magnitude() > 1e-30) {
                n = n.WithMagnitude(1);
                Vector mid = S.Lo().Plus(S.Hi()).ScaledBy(0.5);
                way = (mid.Minus(pair.b.at).Dot(n) < 0) ? n.ScaledBy(-1) : n;
            }
        }
        // Along the way across, what's swept goes as far as the first did,
        // where it was and is, since its trails are straight between.
        Vector d = f.InWay(across);
        if(d.Magnitude() > 1e-12) {
            d = d.WithMagnitude(1);
            double aLo = VERY_POSITIVE, aHi = -VERY_POSITIVE,
                   bLo = VERY_POSITIVE, bHi = -VERY_POSITIVE;
            for(const std::vector<Piece> *list : { aWas, &aNow }) {
                for(const Piece &pc : *list) ExtentAlong(pc, d, &aLo, &aHi);
            }
            for(const Piece &pc : bNow) ExtentAlong(pc, d, &bLo, &bHi);
            r.gap = aLo - bHi - g;
            r.gapBack = bLo - aHi - g;
        }
    } else {
        // Of what's swept, the furthest out of the second, which it must be
        // in, by the margin; and if some of the second's edge is in what's
        // swept, as a hole in it swept over, so far out of it too.
        if(!GB.region) return r;
        Extreme out = OverlapGeom::ExtremeGap(S, GB, /*outermost=*/true, tol);
        if(!out.found) return r;
        by = out.gap + g;
        way = out.out.ScaledBy(-1);
        Extreme in;
        if(InSwept(S, GB, tol, &in) && g - in.gap > by) {
            by = g - in.gap;
            way = in.out.ScaledBy(-1);
        }
        r.broken = by > tol;
    }
    r.measured = true;
    r.margin = -by;
    r.way = f.OutWay(way);
    return r;
}

// Of an obstacle's rule, which part of everything that moves a line or curve
// is of; or -1.
static int ObstaclePartWith(const Constraint &c, hEntity he, uint64_t stamp) {
    Everything *ev = EverythingOf(c, FrameOf(c), stamp);
    for(size_t p = 0; p < ev->parts.size(); p++) {
        const std::vector<hEntity> &curves = ev->parts[p].curves;
        if(std::binary_search(curves.begin(), curves.end(), he,
                              [](hEntity a, hEntity b) { return a.v < b.v; })) {
            return (int)p;
        }
    }
    return -1;
}

// What an obstacle of the group is made from, its parameters, each held at
// what it is now, while the rule's held, as a stop.
// Held, as a stop, wherever a solve breaks one: a place on each where they'd
// touch, held there, and solved again, in rounds, as many as it takes, up to
// so many. Where that can't be solved, or still breaks one, while dragging,
// back where it all last held; otherwise as it is, shown broken.
void SolveSpaceUI::EnforceOverlapRules(hGroup hg, bool andFindFree) {
    // Found only if there are any rules.
    uint64_t stamp = 0;
    std::vector<hConstraint> rules;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !c.IsOverlapRule() || c.reference) continue;
        if(stamp == 0) stamp = StructureStamp();
        // Only one that something of this group is of, which can move; as
        // everything that moves in the group is, of an obstacle's.
        if(c.IsObstacleRule()) {
            if(OverlapParts(c, stamp) > 0) rules.push_back(c.h);
            continue;
        }
        Frame f = FrameOf(c);
        bool moves = false;
        for(bool second : { false, true }) {
            Side *s = SideOf(c, second, f, stamp);
            if(!s) {
                moves = false;
                break;
            }
            for(hEntity h : s->curves) {
                Entity *e = SK.GetEntity(h);
                if(e->group == hg) moves = true;
                if(e->IsPoint()) continue;
                for(int i = 0; i < ConstraintBase::CurvePoints(e); i++) {
                    Entity *p = SK.entity.FindByIdNoOops(e->point[i]);
                    if(p && p->group == hg) moves = true;
                }
            }
        }
        if(moves) rules.push_back(c.h);
    }
    if(rules.empty()) return;
    if(!SK.GetGroup(hg)->IsSolvedOkay()) return;

    bool dragging = !sys.dragged.empty();
    bool failed = false;
    const int MOST = 8, ROUNDS = 16;
    const double tol = 1e2 * LENGTH_EPS;
    auto same = [](const ConstraintBase::OverlapContact &x,
                   const ConstraintBase::OverlapContact &y) {
        return x.a.entity == y.a.entity && x.b.entity == y.b.entity &&
               fabs(x.a.t - y.a.t) < 1e-9 && fabs(x.b.t - y.b.t) < 1e-9 &&
               x.a.dir.Equals(y.a.dir, 1e-12) && x.b.dir.Equals(y.b.dir, 1e-12) &&
               x.n.Equals(y.n, 1e-12) && fabs(x.offset - y.offset) < 1e-12;
    };
    for(int round = 0; round < ROUNDS; round++) {
        std::vector<std::pair<hConstraint, std::vector<ConstraintBase::OverlapContact>>> was;
        for(hConstraint hc : rules) {
            Constraint *c = SK.GetConstraint(hc);
            // Of an obstacle's, each part of everything that moves, each held
            // where it touches, the same round; of any other, the rule.
            std::vector<OverlapVerdict> verdicts;
            std::vector<int> partOf;
            if(c->IsObstacleRule()) {
                int parts = OverlapParts(*c, stamp);
                for(int p = 0; p < parts; p++) {
                    verdicts.push_back(JudgeObstacle(*c, /*remember=*/false, dragging, stamp, p,
                                                     VERY_POSITIVE, NULL));
                    partOf.push_back(p);
                }
            } else {
                verdicts.push_back(JudgeOverlap(*c, /*remember=*/false, dragging, stamp));
                partOf.push_back(-1);
            }
            bool changed = false;
            std::vector<ConstraintBase::OverlapContact> before = c->overlapContacts;
            for(size_t j = 0; j < verdicts.size(); j++) {
                const OverlapVerdict &v = verdicts[j];
                if(!v.measured || !v.hold) continue;
                // Broken, or held but more than it must be, as where what's
                // held curves away: held as it is now, where it's held
                // already, the way across much the same, or else held there
                // too; of an obstacle's, by the same part.
                bool loose = !v.broken && v.slack > tol && !c->overlapContacts.empty();
                if(!v.broken && !loose) continue;
                // Of an obstacle's, always with the place on what moves first,
                // and the obstacle's second, held as where it is, a number, so
                // that it's what moves that's held back, never the obstacle.
                ConstraintBase::OverlapContact contact = v.contact;
                if(c->IsObstacleRule()) {
                    Entity *ea = SK.entity.FindByIdNoOops(contact.a.entity);
                    if(ea && ea->obstacle) {
                        std::swap(contact.a, contact.b);
                        contact.n = contact.n.ScaledBy(-1);
                    }
                    contact.bFixed = true;
                }
                int at = -1;
                for(size_t i = 0; i < c->overlapContacts.size(); i++) {
                    const ConstraintBase::OverlapContact &oc = c->overlapContacts[i];
                    if(oc.b.entity != contact.b.entity || oc.n.Dot(contact.n) <= 0.9) continue;
                    if(partOf[j] >= 0 && ObstaclePartWith(*c, oc.a.entity, stamp) != partOf[j]) {
                        continue;
                    }
                    at = (int)i;
                }
                if(at < 0 && (!v.broken || c->overlapContacts.size() >= (size_t)MOST)) continue;
                if(at >= 0 && same(c->overlapContacts[at], contact)) continue;
                changed = true;
                if(at >= 0) {
                    c->overlapContacts[at] = contact;
                } else {
                    c->overlapContacts.push_back(contact);
                }
            }
            if(!changed) continue;
            was.push_back({ hc, before });
        }
        if(was.empty()) break;
        std::vector<double> before;
        for(const Param &p : SK.param) before.push_back(p.val);
        SolveGroupFreely(hg, andFindFree);
        if(!SK.GetGroup(hg)->IsSolvedOkay()) {
            // Held so, it can't be: as it was, before.
            for(auto &w : was) SK.GetConstraint(w.first)->overlapContacts = w.second;
            size_t i = 0;
            for(Param &p : SK.param) p.val = before[i++];
            SK.GetGroup(hg)->solved.how = SolveResult::OKAY;
            failed = true;
            break;
        }
    }

    bool broken = failed;
    for(hConstraint hc : rules) {
        OverlapVerdict v = JudgeOverlap(*SK.GetConstraint(hc), /*remember=*/!failed, dragging,
                                        stamp);
        if(v.measured && v.broken) broken = true;
    }
    auto &good = overlapGood[hg.v];
    if(!broken) {
        // Where it all held, to go back to.
        good.clear();
        for(const Param &p : sys.param) {
            if(Param *q = SK.param.FindByIdNoOops(p.h)) good.push_back({ p.h, q->val });
        }
        return;
    }
    if(dragging && !good.empty()) {
        for(const auto &pv : good) {
            if(Param *p = SK.param.FindByIdNoOops(pv.first)) p->val = pv.second;
        }
        for(hConstraint hc : rules) SK.GetConstraint(hc)->overlapContacts.clear();
        SK.GetGroup(hg)->solved.how = SolveResult::OKAY;
    }
}

} // namespace SolveSpace
