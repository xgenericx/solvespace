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

// The open curves joined end to end with he, if they make a closed loop, all
// of them, each end meeting just one other; or none.
std::vector<hEntity> LoopThrough(hEntity he) {
    Entity *e = SK.GetEntity(he);
    std::vector<Ends> all;
    for(const Entity &o : SK.entity) {
        if(o.group != e->group || o.construction != e->construction) continue;
        Ends ends;
        if(!EndsOf(&o, &ends) || ends.closed) continue;
        all.push_back(ends);
    }
    EndGrid grid;
    for(size_t i = 0; i < all.size(); i++) {
        grid.Add(all[i].a, (int)i);
        grid.Add(all[i].b, (int)i);
    }
    auto meeting = [&](Vector p, int not_) {
        std::vector<int> found;
        grid.Near(p, [&](int j) {
            if(j == not_ || std::find(found.begin(), found.end(), j) != found.end()) return;
            if(Meet(all[j].a, p) || Meet(all[j].b, p)) found.push_back(j);
        });
        return found;
    };
    int first = -1;
    for(size_t i = 0; i < all.size(); i++) if(all[i].h == he) first = (int)i;
    if(first < 0) return {};
    // Around it, from its end, each meeting just one other, back to its start.
    std::vector<hEntity> loop = { he };
    int at = first;
    Vector end = all[first].b;
    for(size_t steps = 0; steps < all.size(); steps++) {
        std::vector<int> next = meeting(end, at);
        if(next.size() != 1) return {};
        int j = next[0];
        if(j == first) {
            if(!Meet(end, all[first].a)) return {};
            return loop;
        }
        loop.push_back(all[j].h);
        end = Meet(all[j].a, end) ? all[j].b : all[j].a;
        at = j;
    }
    return {};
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
};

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

// What a thing is to a rule: the point; or the curve, just it, if asked; or
// the whole body it moves with, if asked, and that's known: all the lines and
// curves that move with it, but those for construction; or else what it's
// part of: the rigid body it's of, all its curves but those for construction;
// or the closed loop of curves joined end to end that it's in; and what's
// closed of those filled, in a workplane.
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
            if(h == he || !o || !IsCurveType(o) || o->construction) continue;
            s->curves.push_back(h);
        }
        Once(&s->curves);
    }
    if(!e->IsPoint() && !curveOnly && !s->ofBody) {
        bool inBody = false;
        if(e->group.v != 0) {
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
                    if(o.construction && o.h != he) continue;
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
    // And what the pieces will be made from, all of it, once each.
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
    return true;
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
    std::vector<double> now;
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
std::map<uint32_t, Remembered> remembered;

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
    Side *s = SideOf(c, second, FrameOf(c), StructureStamp());
    return s && s->region;
}

std::vector<hEntity> SolveSpaceUI::OverlapSideCurves(const Constraint &c, bool second) {
    Side *s = SideOf(c, second, FrameOf(c), StructureStamp());
    return s ? s->curves : std::vector<hEntity>();
}

std::string SolveSpaceUI::OverlapBodyFallback(const Constraint &c, bool second) {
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
    remembered.erase(hc.v);
    sides.erase({ hc.v, 0 });
    sides.erase({ hc.v, 1 });
}

SolveSpaceUI::OverlapVerdict SolveSpaceUI::JudgeOverlap(const Constraint &c, bool remember,
                                                        bool dragging, uint64_t stamp) {
    OverlapVerdict v;
    Frame f = FrameOf(c);
    if(stamp == 0) stamp = StructureStamp();
    Side *sa = SideOf(c, false, f, stamp), *sb = SideOf(c, true, f, stamp);
    if(!sa || !sb) return v;
    const Side &A = *sa, &B = *sb;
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
            auto it = remembered.find(c.h.v);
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
        remembered[c.h.v] = r;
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
}

uint64_t SolveSpaceUI::OverlapStructureStamp() {
    return StructureStamp();
}

double SolveSpaceUI::OverlapMargin(const Constraint &c, uint64_t stamp, Vector *way) {
    OverlapVerdict v = JudgeOverlap(c, /*remember=*/false, /*dragging=*/false, stamp);
    if(way) *way = (v.measured && v.hold) ? v.contact.n : Vector::From(0, 0, 0);
    return v.measured ? -v.by : NAN;
}

bool SolveSpaceUI::OverlapSideHas(const Constraint &c, bool second, hEntity he) {
    Frame f = FrameOf(c);
    Side *s = SideOf(c, second, f, StructureStamp());
    if(!s) return false;
    for(hEntity h : s->curves) {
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

double SolveSpaceUI::OverlapGapAlong(const Constraint &c, Vector way, uint64_t stamp) {
    if(c.type != Constraint::Type::OVERLAP_APART) return NAN;
    Frame f = FrameOf(c);
    if(stamp == 0) stamp = StructureStamp();
    Side *sa = SideOf(c, false, f, stamp), *sb = SideOf(c, true, f, stamp);
    if(!sa || !sb || sa->geom.pieces.empty() || sb->geom.pieces.empty()) return NAN;
    Vector d = f.InWay(way);
    if(d.Magnitude() < 1e-12) return NAN;
    d = d.WithMagnitude(1);
    double aLo = VERY_POSITIVE, aHi = -VERY_POSITIVE, bLo = VERY_POSITIVE, bHi = -VERY_POSITIVE;
    for(const Piece &pc : sa->geom.pieces) ExtentAlong(pc, d, &aLo, &aHi);
    for(const Piece &pc : sb->geom.pieces) ExtentAlong(pc, d, &bLo, &bHi);
    // As much apart as it must be, as JudgeOverlap has it.
    double g = max(max(0.0, c.valA), 10 * 1e2 * LENGTH_EPS);
    return aLo - bHi - g;
}

// Whether a rule is broken as it is now, along the moves.
bool SolveSpaceUI::OverlapBrokenNow(const Constraint &c, uint64_t stamp) {
    OverlapVerdict v = JudgeOverlap(c, /*remember=*/false, /*dragging=*/false, stamp);
    return v.measured && v.broken;
}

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
        // Only one that something of this group is of, which can move.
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
            OverlapVerdict v = JudgeOverlap(*c, /*remember=*/false, dragging, stamp);
            if(!v.measured || !v.hold) continue;
            // Broken, or held but more than it must be, as where what's held
            // curves away: held as it is now, where it's held already, the
            // way across much the same, or else held there too.
            bool loose = !v.broken && v.slack > tol && !c->overlapContacts.empty();
            if(!v.broken && !loose) continue;
            int at = -1;
            for(size_t i = 0; i < c->overlapContacts.size(); i++) {
                const ConstraintBase::OverlapContact &oc = c->overlapContacts[i];
                if(oc.b.entity == v.contact.b.entity && oc.n.Dot(v.contact.n) > 0.9) at = (int)i;
            }
            if(at < 0 && (!v.broken || c->overlapContacts.size() >= (size_t)MOST)) continue;
            if(at >= 0 && same(c->overlapContacts[at], v.contact)) continue;
            was.push_back({ hc, c->overlapContacts });
            if(at >= 0) {
                c->overlapContacts[at] = v.contact;
            } else {
                c->overlapContacts.push_back(v.contact);
            }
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
