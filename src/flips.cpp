//-----------------------------------------------------------------------------
// Branch flips: the other arrangements that a group's constraints allow it
// in, as an elbow bent the other way. Each is where some of the sketch hangs
// from just two points of the rest, joined to it nowhere else, so that it can
// be mirrored across the line through them while the rest stays put, which
// keeps every distance and angle; and then solved there, to tell that it is
// one, since what's signed, as a signed distance, may not allow it. A rigid
// body, or an arc, which mirrored would be another shape, is turned instead,
// where it can be. And only where what's mirrored is held where it is: what's
// free to go round to the other side anyway is no other arrangement, only
// another place on the way.
//-----------------------------------------------------------------------------
#include <Eigen/Core>
#include <Eigen/SparseQR>
#include "solvespace.h"

namespace SolveSpace {

namespace {

// At most so many places, for the search to stay quick; and so many flips
// tried, and for so long.
const int     MOST_PLACES = 3000;
const size_t  MOST_TRIED  = 400;
const int64_t MOST_MS     = 4000;
// At most so many flips found, to go through every arrangement of them.
const size_t  MOST_FLIPS  = 60;

// How the group's points are joined, in its workplane. Each place is where
// some points are, those coincident at the same one; each join is a set of
// places, those that an entity's points are at, or a constraint's. The last
// place is the ground, with none of the points: what's of another group is
// held to it, and so is what a constraint holds to the workplane's own axes,
// as a horizontal line. As a graph of both, each place joined to each join
// that it's in: the places first, then the joins.
struct Joined {
    hGroup                              hg;
    hEntity                             wrkpl;
    Vector                              origin, u, v;
    std::vector<std::vector<hEntity>>   at;
    std::vector<char>                   held;
    std::map<uint32_t, int>             placeOf;
    std::vector<std::vector<int>>       joins;
    std::vector<std::vector<int>>       adj;
    int                                 ground;
    double                              size;

    int Places() const { return (int)at.size(); }
    int PlaceOf(hEntity hp) const {
        auto it = placeOf.find(hp.v);
        return (it == placeOf.end()) ? -1 : it->second;
    }
    // In the workplane, as x and y.
    Vector Where(int place) const {
        Vector p = SK.GetEntity(at[place][0])->PointGetNum().Minus(origin);
        return Vector::From(p.Dot(u), p.Dot(v), 0);
    }
    double Tolerance() const { return 1e-7 * size; }
    bool Build(hGroup h, const char **why);
};

bool Joined::Build(hGroup h, const char **why) {
    hg = h;
    Group *g = SK.GetGroup(hg);
    if(g->type != Group::Type::DRAWING_WORKPLANE) {
        *why = _("Branch flips are found in a sketch drawn in a workplane, for now; the active "
                 "group isn't one.");
        return false;
    }
    // Each point, and of those coincident, which one stands for them all.
    std::vector<hEntity> points;
    std::map<uint32_t, int> index;
    std::vector<int> up;
    auto add = [&](hEntity hp) {
        auto it = index.find(hp.v);
        if(it != index.end()) return it->second;
        int i = (int)points.size();
        index[hp.v] = i;
        points.push_back(hp);
        up.push_back(i);
        return i;
    };
    auto top = [&](int i) {
        while(up[i] != i) i = up[i] = up[up[i]];
        return i;
    };
    wrkpl = {};
    for(const Entity &e : SK.entity) {
        if(e.group != hg || !e.IsPoint()) continue;
        if(e.type == Entity::Type::POINT_IN_2D && !wrkpl.v) wrkpl = e.workplane;
        add(e.h);
    }
    if(!wrkpl.v) {
        *why = _("The active group has no points of its own to flip.");
        return false;
    }
    EntityBase *w = SK.GetEntity(wrkpl);
    origin = w->WorkplaneGetOffset();
    u = w->Normal()->NormalU();
    v = w->Normal()->NormalV();
    auto own = [&](hEntity hp) {
        Entity *p = SK.GetEntity(hp);
        return p->group == hg && p->type == Entity::Type::POINT_IN_2D && p->workplane == wrkpl;
    };

    // What each constraint joins, and whether to the ground.
    auto pointsOf = [&](hEntity he, std::vector<int> *to, bool *grounds) {
        if(!he.v) return;
        Entity *e = SK.entity.FindByIdNoOops(he);
        if(!e) return;
        if(e->IsPoint()) {
            to->push_back(add(he));
            return;
        }
        int n = ConstraintBase::CurvePoints(e);
        if(n > 0) {
            for(int i = 0; i < n; i++) to->push_back(add(e->point[i]));
            return;
        }
        // A workplane, a normal, or a face, of its own axes.
        *grounds = true;
    };
    struct Of {
        std::vector<int> points;
        bool             grounds;
        uint32_t         h;
    };
    std::vector<Of> ofConstraints;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || c.type == Constraint::Type::COMMENT || c.ActsAsReference()) continue;
        // An overlap rule holds nothing where it is, only apart, or inside,
        // as against a stop; so a flip keeps it, or breaks it, as it's shown.
        if(c.IsOverlapRule()) continue;
        Of of = {};
        of.h = c.h.v;
        for(hEntity he : { c.ptA, c.ptB, c.entityA, c.entityB, c.entityC, c.entityD }) {
            pointsOf(he, &of.points, &of.grounds);
        }
        switch(c.type) {
            case Constraint::Type::HORIZONTAL:
            case Constraint::Type::VERTICAL:
            case Constraint::Type::SYMMETRIC_HORIZ:
            case Constraint::Type::SYMMETRIC_VERT:
            case Constraint::Type::WHERE_DRAGGED:
                of.grounds = true;
                break;
            default:
                break;
        }
        if(c.type == Constraint::Type::POINTS_COINCIDENT && of.points.size() == 2) {
            up[top(of.points[0])] = top(of.points[1]);
            continue;
        }
        ofConstraints.push_back(of);
    }
    std::vector<Of> ofEntities;
    for(const Entity &e : SK.entity) {
        if(e.group != hg) continue;
        int n = ConstraintBase::CurvePoints(&e);
        if(n < 1) continue;
        Of of = {};
        of.h = e.h.v;
        for(int i = 0; i < n; i++) of.points.push_back(add(e.point[i]));
        ofEntities.push_back(of);
    }

    // The places.
    std::vector<int> placeOfPoint(points.size(), -1);
    at.clear();
    held.clear();
    placeOf.clear();
    for(size_t i = 0; i < points.size(); i++) {
        int t = top((int)i);
        if(placeOfPoint[t] < 0) {
            placeOfPoint[t] = (int)at.size();
            at.push_back({});
            held.push_back(0);
        }
        int place = placeOfPoint[t];
        placeOfPoint[i] = place;
        at[place].push_back(points[i]);
        placeOf[points[i].v] = place;
        if(!own(points[i])) held[place] = 1;
    }
    if((int)at.size() > MOST_PLACES) {
        *why = _("The active group has too many points to look for branch flips in, for now.");
        return false;
    }
    ground = (int)at.size();
    at.push_back({});
    held.push_back(1);

    // The joins.
    joins.clear();
    auto join = [&](const Of &of) {
        std::vector<int> places;
        for(int i : of.points) places.push_back(placeOfPoint[i]);
        if(of.grounds) places.push_back(ground);
        std::sort(places.begin(), places.end());
        places.erase(std::unique(places.begin(), places.end()), places.end());
        if(places.size() >= 2) joins.push_back(places);
    };
    for(const Of &of : ofEntities) join(of);
    for(const Of &of : ofConstraints) join(of);
    for(int p = 0; p < ground; p++) {
        if(held[p]) joins.push_back({ p, ground });
    }
    int P = Places();
    adj.assign(P + joins.size(), {});
    for(size_t j = 0; j < joins.size(); j++) {
        for(int p : joins[j]) {
            adj[p].push_back(P + (int)j);
            adj[P + j].push_back(p);
        }
    }

    BBox box = {};
    for(int p = 0; p < ground; p++) {
        Vector here = Where(p);
        if(p == 0) {
            box = BBox::From(here, here);
        } else {
            box.Include(here);
        }
    }
    size = std::max(1.0, box.maxp.Minus(box.minp).Magnitude());
    return true;
}

// Mirrored across the line through a and b.
Vector MirroredAcross(Vector p, Vector a, Vector b) {
    Vector d = b.Minus(a).WithMagnitude(1), r = p.Minus(a);
    return a.Plus(d.ScaledBy(2 * r.Dot(d))).Minus(r);
}

// Which side of the line from a to b p is on, and how far, times |b - a|.
double SideOf(Vector a, Vector b, Vector p) {
    return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
}

// Where the points at the places moving would be, flipped across the line
// through a and b: mirrored; but each rigid body, and each arc, turned
// instead, to where it then joins the rest, since mirrored it would be
// another shape. False if one can't be: joined to the rest at three places
// or more, not in a line, which turned can't all be where mirrored they
// would.
bool FlippedParams(const Joined &J, int a, int b, const std::vector<int> &moving,
                   std::vector<std::pair<hParam, double>> *params) {
    params->clear();
    std::vector<char> in(J.Places(), 0);
    for(int x : moving) in[x] = 1;
    Vector A = J.Where(a), B = J.Where(b);
    std::map<int, Vector> mirrored, to;
    for(int x : moving) to[x] = mirrored[x] = MirroredAcross(J.Where(x), A, B);
    auto mirroredOf = [&](int x) { return in[x] ? mirrored[x] : J.Where(x); };

    std::vector<std::vector<int>> units;
    std::set<int> ofBodies;
    auto placesOf = [&](const std::vector<hEntity> &points) {
        std::vector<int> places;
        for(hEntity hp : points) {
            int x = J.PlaceOf(hp);
            if(x >= 0 && std::find(places.begin(), places.end(), x) == places.end()) {
                places.push_back(x);
            }
        }
        return places;
    };
    for(const SolveSpaceUI::RigidBody &rb : SolveSpaceUI::RigidBodiesOf(J.hg)) {
        units.push_back(placesOf(rb.points));
        ofBodies.insert(units.back().begin(), units.back().end());
    }
    for(const Entity &e : SK.entity) {
        if(e.group != J.hg || e.type != Entity::Type::ARC_OF_CIRCLE) continue;
        std::vector<int> unit = placesOf({ e.point[0], e.point[1], e.point[2] });
        bool inBody = true;
        for(int x : unit) inBody = inBody && ofBodies.count(x);
        if(!inBody) units.push_back(unit);
    }
    const double tol = 1e3 * J.Tolerance();
    for(const std::vector<int> &unit : units) {
        bool moves = false;
        for(int x : unit) moves = moves || in[x];
        if(!moves) continue;
        // Where it's joined to the rest.
        std::set<int> of(unit.begin(), unit.end());
        std::vector<int> joined;
        for(int x : unit) {
            bool isJoined = (x == a || x == b || !in[x]);
            for(int j : J.adj[x]) {
                for(int y : J.adj[j]) isJoined = isJoined || !of.count(y);
            }
            if(isJoined) joined.push_back(x);
        }
        if(joined.empty()) continue;
        std::function<Vector(Vector)> turned;
        if(joined.size() >= 2) {
            int p = joined[0], q = joined[1];
            double far = -1;
            for(size_t i = 0; i < joined.size(); i++) {
                for(size_t k = i + 1; k < joined.size(); k++) {
                    double d = J.Where(joined[i]).Minus(J.Where(joined[k])).Magnitude();
                    if(d > far) {
                        far = d;
                        p = joined[i];
                        q = joined[k];
                    }
                }
            }
            Vector P = J.Where(p), Q = J.Where(q);
            if(far < tol) {
                Vector shift = mirroredOf(p).Minus(P);
                turned = [shift](Vector x) { return x.Plus(shift); };
            } else {
                // Mirrored across its own line, then as the rest is: turned.
                turned = [P, Q, A, B](Vector x) {
                    return MirroredAcross(MirroredAcross(x, P, Q), A, B);
                };
            }
            for(int x : joined) {
                if(turned(J.Where(x)).Minus(mirroredOf(x)).Magnitude() > tol) return false;
            }
        } else {
            int p = joined[0];
            Vector shift = mirroredOf(p).Minus(J.Where(p));
            turned = [shift](Vector x) { return x.Plus(shift); };
        }
        for(int x : unit) {
            if(in[x]) to[x] = turned(J.Where(x));
        }
    }

    // Turned so that nothing moves: as a rigid body hung from the two places,
    // which only mirrored could be on the other side.
    bool moves = false;
    for(const auto &kv : to) moves = moves || kv.second.Minus(J.Where(kv.first)).Magnitude() > tol;
    if(!moves) return false;

    for(const auto &kv : to) {
        for(hEntity hp : J.at[kv.first]) {
            Entity *e = SK.GetEntity(hp);
            if(e->group != J.hg || e->type != Entity::Type::POINT_IN_2D) continue;
            params->push_back({ e->param[0], kv.second.x });
            params->push_back({ e->param[1], kv.second.y });
        }
    }
    return true;
}

// Put there; and each joint angle, which counts its turns: one between two
// lines that are both mirrored, at just the opposite of what it was, turns
// and all, as the mirror image of it; any other at the nearest of the values
// that it then measures to what it was, since the flip goes there all at
// once, not turning either way. Either within its limits, if it has any.
void PutParams(hGroup hg, const std::vector<std::pair<hParam, double>> &params) {
    for(const auto &p : params) {
        if(Param *pp = SK.param.FindByIdNoOops(p.first)) pp->val = p.second;
    }
    for(Constraint &c : SK.constraint) {
        if(c.group != hg || !c.JointAngleHasParam() || !c.valP.v) continue;
        Param *p = SK.param.FindByIdNoOops(c.valP);
        if(!p) continue;
        auto within = [&](double x) {
            return (!(c.limits & Constraint::LIMIT_MIN) || x >= c.limitMin - 1e-9) &&
                   (!(c.limits & Constraint::LIMIT_MAX) || x <= c.limitMax + 1e-9);
        };
        double measured = c.JointAngleMeasured();
        double mirror = -p->val - measured;
        if(fabs(mirror - 360 * round(mirror / 360)) < 1e-6 && within(-p->val)) {
            p->val = -p->val;
            continue;
        }
        double delta = measured - p->val;
        double to = p->val + delta - 360 * round(delta / 360);
        if(!within(to)) {
            for(double other : { to - 360, to + 360 }) {
                if(within(other)) {
                    to = other;
                    break;
                }
            }
        }
        p->val = to;
    }
}

// Of the group as it is, whether where a point is against the line through
// two others is held there by its constraints, so that nothing that's free
// can take it round to the other side: then the gradient of that is of the
// rows of the Jacobian of the group's equations. One that only its own part
// holds, while what that hangs from is free to move, may not be: as a crank
// free to turn swings the joint at its end from one side to the other of the
// line from the crank's pivot to the rocker's end. With no freedom, all are
// held; and what's selected is held where it is too, as if pinned, so a
// selected crank holds what hangs from it.
struct Locks {
    bool                                all = true;
    std::unordered_map<uint32_t, int>   column;
    Eigen::SparseQR<Eigen::SparseMatrix<double>, Eigen::COLAMDOrdering<int>> qr;
    int                                 rank = 0, n = 0;

    void Find(hGroup hg, const std::vector<hParam> &pinned) {
        all = false;
        Group *g = SK.GetGroup(hg);
        SS.WriteEqSystemForGroup(hg);
        SS.sys.SolveRank(g, &rank);
        const auto &mat = SS.sys.mat;
        n = mat.n;
        for(int i = 0; i < n; i++) column[mat.param[i].v] = i;
        // Transposed, so that the rows are the columns, whose span its QR
        // factorization finds, in the first of its Q's columns, as many as
        // its rank; with a row more for each that's pinned.
        std::vector<Eigen::Triplet<double>> rows;
        for(int k = 0; k < mat.A.num.outerSize(); k++) {
            for(Eigen::SparseMatrix<double>::InnerIterator it(mat.A.num, k); it; ++it) {
                rows.emplace_back((int)it.col(), (int)it.row(), it.value());
            }
        }
        int m = mat.m;
        for(hParam hp : pinned) {
            auto i = column.find(hp.v);
            if(i != column.end()) rows.emplace_back(i->second, m++, 1.0);
        }
        Eigen::SparseMatrix<double> t(n, m);
        t.setFromTriplets(rows.begin(), rows.end());
        t.makeCompressed();
        rank = 0;
        if(m > 0 && n > 0) {
            qr.compute(t);
            rank = (int)qr.rank();
        }
        Platform::FreeAllTemporary();
    }
    bool Held(const Joined &J, int a, int b, int p) {
        if(all) return true;
        Eigen::VectorXd gradient = Eigen::VectorXd::Zero(n);
        auto add = [&](int x, double du, double dv) {
            for(hEntity hp : J.at[x]) {
                Entity *e = SK.GetEntity(hp);
                if(e->group != J.hg || e->type != Entity::Type::POINT_IN_2D) continue;
                auto iu = column.find(e->param[0].v), iv = column.find(e->param[1].v);
                if(iu == column.end() || iv == column.end()) continue;
                gradient[iu->second] += du;
                gradient[iv->second] += dv;
                return;
            }
        };
        Vector A = J.Where(a), B = J.Where(b), S = J.Where(p);
        add(p, -(B.y - A.y), B.x - A.x);
        add(b, S.y - A.y, -(S.x - A.x));
        add(a, B.y - S.y, S.x - B.x);
        double norm = gradient.norm();
        if(norm == 0) return true;
        if(rank == 0) return false;
        // Of them, if there's nothing of it in the rest.
        Eigen::VectorXd onto = qr.matrixQ().transpose() * gradient;
        return onto.tail(n - rank).norm() <= 1e-6 * norm;
    }
};

// What might be flipped: each part of the sketch that hangs from just two
// places, a and b, of the rest, joined to it nowhere else; found, for each a,
// as the places that cut the graph in two once a has been taken from it. Of
// those, the parts held by the ground stay put; or, with nothing held, the
// largest, of those with something selected if any. What's selected is held
// where it is, so only those that don't move it are to be tried; the rest are
// kept too, since a flip within one, of part of it, changes which side of the
// line others are on.
struct Candidate {
    int                 a, b;
    std::vector<int>    places;
    bool                tried;
};
void FindCandidates(const Joined &J, const std::vector<char> &selected, bool anySelected,
                    std::vector<Candidate> *out, bool *stopped) {
    int P = J.Places(), V = (int)J.adj.size();
    std::vector<int> disc(V), low(V), parent(V), end(V), next(V), rootOf(V), pre;
    std::vector<int> nGround, nSelected, nPlaces, nNearA;
    std::vector<char> nearA(V);
    size_t tried = 0;
    for(int a = 0; a < P; a++) {
        if(a == J.ground) continue;
        std::fill(disc.begin(), disc.end(), -1);
        std::fill(nearA.begin(), nearA.end(), 0);
        for(int j : J.adj[a]) nearA[j] = 1;
        pre.clear();
        for(int r = 0; r < V; r++) {
            if(r == a || disc[r] >= 0) continue;
            std::vector<int> stack = { r };
            disc[r] = low[r] = (int)pre.size();
            pre.push_back(r);
            parent[r] = -1;
            next[r] = 0;
            rootOf[r] = r;
            while(!stack.empty()) {
                int x = stack.back();
                if(next[x] < (int)J.adj[x].size()) {
                    int y = J.adj[x][next[x]++];
                    if(y == a) continue;
                    if(disc[y] < 0) {
                        parent[y] = x;
                        disc[y] = low[y] = (int)pre.size();
                        pre.push_back(y);
                        next[y] = 0;
                        rootOf[y] = r;
                        stack.push_back(y);
                    } else if(y != parent[x]) {
                        low[x] = std::min(low[x], disc[y]);
                    }
                } else {
                    stack.pop_back();
                    end[x] = (int)pre.size();
                    if(parent[x] >= 0) low[parent[x]] = std::min(low[parent[x]], low[x]);
                }
            }
        }
        // How many of each are in any run of the order the search found them
        // in, which each part is, but the rest, after those cut off.
        size_t t = pre.size();
        nGround.assign(t + 1, 0);
        nSelected.assign(t + 1, 0);
        nPlaces.assign(t + 1, 0);
        nNearA.assign(t + 1, 0);
        for(size_t k = 0; k < t; k++) {
            int x = pre[k];
            bool place = x < P && x != J.ground;
            nGround[k + 1] = nGround[k] + (x == J.ground);
            nSelected[k + 1] = nSelected[k] + (place && selected[x]);
            nPlaces[k + 1] = nPlaces[k] + place;
            nNearA[k + 1] = nNearA[k] + nearA[x];
        }
        struct Part {
            int  from, to;          // in that order; or the rest, after those cut off
            bool rest;
            int  ground, selected, places, nearA;
        };
        auto count = [](const std::vector<int> &n, int from, int to) { return n[to] - n[from]; };
        Vector A = J.Where(a);
        for(int b = a + 1; b < P; b++) {
            if(b == J.ground || disc[b] < 0) continue;
            if(J.Where(b).Minus(A).Magnitude() < 1e3 * J.Tolerance()) continue;
            std::vector<Part> parts;
            for(int y : J.adj[b]) {
                if(y == a || parent[y] != b || low[y] < disc[b]) continue;
                parts.push_back({ disc[y], end[y], false, count(nGround, disc[y], end[y]),
                                  count(nSelected, disc[y], end[y]),
                                  count(nPlaces, disc[y], end[y]),
                                  count(nNearA, disc[y], end[y]) });
            }
            if(parent[b] >= 0) {
                int r = rootOf[b];
                Part rest = { disc[r], end[r], true, count(nGround, disc[r], end[r]),
                              count(nSelected, disc[r], end[r]) - (selected[b] ? 1 : 0),
                              count(nPlaces, disc[r], end[r]) - 1,
                              count(nNearA, disc[r], end[r]) };
                for(const Part &p : parts) {
                    rest.ground -= p.ground;
                    rest.selected -= p.selected;
                    rest.places -= p.places;
                    rest.nearA -= p.nearA;
                }
                parts.push_back(rest);
            }
            // Those hanging from a as well as b; a part from b alone turns
            // about b, which is no flip.
            std::vector<Part> hang;
            for(const Part &p : parts) {
                if(p.nearA > 0 && (p.places > 0 || p.ground > 0)) hang.push_back(p);
            }
            if(hang.size() < 2) continue;
            bool anyGround = false;
            for(const Part &p : hang) anyGround = anyGround || p.ground > 0;
            int base = -1;
            if(!anyGround) {
                for(int pass = 0; pass < 2 && base < 0; pass++) {
                    for(size_t i = 0; i < hang.size(); i++) {
                        if(pass == 0 && anySelected && hang[i].selected == 0) continue;
                        if(base < 0 || hang[i].places > hang[base].places) base = (int)i;
                    }
                }
            }
            for(size_t i = 0; i < hang.size(); i++) {
                const Part &p = hang[i];
                if(p.ground > 0 || (int)i == base || p.places == 0) continue;
                Candidate c = { a, b, {}, p.selected == 0 };
                if(!p.rest) {
                    for(int k = p.from; k < p.to; k++) {
                        int x = pre[k];
                        if(x < P && x != J.ground) c.places.push_back(x);
                    }
                } else {
                    std::vector<char> cut(t, 0);
                    for(const Part &o : parts) {
                        if(o.rest) continue;
                        for(int k = o.from; k < o.to; k++) cut[k] = 1;
                    }
                    for(int k = p.from; k < p.to; k++) {
                        int x = pre[k];
                        if(cut[k] || x == b || x >= P || x == J.ground) continue;
                        c.places.push_back(x);
                    }
                }
                out->push_back(c);
                if(c.tried) tried++;
                if(tried >= MOST_TRIED || out->size() >= 4 * MOST_TRIED) {
                    *stopped = true;
                    return;
                }
            }
        }
    }
}

uint64_t BranchKey(hGroup hg, std::vector<hEntity> selection) {
    uint64_t k = 1469598103934665603ull;
    auto mix = [&](uint64_t x) {
        k ^= x;
        k *= 1099511628211ull;
    };
    mix(hg.v);
    for(const Entity &e : SK.entity) {
        if(e.group == hg) mix(e.h.v);
    }
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg) continue;
        mix(c.h.v);
        mix((uint64_t)c.type);
        mix(c.reference ? 1 : 0);
    }
    std::sort(selection.begin(), selection.end(),
              [](hEntity x, hEntity y) { return x.v < y.v; });
    for(hEntity he : selection) mix(he.v);
    return k;
}

int Sign(double x, double tol) {
    return (x > tol) ? 1 : (x < -tol) ? -1 : 0;
}

} // namespace

// Which side of its line the point that tells a flip is on now, or 0 if on it.
int SolveSpaceUI::BranchFlipSide(const BranchFlip &f) {
    Entity *a = SK.entity.FindByIdNoOops(f.a), *b = SK.entity.FindByIdNoOops(f.b),
           *w = SK.entity.FindByIdNoOops(f.witness);
    if(!a || !b || !w) return 0;
    Group *g = SK.group.FindByIdNoOops(branchFlips.group);
    Entity *wp = SK.entity.FindByIdNoOops(w->workplane);
    if(!g || !wp) return 0;
    Vector o = wp->WorkplaneGetOffset(), u = wp->Normal()->NormalU(), v = wp->Normal()->NormalV();
    auto flat = [&](Entity *p) {
        Vector at = p->PointGetNum().Minus(o);
        return Vector::From(at.Dot(u), at.Dot(v), 0);
    };
    Vector A = flat(a), B = flat(b), S = flat(w);
    double scale = std::max(1.0, B.Minus(A).Magnitude());
    return Sign(SideOf(A, B, S), 1e-9 * scale * scale);
}

bool SolveSpaceUI::FindBranchFlips(const std::vector<hEntity> &selection, std::string *why) {
    bool everyPose = branchFlips.everyPose;
    branchFlips = {};
    branchFlips.everyPose = everyPose;
    hGroup hg = GW.activeGroup;
    Group *g = SK.GetGroup(hg);
    if(!g->IsSolvedOkay()) {
        *why = _("The active group isn't solved, so it has no arrangement to flip from.");
        return false;
    }
    Joined J;
    const char *cant = NULL;
    if(!J.Build(hg, &cant)) {
        *why = cant;
        return false;
    }
    std::vector<char> selected(J.Places(), 0);
    std::vector<hParam> pinned;
    bool anySelected = false;
    for(hEntity he : selection) {
        Entity *e = SK.entity.FindByIdNoOops(he);
        if(!e) continue;
        std::vector<hEntity> points;
        if(e->IsPoint()) {
            points.push_back(he);
        } else {
            for(int i = 0; i < ConstraintBase::CurvePoints(e); i++) points.push_back(e->point[i]);
        }
        for(hEntity hp : points) {
            int x = J.PlaceOf(hp);
            if(x >= 0) {
                selected[x] = 1;
                anySelected = true;
                for(hEntity at : J.at[x]) {
                    Entity *p = SK.GetEntity(at);
                    if(p->group != hg || p->type != Entity::Type::POINT_IN_2D) continue;
                    pinned.push_back(p->param[0]);
                    pinned.push_back(p->param[1]);
                }
            }
        }
    }

    std::vector<Candidate> candidates;
    FindCandidates(J, selected, anySelected, &candidates, &branchFlips.stopped);
    // The least first, as an elbow before the arm it's on.
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const Candidate &x, const Candidate &y) {
                         return x.places.size() < y.places.size();
                     });

    Locks locks;
    if(g->solved.dof != 0) locks.Find(hg, pinned);

    std::vector<double> start;
    for(const Param &p : SK.param) start.push_back(p.val);
    auto putBack = [&]() {
        size_t i = 0;
        for(Param &p : SK.param) {
            if(i < start.size()) p.val = start[i];
            i++;
        }
    };
    std::vector<Vector> was;
    for(int x = 0; x < J.ground; x++) was.push_back(J.Where(x));
    std::vector<std::vector<Vector>> found;
    const double tol = J.Tolerance(), apart = 1e4 * tol;
    int64_t t0 = GetMilliseconds();
    std::vector<char> mark(J.Places(), 0);
    for(const Candidate &c : candidates) {
        if(!c.tried) continue;
        if(branchFlips.flips.size() >= MOST_FLIPS || GetMilliseconds() - t0 > MOST_MS) {
            branchFlips.stopped = true;
            break;
        }
        putBack();
        // Told by the point furthest from the line that's held where it is;
        // of those that no flip within it moves, if any, since that would
        // change which side the point is on.
        std::vector<int> core;
        for(int x : c.places) mark[x] = 1;
        for(const Candidate &d : candidates) {
            if(d.places.size() >= c.places.size()) continue;
            bool within = true;
            for(int x : d.places) within = within && mark[x] != 0;
            if(!within) continue;
            for(int x : d.places) mark[x] = 2;
        }
        for(int x : c.places) {
            if(mark[x] == 1) core.push_back(x);
            mark[x] = 0;
        }
        if(core.empty()) core = c.places;
        Vector A = was[c.a], B = was[c.b];
        std::vector<int> byFar = core;
        auto far = [&](int x) { return fabs(SideOf(A, B, was[x])) / B.Minus(A).Magnitude(); };
        std::sort(byFar.begin(), byFar.end(), [&](int x, int y) { return far(x) > far(y); });
        if(byFar.empty() || far(byFar[0]) < apart) continue;
        int witness = -1;
        for(size_t i = 0; i < byFar.size() && i < 8; i++) {
            if(far(byFar[i]) < apart) break;
            if(locks.Held(J, c.a, c.b, byFar[i])) {
                witness = byFar[i];
                break;
            }
        }
        if(witness < 0) {
            branchFlips.free++;
            continue;
        }
        std::vector<std::pair<hParam, double>> params;
        if(!FlippedParams(J, c.a, c.b, c.places, &params)) {
            branchFlips.mirrored++;
            continue;
        }
        PutParams(hg, params);
        std::vector<Vector> seed;
        for(int x = 0; x < J.ground; x++) seed.push_back(J.Where(x));
        SolveGroup(hg, /*andFindFree=*/false);
        int before = Sign(SideOf(A, B, was[witness]), tol * B.Minus(A).Magnitude());
        Vector An = J.Where(c.a), Bn = J.Where(c.b);
        int after = Sign(SideOf(An, Bn, J.Where(witness)), tol * Bn.Minus(An).Magnitude());
        // Solved where it was flipped to, as it is if it's another arrangement;
        // not by the solver going on to somewhere else, as when what it
        // mirrored is signed, and so has to go back.
        bool there = true;
        for(int x = 0; x < J.ground; x++) {
            if(J.Where(x).Minus(seed[x]).Magnitude() > 100 * tol) there = false;
        }
        if(!SK.GetGroup(hg)->IsSolvedOkay() || after != -before || !there) {
            branchFlips.failed++;
            continue;
        }
        std::vector<Vector> now;
        for(int x = 0; x < J.ground; x++) now.push_back(J.Where(x));
        auto same = [&](const std::vector<Vector> &other) {
            for(size_t i = 0; i < now.size(); i++) {
                if(now[i].Minus(other[i]).Magnitude() > apart) return false;
            }
            return true;
        };
        bool again = same(was);
        for(const std::vector<Vector> &other : found) again = again || same(other);
        if(again) continue;
        found.push_back(now);
        BranchFlip f = {};
        f.a = J.at[c.a][0];
        f.b = J.at[c.b][0];
        f.witness = J.at[witness][0];
        f.side = before;
        for(int x : c.places) {
            for(hEntity hp : J.at[x]) f.points.push_back(hp);
        }
        branchFlips.flips.push_back(f);
    }
    putBack();
    MarkGroupDirty(hg);
    GenerateAll();

    // Which are within which: a flip of one mirrors those within it too, and
    // so the side of their lines that they're on, without flipping them.
    auto &flips = branchFlips.flips;
    for(size_t j = 0; j < flips.size(); j++) {
        std::set<uint32_t> mine;
        for(hEntity hp : flips[j].points) mine.insert(hp.v);
        for(size_t k = 0; k < flips.size(); k++) {
            if(k == j || flips[k].points.size() <= flips[j].points.size()) continue;
            std::set<uint32_t> theirs;
            for(hEntity hp : flips[k].points) theirs.insert(hp.v);
            bool within = true;
            for(uint32_t v : mine) within = within && theirs.count(v);
            if(within) flips[j].within.push_back((int)k);
        }
    }

    branchFlips.found = true;
    branchFlips.group = hg;
    branchFlips.selection = selection;
    branchFlips.key = BranchKey(hg, selection);
    return true;
}

bool SolveSpaceUI::BranchFlipsFoundFor(const std::vector<hEntity> &selection) {
    return branchFlips.found && branchFlips.group == GW.activeGroup &&
           SK.group.FindByIdNoOops(branchFlips.group) &&
           branchFlips.key == BranchKey(branchFlips.group, selection);
}

// Each, by which side of its line it's on, but as mirrored by each flip that
// it's within, which is flipped or not before it, being larger.
uint64_t SolveSpaceUI::BranchArrangement() {
    const auto &flips = branchFlips.flips;
    std::vector<size_t> order;
    for(size_t i = 0; i < flips.size(); i++) order.push_back(i);
    std::stable_sort(order.begin(), order.end(), [&](size_t x, size_t y) {
        return flips[x].points.size() > flips[y].points.size();
    });
    uint64_t bits = 0;
    for(size_t i : order) {
        const BranchFlip &f = flips[i];
        bool flipped = (BranchFlipSide(f) == -f.side);
        for(int k : f.within) {
            if(bits & ((uint64_t)1 << k)) flipped = !flipped;
        }
        if(flipped) bits |= (uint64_t)1 << i;
    }
    return bits;
}

bool SolveSpaceUI::MakeBranchFlip(size_t i) {
    std::string why, report;
    if(!MakeBranchFlipAt(i, /*remember=*/true, &why, &report)) {
        if(!why.empty()) Error("%s", why.c_str());
        return false;
    }
    if(!report.empty()) Message("%s", report.c_str());
    return true;
}

// The flip made, and if asked, remembered for undo first; false, and why, if
// it can't be; and what's to be said of it, if anything, if it can.
bool SolveSpaceUI::MakeBranchFlipAt(size_t i, bool remember, std::string *why,
                                    std::string *said) {
    if(i >= branchFlips.flips.size()) return false;
    const BranchFlip f = branchFlips.flips[i];
    hGroup hg = branchFlips.group;
    Group *g = SK.group.FindByIdNoOops(hg);
    if(!g) return false;
    // What it is now, flipped from where everything is now.
    auto flipped = [&](std::vector<std::pair<hParam, double>> *params) {
        Joined J;
        const char *cant = NULL;
        if(!J.Build(hg, &cant)) return false;
        int a = J.PlaceOf(f.a), b = J.PlaceOf(f.b);
        std::vector<int> moving;
        for(hEntity hp : f.points) {
            int x = J.PlaceOf(hp);
            if(x >= 0 && std::find(moving.begin(), moving.end(), x) == moving.end()) {
                moving.push_back(x);
            }
        }
        if(a < 0 || b < 0 || moving.empty()) return false;
        return FlippedParams(J, a, b, moving, params);
    };
    std::vector<std::pair<hParam, double>> params;
    if(BranchFlipSide(f) == 0) {
        *why = _("Where it is now, that flip has nothing to mirror: what it moves is on the "
                 "line through the two points that it hangs from.");
        return false;
    }
    if(!flipped(&params)) {
        *why = _("That flip would mirror a rigid body, or an arc, which can't be mirrored.");
        return false;
    }

    // Moving between the poses, where the group is is where the moves have it,
    // so a flip is of them all; or as chosen, while a pose is edited.
    if(g->PoseModeActive() && (g->PosesMove() || branchFlips.everyPose)) {
        if(remember) UndoRemember();
        std::string report;
        auto flip = [&]() {
            std::vector<std::pair<hParam, double>> here;
            if(!flipped(&here)) return false;
            PutParams(hg, here);
            return true;
        };
        if(!FlipInEveryPose(hg, flip, [&]() { return BranchFlipSide(f); }, &report)) {
            *why = report;
            return false;
        }
        *said = report;
        ScheduleShowTW();
        ScheduleShowMW();
        return true;
    }

    int was = BranchFlipSide(f);
    std::vector<double> start;
    for(const Param &p : SK.param) start.push_back(p.val);
    if(remember) UndoRemember();
    PutParams(hg, params);
    MarkGroupDirty(hg);
    GenerateAll();
    if(!SK.GetGroup(hg)->IsSolvedOkay() || BranchFlipSide(f) != -was) {
        size_t k = 0;
        for(Param &p : SK.param) {
            if(k < start.size()) p.val = start[k];
            k++;
        }
        MarkGroupDirty(hg);
        GenerateAll();
        *why = _("That flip doesn't solve from where the sketch is now: something else holds it "
                 "as it is.");
        return false;
    }
    ScheduleShowTW();
    return true;
}

// Through all of the arrangements in turn, as a Gray code counts: each one
// step from the last by a single flip, back to the first after the last.
bool SolveSpaceUI::StepBranchArrangement(int direction) {
    size_t k = branchFlips.flips.size();
    if(k == 0) return false;
    uint64_t gray = BranchArrangement(), at = 0;
    for(uint64_t x = gray; x; x >>= 1) at ^= x;
    uint64_t mask = (k >= 64) ? ~(uint64_t)0 : (((uint64_t)1 << k) - 1);
    uint64_t to = (direction > 0) ? ((at + 1) & mask) : ((at - 1) & mask);
    uint64_t change = gray ^ (to ^ (to >> 1));
    size_t which = 0;
    while(which < k && !(change & ((uint64_t)1 << which))) which++;
    if(which >= k) return false;
    return MakeBranchFlip(which);
}

} // namespace SolveSpace
