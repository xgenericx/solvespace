//-----------------------------------------------------------------------------
// The least change that meets rows of limits, by the dual method of Goldfarb
// and Idnani. The changes are first scaled by their weights, so that what's
// least is the plain length of the change. Then, from no change at all, which
// is the least there is, though it may miss many rows, each row that's missed
// most is held to in turn, letting go of any held already that it shows were
// only in the way, until there's none missed. What's held is kept as a QR of
// the rows held, as columns, so each step is a few products and rotations.
// And if the rows can't all be met, they're met as nearly as can be, by the
// same method, with each row given a variable of its own to take up what it
// misses by. See leastchange.h.
//-----------------------------------------------------------------------------
#include <Eigen/Core>
#include "solvespace.h"
#include "leastchange.h"

namespace SolveSpace {
namespace LeastChange {

namespace {

typedef Eigen::MatrixXd Matrix;
typedef Eigen::VectorXd Column;

// A row is taken to be made of those held, so it adds nothing, when what's
// left of its normal, once the part along those held is taken out, is in
// every place no more than this much of the numbers it was worked out from
// there, of which rounding leaves a few parts in 1e16. That's place by place,
// not of its length, since with weights far apart, what a row adds may be in
// the dear changes only, scaled down so far that it's next to nothing of the
// whole, yet worked out as closely as anything else.
const double DEPENDENT = 1e-10;
// And Q's columns are taken to be at right angles to within this much.
const double ROUNDING = 1e-13;
// A row with no coefficient as big as this is taken to be all zero.
const double NOTHING = 1e-100;
// Where the rows can't all be met, each misses by a variable of its own; and
// what's least is then the sum of the squares of those, over the square of
// this much of the length of a typical row, plus the square of the change, so
// what's missed counts for very much more. That's done again from where it
// got to, each time, so the change counts for less and less, until what's
// missed comes out the same; so this needn't be very small.
const double MISS_SCALE = 1e-4;
// The most times that's done.
const int    MAX_AGAIN = 20;

// The problem as given, made safe: each variable's weight and bounds, and
// each row that's all finite numbers, as a column.
struct Given {
    int                 n = 0;
    double              tolerance = 0;
    std::vector<double> w, lo, hi;
    // The bounds as given, which a variable held halfway between them, when
    // they're the wrong way round, is reported to miss.
    std::vector<double> givenLo, givenHi;
    Matrix              a;
    // Of each row, what it's to be, how far short it may be, whether it's to
    // be exactly that or at least, which row it was as given, and whether
    // it's all zero, so no change can make it any different.
    std::vector<double> b, tol;
    std::vector<char>   exact, zero;
    std::vector<int>    row;
};

bool RowIsFinite(const std::vector<double> &r, double b, int n) {
    if(!std::isfinite(b)) return false;
    int len = min((int)r.size(), n);
    for(int j = 0; j < len; j++) {
        if(!std::isfinite(r[j])) return false;
    }
    return true;
}

void Read(const Problem &p, double tolerance, Given *g) {
    int n = max(0, p.n);
    g->n = n;
    g->tolerance = tolerance;
    g->w.assign(n, 1.0);
    g->lo.assign(n, -INFINITY);
    g->hi.assign(n, INFINITY);
    for(int i = 0; i < n; i++) {
        if(i < (int)p.weight.size() && std::isfinite(p.weight[i]) && p.weight[i] > 0) {
            g->w[i] = p.weight[i];
        }
        if(i < (int)p.lo.size() && std::isfinite(p.lo[i])) g->lo[i] = p.lo[i];
        if(i < (int)p.hi.size() && std::isfinite(p.hi[i])) g->hi[i] = p.hi[i];
    }
    g->givenLo = g->lo;
    g->givenHi = g->hi;
    for(int i = 0; i < n; i++) {
        if(g->lo[i] > g->hi[i]) g->lo[i] = g->hi[i] = (g->lo[i] + g->hi[i]) / 2;
    }

    // Which rows, at least and then exactly, are fit to use.
    struct Use { const std::vector<double> *r; double b; bool exact; int row; };
    std::vector<Use> use;
    for(int k = 0; k < (int)p.Aineq.size(); k++) {
        double b = (k < (int)p.bineq.size()) ? p.bineq[k] : 0;
        if(RowIsFinite(p.Aineq[k], b, n)) use.push_back({ &p.Aineq[k], b, false, k });
    }
    for(int k = 0; k < (int)p.Aeq.size(); k++) {
        double b = (k < (int)p.beq.size()) ? p.beq[k] : 0;
        if(RowIsFinite(p.Aeq[k], b, n)) use.push_back({ &p.Aeq[k], b, true, k });
    }
    int m = (int)use.size();
    g->a = Matrix::Zero(n, m);
    g->b.resize(m);
    g->tol.resize(m);
    g->exact.resize(m);
    g->zero.resize(m);
    g->row.resize(m);
    for(int k = 0; k < m; k++) {
        const std::vector<double> &r = *use[k].r;
        int len = min((int)r.size(), n);
        double biggest = 0;
        for(int j = 0; j < len; j++) {
            g->a(j, k) = r[j];
            biggest = max(biggest, fabs(r[j]));
        }
        g->b[k]     = use[k].b;
        g->exact[k] = use[k].exact;
        g->row[k]   = use[k].row;
        g->zero[k]  = (biggest < NOTHING);
        if(g->zero[k]) g->a.col(k).setZero();
        g->tol[k]   = tolerance * (fabs(use[k].b) + g->a.col(k).norm());
    }
}

double BoundTolerance(const Given &g, double bound) {
    return g.tolerance * (1 + fabs(bound));
}

// What the dual method ended with: all met, or that they can't all be, or
// that it took too long to tell.
enum class Status { MET, CANT, TOO_LONG };

// Something to be met: one of the rows, or a bound on a variable, from below
// or from above.
struct Con {
    enum class Kind : uint8_t { ROW, LOWER, UPPER };
    Kind   kind  = Kind::ROW;
    bool   exact = false;
    // Which of the rows it is, as a column, or which variable it bounds.
    int    index = 0;
    // A row that may be missed has a variable of its own to take that up,
    // this many past the changes; or -1, if not.
    int    slot  = -1;
    // What it's to be, as from no change; and that, less what it is at the
    // centre the change is from.
    double base  = 0;
    double b     = 0;
    // The length of its normal, and how far short of it it may be.
    double norm  = 1;
    double tol   = 0;
};

// The dual method, for the least length of a change y, from a centre, such
// that each Con is met. The y has the n changes, as scaled, and then one for
// each row that may be missed.
class Dual {
public:
    int                 n = 0;
    int                 size = 0;
    // Each row, as scaled, as a column; and how much the variable of a row
    // that may be missed counts in it.
    Matrix              rows;
    double              delta = 0;
    std::vector<Con>    con;
    Column              y;

    void   Start(int slots);
    void   From(const Column &centre);
    Status Run(int *steps);

private:
    // How many are held, and the QR of their normals, each a column: so
    // Q has orthonormal columns, and R is upper triangular. Then of each
    // held, its multiplier, and which Con it is; and of each Con, where it
    // is in those, or -1 if it isn't held.
    int                 q = 0;
    Matrix              Q, R;
    Column              u;
    std::vector<int>    active, held;
    // In each place, how many of those held have anything there. Where none
    // do, Q's columns should have nothing there either; but letting go of
    // the last that did leaves rounding there, which, unlike rounding where
    // there's something, is no smaller for what's there being small, as
    // nothing is; so it's put back to nothing.
    std::vector<int>    touch;
    // The normal of a Con, all of it and the part of it not along those
    // held; how much of it is along each, as Q's columns; and how much each
    // multiplier gives way as that Con's grows, as R's.
    Column              v, z, d, r;
    // The size, in each place, of the numbers that z was worked out from;
    // and how much of Q's columns there is there.
    Column              e, f;
    // Each row times y.
    Column              at;

    void   Normal(int k);
    void   Project();
    bool   Dependent();
    void   Multipliers();
    void   Hold(int k, double multiplier);
    void   LetGo(int j);
    void   Touch(int k, int by);
    bool   Refine();
    double Slack(int k) const;
};

void Dual::Start(int slots) {
    size = n + slots;
    int ncon = (int)con.size(), cap = max(1, min(size, ncon));
    Q.resize(max(1, size), cap);
    R.resize(cap, cap);
    u.resize(cap);
    d.resize(cap);
    r.resize(cap);
    v.resize(size);
    z.resize(size);
    e.resize(size);
    f.resize(size);
    touch.assign(size, 0);
    y = Column::Zero(size);
    at.resize(rows.cols());
    active.assign(cap, -1);
    held.assign(ncon, -1);
    for(Con &c : con) {
        if(c.kind == Con::Kind::ROW) {
            double nn = rows.col(c.index).squaredNorm();
            if(c.slot >= 0) nn += delta * delta;
            c.norm = sqrt(nn);
        } else {
            c.norm = 1;
        }
        c.b = c.base;
    }
}

void Dual::From(const Column &centre) {
    if(rows.cols() > 0) at.noalias() = rows.transpose() * centre;
    for(Con &c : con) {
        switch(c.kind) {
            case Con::Kind::ROW:   c.b = c.base - at(c.index); break;
            case Con::Kind::LOWER: c.b = c.base - centre(c.index); break;
            case Con::Kind::UPPER: c.b = c.base + centre(c.index); break;
        }
    }
}

void Dual::Normal(int k) {
    const Con &c = con[k];
    v.setZero();
    switch(c.kind) {
        case Con::Kind::ROW:
            v.head(n) = rows.col(c.index);
            if(c.slot >= 0) v(n + c.slot) = delta;
            break;
        case Con::Kind::LOWER: v(c.index) = 1; break;
        case Con::Kind::UPPER: v(c.index) = -1; break;
    }
}

void Dual::Project() {
    if(q == 0) {
        z = v;
        return;
    }
    auto Qa = Q.leftCols(q);
    d.head(q).noalias() = Qa.transpose() * v;
    z = v;
    z.noalias() -= Qa * d.head(q);
    // Once more, if most of it was along those held, since what's left is
    // then mostly rounding, which once more takes out.
    if(z.squaredNorm() < 0.5 * v.squaredNorm()) {
        r.head(q).noalias() = Qa.transpose() * z;
        z.noalias() -= Qa * r.head(q);
        d.head(q) += r.head(q);
    }
}

bool Dual::Dependent() {
    // With as many held as there are variables, there's nothing left that
    // anything could add.
    if(q >= size) return true;
    // More than a millionth of it left is plainly something.
    if(z.squaredNorm() > 1e-12 * v.squaredNorm()) return false;
    // The numbers it was worked out from, in each place: the normal's, and
    // what was taken out along each of Q's columns, without signs, so nothing
    // cancels. And then how much there is of Q's columns there, since they're
    // only so nearly at right angles, which leaves a little of anything at
    // all along them, wherever they are.
    e = v.cwiseAbs();
    f.setZero();
    for(int k = 0; k < q; k++) {
        e += fabs(d(k)) * Q.col(k).cwiseAbs();
        f += Q.col(k).cwiseAbs();
    }
    double vn = v.norm();
    for(int i = 0; i < size; i++) {
        if(fabs(z(i)) > DEPENDENT * e(i) + ROUNDING * vn * f(i)) return false;
    }
    return true;
}

void Dual::Multipliers() {
    if(q == 0) return;
    r.head(q) = d.head(q);
    R.topLeftCorner(q, q).triangularView<Eigen::Upper>().solveInPlace(r.head(q));
}

void Dual::Hold(int k, double multiplier) {
    // There's room for as many as could be independent; never more.
    if(q >= (int)active.size()) return;
    double zn = z.norm();
    Q.col(q) = z / zn;
    if(q > 0) R.col(q).head(q) = d.head(q);
    R(q, q) = zn;
    u(q) = multiplier;
    active[q] = k;
    held[k] = q;
    q++;
    Touch(k, 1);
}

void Dual::Touch(int k, int by) {
    const Con &c = con[k];
    auto mark = [&](int i) {
        touch[i] += by;
        if(touch[i] == 0) Q.row(i).head(q).setZero();
    };
    switch(c.kind) {
        case Con::Kind::ROW:
            for(int i = 0; i < n; i++) {
                if(rows(i, c.index) != 0) mark(i);
            }
            if(c.slot >= 0) mark(n + c.slot);
            break;
        case Con::Kind::LOWER:
        case Con::Kind::UPPER:
            mark(c.index);
            break;
    }
}

void Dual::LetGo(int j) {
    int gone = active[j];
    held[gone] = -1;
    for(int i = j; i + 1 < q; i++) {
        R.col(i).head(i + 2) = R.col(i + 1).head(i + 2);
        active[i] = active[i + 1];
        u(i) = u(i + 1);
        held[active[i]] = i;
    }
    q--;
    // R is now upper triangular but for one below each from j on; each is
    // rotated out, rotating Q's columns the same way, so Q times R is as it
    // was. Q's last column is then of none of those held.
    for(int i = j; i < q; i++) {
        double a = R(i, i), b = R(i + 1, i), h = hypot(a, b);
        if(!(h > 0)) continue;
        double c = a / h, s = b / h;
        R(i, i) = h;
        R(i + 1, i) = 0;
        for(int col = i + 1; col < q; col++) {
            double x1 = R(i, col), x2 = R(i + 1, col);
            R(i, col)     = c * x1 + s * x2;
            R(i + 1, col) = c * x2 - s * x1;
        }
        double *qi = &Q(0, i), *qj = &Q(0, i + 1);
        for(int row = 0; row < size; row++) {
            double x1 = qi[row], x2 = qj[row];
            qi[row] = c * x1 + s * x2;
            qj[row] = c * x2 - s * x1;
        }
    }
    Touch(gone, -1);
}

double Dual::Slack(int k) const {
    const Con &c = con[k];
    switch(c.kind) {
        case Con::Kind::ROW: {
            double s = at(c.index) - c.b;
            if(c.slot >= 0) s += delta * y(n + c.slot);
            return s;
        }
        case Con::Kind::LOWER: return y(c.index) - c.b;
        case Con::Kind::UPPER: return -y(c.index) - c.b;
    }
    return 0;
}

bool Dual::Refine() {
    if(q == 0) return false;
    if(rows.cols() > 0) at.noalias() = rows.transpose() * y.head(n);
    // How far off each held is; and if none's off by much of what it may
    // be short by, nothing's to be done.
    bool off = false;
    for(int j = 0; j < q; j++) {
        const Con &c = con[active[j]];
        d(j) = -Slack(active[j]);
        if(fabs(d(j)) > 0.01 * c.tol) off = true;
    }
    if(!off) return false;
    // The least change to y that puts it back on each: as the normals held
    // are Q times R, that's Q times what R transposed takes to how far off
    // each is; and the multipliers change by what R takes to that, so y is
    // still the normals held times them.
    auto Rq = R.topLeftCorner(q, q).triangularView<Eigen::Upper>();
    Rq.transpose().solveInPlace(d.head(q));
    y.noalias() += Q.leftCols(q) * d.head(q);
    Rq.solveInPlace(d.head(q));
    u.head(q) += d.head(q);
    return true;
}

Status Dual::Run(int *steps) {
    q = 0;
    y.setZero();
    std::fill(held.begin(), held.end(), -1);
    std::fill(touch.begin(), touch.end(), 0);
    int ncon = (int)con.size(), limit = 100 + 10 * (ncon + size), taken = 0;
    Status how = Status::MET;

    // What's exact first, each a step all the way to it, along what's left
    // of its normal once that along those held is taken out; or, if there's
    // none left, nothing, if it's met already, as it's made of those held.
    for(int k = 0; k < ncon && how == Status::MET; k++) {
        if(!con[k].exact) continue;
        Normal(k);
        Project();
        double s = v.dot(y) - con[k].b, zz = z.squaredNorm();
        if(!(zz > 0) || Dependent()) {
            if(fabs(s) > con[k].tol) how = Status::CANT;
            continue;
        }
        Multipliers();
        double t = -s / zz;
        y += t * z;
        if(q > 0) u.head(q) -= t * r.head(q);
        Hold(k, t);
        taken++;
    }

    bool refined = false;
    while(how == Status::MET) {
        if(taken++ > limit) {
            how = Status::TOO_LONG;
            break;
        }
        // The one missed most, as a distance in the changes as scaled.
        if(rows.cols() > 0) at.noalias() = rows.transpose() * y.head(n);
        int p = -1;
        double most = 0;
        for(int k = 0; k < ncon; k++) {
            if(con[k].exact || held[k] >= 0) continue;
            double s = Slack(k);
            if(s >= -con[k].tol) continue;
            double by = s / con[k].norm;
            if(by < most) {
                most = by;
                p = k;
            }
        }
        if(p < 0) {
            // None missed, but those held may have drifted off, a little, as
            // what's left of a normal, once the part along those held is
            // taken out, isn't quite at right angles to them; and a long step
            // along a short one makes that more. So back onto those held,
            // then look again, unless that's been done already.
            if(refined || !Refine()) break;
            refined = true;
            continue;
        }
        refined = false;

        // Then toward meeting it: along what's left of its normal, once that
        // along those held is taken out, while its multiplier grows and those
        // of those held give way; letting go of any whose multiplier gets to
        // zero first, and going on from there; until it's met, and held too.
        Normal(p);
        double up = 0;
        for(;;) {
            Project();
            Multipliers();
            double t1 = INFINITY;
            int j1 = -1;
            if(q > 0) {
                double small = 1e-12 * r.head(q).cwiseAbs().maxCoeff();
                for(int j = 0; j < q; j++) {
                    if(con[active[j]].exact || !(r(j) > small)) continue;
                    double t = max(0.0, u(j)) / r(j);
                    if(t < t1) {
                        t1 = t;
                        j1 = j;
                    }
                }
            }
            double zz = z.squaredNorm();
            if(!(zz > 0) || Dependent()) {
                // It's made of those held, so meeting it is only giving way
                // on them; and if none of those can, it can't be met with them.
                if(j1 < 0) {
                    how = Status::CANT;
                    break;
                }
                u.head(q) -= t1 * r.head(q);
                up += t1;
                LetGo(j1);
            } else {
                double sp = v.dot(y) - con[p].b, t2 = max(0.0, -sp / zz), t = min(t1, t2);
                y += t * z;
                if(q > 0) u.head(q) -= t * r.head(q);
                up += t;
                if(t2 <= t1) {
                    Hold(p, up);
                    break;
                }
                LetGo(j1);
            }
            if(taken++ > limit) {
                how = Status::TOO_LONG;
                break;
            }
        }
    }
    *steps += taken;
    return how;
}

// The problem for the dual method, in the changes each times so much, which
// each bound is scaled by too: with each row as given, or, if it's at least
// and missAtLeast, or exactly and missExact, missed by a variable of its own.
// And without the rows at least, unless withAtLeast.
void Make(Dual *D, const Given &g, const Column &scale, const std::vector<double> &b,
          bool missAtLeast, bool missExact, bool withAtLeast) {
    int n = g.n, m = (int)g.b.size();
    std::vector<int> use;
    for(int k = 0; k < m; k++) {
        if(g.zero[k]) continue;
        if(!g.exact[k] && !withAtLeast) continue;
        use.push_back(k);
    }
    D->n = n;
    D->rows.resize(n, (int)use.size());
    D->con.clear();
    int slots = 0;
    double sum = 0;
    for(int c = 0; c < (int)use.size(); c++) {
        int k = use[c];
        D->rows.col(c) = g.a.col(k).cwiseQuotient(scale);
        Con cn;
        cn.kind  = Con::Kind::ROW;
        cn.exact = g.exact[k];
        cn.index = c;
        cn.base  = b[k];
        cn.tol   = g.tol[k];
        if(g.exact[k] ? missExact : missAtLeast) {
            cn.slot = slots++;
            sum += D->rows.col(c).squaredNorm();
        }
        D->con.push_back(cn);
    }
    D->delta = (slots > 0) ? MISS_SCALE * sqrt(sum / slots) : 0;
    for(int i = 0; i < n; i++) {
        double lo = g.lo[i], hi = g.hi[i], s = scale(i);
        Con cn;
        cn.index = i;
        if(lo == hi) {
            cn.kind  = Con::Kind::LOWER;
            cn.exact = true;
            cn.base  = s * lo;
            cn.tol   = s * BoundTolerance(g, lo);
            D->con.push_back(cn);
            continue;
        }
        if(std::isfinite(lo)) {
            cn.kind = Con::Kind::LOWER;
            cn.base = s * lo;
            cn.tol  = s * BoundTolerance(g, lo);
            D->con.push_back(cn);
        }
        if(std::isfinite(hi)) {
            cn.kind = Con::Kind::UPPER;
            cn.base = -s * hi;
            cn.tol  = s * BoundTolerance(g, hi);
            D->con.push_back(cn);
        }
    }
    D->Start(slots);
}

Column Weights(const Given &g) {
    return Eigen::Map<const Column>(g.w.data(), g.n);
}

// The least change that meets every row, each to be what b says, and every
// bound; or false, if they can't all be met.
bool Least(const Given &g, const std::vector<double> &b, Column *x, int *steps) {
    Column w = Weights(g);
    Dual D;
    Make(&D, g, w, b, false, false, true);
    D.From(Column::Zero(g.n));
    if(D.Run(steps) != Status::MET) return false;
    *x = D.y.head(g.n).cwiseQuotient(w);
    return true;
}

// What each of the rows at least, or exactly, misses by at x: how far short
// of it, or, of those exactly, how far either side.
void Misses(const Given &g, const std::vector<double> &b, const Column &x, bool exactRows,
            std::vector<double> *out) {
    out->clear();
    for(int k = 0; k < (int)g.b.size(); k++) {
        if(g.zero[k] || (bool)g.exact[k] != exactRows) continue;
        double s = g.a.col(k).dot(x) - b[k];
        out->push_back(exactRows ? s : max(0.0, -s));
    }
}

// Of the changes that meet the bounds, and the rows exactly unless it's
// those that are to be missed, one that misses those to be missed, either
// the rows at least or the rows exactly, by the least sum of squares. Or
// false, if the bounds and the rows exactly can't be met, when it's the
// rows at least that are to be missed.
//
// The changes are scaled so each is as much in those rows as any other, and
// the change counts for very little against what's missed; then that's done
// again, from where it got to, each time, so the change counts for less and
// less, until what's missed comes out the same.
bool LeastMissed(const Given &g, const std::vector<double> &b, bool exactRows, Column *x,
                 int *steps) {
    int n = g.n, m = (int)g.b.size();
    Column scale = Column::Zero(n);
    std::vector<double> rowSize;
    for(int k = 0; k < m; k++) {
        if(g.zero[k] || (bool)g.exact[k] != exactRows) continue;
        scale += g.a.col(k).cwiseAbs2();
        rowSize.push_back(fabs(b[k]) + g.a.col(k).norm());
    }
    double sum = 0;
    int counted = 0;
    for(int j = 0; j < n; j++) {
        if(scale(j) > 0) {
            sum += scale(j);
            counted++;
        }
    }
    double typical = (counted > 0) ? sqrt(sum / counted) : 1;
    for(int j = 0; j < n; j++) {
        scale(j) = (scale(j) > 0) ? sqrt(scale(j)) : typical;
    }

    Dual D;
    Make(&D, g, scale, b, !exactRows, exactRows, !exactRows);
    Column centre = Column::Zero(n);
    std::vector<double> before, now;
    Misses(g, b, Column::Zero(n), exactRows, &before);
    double last = INFINITY;
    bool any = false;
    for(int again = 0; again < MAX_AGAIN; again++) {
        D.From(centre);
        Status how = D.Run(steps);
        if(how == Status::CANT) break;
        any = true;
        centre += D.y.head(n);
        Misses(g, b, centre.cwiseQuotient(scale), exactRows, &now);
        double change = 0;
        for(int k = 0; k < (int)now.size(); k++) {
            change = max(change, fabs(now[k] - before[k]) / rowSize[k]);
        }
        if(how == Status::TOO_LONG) break;
        // Done when what's missed changes by next to nothing, or by so much
        // less each time that next time it would.
        double enough = 0.01 * g.tolerance;
        if(again > 0 && (change <= enough || change * change <= enough * last)) break;
        before.swap(now);
        last = change;
    }
    if(!any) return false;
    *x = centre.cwiseQuotient(scale);
    return true;
}

void Report(const Given &g, Column x, Result *res) {
    int n = g.n, m = (int)g.b.size();
    if(!x.allFinite()) x.setZero();
    // Whether it's feasible, as the dual method has it, so before it's put
    // exactly within the bounds.
    bool feasible = true;
    for(int k = 0; k < m && feasible; k++) {
        double s = g.a.col(k).dot(x) - g.b[k];
        if((g.exact[k] ? fabs(s) : -s) > g.tol[k]) feasible = false;
    }
    for(int i = 0; i < n && feasible; i++) {
        if(g.givenLo[i] - x(i) > BoundTolerance(g, g.givenLo[i])) feasible = false;
        if(x(i) - g.givenHi[i] > BoundTolerance(g, g.givenHi[i])) feasible = false;
    }
    for(int i = 0; i < n; i++) {
        x(i) = min(max(x(i), g.lo[i]), g.hi[i]);
    }
    res->x.assign(x.data(), x.data() + n);
    res->feasible = feasible;
    res->worst = 0;
    res->worstRow = res->worstEq = -1;
    if(feasible) return;
    for(int k = 0; k < m; k++) {
        double s = g.a.col(k).dot(x) - g.b[k], miss = g.exact[k] ? fabs(s) : -s;
        if(miss > res->worst) {
            res->worst = miss;
            res->worstRow = g.exact[k] ? -1 : g.row[k];
            res->worstEq  = g.exact[k] ? g.row[k] : -1;
        }
    }
    for(int i = 0; i < n; i++) {
        double miss = max(g.givenLo[i] - x(i), x(i) - g.givenHi[i]);
        if(miss > res->worst) {
            res->worst = miss;
            res->worstRow = res->worstEq = -1;
        }
    }
}

}

Result Solve(const Problem &p, double tolerance) {
    if(!(tolerance >= 0)) tolerance = 0;
    Given g;
    Read(p, tolerance, &g);
    Result res;
    Column x = Column::Zero(g.n);
    std::vector<double> b = g.b;
    if(g.n > 0 && !Least(g, b, &x, &res.iterations)) {
        // They can't all be met. As near as can be to the rows at least, then,
        // meeting the bounds and the rows exactly.
        Column best = x;
        bool found = LeastMissed(g, b, false, &best, &res.iterations), done = false;
        if(!found) {
            // Nor can the rows exactly be met, within the bounds: as near as
            // can be to those, then, and each held to what it comes to there.
            if(LeastMissed(g, b, true, &best, &res.iterations)) {
                for(int k = 0; k < (int)b.size(); k++) {
                    if(g.exact[k] && !g.zero[k]) b[k] = g.a.col(k).dot(best);
                }
            }
            done = Least(g, b, &x, &res.iterations);
            if(!done) LeastMissed(g, b, false, &best, &res.iterations);
        }
        if(!done) {
            // Of all the changes that miss the rows at least by no more than
            // that, the least.
            std::vector<double> c = b;
            for(int k = 0; k < (int)c.size(); k++) {
                if(!g.exact[k] && !g.zero[k]) c[k] = min(b[k], g.a.col(k).dot(best));
            }
            if(!Least(g, c, &x, &res.iterations)) x = best;
        }
    }
    Report(g, x, &res);
    return res;
}

}
}
