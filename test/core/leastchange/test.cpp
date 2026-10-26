//-----------------------------------------------------------------------------
// The least change that meets rows of limits, on its own: small problems
// worked by hand, and what's degenerate; then problems made at random, small
// ones against the same found by brute force, by trying every set of rows
// held exactly, and bigger ones against themselves, put another way; and how
// long it takes on bigger ones still, if LEASTCHANGE_TIMING is set.
//-----------------------------------------------------------------------------
#include <chrono>
#include <random>
#include <Eigen/Dense>
#include "solvespace.h"
#include "leastchange.h"

#include "harness.h"

using namespace SolveSpace::LeastChange;

namespace {

std::mt19937 rng(20261026);

// What each test made at random starts from: the same each time, whatever
// order the tests are run in, unless another's asked for, by LEASTCHANGE_SEED.
// These make, among others, problems that once went wrong.
unsigned Seed(unsigned k) {
    const char *s = getenv("LEASTCHANGE_SEED");
    return (s ? (unsigned)atol(s) : 1u) + k;
}

double Uni(double a, double b) {
    return std::uniform_real_distribution<double>(a, b)(rng);
}
int UniInt(int a, int b) {
    return std::uniform_int_distribution<int>(a, b)(rng);
}

// So many problems made at random, or a fifth as many, to be quick, unless
// all are asked for, by LEASTCHANGE_FULL.
int Reps(int n) {
    return getenv("LEASTCHANGE_FULL") ? n : max(1, n / 5);
}

// A problem of n variables, each weighted 1, without bounds or rows.
Problem Blank(int n) {
    Problem p;
    p.n = n;
    p.weight.assign(n, 1.0);
    p.lo.assign(n, -INFINITY);
    p.hi.assign(n, INFINITY);
    return p;
}
void AtLeast(Problem *p, std::vector<double> a, double b) {
    p->Aineq.push_back(a);
    p->bineq.push_back(b);
}
void Exactly(Problem *p, std::vector<double> a, double b) {
    p->Aeq.push_back(a);
    p->beq.push_back(b);
}

double Dot(const std::vector<double> &a, const std::vector<double> &x) {
    double s = 0;
    for(int j = 0; j < (int)min(a.size(), x.size()); j++) s += a[j] * x[j];
    return s;
}

// What's missed at x: the most by any row or bound, which that is, and the
// sums of the squares of what the rows at least, and the rows exactly, miss by.
struct Missed {
    double worst = 0;
    int    worstRow = -1, worstEq = -1;
    double atLeast = 0, exactly = 0, bounds = 0;
};
Missed Measure(const Problem &p, const std::vector<double> &x) {
    Missed m;
    for(int k = 0; k < (int)p.Aineq.size(); k++) {
        double miss = max(0.0, p.bineq[k] - Dot(p.Aineq[k], x));
        m.atLeast += miss * miss;
        if(miss > m.worst) {
            m.worst = miss;
            m.worstRow = k;
            m.worstEq = -1;
        }
    }
    for(int k = 0; k < (int)p.Aeq.size(); k++) {
        double miss = fabs(Dot(p.Aeq[k], x) - p.beq[k]);
        m.exactly += miss * miss;
        if(miss > m.worst) {
            m.worst = miss;
            m.worstRow = -1;
            m.worstEq = k;
        }
    }
    for(int i = 0; i < p.n; i++) {
        double miss = max(0.0, max(p.lo[i] - x[i], x[i] - p.hi[i]));
        m.bounds = max(m.bounds, miss);
        if(miss > m.worst) {
            m.worst = miss;
            m.worstRow = m.worstEq = -1;
        }
    }
    return m;
}

// A problem, and what came of it, in full, to be made again, if
// LEASTCHANGE_DEBUG is set.
void Dump(const Problem &p, const Result &r) {
    if(!getenv("LEASTCHANGE_DEBUG")) return;
    printf("    feasible %d, worst %.17g, row %d, row exactly %d, %d steps\n", r.feasible,
           r.worst, r.worstRow, r.worstEq, r.iterations);
    for(int i = 0; i < p.n; i++) {
        printf("    weight %.17g lo %.17g hi %.17g: %.17g\n", p.weight[i], p.lo[i], p.hi[i],
               r.x[i]);
    }
    for(int k = 0; k < (int)p.Aineq.size(); k++) {
        printf("    at least");
        for(double a : p.Aineq[k]) printf(" %.17g", a);
        printf(", %.17g\n", p.bineq[k]);
    }
    for(int k = 0; k < (int)p.Aeq.size(); k++) {
        printf("    exactly");
        for(double a : p.Aeq[k]) printf(" %.17g", a);
        printf(", %.17g\n", p.beq[k]);
    }
}

double Change(const Problem &p, const std::vector<double> &x) {
    double s = 0;
    for(int i = 0; i < p.n; i++) s += (p.weight[i] * x[i]) * (p.weight[i] * x[i]);
    return s;
}

// What a result says it misses by, as it does: the row or bound it names is
// missed by just that, and none by more.
bool Consistent(const Problem &p, const Result &r, std::string *why) {
    Missed m = Measure(p, r.x);
    double eps = 1e-12 * (1 + m.worst);
    if(r.feasible) {
        if(r.worst != 0 || r.worstRow != -1 || r.worstEq != -1) {
            *why = "feasible but says it misses";
            return false;
        }
        // And it is: each row met, to within a few times the tolerance.
        for(int pass = 0; pass < 2; pass++) {
            const auto &A = pass ? p.Aeq : p.Aineq;
            const auto &b = pass ? p.beq : p.bineq;
            for(int k = 0; k < (int)A.size(); k++) {
                double s = Dot(A[k], r.x) - b[k], len = 0;
                for(double a : A[k]) len += a * a;
                if((pass ? fabs(s) : -s) > 1e-8 * (fabs(b[k]) + sqrt(len))) {
                    *why = ssprintf("feasible, but row %d%s misses by %.3g", k,
                                    pass ? " exactly" : "", pass ? fabs(s) : -s);
                    return false;
                }
            }
        }
        return true;
    }
    if(fabs(r.worst - m.worst) > eps) {
        *why = ssprintf("worst %.12g, but %.12g", r.worst, m.worst);
        return false;
    }
    if(r.worstRow >= 0) {
        double miss = p.bineq[r.worstRow] - Dot(p.Aineq[r.worstRow], r.x);
        if(fabs(miss - r.worst) > eps) {
            *why = ssprintf("row %d misses by %.12g, not %.12g", r.worstRow, miss, r.worst);
            return false;
        }
    }
    if(r.worstEq >= 0) {
        double miss = fabs(Dot(p.Aeq[r.worstEq], r.x) - p.beq[r.worstEq]);
        if(fabs(miss - r.worst) > eps) {
            *why = ssprintf("row exactly %d misses by %.12g, not %.12g", r.worstEq, miss, r.worst);
            return false;
        }
    }
    return true;
}

//-----------------------------------------------------------------------------
// The brute force.
//-----------------------------------------------------------------------------

typedef Eigen::MatrixXd Matrix;
typedef Eigen::VectorXd Column;

// Of the x with C x = d, those for which A x is nearest b, and of those, the
// one with the least weighted change; or false, if no x has C x = d. In the
// changes as weighted, y, it's the shortest y on C y = d, plus the shortest
// of the rest, across C, that makes A y nearest b, which can't make it longer.
bool LeastSquaresOn(const Column &w, const Matrix &C, const Column &d, const Matrix &A,
                    const Column &b, Column *x) {
    int n = (int)w.size();
    Column yp = Column::Zero(n);
    Matrix Z = Matrix::Identity(n, n);
    if(C.rows() > 0) {
        Matrix Cw = C * w.cwiseInverse().asDiagonal();
        Eigen::JacobiSVD<Matrix> svd(Cw, Eigen::ComputeFullU | Eigen::ComputeFullV);
        svd.setThreshold(1e-10);
        yp = svd.solve(d);
        if((Cw * yp - d).norm() > 1e-9 * (1 + d.norm())) return false;
        int rank = (int)svd.rank();
        Z = svd.matrixV().rightCols(n - rank);
    }
    Column y = yp;
    if(A.rows() > 0 && Z.cols() > 0) {
        Matrix M = A * w.cwiseInverse().asDiagonal() * Z;
        Eigen::JacobiSVD<Matrix> svd(M, Eigen::ComputeThinU | Eigen::ComputeThinV);
        svd.setThreshold(1e-10);
        Column t = svd.solve(b - A * w.cwiseInverse().asDiagonal() * yp);
        y += Z * t;
    }
    *x = y.cwiseQuotient(w);
    return true;
}

struct Brute {
    Column w;
    // Each row at least, the rows of the bounds then, as rows at least of a
    // single variable; and the rows exactly.
    Matrix ineq, eq;
    Column bi, be;
    std::vector<int> boundOf;
    int    rows = 0;
};

Brute MakeBrute(const Problem &p) {
    Brute B;
    int n = p.n;
    B.w = Eigen::Map<const Column>(p.weight.data(), n);
    std::vector<std::vector<double>> a;
    std::vector<double> b;
    for(int k = 0; k < (int)p.Aineq.size(); k++) {
        a.push_back(p.Aineq[k]);
        b.push_back(p.bineq[k]);
        B.boundOf.push_back(-1);
    }
    B.rows = (int)a.size();
    for(int i = 0; i < n; i++) {
        std::vector<double> e(n, 0.0);
        if(std::isfinite(p.lo[i])) {
            e[i] = 1;
            a.push_back(e);
            b.push_back(p.lo[i]);
            B.boundOf.push_back(i);
        }
        if(std::isfinite(p.hi[i])) {
            e[i] = -1;
            a.push_back(e);
            b.push_back(-p.hi[i]);
            B.boundOf.push_back(i);
        }
    }
    B.ineq.resize(a.size(), n);
    B.bi.resize(a.size());
    for(int k = 0; k < (int)a.size(); k++) {
        for(int j = 0; j < n; j++) B.ineq(k, j) = a[k][j];
        B.bi(k) = b[k];
    }
    B.eq.resize(p.Aeq.size(), n);
    B.be.resize(p.Aeq.size());
    for(int k = 0; k < (int)p.Aeq.size(); k++) {
        for(int j = 0; j < n; j++) B.eq(k, j) = p.Aeq[k][j];
        B.be(k) = p.beq[k];
    }
    return B;
}

std::vector<double> ToVector(const Column &x) {
    return std::vector<double>(x.data(), x.data() + x.size());
}

// The least change, by holding every set of the inequalities exactly, with
// the rows exactly, no more of them than there are variables, and keeping the
// least of those that meet the rest; or false, if none does.
bool BruteLeast(const Problem &p, std::vector<double> *x, double *objective) {
    Brute B = MakeBrute(p);
    int n = p.n, m = (int)B.ineq.rows(), me = (int)B.eq.rows();
    bool found = false;
    *objective = INFINITY;
    for(int mask = 0; mask < (1 << m); mask++) {
        int count = 0;
        for(int k = 0; k < m; k++) count += (mask >> k) & 1;
        if(count + me > n) continue;
        Matrix C(me + count, n);
        Column d(me + count);
        C.topRows(me) = B.eq;
        d.head(me) = B.be;
        int at = me;
        for(int k = 0; k < m; k++) {
            if(!((mask >> k) & 1)) continue;
            C.row(at) = B.ineq.row(k);
            d(at++) = B.bi(k);
        }
        Column xs;
        if(!LeastSquaresOn(B.w, C, d, Matrix(0, n), Column(0), &xs)) continue;
        bool ok = true;
        for(int k = 0; k < m && ok; k++) {
            if(B.ineq.row(k).dot(xs) < B.bi(k) - 1e-9 * (1 + fabs(B.bi(k)))) ok = false;
        }
        if(!ok) continue;
        double f = xs.cwiseProduct(B.w).squaredNorm();
        if(f < *objective) {
            *objective = f;
            *x = ToVector(xs);
            found = true;
        }
    }
    return found;
}

// The least sum of squares of what the rows at least, or if exactRows, the
// rows exactly, miss by, within the bounds and, if not exactRows, meeting the
// rows exactly. By trying every set of the rows to be missed, as those that
// count, and every choice of which bound of each variable is held, if
// either; keeping the least of those within all the bounds. And of those that
// miss by that, the least change.
double BruteMissed(const Problem &p, bool exactRows, double *leastChange) {
    Brute B = MakeBrute(p);
    int n = p.n;
    Matrix soft = exactRows ? B.eq : (Matrix)B.ineq.topRows(B.rows);
    Column sb = exactRows ? B.be : (Column)B.bi.head(B.rows);
    int ms = (int)soft.rows(), me = exactRows ? 0 : (int)B.eq.rows();
    // Each variable's bounds, as rows of B.ineq: lower, upper, either -1.
    std::vector<int> lower(n, -1), upper(n, -1);
    for(int k = B.rows; k < (int)B.ineq.rows(); k++) {
        int i = B.boundOf[k];
        if(B.ineq(k, i) > 0) lower[i] = k; else upper[i] = k;
    }
    int choices = 1;
    for(int i = 0; i < n; i++) choices *= 3;
    double best = INFINITY;
    std::vector<std::pair<double, double>> found;
    for(int mask = 0; mask < (1 << ms); mask++) {
        // Rows exactly are missed either side, so all of them always count.
        if(exactRows && mask != (1 << ms) - 1) continue;
        int count = 0;
        for(int k = 0; k < ms; k++) count += (mask >> k) & 1;
        Matrix A(count, n);
        Column b(count);
        int at = 0;
        for(int k = 0; k < ms; k++) {
            if(!((mask >> k) & 1)) continue;
            A.row(at) = soft.row(k);
            b(at++) = sb(k);
        }
        for(int choice = 0; choice < choices; choice++) {
            std::vector<int> held;
            int c = choice;
            bool ok = true;
            for(int i = 0; i < n; i++) {
                int which = c % 3;
                c /= 3;
                if(which == 1) {
                    if(lower[i] < 0) ok = false; else held.push_back(lower[i]);
                } else if(which == 2) {
                    if(upper[i] < 0) ok = false; else held.push_back(upper[i]);
                }
            }
            if(!ok || me + (int)held.size() > n) continue;
            Matrix C(me + held.size(), n);
            Column d(me + held.size());
            if(me > 0) {
                C.topRows(me) = B.eq;
                d.head(me) = B.be;
            }
            for(int h = 0; h < (int)held.size(); h++) {
                C.row(me + h) = B.ineq.row(held[h]);
                d(me + h) = B.bi(held[h]);
            }
            Column xs;
            if(!LeastSquaresOn(B.w, C, d, A, b, &xs)) continue;
            for(int k = B.rows; k < (int)B.ineq.rows() && ok; k++) {
                if(B.ineq.row(k).dot(xs) < B.bi(k) - 1e-9 * (1 + fabs(B.bi(k)))) ok = false;
            }
            if(!ok) continue;
            double f = 0;
            for(int k = 0; k < ms; k++) {
                double s = soft.row(k).dot(xs) - sb(k);
                if(!exactRows) s = min(0.0, s);
                f += s * s;
            }
            best = min(best, f);
            found.push_back({ f, xs.cwiseProduct(B.w).squaredNorm() });
        }
    }
    *leastChange = INFINITY;
    for(const auto &f : found) {
        if(f.first <= best + 1e-10 * (1 + best)) *leastChange = min(*leastChange, f.second);
    }
    return best;
}

// A problem made at random, of n variables: rows at least, and exactly, all
// met at a place made at random, so it's feasible, some just so; and bounds
// round that, on some.
Problem RandomFeasible(int n, int rows, int exact) {
    Problem p = Blank(n);
    std::vector<double> x0(n);
    for(int i = 0; i < n; i++) {
        x0[i] = Uni(-1.5, 1.5);
        p.weight[i] = exp(Uni(log(0.1), log(10.0)));
    }
    for(int k = 0; k < rows; k++) {
        std::vector<double> a(n);
        for(int j = 0; j < n; j++) a[j] = Uni(-1, 1);
        double slack = (Uni(0, 1) < 0.3) ? 0 : Uni(0, 0.5);
        AtLeast(&p, a, Dot(a, x0) - slack);
        // Now and then, the same again, or nearly.
        if(Uni(0, 1) < 0.1) AtLeast(&p, a, Dot(a, x0) - slack * Uni(0, 1));
    }
    for(int k = 0; k < exact; k++) {
        std::vector<double> a(n);
        for(int j = 0; j < n; j++) a[j] = Uni(-1, 1);
        Exactly(&p, a, Dot(a, x0));
    }
    for(int i = 0; i < n; i++) {
        if(Uni(0, 1) < 0.4) p.lo[i] = x0[i] - ((Uni(0, 1) < 0.3) ? 0 : Uni(0, 1));
        if(Uni(0, 1) < 0.4) p.hi[i] = x0[i] + ((Uni(0, 1) < 0.3) ? 0 : Uni(0, 1));
    }
    return p;
}

// One made at random that's mostly not feasible: rows wanting too much, and
// bounds that keep them from it, on some.
Problem RandomTight(int n, int rows, int exact) {
    Problem p = Blank(n);
    for(int i = 0; i < n; i++) {
        p.weight[i] = exp(Uni(log(0.1), log(10.0)));
        if(Uni(0, 1) < 0.6) p.lo[i] = -Uni(0, 1);
        if(Uni(0, 1) < 0.6) p.hi[i] = Uni(0, 1);
    }
    for(int k = 0; k < rows; k++) {
        std::vector<double> a(n);
        for(int j = 0; j < n; j++) a[j] = Uni(-1, 1);
        AtLeast(&p, a, Uni(-0.5, 2));
    }
    for(int k = 0; k < exact; k++) {
        std::vector<double> a(n);
        for(int j = 0; j < n; j++) a[j] = Uni(-1, 1);
        Exactly(&p, a, Uni(-0.5, 0.5));
    }
    return p;
}

bool WithinBounds(const Problem &p, const std::vector<double> &x) {
    for(int i = 0; i < p.n; i++) {
        if(x[i] < p.lo[i] || x[i] > p.hi[i]) return false;
    }
    return true;
}

double Seconds(std::chrono::steady_clock::time_point since) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
}

}

//-----------------------------------------------------------------------------
// Worked by hand.
//-----------------------------------------------------------------------------

TEST_CASE(one_row) {
    Problem p = Blank(1);
    AtLeast(&p, { 1 }, 2);
    Result r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 2);
    CHECK_TRUE(r.worst == 0 && r.worstRow == -1);
}

TEST_CASE(weighted) {
    // Least x^2 + 4y^2 with x + y at least 1: where 2x = 8y.
    Problem p = Blank(2);
    p.weight = { 1, 2 };
    AtLeast(&p, { 1, 1 }, 1);
    Result r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.8);
    CHECK_EQ_EPS(r.x[1], 0.2);
}

TEST_CASE(exactly_and_at_least) {
    // x + y + z exactly 3: evenly, unless x must be at least 2.
    Problem p = Blank(3);
    Exactly(&p, { 1, 1, 1 }, 3);
    AtLeast(&p, { 1, 0, 0 }, 0.5);
    Result r = Solve(p);
    CHECK_TRUE(r.feasible);
    for(int i = 0; i < 3; i++) CHECK_EQ_EPS(r.x[i], 1);
    p.bineq[0] = 2;
    r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 2);
    CHECK_EQ_EPS(r.x[1], 0.5);
    CHECK_EQ_EPS(r.x[2], 0.5);
}

TEST_CASE(bounds_held) {
    // x + y at least 2, with x no more than 0.5: y takes the rest.
    Problem p = Blank(2);
    AtLeast(&p, { 1, 1 }, 2);
    p.hi[0] = 0.5;
    Result r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.5);
    CHECK_EQ_EPS(r.x[1], 1.5);
    // A lower bound above no change moves it there, which meets the row.
    p = Blank(2);
    AtLeast(&p, { 1, 1 }, 2);
    p.lo[1] = 3;
    r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0);
    CHECK_EQ_EPS(r.x[1], 3);
    // Bounds the same are exact.
    p = Blank(2);
    AtLeast(&p, { 1, 1 }, 2);
    p.lo[0] = p.hi[0] = -1;
    r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_TRUE(r.x[0] == -1);
    CHECK_EQ_EPS(r.x[1], 3);
}

TEST_CASE(rows_met_already) {
    Problem p = Blank(2);
    AtLeast(&p, { 1, 0 }, -1);
    AtLeast(&p, { 1, 1 }, -2);
    AtLeast(&p, { 0, -1 }, -3);
    AtLeast(&p, { 0, 0 }, 0);
    p.lo = { -1, -1 };
    p.hi = { 1, 1 };
    Result r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_TRUE(r.x[0] == 0 && r.x[1] == 0);
    CHECK_TRUE(r.worst == 0 && r.worstRow == -1 && r.worstEq == -1);
}

TEST_CASE(bound_out_of_reach) {
    // x at least 1, but no more than 0.5.
    Problem p = Blank(1);
    AtLeast(&p, { 1 }, 1);
    p.hi[0] = 0.5;
    Result r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.5);
    CHECK_EQ_EPS(r.worst, 0.5);
    CHECK_TRUE(r.worstRow == 0);
}

TEST_CASE(rows_contradict) {
    // x at least 1, and no more than 0: halfway misses both least.
    Problem p = Blank(1);
    AtLeast(&p, { 1 }, 1);
    AtLeast(&p, { -1 }, 0);
    Result r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.5);
    CHECK_EQ_EPS(r.worst, 0.5);
    CHECK_TRUE(r.worstRow == 0 || r.worstRow == 1);
    std::string why;
    CHECK_TRUE(Consistent(p, r, &why));
    // Of x + y at least 1 and no more than 0, missing both least means x + y
    // is 0.5; and of those, the least x^2 + 4y^2 is where 2x = 8y.
    p = Blank(2);
    p.weight = { 1, 2 };
    AtLeast(&p, { 1, 1 }, 1);
    AtLeast(&p, { -1, -1 }, 0);
    r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_EQ_EPS(r.x[0] + r.x[1], 0.5);
    CHECK_EQ_EPS(r.x[0], 0.4);
    CHECK_EQ_EPS(r.x[1], 0.1);
    // And with a third that can be met, it's met.
    AtLeast(&p, { 0, 1 }, 0.3);
    r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.2);
    CHECK_EQ_EPS(r.x[1], 0.3);
}

TEST_CASE(duplicate_rows) {
    Problem p = Blank(2);
    for(int k = 0; k < 3; k++) AtLeast(&p, { 1, 1 }, 1);
    AtLeast(&p, { 2, 2 }, 2);
    AtLeast(&p, { 1, 1 }, 1 + 1e-12);
    Result r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.5);
    CHECK_EQ_EPS(r.x[1], 0.5);
    // One a little more than the rest is what's met.
    AtLeast(&p, { 1, 1 }, 1.1);
    r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.55);
    CHECK_EQ_EPS(r.x[1], 0.55);
}

TEST_CASE(zero_rows) {
    Problem p = Blank(2);
    AtLeast(&p, { 0, 0 }, -1);
    AtLeast(&p, { 0, 0 }, 0);
    AtLeast(&p, { 1, 0 }, 1);
    AtLeast(&p, {}, -2);
    Result r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 1);
    CHECK_EQ_EPS(r.x[1], 0);
    // A zero row that's to be at least 1 can't be, whatever the change; the
    // rest are met as if it weren't there.
    AtLeast(&p, { 0, 0 }, 1);
    r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 1);
    CHECK_EQ_EPS(r.x[1], 0);
    CHECK_EQ_EPS(r.worst, 1);
    CHECK_TRUE(r.worstRow == 4);
    // Zero rows exactly, likewise.
    p = Blank(1);
    Exactly(&p, { 0 }, 0);
    AtLeast(&p, { 1 }, 1);
    r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 1);
    Exactly(&p, { 0 }, -2);
    r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 1);
    CHECK_EQ_EPS(r.worst, 2);
    CHECK_TRUE(r.worstEq == 1 && r.worstRow == -1);
}

TEST_CASE(dependent_exact_rows) {
    // The same row exactly, three ways: met once, the rest follow.
    Problem p = Blank(2);
    Exactly(&p, { 1, 1 }, 1);
    Exactly(&p, { 2, 2 }, 2);
    Exactly(&p, { -1, -1 }, -1);
    Exactly(&p, { 1, -1 }, 0);
    Exactly(&p, { 3, 1 }, 2);
    Result r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.5);
    CHECK_EQ_EPS(r.x[1], 0.5);
    // Two that contradict: an even compromise, x + y as 1.5.
    p = Blank(2);
    Exactly(&p, { 1, 1 }, 1);
    Exactly(&p, { 1, 1 }, 2);
    r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.75);
    CHECK_EQ_EPS(r.x[1], 0.75);
    CHECK_EQ_EPS(r.worst, 0.5);
    CHECK_TRUE(r.worstEq == 0 || r.worstEq == 1);
    std::string why;
    CHECK_TRUE(Consistent(p, r, &why));
}

TEST_CASE(exact_out_of_bounds) {
    // x exactly 2, but no more than 1.
    Problem p = Blank(1);
    Exactly(&p, { 1 }, 2);
    p.hi[0] = 1;
    Result r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_TRUE(r.x[0] <= 1);
    CHECK_EQ_EPS(r.x[0], 1);
    CHECK_EQ_EPS(r.worst, 1);
    CHECK_TRUE(r.worstEq == 0);
    // And then y at least x + 1, from where x got to.
    p = Blank(2);
    Exactly(&p, { 1, 0 }, 2);
    AtLeast(&p, { -1, 1 }, 1);
    p.hi[0] = 1;
    r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_TRUE(r.x[0] <= 1);
    CHECK_EQ_EPS(r.x[0], 1);
    CHECK_EQ_EPS(r.x[1], 2);
    CHECK_TRUE(r.worstEq == 0);
    // The same, with x + y exactly 3 as well, which y can still meet; so it
    // does, and then y at least x + 1.5 is missed by half.
    p = Blank(2);
    Exactly(&p, { 1, 0 }, 2);
    Exactly(&p, { 1, 1 }, 3);
    AtLeast(&p, { -1, 1 }, 1.5);
    p.hi[0] = 1;
    r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_TRUE(r.x[0] <= 1);
    CHECK_EQ_EPS(r.x[0], 1);
    CHECK_EQ_EPS(r.x[1], 2);
    CHECK_EQ_EPS(r.worst, 1);
    CHECK_TRUE(r.worstEq == 0);
    Missed m = Measure(p, r.x);
    CHECK_EQ_EPS(m.atLeast, 0.25);
}

TEST_CASE(nothing_to_change) {
    Problem p = Blank(0);
    Result r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_TRUE(r.x.empty());
    AtLeast(&p, {}, -1);
    r = Solve(p);
    CHECK_TRUE(r.feasible);
    AtLeast(&p, {}, 1);
    r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_EQ_EPS(r.worst, 1);
    CHECK_TRUE(r.worstRow == 1);
    // No rows: no change.
    p = Blank(3);
    r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_TRUE(r.x.size() == 3 && r.x[0] == 0 && r.x[1] == 0 && r.x[2] == 0);
}

TEST_CASE(extreme_weights) {
    // What's cheap changes; what's dear, next to nothing.
    Problem p = Blank(2);
    p.weight = { 1e-6, 1e6 };
    AtLeast(&p, { 1, 1 }, 1);
    Result r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_TRUE(fabs(r.x[0] - 1) < 1e-9 && fabs(r.x[1]) < 1e-9);
    p.weight = { 1e6, 1e-6 };
    r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_TRUE(fabs(r.x[1] - 1) < 1e-9 && fabs(r.x[0]) < 1e-9);
    // Unless what's cheap is bounded.
    p.hi[1] = 0.25;
    r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.75);
    CHECK_EQ_EPS(r.x[1], 0.25);
    // And where it can't all be met, as near as can be, whatever the weights.
    p = Blank(3);
    p.weight = { 1e6, 1e-6, 1 };
    AtLeast(&p, { 1, 0, 0 }, 1);
    AtLeast(&p, { -1, 0, 0 }, 0);
    AtLeast(&p, { 0, 1, 1 }, 2);
    AtLeast(&p, { 0, -1, -1 }, 0);
    r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.5);
    CHECK_EQ_EPS(r.x[1] + r.x[2], 1);
    CHECK_TRUE(fabs(r.x[2]) < 1e-9);
}

TEST_CASE(not_as_it_should_be) {
    // A row with something not a number in it is left out; a weight that
    // isn't positive counts as 1; a bound that isn't a number isn't one.
    Problem p = Blank(2);
    p.weight = { 0, NAN };
    p.lo = { NAN, -INFINITY };
    p.hi = { INFINITY, NAN };
    AtLeast(&p, { 1, NAN }, 5);
    AtLeast(&p, { 1, 1 }, NAN);
    AtLeast(&p, { 1, 1 }, 1);
    Result r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.5);
    CHECK_EQ_EPS(r.x[1], 0.5);
    // Bounds the wrong way round hold the variable halfway, missing both.
    p = Blank(1);
    p.lo[0] = 1;
    p.hi[0] = 0;
    r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.5);
    CHECK_EQ_EPS(r.worst, 0.5);
    // Rows longer or shorter than n, and fewer numbers to meet than rows.
    p = Blank(2);
    p.Aineq = { { 1, 0, 7 }, { 0 } };
    p.bineq = { 1 };
    r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 1);
    CHECK_EQ_EPS(r.x[1], 0);
    // Weights, and bounds, missing.
    p = Blank(2);
    p.weight.clear();
    p.lo.clear();
    p.hi = { 0.25 };
    AtLeast(&p, { 1, 1 }, 1);
    r = Solve(p);
    CHECK_TRUE(r.feasible);
    CHECK_EQ_EPS(r.x[0], 0.25);
    CHECK_EQ_EPS(r.x[1], 0.75);
}

TEST_CASE(held_then_let_go) {
    // Two once made at random, that went wrong: in each, the row exactly
    // can't be met within the bounds, so it's as near as can be, at a corner
    // of them; and on the way there, with the rows at least to be missed by
    // as little as can be, as the rows exactly can be met, as it seems, rows
    // are held, and let go, and then a bound is made of others that are held.
    // Rounding had left a little of those let go where nothing held has
    // anything, which was taken for the bound adding something.
    Problem p = Blank(2);
    p.weight = { 0.12251868824541975, 0.17765733134833206 };
    p.lo = { -0.13655245918389847, -INFINITY };
    p.hi = { 0.19832379458593852, 0.34167359346648835 };
    AtLeast(&p, { 0.91725251193648316, 0.91161317196864866 }, 0.25575664971534029);
    AtLeast(&p, { 0.2067945073857469, 0.10391766087541821 }, -0.0913915048842453);
    AtLeast(&p, { -0.0056905810234394449, 0.4649167514914585 }, 0.14498092237007043);
    AtLeast(&p, { 0.29188974802655743, 0.95058439644853099 }, 1.3884774101827402);
    Exactly(&p, { 0.75014158055989988, -0.39209568146698093 }, -0.38357093624028127);
    Result r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_TRUE(WithinBounds(p, r.x));
    CHECK_EQ_EPS(r.x[0], p.lo[0]);
    CHECK_EQ_EPS(r.x[1], p.hi[1]);
    CHECK_EQ_EPS(Measure(p, r.x).exactly, 0.0216585727519);

    p = Blank(3);
    p.weight = { 9.3472969011957545, 0.13520921211134584, 9.2865783915307034 };
    p.lo = { -0.015888013787873124, -0.32879475795708324, -0.2680800215246073 };
    p.hi = { 0.60427246017218839, INFINITY, 0.55504933829059533 };
    AtLeast(&p, { 0.1914664338033214, 0.38823108895756619, -0.23678009319487214 },
            1.3663763489818703);
    AtLeast(&p, { -0.70140548509596656, -0.91999056933694001, 0.30700308370588059 },
            -0.3212707545404434);
    AtLeast(&p, { -0.52568072407172928, 0.35714937757023257, 0.39238613584118198 },
            0.51596425829935999);
    AtLeast(&p, { 0.86082409720476205, -0.39727713233051576, -0.75461441391960427 },
            0.24386453726458024);
    Exactly(&p, { 0.1316837483647304, 0.23141694909843058, 0.97969080672556164 },
            -0.38395271879557114);
    r = Solve(p);
    CHECK_FALSE(r.feasible);
    CHECK_TRUE(WithinBounds(p, r.x));
    for(int i = 0; i < 3; i++) CHECK_EQ_EPS(r.x[i], p.lo[i]);
    CHECK_EQ_EPS(Measure(p, r.x).exactly, 0.00186074152214);
}

//-----------------------------------------------------------------------------
// Against brute force.
//-----------------------------------------------------------------------------

TEST_CASE(random_against_brute_force) {
    rng.seed(Seed(1));
    int tested = 0, fails = 0, infeasible = 0;
    double worst = 0;
    int reps = Reps(15000);
    for(int rep = 0; rep < reps; rep++) {
        int n = UniInt(2, 4), rows = UniInt(1, 4), exact = (Uni(0, 1) < 0.35) ? 1 : 0;
        if(n == 4 && Uni(0, 1) < 0.2) exact = 2;
        Problem p = RandomFeasible(n, rows, exact);
        Result r = Solve(p);
        std::vector<double> xb;
        double fb;
        if(!BruteLeast(p, &xb, &fb)) {
            // The brute force's tolerance is coarser; it's not to be trusted
            // on these, nor are they to be counted.
            infeasible++;
            continue;
        }
        tested++;
        double f = Change(p, r.x), err = fabs(f - fb) / (fb + 1e-12);
        Missed m = Measure(p, r.x);
        bool meets = m.worst <= 1e-8;
        if(!r.feasible || !meets || err > 1e-7) {
            if(fails++ < 10) {
                printf("  FAIL n %d rows %d exact %d: feasible %d, misses %.3g, "
                       "change %.12g vs %.12g\n", n, (int)p.Aineq.size(), (int)p.Aeq.size(),
                       r.feasible, m.worst, f, fb);
                Dump(p, r);
            }
        }
        worst = max(worst, err);
    }
    printf("  random_against_brute_force: %d tested (%d the brute force couldn't), %d failed, "
           "worst relative error %.3g\n", tested, infeasible, fails, worst);
    CHECK_TRUE(fails == 0);
}

TEST_CASE(random_infeasible_against_brute_force) {
    rng.seed(Seed(2));
    int tested = 0, feasible = 0, exactMissed = 0, fails = 0, least = 0;
    double worst = 0;
    int reps = Reps(5000);
    for(int rep = 0; rep < reps; rep++) {
        int n = UniInt(1, 3), rows = UniInt(2, 4), exact = (n >= 2 && Uni(0, 1) < 0.3) ? 1 : 0;
        Problem p = RandomTight(n, rows, exact);
        Result r = Solve(p);
        std::string why;
        bool ok = Consistent(p, r, &why);
        if(ok && !WithinBounds(p, r.x)) {
            ok = false;
            why = "outside the bounds";
        }
        Missed m = Measure(p, r.x);
        // The rows exactly may not be met within the bounds, when they're
        // to be missed by as little as can be instead.
        double unused, fe = (exact > 0) ? BruteMissed(p, true, &unused) : 0;
        if(ok && fe > 1e-14) {
            exactMissed++;
            double err = fabs(m.exactly - fe) / fe;
            worst = max(worst, err);
            if(r.feasible || err > 1e-7) {
                ok = false;
                why = ssprintf("rows exactly missed by %.12g squared, not %.12g", m.exactly, fe);
            }
        } else if(ok && m.exactly > 1e-16) {
            ok = false;
            why = ssprintf("rows exactly missed by %.3g", sqrt(m.exactly));
        } else if(ok && r.feasible) {
            feasible++;
            std::vector<double> xb;
            double fb;
            if(BruteLeast(p, &xb, &fb)) {
                double f = Change(p, r.x);
                if(fabs(f - fb) > 1e-7 * (fb + 1e-12)) {
                    ok = false;
                    why = ssprintf("feasible, change %.12g vs %.12g", f, fb);
                }
            }
        } else if(ok) {
            tested++;
            double change, fb = BruteMissed(p, false, &change);
            double err = fabs(m.atLeast - fb) / (fb + 1e-12);
            worst = max(worst, err);
            if(err > 1e-7) {
                ok = false;
                why = ssprintf("misses by %.12g squared, not %.12g", m.atLeast, fb);
            } else if(fabs(Change(p, r.x) - change) <= 1e-6 * (change + 1e-12)) {
                least++;
            }
        }
        if(!ok && fails++ < 10) {
            printf("  FAIL n %d rows %d exact %d: %s\n", n, rows, exact, why.c_str());
            Dump(p, r);
        }
    }
    printf("  random_infeasible_against_brute_force: %d infeasible tested, of which the least "
           "change too in %d; %d with rows exactly that can't be met; %d feasible; %d failed, "
           "worst relative error %.3g\n", tested, least, exactMissed, feasible, fails, worst);
    CHECK_TRUE(fails == 0);
    // Of those that miss by the least, the least change is to be had, though
    // it's less to be counted on, as the brute force's is, too.
    CHECK_TRUE(least >= tested * 99 / 100);
}

TEST_CASE(random_exact_rows_contradict) {
    // More rows exactly than variables, so they can't all be met: as near
    // as can be, within the bounds.
    rng.seed(Seed(3));
    int fails = 0;
    double worst = 0;
    int reps = Reps(2000);
    for(int rep = 0; rep < reps; rep++) {
        int n = UniInt(1, 3);
        Problem p = RandomTight(n, 0, n + UniInt(1, 2));
        Result r = Solve(p);
        std::string why;
        bool ok = Consistent(p, r, &why);
        if(ok && !WithinBounds(p, r.x)) {
            ok = false;
            why = "outside the bounds";
        }
        if(ok && r.feasible) {
            ok = false;
            why = "feasible";
        }
        if(ok) {
            Missed m = Measure(p, r.x);
            double change, fb = BruteMissed(p, true, &change);
            double err = fabs(m.exactly - fb) / (fb + 1e-12);
            worst = max(worst, err);
            if(err > 1e-7) {
                ok = false;
                why = ssprintf("misses by %.12g squared, not %.12g", m.exactly, fb);
            }
        }
        if(!ok && fails++ < 10) {
            printf("  FAIL n %d: %s\n", n, why.c_str());
            Dump(p, r);
        }
    }
    printf("  random_exact_rows_contradict: %d tested, %d failed, worst relative error %.3g\n",
           reps, fails, worst);
    CHECK_TRUE(fails == 0);
}

// The same problem, put another way: its rows in another order, with zero
// rows met already among them; and, if it's feasible, so what's to be met
// is all that matters, each row times some positive number of its own, with
// more that add nothing, as rows the same again, or rows exactly made of
// others. What's least is just one change, so it's to come out the same.
Problem Disguised(const Problem &p, bool feasible) {
    Problem q = p;
    q.Aineq.clear();
    q.bineq.clear();
    q.Aeq.clear();
    q.beq.clear();
    std::vector<int> order;
    for(int k = 0; k < (int)p.Aineq.size(); k++) {
        order.push_back(k);
        if(feasible && Uni(0, 1) < 0.2) order.push_back(k);
    }
    std::shuffle(order.begin(), order.end(), rng);
    for(int k : order) {
        double s = feasible ? exp(Uni(log(1e-3), log(1e3))) : 1;
        std::vector<double> a = p.Aineq[k];
        for(double &e : a) e *= s;
        AtLeast(&q, a, p.bineq[k] * s);
        if(Uni(0, 1) < 0.05) AtLeast(&q, std::vector<double>(p.n, 0.0), -Uni(0, 1));
    }
    order.clear();
    for(int k = 0; k < (int)p.Aeq.size(); k++) order.push_back(k);
    std::shuffle(order.begin(), order.end(), rng);
    for(int k : order) {
        double s = feasible ? (Uni(0, 1) < 0.5 ? -1 : 1) * exp(Uni(log(1e-2), log(1e2))) : 1;
        std::vector<double> a = p.Aeq[k];
        for(double &e : a) e *= s;
        Exactly(&q, a, p.beq[k] * s);
    }
    if(feasible && p.Aeq.size() >= 2) {
        // One made of two of the others.
        std::vector<double> a(p.n);
        double c0 = Uni(-2, 2), c1 = Uni(-2, 2);
        for(int j = 0; j < p.n; j++) a[j] = c0 * p.Aeq[0][j] + c1 * p.Aeq[1][j];
        Exactly(&q, a, c0 * p.beq[0] + c1 * p.beq[1]);
    }
    return q;
}

TEST_CASE(random_disguised) {
    rng.seed(Seed(5));
    int tested = 0, infeasible = 0, fails = 0;
    double worst = 0;
    int reps = Reps(5000);
    for(int rep = 0; rep < reps; rep++) {
        int n = UniInt(5, 40), rows = UniInt(n / 2, 3 * n), exact = UniInt(0, n / 4);
        bool tight = Uni(0, 1) < 0.3;
        Problem p = tight ? RandomTight(n, rows, exact) : RandomFeasible(n, rows, exact);
        for(int i = 0; i < n; i++) {
            if(Uni(0, 1) < 0.1) p.weight[i] *= (Uni(0, 1) < 0.5) ? 1e-5 : 1e5;
        }
        Problem q = Disguised(p, !tight);
        Result r = Solve(p), rq = Solve(q);
        std::string why;
        bool ok = Consistent(p, r, &why) && Consistent(q, rq, &why);
        if(ok && (!WithinBounds(p, r.x) || !WithinBounds(q, rq.x))) {
            ok = false;
            why = "outside the bounds";
        }
        if(ok && !tight && !r.feasible) {
            ok = false;
            why = ssprintf("not feasible, misses by %.3g", r.worst);
        }
        if(ok && r.feasible != rq.feasible) {
            ok = false;
            why = ssprintf("feasible %d, but put another way, %d", r.feasible, rq.feasible);
        }
        double size = 1, apart = 0;
        for(int i = 0; i < n; i++) {
            size = max(size, fabs(r.x[i]));
            apart = max(apart, fabs(r.x[i] - rq.x[i]));
        }
        if(!r.feasible) infeasible++;
        if(ok && apart > 1e-6 * size) {
            ok = false;
            why = ssprintf("changes %.3g apart", apart);
        }
        if(ok) tested++;
        worst = max(worst, apart / size);
        if(!ok && fails++ < 10) {
            printf("  FAIL n %d rows %d exact %d: %s\n", n, rows, exact, why.c_str());
            Dump(p, r);
            Dump(q, rq);
        }
    }
    printf("  random_disguised: %d tested, %d infeasible, %d failed, most apart %.3g\n", tested,
           infeasible, fails, worst);
    CHECK_TRUE(fails == 0);
}

//-----------------------------------------------------------------------------
// How long it takes.
//-----------------------------------------------------------------------------

TEST_CASE(timing) {
    if(!getenv("LEASTCHANGE_TIMING")) return;
    rng.seed(Seed(4));
    // So many variables, rows at least, and rows exactly; how many problems.
    struct Size { int n, m, me, count; bool feasible; };
    for(Size s : { Size{ 10, 30, 0, 2000, true }, Size{ 40, 100, 0, 400, true },
                   Size{ 40, 100, 10, 400, true }, Size{ 200, 500, 0, 20, true },
                   Size{ 200, 500, 50, 20, true }, Size{ 10, 30, 0, 1000, false },
                   Size{ 40, 100, 0, 100, false }, Size{ 200, 500, 0, 5, false } }) {
        std::vector<Problem> ps;
        for(int k = 0; k < s.count; k++) {
            // Each met, or all but one, at a place made at random, within
            // bounds round it, some of them with room to spare.
            Problem p = Blank(s.n);
            std::vector<double> x0(s.n);
            for(int i = 0; i < s.n; i++) {
                x0[i] = Uni(-1, 1);
                p.weight[i] = exp(Uni(log(0.1), log(10.0)));
                p.lo[i] = x0[i] - Uni(0, 2);
                p.hi[i] = x0[i] + Uni(0, 2);
            }
            for(int j = 0; j < s.m + s.me; j++) {
                std::vector<double> a(s.n);
                for(int i = 0; i < s.n; i++) a[i] = Uni(-1, 1);
                if(j < s.m) {
                    AtLeast(&p, a, Dot(a, x0) - Uni(0, 1));
                } else {
                    Exactly(&p, a, Dot(a, x0));
                }
            }
            if(!s.feasible) {
                // A row, and its opposite, a little more than it.
                std::vector<double> a(s.n), na(s.n);
                for(int i = 0; i < s.n; i++) na[i] = -(a[i] = Uni(-1, 1));
                AtLeast(&p, a, Dot(a, x0) + 0.5);
                AtLeast(&p, na, -Dot(a, x0));
            }
            ps.push_back(p);
        }
        std::vector<Result> rs;
        auto start = std::chrono::steady_clock::now();
        for(const Problem &p : ps) rs.push_back(Solve(p));
        double each = Seconds(start) / s.count;

        // And then that each is as it should be: those made feasible found
        // so, and the same, put another way; the others missing the row and
        // its opposite by at least as little as can be, and no more than at
        // the place they were made round.
        int iterations = 0, met = 0, wrong = 0, mostSteps = 0;
        for(int k = 0; k < s.count; k++) {
            const Problem &p = ps[k];
            const Result &r = rs[k];
            iterations += r.iterations;
            mostSteps = max(mostSteps, r.iterations);
            met += r.feasible;
            std::string why;
            bool ok = Consistent(p, r, &why) && WithinBounds(p, r.x) && r.feasible == s.feasible;
            if(ok && !s.feasible) {
                double f = Measure(p, r.x).atLeast;
                ok = (f >= 0.125 - 1e-9 && f <= 0.25 + 1e-9);
            }
            if(ok && s.feasible && k < 3) {
                Result rq = Solve(Disguised(p, true));
                double size = 1, apart = 0;
                for(int i = 0; i < s.n; i++) {
                    size = max(size, fabs(r.x[i]));
                    apart = max(apart, fabs(r.x[i] - rq.x[i]));
                }
                ok = rq.feasible && apart <= 1e-6 * size;
            }
            if(!ok) wrong++;
        }
        printf("  timing n %d, m %d, exactly %d, %s: %.3f ms each, %.1f steps each, at most %d; "
               "%d of %d feasible, %d wrong\n", s.n, s.m, s.me,
               s.feasible ? "feasible" : "infeasible", each * 1e3,
               (double)iterations / s.count, mostSteps, met, s.count, wrong);
        CHECK_TRUE(wrong == 0);
    }
}
