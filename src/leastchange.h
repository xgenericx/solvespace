//-----------------------------------------------------------------------------
// The least change to some numbers that meets rows of limits on them: the
// smallest weighted sum of the squares of the changes such that some rows of
// them, each a sum of the changes times so much, are each at least so much,
// others are exactly so much, and each change is within bounds of its own.
// It's what prodding poses clear of what they hit comes to, once the gaps are
// made straight lines in the changes, as near where they are. Just numbers,
// nothing of the sketch: so quick, and safe on many threads at once.
//-----------------------------------------------------------------------------
#ifndef SOLVESPACE_LEASTCHANGE_H
#define SOLVESPACE_LEASTCHANGE_H

#include <vector>

namespace SolveSpace {
namespace LeastChange {

// minimize   sum_i (weight[i] * x[i])^2
// subject to Aineq * x >= bineq   (each row a dense vector of n)
//            Aeq   * x == beq
//            lo[i] <= x[i] <= hi[i]   (may be -INFINITY / +INFINITY)
//
// What's given is taken as it comes, never trusted: a weight that isn't a
// positive number counts as 1; a bound that isn't a finite number isn't a
// bound; a variable with lo above hi is held at halfway between, which can't
// meet either, so isn't feasible; a row shorter than n has zeroes after it,
// and one longer is cut at n; a row without a number to meet is to meet 0;
// and a row with anything in it that isn't a finite number is left out.
struct Problem {
    int                              n = 0;
    std::vector<double>              weight;   // n, each > 0
    std::vector<double>              lo, hi;   // n
    std::vector<std::vector<double>> Aineq;
    std::vector<double>              bineq;
    std::vector<std::vector<double>> Aeq;
    std::vector<double>              beq;
};

// The least change, if every row can be met together; and if not, the best
// there is, as follows.
//
// The bounds are always met, and the rows exactly so if they can be. If the
// rows at least can't all be met as well, x is the change, within the
// bounds and meeting the rows exactly, that misses the rows at least by the
// least sum of squares; and of all that miss them by just that, the least
// change. If the rows exactly can't all be met within the bounds, x is the
// change within them that misses those by the least sum of squares, as an
// even compromise; then of all those, it's the one that misses the rows at
// least by the least, as before; and then, of all those, the least change.
//
// A row counts as met when it's short by no more than the tolerance times the
// size of its numbers, |b| plus the length of the row; and a bound, by the
// tolerance times 1 plus |bound|. So a row all zeroes is met if what it's to
// be at least is no more than 0, and never otherwise, whatever the change. A
// tolerance that isn't a number at least 0 is taken as 0.
struct Result {
    bool                feasible = false;
    // The change, n numbers, always within the bounds.
    std::vector<double> x;
    // The most that any row, or bound, is missed by, at x, as an amount of
    // that row's own; or 0, if it's feasible.
    double              worst = 0;
    // Which of the rows at least that is, if it's one of them; or of the rows
    // exactly, if it's one of those. Each -1 otherwise.
    int                 worstRow = -1;
    int                 worstEq = -1;
    // How many steps it took, in all: each a row or bound let go of, or held.
    int                 iterations = 0;
};

Result Solve(const Problem &p, double tolerance = 1e-9);

}
}

#endif
