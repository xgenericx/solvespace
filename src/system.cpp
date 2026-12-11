//-----------------------------------------------------------------------------
// Once we've written our constraint equations in the symbolic algebra system,
// these routines linearize them, and solve by a modified Newton's method.
// This also contains the routines to detect non-convergence or inconsistency,
// and report diagnostics to the user.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"

#include <Eigen/Core>
#include <Eigen/SparseQR>

namespace SolveSpace {

// The solver will converge all unknowns to within this tolerance. This must
// always be much less than LENGTH_EPS, and in practice should be much less.
const double System::CONVERGE_TOLERANCE = (LENGTH_EPS/(1e2));

constexpr size_t LikelyPartialCountPerEq = 10;

bool System::checkPartials = false;
long System::partialsChecked = 0, System::partialsDiffered = 0;

// Whether two expressions are the same, node for node: the same operations,
// the same constants, bit for bit, and the same parameters.
static bool SameExpr(const Expr *x, const Expr *y) {
    if(x == y) return true;
    if(x->op != y->op) return false;
    switch(x->op) {
        case Expr::Op::CONSTANT:  return memcmp(&x->v, &y->v, sizeof(double)) == 0;
        case Expr::Op::PARAM:     return x->parh == y->parh;
        case Expr::Op::PARAM_PTR: return x->parp == y->parp;
        default: break;
    }
    int c = x->Children();
    if(c >= 1 && !SameExpr(x->a, y->a)) return false;
    if(c >= 2 && !SameExpr(x->b, y->b)) return false;
    return true;
}

// Of what an expression is, as a number, to tell if it's changed.
static uint64_t PrintOf(const Expr *x) {
    uint64_t h = (uint64_t)x->op * 0x9E3779B97F4A7C15ull;
    switch(x->op) {
        case Expr::Op::CONSTANT: {
            uint64_t bits;
            memcpy(&bits, &x->v, sizeof(bits));
            return h ^ bits;
        }
        case Expr::Op::PARAM:     return h ^ x->parh.v;
        case Expr::Op::PARAM_PTR: return h ^ (uint64_t)(uintptr_t)x->parp;
        default: break;
    }
    int c = x->Children();
    if(c >= 1) h = (h ^ PrintOf(x->a)) * 1099511628211ull;
    if(c >= 2) h = (h ^ PrintOf(x->b)) * 1099511628211ull;
    return h;
}

bool System::WriteJacobian(int tag) {
    tapeWritten = false;
    leastSquaresScale.clear();
    adJacobian.Clear();
    // Clear all
    mat.param.clear();
    mat.eq.clear();
    mat.A.sym.setZero();
    mat.B.sym.clear();

    for(Equation &e : eq) {
        if(e.tag != tag) continue;
        mat.eq.push_back(&e);
    }
    if(mat.eq.size() >= MAX_UNKNOWNS) {
        return false;
    }
    mat.m = mat.eq.size();

    std::unordered_map<uint32_t, int> paramToIndex;
    for(Param &p : param) {
        if(p.tag != tag) continue;
        // Fill the param id to index map
        paramToIndex[p.h.v] = mat.param.size();
        mat.param.push_back(p.h);
    }
    mat.n = mat.param.size();

    // In some experimenting, this is almost always the right size.
    // Value is usually between 0 and 20, comes from number of constraints?
    mat.A.sym.resize(mat.m, mat.n);
    mat.A.sym.reserve(Eigen::VectorXi::Constant(mat.n, LikelyPartialCountPerEq));

    mat.B.sym.reserve(mat.eq.size());
    // What each of the expressions in them folds to, those used again in the
    // same equation or in another, as many are, folded once.
    FoldedMemo folded;
    folded.Reserve(16 * mat.eq.size());
    ExprPartials partials;
    for(size_t i = 0; i < mat.eq.size(); i++) {
        Equation *e = mat.eq[i];
        // Deep-copy and simplify (fold) the current equation.
        Expr *f = e->e->DeepCopyFolded(&param, &(SK.param), &folded);

        // Its derivatives found from it as it's evaluated, if asked, rather
        // than each written out.
        if(jacobianByAD) {
            if(i == 0) adJacobian.Clear();
            adJacobian.AddRow(f, [&](const Param *p) {
                auto it = paramToIndex.find(p->h.v);
                return (it == paramToIndex.end()) ? -1 : it->second;
            });
            mat.B.sym.push_back(f);
            continue;
        }

        // Its derivatives, without writing out again, for each parameter,
        // what doesn't depend on it, nor what's used again; or, of one of
        // many parameters, each written out.
        if(partials.Of(f)) {
            const std::vector<hParam> &used = partials.Params();
            for(size_t k = 0; k < used.size(); k++) {
                auto it = paramToIndex.find(used[k].v);
                if(it == paramToIndex.end()) continue;
                const int j = it->second;
                Expr *pd = partials.Wrt((int)k);
                if(checkPartials) {
                    uint64_t was = PrintOf(f);
                    Expr *before = f->PartialWrt(used[k])->FoldConstants(/*allocCopy=*/false);
                    partialsChecked++;
                    if(!SameExpr(pd, before) || PrintOf(f) != was) partialsDiffered++;
                }
                if(pd->IsZeroConst())
                    continue;
                mat.A.sym.insert(i, j) = pd;
            }
            mat.B.sym.push_back(f);
            continue;
        }

        ParamSet paramsUsed;
        f->ParamsUsedList(&paramsUsed);

        for(hParam p : paramsUsed) {
            // Find the index of this parameter
            auto it = paramToIndex.find(p.v);
            if(it == paramToIndex.end()) continue;
            // this is the parameter index
            const int j = it->second;
            // compute partial derivative of f
            Expr *pd = f->PartialWrt(p);
            pd = pd->FoldConstants(/*allocCopy=*/false);
            if(pd->IsZeroConst())
                continue;
            mat.A.sym.insert(i, j) = pd;
        }
        mat.B.sym.push_back(f);
    }
    return true;
}

void System::WriteTape() {
    tape.Clear();
    tapeB.clear();
    tapeA.clear();
    for(Expr *e : mat.B.sym) tapeB.push_back(tape.Add(e));
    const int size = mat.A.sym.outerSize();
    for(int k = 0; k < size; k++) {
        for(Eigen::SparseMatrix <Expr *>::InnerIterator it(mat.A.sym, k); it; ++it) {
            tapeA.push_back(tape.Add(it.value()));
        }
    }
    tapeWritten = true;
    tapeRan = false;
}

// The equations' values, where the parameters are now.
void System::EvalEquations() {
    mat.B.num = Eigen::VectorXd(mat.m);
    if(onTape) {
        tape.Run();
        tapeRan = true;
        for(int i = 0; i < mat.m; i++) mat.B.num[i] = tape.Value(tapeB[i]);
        return;
    }
    for(int i = 0; i < mat.m; i++) mat.B.num[i] = (mat.B.sym[i])->Eval();
}

void System::EvalJacobian() {
    using namespace Eigen;
    mat.A.num.setZero();
    mat.A.num.resize(mat.m, mat.n);
    const int size = mat.A.sym.outerSize();

    if(jacobianByAD) {
        adJacobian.Evaluate(&adEntries);
        std::vector<Triplet<double>> entries;
        entries.reserve(adEntries.size());
        for(const ExprJacobian::Entry &e : adEntries) entries.emplace_back(e.row, e.col, e.value);
        mat.A.num.setFromTriplets(entries.begin(), entries.end());
        mat.A.num.makeCompressed();
        return;
    }

    if(onTape) {
        if(!tapeRan) {
            tape.Run();
            tapeRan = true;
        }
        size_t at = 0;
        for(int k = 0; k < size; k++) {
            for(SparseMatrix <Expr *>::InnerIterator it(mat.A.sym, k); it; ++it) {
                double value = tape.Value(tapeA[at++]);
                if(EXACT(value == 0.0)) continue;
                mat.A.num.insert(it.row(), it.col()) = value;
            }
        }
        mat.A.num.makeCompressed();
        return;
    }

    for(int k = 0; k < size; k++) {
        for(SparseMatrix <Expr *>::InnerIterator it(mat.A.sym, k); it; ++it) {
            double value = it.value()->Eval();
            if(EXACT(value == 0.0)) continue;
            mat.A.num.insert(it.row(), it.col()) = value;
        }
    }
    mat.A.num.makeCompressed();
}

bool System::IsDragged(hParam p) {
    return dragged.find(p) != dragged.end();
}

SubstitutionMap System::SolveBySubstitution() {
    // Contains pointers to last substitutions in a substitution chain
    std::vector<Param *> subVec;
    // Maps a parameter to the index of its last substitution in  `subVec`
    std::unordered_map<hParam, size_t, HandleHasher<hParam>> leaves;
    // Tracks how many slots in `subVec` contain a specific last substitution
    // (this can happen as slots that once contained a specific substitution
    //  are updated to point to another over the run of the substitution algorithm)
    std::unordered_map<hParam, std::vector<size_t>, HandleHasher<hParam>> slotTrack;

    for(auto &teq : eq) {
        Expr *tex = teq.e;

        // If we have `(a - b) = 0` where both a and b are parameters, then `a = b` and we can substitute
        if(tex->op    == Expr::Op::MINUS &&
           tex->a->op == Expr::Op::PARAM &&
           tex->b->op == Expr::Op::PARAM)
        {
            Param *sub = param.FindByIdNoOops(tex->a->parh);
            Param *by = param.FindByIdNoOops(tex->b->parh);
            if(!sub || !by) {
                // Don't substitute unless they're both solver params;
                // otherwise it's an equation that can be solved immediately,
                // or an error to flag later.
                continue;
            }

            if(sub->h == by->h) {
                teq.tag = EQ_SUBSTITUTED;
                continue;
            }

            // Take the last substitution of parameter a
            size_t subIdx = 0;
            auto it = leaves.find(sub->h);
            if(it != leaves.end()) {
                subIdx = it->second;
                sub = subVec.at(it->second - 1);
            }

            // Take the last substitution of parameter b
            size_t byIdx = 0;
            it = leaves.find(by->h);
            if(it != leaves.end()) {
                byIdx = it->second;
                by = subVec.at(it->second - 1);
            }

            // If the last substituton of `a` is a dragged param, keep it
            // and substitute the other param
            if(IsDragged(sub->h)) {
                std::swap(sub, by);
                std::swap(subIdx, byIdx);
            }

            if(subIdx == 0) {
                if(byIdx == 0) {
                    // Neither `sub` nor `by` are in the map, so add them and
                    // set the target index
                    subVec.push_back(by);
                    leaves[by->h] = leaves[sub->h] = subVec.size();
                } else {
                    // `sub` isn't in the map, but `by` is, so just add `sub` to
                    // the map with `by` as the target
                    leaves[sub->h] = byIdx;
                }
            } else {
                // `sub` already exists in the map, so just update any slots
                // that point to it as the last substitution to point to `by`
                // instead
                auto it = slotTrack.find(sub->h);
                if(it == slotTrack.end()) {
                    // There's only this one slot, so just replace it with `by`
                    subVec[subIdx - 1] = by;

                    // If `by` was already in the map, that means we now have
                    // an additional slot where it resides, so add it to the
                    // slot tracker
                    if(byIdx != 0) {
                        // If `by` is already in the slot tracker, we'll get
                        // back a vector with at least two elements; otherwise
                        // this access will add a new item to the slot tracker
                        // with an empty vector
                        auto &bySlots = slotTrack[by->h];
                        if(bySlots.empty()) {
                            bySlots.push_back(byIdx);
                        }
                        bySlots.push_back(subIdx);
                    }
                } else {
                    // We have more than one slot pointing to `sub`, so update
                    // all of the slots to point to `by`
                    for(size_t i : it->second) {
                        subVec[i - 1] = by;
                    }

                    // No more slots are pointing to `sub`, so extract the slot list
                    // and erase `sub` from the tracker
                    auto subSlots = std::move(it->second);
                    slotTrack.erase(it);

                    // Same as above: this access either gives us an existing vector
                    // with at least two elements, or creates an empty vector
                    auto &bySlots = slotTrack[by->h];
                    if(bySlots.empty()) {
                        bySlots = std::move(subSlots);
                        if(byIdx != 0) {
                            bySlots.push_back(byIdx);
                        }
                    } else {
                        bySlots.insert(bySlots.end(), subSlots.begin(), subSlots.end());
                    }
                }

                leaves[by->h] = subIdx;
            }

            sub->tag = VAR_SUBSTITUTED;
            teq.tag = EQ_SUBSTITUTED;
        }
    }

    SubstitutionMap subMap;
    for(auto &sub : leaves) {
        Param *by = subVec[sub.second - 1];
        if(sub.first != by->h) {
            subMap[sub.first] = by;
        }
    }

    // Substitute all the equations
    for(auto &req : eq) {
        req.e->Substitute(subMap);
    }

    return subMap;
}

//-----------------------------------------------------------------------------
// Calculate the rank of the Jacobian matrix
//-----------------------------------------------------------------------------
// A sparse QR factorization, kept with the ordering of its columns, which is
// all that the pattern of the matrix factored decides: found again only when
// that changes. So just as computing it in full, to the same values, but
// quicker, factoring one matrix after another of the same pattern, as each
// step of Newton's method does, and each step along a move.
struct System::KeptQR {
    Eigen::SparseQR<Eigen::SparseMatrix<double>, Eigen::COLAMDOrdering<int>> solver;
    Eigen::Index                rows = -1, cols = -1;
    std::vector<int>            outer, inner;

    void Factor(const Eigen::SparseMatrix<double> &a) {
        const int *o = a.outerIndexPtr(), *i = a.innerIndexPtr();
        size_t no = (size_t)a.outerSize() + 1, ni = (size_t)a.nonZeros();
        bool same = a.rows() == rows && a.cols() == cols && outer.size() == no &&
                    inner.size() == ni && std::equal(o, o + no, outer.begin()) &&
                    std::equal(i, i + ni, inner.begin());
        if(!same) {
            solver.analyzePattern(a);
            rows = a.rows();
            cols = a.cols();
            outer.assign(o, o + no);
            inner.assign(i, i + ni);
        }
        solver.factorize(a);
    }
};

// A matrix's transpose, compressed, to be factored.
static Eigen::SparseMatrix<double> Transposed(const Eigen::SparseMatrix<double> &a) {
    Eigen::SparseMatrix<double> t = a.transpose();
    t.makeCompressed();
    return t;
}

// The Jacobian itself factored, A P = Q R, and its rank as that finds it: of
// which R the freedoms and the conditioning are found.
int System::RankOfJacobian() {
    if(mat.n == 0 || mat.m == 0) return 0;
    if(!rankQR) rankQR = std::make_shared<KeptQR>();
    rankQR->Factor(mat.A.num);
    return (int)rankQR->solver.rank();
}

// The rank of the Jacobian. A sparse QR finds each column of what it factors
// that depends on those before it, but not each row that depends on others:
// of a Jacobian with fewer equations than unknowns, two the same, as when a
// dimension's made twice, it can count both; and then the sketch is found
// solved, not redundant, with a degree of freedom fewer than it has, as an
// arm of fifty links was, and any constraint at all found to fix it. So
// found of the Jacobian, or of its transpose, whichever's the taller, whose
// columns are then its equations.
int System::CalculateRank() {
    if(mat.n == 0 || mat.m == 0) return 0;
    if(mat.m >= mat.n) return RankOfJacobian();
    if(!rankQRTransposed) rankQRTransposed = std::make_shared<KeptQR>();
    rankQRTransposed->Factor(Transposed(mat.A.num));
    return (int)rankQRTransposed->solver.rank();
}

// How near the Jacobian is to losing rank, whatever the units of its
// parameters: the least singular value of it with each column scaled to be
// one long, from 0, singular, to 1. Found from the factoring the rank test
// made, A P = Q R, without another: Q keeps lengths, so the columns of R are
// as long as A's, and scaling them scales A's; and the least singular value
// of the square of R that's of full rank by inverse iteration, solving with it
// and its transpose, which are triangular. Of the whole of R when A is square;
// else a bound on it, from below.
double System::FindConditioning(int rank) {
    using namespace Eigen;
    const SparseMatrix<double> &R = rankQR->solver.matrixR();
    if(rank <= 0 || R.rows() < rank || R.cols() < rank) return NAN;
    // Scaled as R D, by the lengths of its columns, l: solving with which is
    // solving with R, l / x for x, and z / l for z.
    VectorXd length(rank);
    for(int k = 0; k < rank; k++) {
        double sum = 0;
        for(SparseMatrix<double>::InnerIterator it(R, k); it; ++it) sum += it.value() * it.value();
        if(sum <= 0) return 0;
        length[k] = sqrt(sum);
    }
    // Of all of R, as it is, when it's square; else the square of it.
    SparseMatrix<double> square;
    bool whole = (R.rows() == rank && R.cols() == rank);
    if(!whole) {
        square = R.topLeftCorner(rank, rank);
        square.makeCompressed();
    }
    const SparseMatrix<double> &S = whole ? R : square;
    // From where the last ended, if of the same size, which along a move is
    // all but where this will, and so needs fewer steps.
    bool warm = (conditionVector.size() == (size_t)rank);
    VectorXd x = warm ? Map<const VectorXd>(conditionVector.data(), rank)
                      : VectorXd(VectorXd::Ones(rank) / sqrt((double)rank));
    double lambda = 0;
    for(int i = 0; i < (warm ? 3 : 8); i++) {
        VectorXd y = S.triangularView<Upper>().transpose().solve(
            VectorXd(x.cwiseProduct(length)));
        VectorXd z = S.triangularView<Upper>().solve(y).cwiseProduct(length);
        lambda = z.norm();
        if(!(lambda > 0) || !std::isfinite(lambda)) {
            conditionVector.clear();
            return 0;
        }
        x = z / lambda;
    }
    conditionVector.assign(x.data(), x.data() + rank);
    return 1 / sqrt(lambda);
}

bool System::TestRank(int *dof, int *rank) {
    EvalJacobian();
    int jacobianRank = CalculateRank();
    conditioning = NAN;
    if(findConditioning && mat.n > 0 && mat.m > 0) {
        if(jacobianRank < std::min(mat.m, mat.n)) {
            conditioning = 0;
        } else {
            // Of the Jacobian itself factored, if it was its transpose.
            if(mat.m < mat.n) RankOfJacobian();
            conditioning = FindConditioning(jacobianRank);
        }
    }
    // We are calculating dof based on real rank, not mat.m.
    // Using this approach we can calculate real dof even when redundant is allowed.
    if(dof != NULL) *dof = mat.n - jacobianRank;
    if(rank) {
        *rank = jacobianRank;
    }
    return jacobianRank == mat.m;
}

// While a drag shapes a pose, what's locked is held where it was, so that what
// it locks can be more than the drag could change: redundant, but never
// inconsistent, since all of it is as it was. Whether that's all the
// redundancy there is: the rest of the equations independent, without those
// that hold what's locked, and would otherwise only measure, or be left free.
// A joint angle's own parameter still follows the geometry.
bool System::RedundantOnlyByLocks(Group *g) {
    if(!g->poseEditDrag) return false;
    std::vector<Equation *> aside;
    for(Equation &e : eq) {
        if(e.tag != 0 || !e.h.isFromConstraint()) continue;
        ConstraintBase *c = SK.constraint.FindByIdNoOops(e.h.constraint());
        if(!c || !c->LockedWhileShaping()) continue;
        if(!c->IsPoseEditable() && !c->ActsAsReferenceApartFromDrag()) continue;
        if(c->JointAngleHasParam() && (e.h.v & 0xffff) == 1) continue;
        aside.push_back(&e);
    }
    if(aside.empty()) return false;
    double conditioningWas = conditioning;
    for(Equation *e : aside) e->tag = -1;
    bool independent = WriteJacobian(0) && TestRank();
    for(Equation *e : aside) e->tag = 0;
    WriteJacobian(0);
    EvalJacobian();
    conditioning = conditioningWas;
    return independent;
}

// The ways the group's unknowns, mat.param, can move while every equation
// holds, to first order: as many as the degrees of freedom the rank test finds,
// from its factoring, A P = Q R, one for each column of R past its rank, that
// unknown moved by one, and those before it as that takes. What no equation
// links to it is left still, so a line drawn by itself has freedoms of its
// own, not mixed with an arm's.
bool System::FindFreedoms(Group *g, std::vector<std::vector<double>> *ways) {
    using namespace Eigen;
    ways->clear();
    WriteEquationsExceptFor(Constraint::NO_CONSTRAINT, g);
    param.ClearTags();
    eq.ClearTags();
    if(!WriteJacobian(0)) return false;
    int n = mat.n;
    if(n == 0) return true;
    EvalJacobian();
    int rank = RankOfJacobian();
    if(rank >= n) return true;
    if(mat.m == 0) {
        for(int c = 0; c < n; c++) {
            std::vector<double> way(n, 0.0);
            way[c] = 1;
            ways->push_back(way);
        }
        return true;
    }
    const SparseMatrix<double> &R = rankQR->solver.matrixR();
    SparseMatrix<double> R11;
    if(rank > 0) {
        R11 = R.topLeftCorner(rank, rank);
        R11.makeCompressed();
    }
    for(int c = rank; c < n; c++) {
        VectorXd moved = VectorXd::Zero(n);
        moved[c] = 1;
        if(rank > 0) {
            VectorXd takes = -VectorXd(R.block(0, c, rank, 1));
            moved.head(rank) = R11.triangularView<Upper>().solve(takes);
        }
        VectorXd way = rankQR->solver.colsPermutation() * moved;
        ways->push_back(std::vector<double>(way.data(), way.data() + n));
    }
    return true;
}

bool System::SolveLinearSystem(const Eigen::SparseMatrix <double> &A,
                               const Eigen::VectorXd &B, Eigen::VectorXd *X)
{
    if(A.outerSize() == 0) return true;
    using namespace Eigen;
    SparseQR<SparseMatrix<double>, COLAMDOrdering<int>> solver;
    //SimplicialLDLT<SparseMatrix<double>> solver;
    solver.compute(A);
    *X = solver.solve(B);
    return (solver.info() == Success);
}

bool System::SolveLeastSquares() {
    using namespace Eigen;
    // Scale the columns; this scale weights the parameters for the least
    // squares solve, so that we can encourage the solver to make bigger
    // changes in some parameters, and smaller in others. The same for each
    // step of Newton's method, till the Jacobian is written again.
    if(leastSquaresScale.size() != (size_t)mat.n) {
        VectorXd scale = VectorXd::Ones(mat.n);
        for(int c = 0; c < mat.n; c++) {
            if(IsDragged(mat.param[c])) {
                // It's least squares, so this parameter doesn't need to be all
                // that big to get a large effect.
                scale[c] = 1 / 20.0;
            }
            // A joint angle's parameter only measures the geometry, unless
            // something else fixes it, so strongly prefer changing it to moving
            // the geometry to match it: dragging a link must turn the joint, not
            // be resisted by it.
            hParam hp = mat.param[c];
            hConstraint hc = ConstraintOfParam(hp);
            if(hc.v != 0) {
                ConstraintBase *cb = SK.constraint.FindByIdNoOops(hc);
                if(cb && cb->JointAngleHasParam() && hp.v == hc.param(0).v) scale[c] = 1000.0;
            }
            // Likewise a group's S, left free when it's dragged in pose mode.
            if((hp.v & 0x80000000) && (hp.v & 0xffff) == (uint32_t)Group::POSE_S_PARAM) {
                scale[c] = 1000.0;
            }
        }
        leastSquaresScale.assign(scale.data(), scale.data() + mat.n);
    }
    const Map<const VectorXd> scale(leastSquaresScale.data(), mat.n);

    const int size = mat.A.num.outerSize();
    for(int k = 0; k < size; k++) {
        for(SparseMatrix<double>::InnerIterator it(mat.A.num, k); it; ++it) {
            it.valueRef() *= scale[it.col()];
        }
    }

    if(mat.m == 0 || mat.n == 0) {
        mat.X = VectorXd::Zero(mat.n);
        return true;
    }

    // One equation in one unknown, as each solved alone is: just as below,
    // where R is the derivative, to the same value, without factoring it.
    if(mat.m == 1 && mat.n == 1) {
        double a = (mat.A.num.nonZeros() > 0) ? mat.A.num.valuePtr()[0] : 0.0;
        VectorXd x = VectorXd::Zero(1);
        if(a != 0) {
            double w = mat.B.num[0] / a, v = w / a;
            // Added to zero, as the product below is: so not -0.
            x[0] = 0.0 + a * v;
        }
        x[0] *= scale[0];
        mat.X = x;
        return true;
    }

    if(mat.m <= mat.n) {
        // We want the minimum norm solution of the underdetermined system
        // A*x = B, which is x = A'*(A*A')^-1*B. Forming the normal equations
        // A*A' explicitly squares the condition number of A; since our
        // Jacobian mixes dimensionless quantities with lengths, areas and
        // volumes, its condition number already grows with the size of the
        // sketch, and squaring it is what makes large models fail. Eigen's
        // rank-revealing QR then drops pivots below a threshold proportional
        // to the largest column norm, and its rank-truncated solve silently
        // zeroes the corresponding component of the Newton step, so the
        // residual of one equation can never be driven to zero and we report
        // unsolvable constraints for a perfectly solvable sketch.
        //
        // Factor A' instead, as A'*P = Q*R. Then A*A' = P*R'*R*P', so
        //     z = (A*A')^-1*B = P*R^-1*R'^-1*P'*B,
        // which is two triangular solves, and the rank decision is taken on
        // R (whose pivots scale like A, not like A*A').
        SparseMatrix<double> At = mat.A.num.transpose();
        At.makeCompressed();

        if(!leastSquaresQR) leastSquaresQR = std::make_shared<KeptQR>();
        leastSquaresQR->Factor(At);
        auto &solver = leastSquaresQR->solver;
        if(solver.info() != Success) return false;

        const int rank = (int)solver.rank();
        VectorXd rhs = solver.colsPermutation().transpose() * mat.B.num;
        VectorXd v   = VectorXd::Zero(mat.m);
        if(rank > 0) {
            SparseMatrix<double> R = solver.matrixR().topLeftCorner(rank, rank);
            VectorXd w = R.triangularView<Upper>().transpose()
                             .solve(rhs.topRows(rank));
            v.topRows(rank) = R.triangularView<Upper>().solve(w);
        }
        VectorXd z = solver.colsPermutation() * v;

        mat.X = mat.A.num.transpose() * z;
    } else {
        // More equations than unknowns; A' is wide, which Eigen's sparse QR
        // does not handle, so fall back to the normal equations. A system
        // like that is redundant anyway, and gets reported as such.
        SparseMatrix<double> AAt = mat.A.num * mat.A.num.transpose();
        AAt.makeCompressed();
        VectorXd z(mat.m);

        if(!SolveLinearSystem(AAt, mat.B.num, &z)) return false;

        mat.X = mat.A.num.transpose() * z;
    }

    for(int c = 0; c < mat.n; c++) {
        mat.X[c] *= scale[c];
    }
    return true;
}

bool System::NewtonSolve() {

    int iter = 0;
    bool converged = false;
    int i;

    // The places on splines that are solved for here, by column.
    std::vector<std::pair<int, const ConstraintBase::OnCurve *>> along;
    for(const ConstraintBase::OnCurve &a : segments) {
        for(i = 0; i < mat.n; i++) {
            if(mat.param[i] == a.param) along.push_back({ i, &a });
        }
    }

    // Evaluate the functions at our operating point.
    EvalEquations();
    do {
        // And evaluate the Jacobian at our initial operating point.
        EvalJacobian();

        if(!SolveLeastSquares()) break;

        // A step that would take a place on a spline far along it is taken
        // only part of the way, again and again as it needs: so the solve goes
        // along the spline as it goes, and doesn't guess where the spline
        // will be from too far away, which can find it touching the wrong way.
        // Unless it's to go there in one, as a last try.
        const double MOST_ALONG = 0.25;
        double part = 1;
        for(const auto &c : along) {
            double step = fabs(mat.X[c.first]);
            if(step > MOST_ALONG && !jumpAlongSplines) part = min(part, MOST_ALONG / step);
        }

        // Take the Newton step;
        //      J(x_n) (x_{n+1} - x_n) = 0 - F(x_n)
        tapeRan = false;
        for(i = 0; i < mat.n; i++) {
            Param *p = param.FindById(mat.param[i]);
            p->val -= part * mat.X[i];
            if(IsReasonable(p->val)) {
                // Very bad, and clearly not convergent
                return false;
            }
        }

        // A place on a spline that the step took out of the segment that its
        // equations are written for is somewhere that they say nothing about
        // the spline; so stop there, to go on with them written for the
        // segment that it's in now.
        for(const auto &c : along) {
            double t = param.FindById(mat.param[c.first])->val;
            if(t < c.second->from - ConstraintBase::NEAR_SEGMENT_END ||
               t > c.second->to + ConstraintBase::NEAR_SEGMENT_END) {
                leftSegment = true;
                return false;
            }
        }

        // Re-evalute the functions, since the params have just changed.
        EvalEquations();
        for(i = 0; i < mat.m; i++) {
            if(IsReasonable(mat.B.num[i])) {
                // Very bad, and clearly not convergent
                return false;
            }
        }
        
        // Check for convergence
        converged = true;
        for(i = 0; i < mat.m; i++) {
            if(fabs(mat.B.num[i]) > CONVERGE_TOLERANCE) {
                converged = false;
                break;
            }
        }
    } while(iter++ < 50 && !converged);

    return converged;
}

void System::WriteEquationsExceptFor(hConstraint hc, Group *g) {
    // What the group's rigid bodies hold anyway, which then only measures.
    ConstraintBase::MarkHeldByRigid(g->h);
    // And which way round each that can be is kept, for those not kept so yet.
    ConstraintBase::TakeSenses(g->h);
    // In pose mode, S is fixed where it was put, unless the group is being
    // dragged, when it is left free, so that the drag moves along the moves;
    // except where the drag has reached the first or last pose. Which it is
    // decides which move the dimensions' equations are for, so first. But
    // while a pose is being edited, or before there are two to move between,
    // a drag shapes the pose instead, leaving the joints free, and what else
    // changes between the poses.
    bool dragging = false;
    for(hParam hp : dragged) {
        if(param.FindByIdNoOops(hp)) dragging = true;
    }
    // A drag lets go of where two moves are blended, to move along a move.
    if(dragging) g->poseBlendAt = 0;
    g->poseEditDrag = dragging && g->PoseShaping();
    g->poseSFree = false;
    bool poseS = g->PoseModeActive() && param.FindByIdNoOops(g->PoseSParam());
    if(poseS) {
        g->poseSFree = dragging && !g->poseHoldS && g->PosesMove();
    }

    // Generate all the equations from constraints in this group
    for(auto &con : SK.constraint) {
        ConstraintBase *c = &con;
        if(c->group != g->h) continue;
        if(c->h == hc) continue;

        // A joint angle's parameter always follows the geometry, whatever
        // else is done with the constraint below.
        c->GenerateJointAngleEquation(&eq);

        if(c->HasLabel() && c->type != Constraint::Type::COMMENT &&
                g->allDimsReference)
        {
            // When all dimensions are reference, we adjust them to display
            // the correct value, and then don't generate any equations.
            c->ModifyToSatisfy();
            continue;
        }
        if(g->relaxConstraints && c->type != Constraint::Type::POINTS_COINCIDENT) {
            // When the constraints are relaxed, we keep only the point-
            // coincident constraints, and the constraints generated by
            // the entities and groups.
            continue;
        }

        c->GenerateEquations(&eq);
    }
    // And the equations from entities
    SK.ForEachEntityOf(g->h, [&](EntityBase &e) { e.GenerateEquations(&eq); });
    // And from the groups themselves
    g->GenerateEquations(&eq);

    // And S fixed, unless it's free.
    if(poseS) {
        if(!g->poseSFree) {
            Equation e = {};
            e.e = Expr::From(g->PoseSParam())->Minus(Expr::From(g->poseS));
            e.h = g->h.equation(Group::POSE_S_EQUATION);
            eq.Add(&e);
        }
    }
}

bool System::findingByRebuilding = false;

// The rank of a Jacobian, as CalculateRank finds it, but of a matrix of its
// own; so that many can be found at once.
static int RankOf(const Eigen::SparseMatrix<double> &a) {
    if(a.cols() == 0 || a.rows() == 0) return 0;
    Eigen::SparseQR<Eigen::SparseMatrix<double>, Eigen::COLAMDOrdering<int>> solver;
    if(a.rows() >= a.cols()) {
        solver.analyzePattern(a);
        solver.factorize(a);
    } else {
        Eigen::SparseMatrix<double> t = Transposed(a);
        solver.analyzePattern(t);
        solver.factorize(t);
    }
    return (int)solver.rank();
}

// A Jacobian without some of its rows, or one of its columns: just as it's
// evaluated when it's written without those equations, or that parameter.
static Eigen::SparseMatrix<double> Without(const Eigen::SparseMatrix<double> &a,
                                          const std::vector<char> &rowGone, int colGone) {
    using namespace Eigen;
    std::vector<int> rowTo(a.rows(), -1);
    int rows = 0;
    for(int r = 0; r < a.rows(); r++) {
        if(rowGone.empty() || !rowGone[r]) rowTo[r] = rows++;
    }
    int cols = (int)a.cols() - (colGone >= 0 ? 1 : 0);
    SparseMatrix<double> w(rows, cols);
    w.reserve(a.nonZeros());
    int k = 0;
    for(int c = 0; c < a.outerSize(); c++) {
        if(c == colGone) continue;
        w.startVec(k);
        for(SparseMatrix<double>::InnerIterator it(a, c); it; ++it) {
            if(rowTo[it.row()] < 0) continue;
            w.insertBack(rowTo[it.row()], k) = it.value();
        }
        k++;
    }
    w.finalize();
    return w;
}

// Which constraints, each removed alone, would leave the group's equations
// independent: as found by writing them all again without each, which is just
// the Jacobian written once with that constraint's rows taken out of it, and
// so found so, each the same, and at once. But for a constraint with an
// equation that substitutes one parameter for another, or might, without
// which what's substituted changes: that's found by writing them again, as
// before; as is the last, so that the system's left as it was left before.
void System::FindWhichToRemoveToFixJacobian(Group *g, List<hConstraint> *bad, bool forceDofCheck) {
    if(findingByRebuilding) {
        FindWhichToRemoveByRebuilding(g, bad, forceDofCheck);
        return;
    }
    auto time = GetMilliseconds();
    g->solved.timeout = false;

    // In the order they're tried: all but those that make points coincident,
    // then those, so they come last.
    std::vector<ConstraintBase *> order;
    for(int a = 0; a < 2; a++) {
        for(auto &con : SK.constraint) {
            if(con.group != g->h) continue;
            bool coincident = (con.type == Constraint::Type::POINTS_COINCIDENT);
            if(coincident != (a == 1)) continue;
            order.push_back(&con);
        }
    }
    if(order.empty()) return;

    param.ClearTags();
    eq.Clear();
    WriteEquationsExceptFor(Constraint::NO_CONSTRAINT, g);
    eq.ClearTags();
    // Those with an equation a substitution would use: of a parameter less
    // another.
    std::unordered_set<uint32_t> substituting;
    for(Equation &e : eq) {
        const Expr *ex = e.e;
        if(!forceDofCheck && e.h.isFromConstraint() && ex->op == Expr::Op::MINUS &&
           ex->a->op == Expr::Op::PARAM && ex->b->op == Expr::Op::PARAM) {
            substituting.insert(e.h.constraint().v);
        }
    }
    if(!forceDofCheck) {
        SolveBySubstitution();
    }
    if(!WriteJacobian(0)) {
        // Too many to write at all; as each was tried before.
        FindWhichToRemoveByRebuilding(g, bad, forceDofCheck);
        return;
    }
    EvalJacobian();
    Eigen::SparseMatrix<double> all = mat.A.num;
    std::vector<uint32_t> rowOf(mat.m, 0);
    for(int i = 0; i < mat.m; i++) {
        hEquation he = mat.eq[i]->h;
        if(he.isFromConstraint()) rowOf[i] = he.constraint().v;
    }

    // Each found at once, but for those written again, which are written in
    // turn after.
    std::vector<char> fixes(order.size(), 0);
    const int last = (int)order.size() - 1;
#pragma omp parallel for schedule(dynamic) if(last >= 8)
    for(int k = 0; k < last; k++) {
        uint32_t hc = order[k]->h.v;
        if(substituting.count(hc)) continue;
        std::vector<char> gone(rowOf.size(), 0);
        for(size_t i = 0; i < rowOf.size(); i++) gone[i] = (rowOf[i] == hc);
        Eigen::SparseMatrix<double> without = Without(all, gone, -1);
        fixes[k] = (RankOf(without) == without.rows());
    }

    for(int k = 0; k <= last; k++) {
        if((GetMilliseconds() - time) > g->solved.findToFixTimeout) {
            g->solved.timeout = true;
            return;
        }
        ConstraintBase *c = order[k];
        if(k == last || substituting.count(c->h.v)) {
            FindWhichToRemoveByRebuilding(g, bad, forceDofCheck, c->h);
        } else if(fixes[k]) {
            bad->Add(&(c->h));
        }
    }
}

// As above, but each by writing the whole system again without it; or just
// the one asked for.
void System::FindWhichToRemoveByRebuilding(Group *g, List<hConstraint> *bad,
                                           bool forceDofCheck, hConstraint only) {
    auto time = GetMilliseconds();
    if(only.v == 0) g->solved.timeout = false;
    int a;

    for(a = 0; a < 2; a++) {
        for(auto &con : SK.constraint) {
            if(only.v != 0 && con.h != only) continue;
            if(only.v == 0 && (GetMilliseconds() - time) > g->solved.findToFixTimeout) {
                g->solved.timeout = true;
                return;
            }

            ConstraintBase *c = &con;
            if(c->group != g->h) continue;
            if((c->type == Constraint::Type::POINTS_COINCIDENT && a == 0) ||
               (c->type != Constraint::Type::POINTS_COINCIDENT && a == 1))
            {
                // Do the constraints in two passes: first everything but
                // the point-coincident constraints, then only those
                // constraints (so they appear last in the list).
                continue;
            }

            param.ClearTags();
            eq.Clear();
            WriteEquationsExceptFor(c->h, g);
            eq.ClearTags();

            // It's a major speedup to solve the easy ones by substitution here,
            // and that doesn't break anything.
            if(!forceDofCheck) {
                SolveBySubstitution();
            }

            WriteJacobian(0);
            EvalJacobian();

            int rank = CalculateRank();
            if(rank == mat.m) {
                // We fixed it by removing this constraint
                bad->Add(&(c->h));
            }
        }
    }
}

// An expression with each parameter that a rigid body places replaced by where
// it's placed; or the same expression, if it has none of them.
static Expr *WithPlaced(Expr *e, const std::unordered_map<uint32_t, Expr *> &at) {
    if(e->op == Expr::Op::PARAM) {
        auto it = at.find(e->parh.v);
        return (it == at.end()) ? e : it->second;
    }
    int c = e->Children();
    if(c == 0) return e;
    Expr *a = WithPlaced(e->a, at);
    Expr *b = (c >= 2) ? WithPlaced(e->b, at) : NULL;
    if(a == e->a && (c < 2 || b == e->b)) return e;
    return a->AnyOp(e->op, b);
}

// Of each rigid body in the group's plane, its points but the two that its
// frame is of: each where the frame puts it, the point q from the first, a, as
// far along e, toward the second, b, and across it as the body has it, at
// whatever length e is, which is what its two equations say, exactly; so
// they're dropped, with its two unknowns, and it's written as that in every
// other equation; an arc's end too, which the body holds as it does any
// other. Not a point that a frame is of, of this body or another, nor one
// dragged, which is pulled toward the mouse. And only where each body is in its
// shape, as any solve leaves it: not from where a pose taught before the body
// was made as it is has its points, far from where its frame puts them, which
// the solve may not find its way from with them placed there at once. Then
// solved as they are, and placed in the next solve, from where that leaves
// them.
void System::PlaceByRigidBodies(Group *g, const SubstitutionMap &subMap) {
    placed.clear();
    unshaped.clear();
    auto solvedAs = [&](hParam hp) -> Param * {
        auto it = subMap.find(hp);
        return (it != subMap.end()) ? it->second : param.FindByIdNoOops(hp);
    };
    auto inPlane = [&](hEntity he, hEntity wrkpl) {
        EntityBase *e = SK.entity.FindByIdNoOops(he);
        return e && e->type == EntityBase::Type::POINT_IN_2D && e->workplane == wrkpl;
    };
    auto isBodyPoint = [](const ConstraintBase &c) {
        return c.type == ConstraintBase::Type::RIGID && c.ptA.v != 0 &&
               c.workplane != EntityBase::FREE_IN_3D;
    };
    // The frames' points, as solved for, of all the bodies and of each.
    std::set<Param *> anchors;
    std::map<uint32_t, std::set<Param *>> ofBody;
    std::set<uint32_t> notPlaced;
    for(const ConstraintBase &c : SK.constraint) {
        if(c.group != g->h || !isBodyPoint(c)) continue;
        if(!inPlane(c.ptB, c.workplane) || !inPlane(c.entityA, c.workplane)) {
            notPlaced.insert(c.ptB.v);
            continue;
        }
        for(hEntity he : { c.ptB, c.entityA }) {
            EntityBase *e = SK.GetEntity(he);
            for(int i = 0; i < 2; i++) {
                if(Param *p = solvedAs(e->param[i])) {
                    anchors.insert(p);
                    ofBody[c.ptB.v].insert(p);
                }
            }
        }
    }
    std::unordered_map<uint32_t, Expr *> at;
    std::unordered_map<Param *, uint32_t> bodyOf;
    std::map<uint32_t, std::vector<Equation *>> droppedOf;
    auto drop = [&](const ConstraintBase &c, int i) {
        Equation *e = eq.FindByIdNoOops(c.h.equation(i));
        if(e && e->tag == 0) {
            e->tag = EQ_PLACED;
            droppedOf[c.ptB.v].push_back(e);
        }
    };
    // Where the frame of c's body puts a point, as far along and across as it
    // says.
    auto where = [&](const ConstraintBase &c, double along, double across, Expr **x, Expr **y) {
        ExprVector a = SK.GetEntity(c.ptB)->PointGetExprsInWorkplane(c.workplane),
                   b = SK.GetEntity(c.entityA)->PointGetExprsInWorkplane(c.workplane);
        for(Expr *ex : { a.x, a.y, b.x, b.y }) ex->Substitute(subMap);
        Expr *ex = b.x->Minus(a.x), *ey = b.y->Minus(a.y);
        Expr *k = Expr::From(c.rigid[ConstraintBase::RIGID_SPAN])->Div(
                      ex->Square()->Plus(ey->Square()));
        Expr *al = Expr::From(along), *ac = Expr::From(across);
        *x = a.x->Plus((al->Times(ex))->Minus(ac->Times(ey))->Times(k));
        *y = a.y->Plus((al->Times(ey))->Plus(ac->Times(ex))->Times(k));
    };
    auto placeable = [&](Param *u, Param *v) {
        return u && v && u != v && u->tag == 0 && v->tag == 0 && !IsDragged(u->h) &&
               !IsDragged(v->h) && !anchors.count(u) && !anchors.count(v);
    };
    // Each point of a body.
    for(const ConstraintBase &c : SK.constraint) {
        if(c.group != g->h || !isBodyPoint(c) || notPlaced.count(c.ptB.v)) continue;
        if(c.ptA == c.entityA) continue;
        if(!inPlane(c.ptA, c.workplane)) continue;
        EntityBase *pt = SK.GetEntity(c.ptA);
        Param *u = solvedAs(pt->param[0]), *v = solvedAs(pt->param[1]);
        // The same point as another of the same body, as already placed.
        if(u && v && u->tag == VAR_PLACED && v->tag == VAR_PLACED &&
           bodyOf[u] == c.ptB.v && bodyOf[v] == c.ptB.v) {
            drop(c, 0);
            drop(c, 1);
            continue;
        }
        if(!placeable(u, v)) continue;
        Expr *x, *y;
        where(c, c.valA, c.rigid[ConstraintBase::RIGID_ACROSS], &x, &y);
        at[u->h.v] = x;
        at[v->h.v] = y;
        u->tag = v->tag = VAR_PLACED;
        bodyOf[u] = bodyOf[v] = c.ptB.v;
        drop(c, 0);
        drop(c, 1);
    }
    if(at.empty()) return;
    std::map<uint32_t, std::vector<Placed>> would;
    for(Param &p : param) {
        if(p.tag != VAR_PLACED) continue;
        would[bodyOf[&p]].push_back(
            { &p, at[p.h.v]->DeepCopyWithParamsAsPointers(&param, &(SK.param)) });
    }
    // Each body that's out of its shape solved as it is, its points and their
    // equations as they were, and the rest placed: so one body out of shape
    // costs a solve of its own points, not of every body's.
    for(auto &body : would) {
        if(PlacedInShape(body.second)) {
            placed.insert(placed.end(), body.second.begin(), body.second.end());
            continue;
        }
        for(const Placed &pl : body.second) {
            pl.param->tag = 0;
            at.erase(pl.param->h.v);
        }
        for(Equation *e : droppedOf[body.first]) e->tag = 0;
        unshaped.insert(unshaped.end(), body.second.begin(), body.second.end());
    }
    if(at.empty()) return;
    for(Equation &e : eq) {
        if(e.tag == 0) e.e = WithPlaced(e.e, at);
    }
}

// Whether each of those points is where its body's frame puts it, as closely
// as a solve leaves it.
bool System::PlacedInShape(const std::vector<Placed> &points) {
    for(const Placed &pl : points) {
        if(!(fabs(pl.at->Eval() - pl.param->val) <= LENGTH_EPS)) return false;
    }
    return true;
}

// Each point placed by its body, where the solve has left its frame.
void System::PutPlaced() {
    for(const Placed &pl : placed) pl.param->val = pl.at->Eval();
}

SolveResult System::Solve(Group *g, int *dof, List<hConstraint> *bad,
                          bool andFindBad, bool andFindFree, bool forceDofCheck)
{
    canSolveAgain = false;
    conditioning = NAN;
    WriteEquationsExceptFor(Constraint::NO_CONSTRAINT, g);
    segments = ConstraintBase::PlacesOnCurves(g->h);
    leftSegment = false;

    bool rankOk;

    // int x;
    // printf("%d equations", eq.n);
    // for(x = 0; x < eq.n; x++) {
    //     printf("  %.3f = %s = 0", eq[x].e->Eval(), eq[x].e->Print().c_str());
    // }
    // printf("%d parameters", param.n);
    // for(x = 0; x < param.n; x++) {
    //     printf("   param %08x at %.3f", param[x].h.v, param[x].val);
    // }

    // All params and equations are assigned to group zero.
    param.ClearTags();
    eq.ClearTags();

    SubstitutionMap subMap;

    // Since we are suppressing dof calculation or allowing redundant, we
    // can't / don't want to catch result of dof checking without substitution
    if(g->suppressDofCalculation || g->allowRedundant || !forceDofCheck) {
        subMap = SolveBySubstitution();
    }
    // And the points that rigid bodies place, written as where they're placed.
    placed.clear();
    unshaped.clear();
    placeAgain = false;
    if(placeByRigid && !andFindFree && !forceDofCheck && segments.empty()) {
        PlaceByRigidBodies(g, subMap);
    }

    // Before solving the big system, see if we can find any equations that
    // are soluble alone. This can be a huge speedup. We don't know whether
    // the system is consistent yet, but if it isn't then we'll catch that
    // later.
    int alone = 1;
    for(auto &e : eq) {
        if(e.tag != 0)
            continue;

        hParam hp = e.e->ReferencedParams(&param);
        if(hp == Expr::NO_PARAMS) continue;
        if(hp == Expr::MULTIPLE_PARAMS) continue;

        Param *p = param.FindById(hp);
        if(p->tag != 0) continue; // let rank test catch inconsistency

        e.tag  = alone;
        p->tag = alone;
        WriteJacobian(alone);
        if(!NewtonSolve()) {
            if(leftSegment) goto left_segment;
            // We don't do the rank test, so let's arbitrarily return
            // the DIDNT_CONVERGE result here.
            rankOk = true;
            // Failed to converge, bail out early
            goto didnt_converge;
        }
        alone++;
    }

    // Now write the Jacobian for what's left, and do a rank test; that
    // tells us if the system is inconsistently constrained.
    if(!WriteJacobian(0)) {
        return SolveResult::TOO_MANY_UNKNOWNS;
    }
    // Clear dof value in order to have indication when dof is actually not calculated
    if(dof != NULL) *dof = -1;
    // We are suppressing or allowing redundant, so we no need to catch unsolveable + redundant
    // Nor while the moves are walked, which only asks if it's solved, and how
    // many degrees of freedom it has after: as the test below says.
    rankOk = true;
    {
        // Whether it's consistent, as it was before it was solved, is only
        // asked if it can't be solved; so found then, from where it started,
        // and not before every solve, which a drag does again and again. But
        // found first when how near it is to losing rank is asked too, since
        // each time that's found it starts from where it was last found.
        bool testRank = !g->suppressDofCalculation && !g->allowRedundant && !jacobianByAD;
        std::vector<double> started;
        if(testRank && findConditioning) {
            rankOk = TestRank(dof);
            testRank = false;
        } else if(testRank) {
            started.reserve(param.n);
            for(const Param &p : param) started.push_back(p.val);
        }

        // And do the leftovers as one big system
        if(!NewtonSolve()) {
            if(testRank) {
                std::vector<double> got;
                got.reserve(param.n);
                size_t i = 0;
                for(Param &p : param) {
                    got.push_back(p.val);
                    p.val = started[i++];
                }
                tapeRan = false;
                rankOk = TestRank(dof);
                i = 0;
                for(Param &p : param) p.val = got[i++];
                tapeRan = false;
            }
            if(leftSegment) goto left_segment;
            goto didnt_converge;
        }
    }

    // Here we are want to calculate dof even when redundant is allowed, so just handle suppressing
    rankOk = (!g->suppressDofCalculation) ? TestRank(dof) : true;
    // Redundant only by what's locked against a drag that shapes a pose, it's
    // solved, and what's locked kept: the drag just can't change as much.
    if(!rankOk && RedundantOnlyByLocks(g)) rankOk = true;
    if(!rankOk) {
        if(andFindBad) FindWhichToRemoveToFixJacobian(g, bad, forceDofCheck);
    } else {
        MarkParamsFree(andFindFree);
    }
    // System solved correctly, so write the new values back in to the
    // main parameter table: with the points placed where they are.
    PutPlaced();
    // Or not placed, the bodies out of their shapes, which they're now in: to
    // be solved again with them placed, from here, as the solves after will
    // be.
    placeAgain = rankOk && !unshaped.empty() && PlacedInShape(unshaped);
    for(auto &p : param) {
        auto it = subMap.find(p.h);
        double val = it == subMap.end() ? p.val : it->second->val;

        Param *pp = SK.GetParam(p.h);
        pp->val = val;
        pp->known = true;
        pp->free  = p.free;
    }
    // As it is now, it can be solved again for another value of a parameter
    // solved alone, as long as nothing on a spline moves in segments.
    canSolveAgain = rankOk && segments.empty() && !andFindFree;
    lastSubstitution = subMap;
    againTo.clear();
    againFrom.clear();
    for(auto &p : param) {
        auto it = subMap.find(p.h);
        againTo.push_back(SK.GetParam(p.h));
        againFrom.push_back(it == subMap.end() ? &p : it->second);
    }
    solvedAt.clear();
    RememberSolved();
    return rankOk ? SolveResult::OKAY : SolveResult::REDUNDANT_OKAY;

left_segment:
    // Not solved yet, but where it got to, to go on from with the equations
    // written again for the segments that the places on splines are in now.
    PutPlaced();
    for(auto &p : param) {
        auto it = subMap.find(p.h);
        SK.GetParam(p.h)->val = (it == subMap.end()) ? p.val : it->second->val;
    }
    return SolveResult::OKAY;

didnt_converge:
    SK.constraint.ClearTags();
    // Not using range-for here because index is used in additional ways
    for(size_t i = 0; i < mat.eq.size(); i++) {
        if(fabs(mat.B.num[i]) > CONVERGE_TOLERANCE || IsReasonable(mat.B.num[i])) {
            // This constraint is unsatisfied.
            if(!mat.eq[i]->h.isFromConstraint()) continue;

            hConstraint hc = mat.eq[i]->h.constraint();
            ConstraintBase *c = SK.constraint.FindByIdNoOops(hc);
            if(!c) continue;
            // Don't double-show constraints that generated multiple
            // unsatisfied equations
            if(!c->tag) {
                bad->Add(&(c->h));
                c->tag = 1;
            }
        }
    }

    return rankOk ? SolveResult::DIDNT_CONVERGE : SolveResult::REDUNDANT_DIDNT_CONVERGE;
}

bool System::SolveAgain(Group *g, hParam changed, hEquation alone, double value, int *dof) {
    conditioning = NAN;
    if(!canSolveAgain) return false;
    canSolveAgain = false;
    Param *p = param.FindByIdNoOops(changed);
    Equation *e = eq.FindByIdNoOops(alone);
    // It must be one solved alone, by that equation, which the equations as
    // written read but don't solve for.
    if(!p || !e || p->tag == 0 || e->tag != p->tag) return false;
    // From where everything is now, as a solve would start; unless that's
    // where it was solved last, after where it was solved before, when it
    // starts as far again on from there, in proportion, as the solution
    // will likely be, along a move. Which Newton's method needs fewer
    // steps from.
    bool onFrom = (solvedAt.size() >= 2);
    size_t i = 0, at = 0;
    for(auto &q : param) {
        q.val = againTo[i]->val;
        if(onFrom && q.val != solvedAt.back()[i]) onFrom = false;
        if(&q == p) at = i;
        i++;
    }
    // Or, from where it was solved the last three times, on along the curve
    // through them, which is nearer again.
    size_t have = solvedAt.size();
    if(onFrom && have == 3) {
        double s0 = solvedAt[0][at], s1 = solvedAt[1][at], s2 = solvedAt[2][at], s = value;
        bool on = (s0 < s1 && s1 < s2 && s2 < s) || (s0 > s1 && s1 > s2 && s2 > s);
        if(on && fabs(s - s2) <= 2 * fabs(s2 - s1)) {
            double w0 = (s - s1) * (s - s2) / ((s0 - s1) * (s0 - s2)),
                   w1 = (s - s0) * (s - s2) / ((s1 - s0) * (s1 - s2)),
                   w2 = (s - s0) * (s - s1) / ((s2 - s0) * (s2 - s1));
            i = 0;
            for(auto &q : param) {
                if(q.tag == 0) {
                    q.val = w0 * solvedAt[0][i] + w1 * solvedAt[1][i] + w2 * solvedAt[2][i];
                }
                i++;
            }
            onFrom = false;
        }
    }
    if(onFrom) {
        double before = solvedAt[have - 2][at], last = solvedAt[have - 1][at];
        double ratio = (last == before) ? 0 : (value - last) / (last - before);
        if(ratio > 0 && ratio <= 2) {
            i = 0;
            for(auto &q : param) {
                if(q.tag == 0) q.val += ratio * (solvedAt[have - 1][i] - solvedAt[have - 2][i]);
                i++;
            }
        }
    }
    p->val = value;
    // With the equations on a tape, written once for all the steps.
    if(!tapeWritten) WriteTape();
    onTape = true;
    tapeRan = false;
    bool solved = NewtonSolve();
    // And as it would end: and if it's not as well, solved in full, to find
    // why.
    if(solved && !g->suppressDofCalculation && !g->allowRedundant) solved = TestRank(dof);
    onTape = false;
    if(!solved) return false;
    PutPlaced();
    i = 0;
    for(auto &q : param) {
        Param *pp = againTo[i];
        pp->val = againFrom[i]->val;
        pp->known = true;
        pp->free  = q.free;
        i++;
    }
    canSolveAgain = true;
    RememberSolved();
    return true;
}

void System::RememberSolved() {
    if(solvedAt.size() == 3) solvedAt.erase(solvedAt.begin());
    std::vector<double> at;
    at.reserve(againTo.size());
    for(const Param *q : againTo) at.push_back(q->val);
    solvedAt.push_back(std::move(at));
}

SolveResult System::SolveRank(Group *g, int *rank, int *dof, List<hConstraint> *bad,
                              bool andFindBad, bool andFindFree)
{
    WriteEquationsExceptFor(Constraint::NO_CONSTRAINT, g);

    // All params and equations are assigned to group zero.
    param.ClearTags();
    eq.ClearTags();

    // Now write the Jacobian, and do a rank test; that
    // tells us if the system is inconsistently constrained.
    if(!WriteJacobian(0)) {
        return SolveResult::TOO_MANY_UNKNOWNS;
    }

    bool rankOk = TestRank(dof, rank);
    if(!rankOk) {
        // When we are testing with redundant allowed, we don't want to have additional info
        // about redundants since this test is working only for single redundant constraint
        if(!g->suppressDofCalculation && !g->allowRedundant) {
            if(andFindBad) FindWhichToRemoveToFixJacobian(g, bad, true);
        }
    } else {
        MarkParamsFree(andFindFree);
    }
    return rankOk ? SolveResult::OKAY : SolveResult::REDUNDANT_OKAY;
}

void System::Clear() {
    entity.Clear();
    param.Clear();
    eq.Clear();
    dragged.clear();
    placed.clear();
    unshaped.clear();
    placeAgain = false;
    mat.A.num.setZero();
    mat.A.sym.setZero();
}

// Which parameters are free: each that the equations' Jacobian keeps its rank
// without, as found by writing it again without that parameter; which is just
// the Jacobian written once with its column taken out, and so found so, each
// the same, and at once. Then the last written again without it, so that the
// system's left as it was left before.
void System::MarkParamsFree(bool find) {
    if(!find || findingByRebuilding) {
        MarkParamsFreeByRebuilding(find);
        return;
    }
    std::vector<Param *> tested;
    for(auto &p : param) {
        p.free = false;
        if(p.tag == 0) tested.push_back(&p);
    }
    if(tested.empty()) return;
    if(!WriteJacobian(0) || mat.n != (int)tested.size()) {
        MarkParamsFreeByRebuilding(find);
        return;
    }
    EvalJacobian();
    Eigen::SparseMatrix<double> all = mat.A.num;
    const int rows = mat.m, last = (int)tested.size() - 1;
    std::vector<char> free(tested.size(), 0);
    const std::vector<char> none;
#pragma omp parallel for schedule(dynamic) if(last >= 8)
    for(int j = 0; j < last; j++) {
        free[j] = (RankOf(Without(all, none, j)) == rows);
    }
    for(int j = 0; j < last; j++) tested[j]->free = free[j];

    Param *p = tested[last];
    p->tag = VAR_DOF_TEST;
    WriteJacobian(0);
    EvalJacobian();
    int rank = CalculateRank();
    if(rank == mat.m) {
        p->free = true;
    }
    p->tag = 0;
}

void System::MarkParamsFreeByRebuilding(bool find) {
    // If requested, find all the free (unbound) variables. This might be
    // more than the number of degrees of freedom. Don't always do this,
    // because the display would get annoying and it's slow.
    for(auto &p : param) {
        p.free = false;

        if(find) {
            if(p.tag == 0) {
                p.tag = VAR_DOF_TEST;
                WriteJacobian(0);
                EvalJacobian();
                int rank = CalculateRank();
                if(rank == mat.m) {
                    p.free = true;
                }
                p.tag = 0;
            }
        }
    }
}

} // namespace SolveSpace
