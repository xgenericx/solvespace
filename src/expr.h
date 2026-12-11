//-----------------------------------------------------------------------------
// An expression in our symbolic algebra system, used to write, linearize,
// and solve our constraint equations.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#ifndef SOLVESPACE_EXPR_H
#define SOLVESPACE_EXPR_H

#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include "dsc.h"
#include "param.h"

namespace SolveSpace {

using SubstitutionMap = std::unordered_map<hParam, Param *, HandleHasher<hParam>>;

struct Folded;
class FoldedMemo;

class Expr {
public:

    enum class Op : uint32_t {
        // A parameter, by the hParam handle
        PARAM          =  0,
        // A parameter, by a pointer straight in to the param table (faster,
        // if we know that the param table won't move around)
        PARAM_PTR      =  1,

        // Operands
        CONSTANT       = 20,
        VARIABLE       = 21,

        // Binary ops
        PLUS           = 100,
        MINUS          = 101,
        TIMES          = 102,
        DIV            = 103,
        // The angle, in radians within (-pi, pi], of the point (b, a): of a
        // sine a and a cosine b, as atan2(a, b).
        ATAN2          = 111,
        // Unary ops
        NEGATE         = 104,
        SQRT           = 105,
        SQUARE         = 106,
        SIN            = 107,
        COS            = 108,
        ASIN           = 109,
        ACOS           = 110,
    };

    Op      op;
    // Where something working on many expressions keeps what it found of
    // this one, if anything, as it says; in what would otherwise be padding.
    mutable uint32_t mark = 0;
    Expr    *a;
    union {
        double  v;
        hParam  parh;
        Param  *parp;
        Expr    *b;
    };

    Expr() = default;
    Expr(double val) : op(Op::CONSTANT) { v = val; }

    static Expr *From(hParam p);
    static Expr *From(double v);

    Expr *AnyOp(Op op, Expr *b);
    inline Expr *Plus (Expr *b_) { return AnyOp(Op::PLUS,  b_); }
    inline Expr *Minus(Expr *b_) { return AnyOp(Op::MINUS, b_); }
    inline Expr *Times(Expr *b_) { return AnyOp(Op::TIMES, b_); }
    inline Expr *Div  (Expr *b_) { return AnyOp(Op::DIV,   b_); }
    inline Expr *Atan2(Expr *b_) { return AnyOp(Op::ATAN2, b_); }

    inline Expr *Negate() { return AnyOp(Op::NEGATE, NULL); }
    inline Expr *Sqrt  () { return AnyOp(Op::SQRT,   NULL); }
    inline Expr *Square() { return AnyOp(Op::SQUARE, NULL); }
    inline Expr *Sin   () { return AnyOp(Op::SIN,    NULL); }
    inline Expr *Cos   () { return AnyOp(Op::COS,    NULL); }
    inline Expr *ASin  () { return AnyOp(Op::ASIN,   NULL); }
    inline Expr *ACos  () { return AnyOp(Op::ACOS,   NULL); }

    Expr *PartialWrt(hParam p) const;
    double Eval() const;
    void ParamsUsedList(ParamSet *list) const;
    bool DependsOn(hParam p) const;
    static bool Tol(double a, double b);
    bool IsZeroConst() const;
    Expr *FoldConstants(bool allocCopy = true, size_t depth = std::numeric_limits<size_t>::max());
    void Substitute(const SubstitutionMap &subMap);

    static const hParam NO_PARAMS, MULTIPLE_PARAMS;
    hParam ReferencedParams(ParamList *pl) const;

    void ParamsToPointers();

    std::string Print() const;

    // number of child nodes: 0 (e.g. constant), 1 (sqrt), or 2 (+)
    int Children() const;
    // total number of nodes in the tree
    int Nodes() const;

    // Make a simple copy
    Expr *DeepCopy() const;
    // Make a copy, with the parameters (usually referenced by hParam)
    // resolved to pointers to the actual value. This speeds things up
    // considerably.
    Expr *DeepCopyWithParamsAsPointers(ParamList *firstTry,
                                       ParamList *thenTry,
                                       bool foldConstants = false) const;
    // The same, with constants folded; quicker, evaluating what's constant
    // without copying it first.
    // Each expression in it folded once, however many times it's used, if
    // given where to keep those, for as long as nothing they're of changes.
    Expr *DeepCopyFolded(ParamList *firstTry, ParamList *thenTry,
                         FoldedMemo *memo = NULL) const;

    static Expr *Parse(const std::string &input, std::string *error);
    static Expr *From(const std::string &input, bool popUpError);
};

// An equation's derivatives with respect to each of its parameters, folded:
// each just the expression that writing it out with PartialWrt and then
// folding it with FoldConstants makes, node for node, so evaluated to the very
// same values; but made without writing out, for each parameter, the
// derivatives of all the parts of it that don't depend on that parameter,
// which come to the same for every such parameter and are made once, nor of
// any part used again, each made once for each parameter. Of an equation
// already folded, with no more than 64 parameters.
class ExprPartials {
public:
    static const int MOST_PARAMS = 64;
    // Its parameters, in the order first come to; false if there are more.
    bool Of(const Expr *f);
    const std::vector<hParam> &Params() const { return params; }
    // With respect to the k-th of them.
    Expr *Wrt(int k);
    // Forgotten, as must be done once the expressions it's of may be gone.
    void Clear();

private:
    // What's found of each part: which parameters it depends on, of which
    // equation; and its derivative with respect to none of them, and to which
    // of them, if found. Each part marked with where it's kept.
    struct Slot {
        const Expr  *e;
        uint64_t    mask;
        uint32_t    maskOf, ofThisOf;
        Expr        *none, *ofThis;
    };
    Slot *SlotOf(const Expr *e);
    uint64_t Mask(const Expr *e);
    Expr *D(const Expr *e);
    Expr *Made(const Expr *e);
    int ParamIndex(hParam h);

    const Expr                                  *f = NULL;
    int                                         k = -1;
    // Which equation, and which derivative of it, is being found.
    uint32_t                                    equation = 0, derivative = 0;
    std::vector<hParam>                         params;
    std::vector<Slot>                           slots;
};

// Expressions written out as a list of operations, each on the results of
// those before it, and each only once, however many of the expressions share
// it, as an expression's derivatives do, with each other and with it: so all
// of them are evaluated at once, far quicker than each by itself, but to just
// the same values.
class ExprTape {
public:
    void Clear();
    // Where its value will be.
    int Add(const Expr *e);
    // Evaluate them all.
    void Run();
    double Value(int at) const { return value[at]; }
    size_t Size() const { return code.size(); }

private:
    struct Step {
        Expr::Op        op;
        int             a, b;
        double          v;
        const double   *p;
        uint32_t        h;
    };
    struct Key {
        Expr::Op        op;
        int             a, b;
        uint64_t        bits;
        bool operator==(const Key &o) const {
            return op == o.op && a == o.a && b == o.b && bits == o.bits;
        }
    };
    struct KeyHash {
        size_t operator()(const Key &k) const {
            uint64_t x = (uint64_t)k.op * 0x9E3779B97F4A7C15ull;
            x ^= (uint64_t)(uint32_t)k.a + 0x7F4A7C159E3779B9ull + (x << 6) + (x >> 2);
            x ^= (uint64_t)(uint32_t)k.b + 0x9E3779B97F4A7C15ull + (x << 6) + (x >> 2);
            x ^= k.bits + 0x7F4A7C159E3779B9ull + (x << 6) + (x >> 2);
            return (size_t)x;
        }
    };
    std::vector<Step>                           code;
    std::vector<double>                         value;
    std::unordered_map<const Expr *, int>       added;
    std::unordered_map<Key, int, KeyHash>       same;
};

// Equations written out as lists of operations, a row each, to find each
// one's derivatives with respect to all of its parameters at once, by going
// back over it from its value, rather than by writing out an expression for
// each derivative and evaluating those: which is most of the time it takes to
// write and solve a system, again and again. The same derivatives, but for
// the last bits.
class ExprJacobian {
public:
    struct Entry {
        int     row, col;
        double  value;
    };
    void Clear();
    // An equation, as the next row; with each of its parameters' columns, or
    // -1 for one that's not solved for.
    void AddRow(const Expr *e, const std::function<int(const Param *)> &columnOf);
    // Its derivatives where the parameters are now, but those that are zero.
    void Evaluate(std::vector<Entry> *entries);

private:
    struct Step {
        Expr::Op        op;
        int             a, b;
        double          v;
        const double   *p;
    };
    struct Row {
        int             start, end;
        // Its parameters: where each one's value is, its column, and which
        // of the steps are it.
        int             firstParam, params;
    };
    struct RowParam {
        const Param    *param;
        int             col;
    };
    int Write(const Expr *e, Row *row);
    std::vector<Step>       code;
    std::vector<int>        paramOf;
    std::vector<Row>        rows;
    std::vector<RowParam>   rowParams;
    std::vector<double>     value, adjoint, derivative;
};

// An expression folded: a copy, or just its value, if it's constant.
struct Folded {
    Expr   *e;
    bool    constant;
    double  v;
};

// What each expression folded to, of those folded, for as long as nothing
// they're of changes: each marked with where it's kept, so found again
// without looking for it.
class FoldedMemo {
public:
    const Folded *Find(const Expr *e) const {
        uint32_t m = e->mark;
        if(m > 0 && m <= kept.size() && kept[m - 1].first == e) return &kept[m - 1].second;
        return NULL;
    }
    void Keep(const Expr *e, const Folded &f) {
        kept.push_back({ e, f });
        e->mark = (uint32_t)kept.size();
    }
    void Reserve(size_t n) { kept.reserve(n); }

private:
    std::vector<std::pair<const Expr *, Folded>> kept;
};

class ExprVector {
public:
    Expr *x, *y, *z;

    static ExprVector From(Expr *x, Expr *y, Expr *z);
    static ExprVector From(Vector vn);
    static ExprVector From(hParam x, hParam y, hParam z);
    static ExprVector From(double x, double y, double z);

    ExprVector Plus(ExprVector b) const;
    ExprVector Minus(ExprVector b) const;
    Expr *Dot(ExprVector b) const;
    ExprVector Cross(ExprVector b) const;
    ExprVector ScaledBy(Expr *s) const;
    ExprVector WithMagnitude(Expr *s) const;
    Expr *Magnitude() const;

    Vector Eval() const;
};

class ExprQuaternion {
public:
    Expr *w, *vx, *vy, *vz;

    static ExprQuaternion From(Expr *w, Expr *vx, Expr *vy, Expr *vz);
    static ExprQuaternion From(Quaternion qn);
    static ExprQuaternion From(hParam w, hParam vx, hParam vy, hParam vz);

    ExprVector RotationU() const;
    ExprVector RotationV() const;
    ExprVector RotationN() const;

    ExprVector Rotate(ExprVector p) const;
    ExprQuaternion Times(ExprQuaternion b) const;

    Expr *Magnitude() const;
};

} // namespace SolveSpace

#endif
