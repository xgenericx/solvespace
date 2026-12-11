//-----------------------------------------------------------------------------
// The symbolic algebra system used to write our constraint equations;
// routines to build expressions in software or from a user-provided string,
// and to compute the partial derivatives that we'll use when write our
// Jacobian matrix.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

static inline Expr *AllocExpr() {
    return (Expr *)Platform::AllocTemporary(sizeof(Expr));
}

ExprVector ExprVector::From(Expr *x, Expr *y, Expr *z) {
    ExprVector r = { x, y, z};
    return r;
}

ExprVector ExprVector::From(Vector vn) {
    ExprVector ve;
    ve.x = Expr::From(vn.x);
    ve.y = Expr::From(vn.y);
    ve.z = Expr::From(vn.z);
    return ve;
}

ExprVector ExprVector::From(hParam x, hParam y, hParam z) {
    ExprVector ve;
    ve.x = Expr::From(x);
    ve.y = Expr::From(y);
    ve.z = Expr::From(z);
    return ve;
}

ExprVector ExprVector::From(double x, double y, double z) {
    ExprVector ve;
    ve.x = Expr::From(x);
    ve.y = Expr::From(y);
    ve.z = Expr::From(z);
    return ve;
}

ExprVector ExprVector::Minus(ExprVector b) const {
    ExprVector r;
    r.x = x->Minus(b.x);
    r.y = y->Minus(b.y);
    r.z = z->Minus(b.z);
    return r;
}

ExprVector ExprVector::Plus(ExprVector b) const {
    ExprVector r;
    r.x = x->Plus(b.x);
    r.y = y->Plus(b.y);
    r.z = z->Plus(b.z);
    return r;
}

Expr *ExprVector::Dot(ExprVector b) const {
    Expr *r;
    r =         x->Times(b.x);
    r = r->Plus(y->Times(b.y));
    r = r->Plus(z->Times(b.z));
    return r;
}

ExprVector ExprVector::Cross(ExprVector b) const {
    ExprVector r;
    r.x = (y->Times(b.z))->Minus(z->Times(b.y));
    r.y = (z->Times(b.x))->Minus(x->Times(b.z));
    r.z = (x->Times(b.y))->Minus(y->Times(b.x));
    return r;
}

ExprVector ExprVector::ScaledBy(Expr *s) const {
    ExprVector r;
    r.x = x->Times(s);
    r.y = y->Times(s);
    r.z = z->Times(s);
    return r;
}

ExprVector ExprVector::WithMagnitude(Expr *s) const {
    Expr *m = Magnitude();
    return ScaledBy(s->Div(m));
}

Expr *ExprVector::Magnitude() const {
    Expr *r;
    r =         x->Square();
    r = r->Plus(y->Square());
    r = r->Plus(z->Square());
    return r->Sqrt();
}

Vector ExprVector::Eval() const {
    Vector r;
    r.x = x->Eval();
    r.y = y->Eval();
    r.z = z->Eval();
    return r;
}

ExprQuaternion ExprQuaternion::From(hParam w, hParam vx, hParam vy, hParam vz) {
    ExprQuaternion q;
    q.w  = Expr::From(w);
    q.vx = Expr::From(vx);
    q.vy = Expr::From(vy);
    q.vz = Expr::From(vz);
    return q;
}

ExprQuaternion ExprQuaternion::From(Expr *w, Expr *vx, Expr *vy, Expr *vz)
{
    ExprQuaternion q;
    q.w = w;
    q.vx = vx;
    q.vy = vy;
    q.vz = vz;
    return q;
}

ExprQuaternion ExprQuaternion::From(Quaternion qn) {
    ExprQuaternion qe;
    qe.w = Expr::From(qn.w);
    qe.vx = Expr::From(qn.vx);
    qe.vy = Expr::From(qn.vy);
    qe.vz = Expr::From(qn.vz);
    return qe;
}

ExprVector ExprQuaternion::RotationU() const {
    ExprVector u;
    Expr *two = Expr::From(2);

    u.x = w->Square();
    u.x = (u.x)->Plus(vx->Square());
    u.x = (u.x)->Minus(vy->Square());
    u.x = (u.x)->Minus(vz->Square());

    u.y = two->Times(w->Times(vz));
    u.y = (u.y)->Plus(two->Times(vx->Times(vy)));

    u.z = two->Times(vx->Times(vz));
    u.z = (u.z)->Minus(two->Times(w->Times(vy)));

    return u;
}

ExprVector ExprQuaternion::RotationV() const {
    ExprVector v;
    Expr *two = Expr::From(2);

    v.x = two->Times(vx->Times(vy));
    v.x = (v.x)->Minus(two->Times(w->Times(vz)));

    v.y = w->Square();
    v.y = (v.y)->Minus(vx->Square());
    v.y = (v.y)->Plus(vy->Square());
    v.y = (v.y)->Minus(vz->Square());

    v.z = two->Times(w->Times(vx));
    v.z = (v.z)->Plus(two->Times(vy->Times(vz)));

    return v;
}

ExprVector ExprQuaternion::RotationN() const {
    ExprVector n;
    Expr *two = Expr::From(2);

    n.x =              two->Times( w->Times(vy));
    n.x = (n.x)->Plus (two->Times(vx->Times(vz)));

    n.y =              two->Times(vy->Times(vz));
    n.y = (n.y)->Minus(two->Times( w->Times(vx)));

    n.z =               w->Square();
    n.z = (n.z)->Minus(vx->Square());
    n.z = (n.z)->Minus(vy->Square());
    n.z = (n.z)->Plus (vz->Square());

    return n;
}

ExprVector ExprQuaternion::Rotate(ExprVector p) const {
    // Express the point in the new basis
    return (RotationU().ScaledBy(p.x)).Plus(
            RotationV().ScaledBy(p.y)).Plus(
            RotationN().ScaledBy(p.z));
}

ExprQuaternion ExprQuaternion::Times(ExprQuaternion b) const {
    Expr *sa = w, *sb = b.w;
    ExprVector va = { vx, vy, vz };
    ExprVector vb = { b.vx, b.vy, b.vz };

    ExprQuaternion r;
    r.w = (sa->Times(sb))->Minus(va.Dot(vb));
    ExprVector vr = vb.ScaledBy(sa).Plus(
                    va.ScaledBy(sb).Plus(
                    va.Cross(vb)));
    r.vx = vr.x;
    r.vy = vr.y;
    r.vz = vr.z;
    return r;
}

Expr *ExprQuaternion::Magnitude() const {
    return ((w ->Square())->Plus(
            (vx->Square())->Plus(
            (vy->Square())->Plus(
            (vz->Square())))))->Sqrt();
}


Expr *Expr::From(hParam p) {
    Expr *r = AllocExpr();
    r->op = Op::PARAM;
    r->parh = p;
    return r;
}

Expr *Expr::From(double v) {
    // Statically allocate common constants.
    // Note: this is only valid because AllocExpr() uses AllocTemporary(),
    // and Expr* is never explicitly freed.

    if(v == 0.0) {
        static Expr zero(0.0);
        return &zero;
    }

    if(v == 1.0) {
        static Expr one(1.0);
        return &one;
    }

    if(v == -1.0) {
        static Expr mone(-1.0);
        return &mone;
    }

    if(v == 0.5) {
        static Expr half(0.5);
        return &half;
    }

    if(v == -0.5) {
        static Expr mhalf(-0.5);
        return &mhalf;
    }

    Expr *r = AllocExpr();
    r->op = Op::CONSTANT;
    r->v = v;
    return r;
}

Expr *Expr::AnyOp(Op newOp, Expr *b) {
    Expr *r = AllocExpr();
    r->op = newOp;
    r->a = this;
    r->b = b;
    return r;
}

int Expr::Children() const {
    switch(op) {
        case Op::PARAM:
        case Op::PARAM_PTR:
        case Op::CONSTANT:
        case Op::VARIABLE:
            return 0;

        case Op::PLUS:
        case Op::MINUS:
        case Op::TIMES:
        case Op::DIV:
        case Op::ATAN2:
            return 2;

        case Op::NEGATE:
        case Op::SQRT:
        case Op::SQUARE:
        case Op::SIN:
        case Op::COS:
        case Op::ASIN:
        case Op::ACOS:
            return 1;
    }
    ssassert(false, "Unexpected operation");
}

int Expr::Nodes() const {
    switch(Children()) {
        case 0: return 1;
        case 1: return 1 + a->Nodes();
        case 2: return 1 + a->Nodes() + b->Nodes();
        default: ssassert(false, "Unexpected children count");
    }
}

Expr *Expr::DeepCopy() const {
    Expr *n = AllocExpr();
    *n = *this;
    int c = n->Children();
    if(c > 0) n->a = a->DeepCopy();
    if(c > 1) n->b = b->DeepCopy();
    return n;
}

// As DeepCopyWithParamsAsPointers, folding constants, to just the same; but
// what's constant is evaluated as it's come to, without a copy of each of
// the expressions that are, which in an equation can be most of it: as of a
// workplane, or of anything else of another group, all known.
static Folded CopyFoldedOnce(const Expr *e, ParamList *firstTry, ParamList *thenTry,
                             FoldedMemo *memo);
static Folded CopyFolded(const Expr *e, ParamList *firstTry, ParamList *thenTry,
                         FoldedMemo *memo) {
    // An expression used again, as many are, in the one equation and in
    // others, is folded once: its copy used again.
    if(const Folded *found = memo->Find(e)) return *found;
    Folded f = CopyFoldedOnce(e, firstTry, thenTry, memo);
    memo->Keep(e, f);
    return f;
}

static Folded CopyFoldedOnce(const Expr *e, ParamList *firstTry, ParamList *thenTry,
                             FoldedMemo *memo) {
    typedef Expr::Op Op;
    auto node = [](const Expr *of) {
        Expr *n = AllocExpr();
        *n = *of;
        return n;
    };
    auto constant = [](const Folded &f) {
        if(!f.constant) return f.e;
        Expr *n = AllocExpr();
        n->op = Op::CONSTANT;
        n->v = f.v;
        return n;
    };
    switch(e->op) {
        case Op::PARAM: {
            Param *p = firstTry->FindByIdNoOops(e->parh);
            if(!p) p = thenTry->FindById(e->parh);
            if(p->known) return { NULL, true, p->val };
            Expr *n = AllocExpr();
            n->op = Op::PARAM_PTR;
            n->parp = p;
            return { n, false, 0 };
        }
        case Op::CONSTANT:
            return { NULL, true, e->v };
        case Op::PARAM_PTR:
        case Op::VARIABLE:
            return { node(e), false, 0 };

        case Op::PLUS:
        case Op::MINUS:
        case Op::TIMES:
        case Op::DIV:
        case Op::ATAN2: {
            Folded a = CopyFolded(e->a, firstTry, thenTry, memo),
                   b = CopyFolded(e->b, firstTry, thenTry, memo);
            if(a.constant && b.constant) {
                double v;
                switch(e->op) {
                    case Op::PLUS:  v = a.v + b.v; break;
                    case Op::MINUS: v = a.v - b.v; break;
                    case Op::TIMES: v = a.v * b.v; break;
                    case Op::ATAN2: v = atan2(a.v, b.v); break;
                    default:        v = a.v / b.v; break;
                }
                return { NULL, true, v };
            }
            if(e->op == Op::PLUS && b.constant && Expr::Tol(b.v, 0)) return a;
            if(e->op == Op::PLUS && a.constant && Expr::Tol(a.v, 0)) return b;
            if(e->op == Op::TIMES && b.constant && Expr::Tol(b.v, 1)) return a;
            if(e->op == Op::TIMES && a.constant && Expr::Tol(a.v, 1)) return b;
            if(e->op == Op::TIMES && b.constant && Expr::Tol(b.v, 0)) return { NULL, true, 0 };
            if(e->op == Op::TIMES && a.constant && Expr::Tol(a.v, 0)) return { NULL, true, 0 };
            Expr *n = node(e);
            n->a = constant(a);
            n->b = constant(b);
            return { n, false, 0 };
        }

        case Op::NEGATE:
        case Op::SQRT:
        case Op::SQUARE:
        case Op::SIN:
        case Op::COS:
        case Op::ASIN:
        case Op::ACOS: {
            Folded a = CopyFolded(e->a, firstTry, thenTry, memo);
            if(a.constant) {
                double v;
                switch(e->op) {
                    case Op::NEGATE: v = -a.v; break;
                    case Op::SQRT:   v = sqrt(a.v); break;
                    case Op::SQUARE: v = a.v * a.v; break;
                    case Op::SIN:    v = sin(a.v); break;
                    case Op::COS:    v = cos(a.v); break;
                    case Op::ASIN:   v = asin(a.v); break;
                    default:         v = acos(a.v); break;
                }
                return { NULL, true, v };
            }
            Expr *n = node(e);
            n->a = a.e;
            return { n, false, 0 };
        }
    }
    ssassert(false, "Unexpected operation");
}

Expr *Expr::DeepCopyFolded(ParamList *firstTry, ParamList *thenTry,
                           FoldedMemo *memo) const {
    FoldedMemo own;
    Folded f = CopyFolded(this, firstTry, thenTry, memo ? memo : &own);
    if(!f.constant) return f.e;
    Expr *n = AllocExpr();
    n->op = Op::CONSTANT;
    n->v = f.v;
    return n;
}

Expr *Expr::DeepCopyWithParamsAsPointers(ParamList *firstTry, ParamList *thenTry,
                                         bool foldConstants) const {
    Expr *n = AllocExpr();
    if(op == Op::PARAM) {
        // A param that is referenced by its hParam gets rewritten to go
        // straight in to the parameter table with a pointer, or simply
        // into a constant if it's already known.
        Param *p = firstTry->FindByIdNoOops(parh);
        if(!p) p = thenTry->FindById(parh);
        if(p->known) {
            n->op = Op::CONSTANT;
            n->v = p->val;
        } else {
            n->op = Op::PARAM_PTR;
            n->parp = p;
        }
        return n;
    }

    *n = *this;
    int c = n->Children();
    if(c > 0) {
        n->a = a->DeepCopyWithParamsAsPointers(firstTry, thenTry, foldConstants);
        bool hasConstants = n->a->op == Op::CONSTANT;
        if(c > 1) {
            n->b = b->DeepCopyWithParamsAsPointers(firstTry, thenTry, foldConstants);
            hasConstants |= n->b->op == Op::CONSTANT;
        }
        if(hasConstants && foldConstants) {
            n = n->FoldConstants(false, 0);
        }
    }
    return n;
}

double Expr::Eval() const {
    switch(op) {
        case Op::PARAM:         return SK.GetParam(parh)->val;
        case Op::PARAM_PTR:     return parp->val;

        case Op::CONSTANT:      return v;
        case Op::VARIABLE:      ssassert(false, "Not supported yet");

        case Op::PLUS:          return a->Eval() + b->Eval();
        case Op::MINUS:         return a->Eval() - b->Eval();
        case Op::TIMES:         return a->Eval() * b->Eval();
        case Op::DIV:           return a->Eval() / b->Eval();
        case Op::ATAN2:         return atan2(a->Eval(), b->Eval());

        case Op::NEGATE:        return -(a->Eval());
        case Op::SQRT:          return sqrt(a->Eval());
        case Op::SQUARE:        { double r = a->Eval(); return r*r; }
        case Op::SIN:           return sin(a->Eval());
        case Op::COS:           return cos(a->Eval());
        case Op::ACOS:          return acos(a->Eval());
        case Op::ASIN:          return asin(a->Eval());
    }
    ssassert(false, "Unexpected operation");
}

Expr *Expr::PartialWrt(hParam p) const {
    Expr *da, *db;

    switch(op) {
        case Op::PARAM_PTR: return From(p == parp->h ? 1 : 0);
        case Op::PARAM:     return From(p == parh ? 1 : 0);

        case Op::CONSTANT:  return From(0.0);
        case Op::VARIABLE:  ssassert(false, "Not supported yet");

        case Op::PLUS:      return (a->PartialWrt(p))->Plus(b->PartialWrt(p));
        case Op::MINUS:     return (a->PartialWrt(p))->Minus(b->PartialWrt(p));

        case Op::TIMES:
            da = a->PartialWrt(p);
            db = b->PartialWrt(p);
            return (a->Times(db))->Plus(b->Times(da));

        case Op::DIV:
            da = a->PartialWrt(p);
            db = b->PartialWrt(p);
            return ((da->Times(b))->Minus(a->Times(db)))->Div(b->Square());

        case Op::ATAN2:
            da = a->PartialWrt(p);
            db = b->PartialWrt(p);
            return ((b->Times(da))->Minus(a->Times(db)))->Div(
                (a->Square())->Plus(b->Square()));

        case Op::SQRT:
            return (From(0.5)->Div(a->Sqrt()))->Times(a->PartialWrt(p));

        case Op::SQUARE:
            return (From(2.0)->Times(a))->Times(a->PartialWrt(p));

        case Op::NEGATE:    return (a->PartialWrt(p))->Negate();
        case Op::SIN:       return (a->Cos())->Times(a->PartialWrt(p));
        case Op::COS:       return ((a->Sin())->Times(a->PartialWrt(p)))->Negate();

        case Op::ASIN:
            return (From(1)->Div((From(1)->Minus(a->Square()))->Sqrt()))
                        ->Times(a->PartialWrt(p));
        case Op::ACOS:
            return (From(-1)->Div((From(1)->Minus(a->Square()))->Sqrt()))
                        ->Times(a->PartialWrt(p));
    }
    ssassert(false, "Unexpected operation");
}

void Expr::ParamsUsedList(ParamSet *list) const {
    if(op == Op::PARAM || op == Op::PARAM_PTR) {
        // leaf: just add ourselves if we aren't already there
        hParam param = (op == Op::PARAM) ? parh : parp->h;
        list->insert(param);
        return;
    }

    int c = Children();
    if(c >= 1) {
        a->ParamsUsedList(list);
        if(c >= 2) b->ParamsUsedList(list);
    }
}

bool Expr::DependsOn(hParam p) const {
    if(op == Op::PARAM)     return (parh    == p);
    if(op == Op::PARAM_PTR) return (parp->h == p);

    int c = Children();
    if(c == 1)          return a->DependsOn(p);
    if(c == 2)          return a->DependsOn(p) || b->DependsOn(p);
    return false;
}

bool Expr::Tol(double a, double b) {
    return fabs(a - b) < 0.001;
}

bool Expr::IsZeroConst() const {
    return op == Op::CONSTANT && EXACT(v == 0.0);
}

Expr *Expr::FoldConstants(bool allocCopy, size_t depth) {
    Expr *n;
    
    if(!allocCopy) {
        n = this;
    } else {
        n = AllocExpr();
        *n = *this;
    }

    switch(op) {
        case Op::PARAM_PTR:
        case Op::PARAM:
        case Op::CONSTANT:
        case Op::VARIABLE:
            break;

        case Op::MINUS:
        case Op::TIMES:
        case Op::DIV:
        case Op::PLUS:
        case Op::ATAN2:
            if(depth > 0) {
                n->a = a->FoldConstants(allocCopy, depth - 1);
                n->b = b->FoldConstants(allocCopy, depth - 1);
            }
    
            // If both ops are known, then we can evaluate immediately
            if(n->a->op == Op::CONSTANT && n->b->op == Op::CONSTANT) {
                double nv = n->Eval();
                n->op = Op::CONSTANT;
                n->v = nv;
                break;
            }
            // x + 0 = 0 + x = x
            if(op == Op::PLUS && n->b->op == Op::CONSTANT && Tol(n->b->v, 0)) {
                *n = *(n->a); break;
            }
            if(op == Op::PLUS && n->a->op == Op::CONSTANT && Tol(n->a->v, 0)) {
                *n = *(n->b); break;
            }
            // 1*x = x*1 = x
            if(op == Op::TIMES && n->b->op == Op::CONSTANT && Tol(n->b->v, 1)) {
                *n = *(n->a); break;
            }
            if(op == Op::TIMES && n->a->op == Op::CONSTANT && Tol(n->a->v, 1)) {
                *n = *(n->b); break;
            }
            // 0*x = x*0 = 0
            if(op == Op::TIMES && n->b->op == Op::CONSTANT && Tol(n->b->v, 0)) {
                n->op = Op::CONSTANT; n->v = 0; break;
            }
            if(op == Op::TIMES && n->a->op == Op::CONSTANT && Tol(n->a->v, 0)) {
                n->op = Op::CONSTANT; n->v = 0; break;
            }

            break;

        case Op::SQRT:
        case Op::SQUARE:
        case Op::NEGATE:
        case Op::SIN:
        case Op::COS:
        case Op::ASIN:
        case Op::ACOS:
            if(depth > 0) {
                n->a = a->FoldConstants(allocCopy, depth - 1);
            }

            if(n->a->op == Op::CONSTANT) {
                double nv = n->Eval();
                n->op = Op::CONSTANT;
                n->v = nv;
            }
            break;
    }
    return n;
}

void Expr::Substitute(const SubstitutionMap &subMap) {
    ssassert(op != Op::PARAM_PTR, "Expected an expression that refer to params via handles");

    if(op == Op::PARAM) {
        auto it = subMap.find(parh);
        if(it != subMap.end()) {
            parh = it->second->h;
        }
    } else {
        int c = Children();
        if(c >= 1) {
            a->Substitute(subMap);
            if(c >= 2) b->Substitute(subMap);
        }
    }
}

//-----------------------------------------------------------------------------
// If the expression references only one parameter that appears in pl, then
// return that parameter. If no param is referenced, then return NO_PARAMS.
// If multiple params are referenced, then return MULTIPLE_PARAMS.
//-----------------------------------------------------------------------------
const hParam Expr::NO_PARAMS       = { 0 };
const hParam Expr::MULTIPLE_PARAMS = { std::numeric_limits<decltype(hParam::v)>::max() };
hParam Expr::ReferencedParams(ParamList *pl) const {
    if(op == Op::PARAM) {
        if(pl->FindByIdNoOops(parh)) {
            return parh;
        } else {
            return NO_PARAMS;
        }
    }
    ssassert(op != Op::PARAM_PTR, "Expected an expression that refer to params via handles");

    int c = Children();
    if(c == 0) {
        return NO_PARAMS;
    } else if(c == 1) {
        return a->ReferencedParams(pl);
    } else if(c == 2) {
        hParam pa, pb;
        pa = a->ReferencedParams(pl);
        pb = b->ReferencedParams(pl);
        if(pa == NO_PARAMS) {
            return pb;
        } else if(pb == NO_PARAMS) {
            return pa;
        } else if(pa == pb) {
            return pa; // either, doesn't matter
        } else {
            return MULTIPLE_PARAMS;
        }
    } else ssassert(false, "Unexpected children count");
}


//-----------------------------------------------------------------------------
// Routines to pretty-print an expression. Mostly for debugging.
//-----------------------------------------------------------------------------

std::string Expr::Print() const {
    char c;
    switch(op) {
        case Op::PARAM:     return ssprintf("param(%08x)", parh.v);
        case Op::PARAM_PTR: return ssprintf("param(p%08x)", parp->h.v);

        case Op::CONSTANT:  return ssprintf("%.3f", v);
        case Op::VARIABLE:  return "(var)";

        case Op::PLUS:      c = '+'; goto p;
        case Op::MINUS:     c = '-'; goto p;
        case Op::TIMES:     c = '*'; goto p;
        case Op::DIV:       c = '/'; goto p;
        case Op::ATAN2:     return "(atan2 " + a->Print() + " " + b->Print() + ")";
p:
            return "(" + a->Print() + " " + c + " " + b->Print() + ")";
            break;

        case Op::NEGATE:    return "(- " + a->Print() + ")";
        case Op::SQRT:      return "(sqrt " + a->Print() + ")";
        case Op::SQUARE:    return "(square " + a->Print() + ")";
        case Op::SIN:       return "(sin " + a->Print() + ")";
        case Op::COS:       return "(cos " + a->Print() + ")";
        case Op::ASIN:      return "(asin " + a->Print() + ")";
        case Op::ACOS:      return "(acos " + a->Print() + ")";
    }
    ssassert(false, "Unexpected operation");
}


//-----------------------------------------------------------------------------
// A parser; convert a string to an expression. Infix notation, with the
// usual shift/reduce approach. I had great hopes for user-entered eq
// constraints, but those don't seem very useful, so right now this is just
// to provide calculator type functionality wherever numbers are entered.
//-----------------------------------------------------------------------------

class ExprParser {
public:
    enum class TokenType {
        ERROR = 0,

        PAREN_LEFT,
        PAREN_RIGHT,
        BINARY_OP,
        UNARY_OP,
        OPERAND,

        END,
    };

    class Token {
    public:
        TokenType  type;
        Expr      *expr;

        static Token From(TokenType type = TokenType::ERROR, Expr *expr = NULL);
        static Token From(TokenType type, Expr::Op op);
        bool IsError() const { return type == TokenType::ERROR; }
    };

    std::string::const_iterator it, end;
    std::vector<Token> stack;

    char ReadChar();
    char PeekChar();

    std::string ReadWord();
    void SkipSpace();

    Token PopOperator(std::string *error);
    Token PopOperand(std::string *error);

    int Precedence(Token token);
    Token LexNumber(std::string *error);
    Token Lex(std::string *error);
    bool Reduce(std::string *error);
    bool Parse(std::string *error, size_t reduceUntil = 0);

    static Expr *Parse(const std::string &input, std::string *error);
};

ExprParser::Token ExprParser::Token::From(TokenType type, Expr *expr) {
    Token t;
    t.type = type;
    t.expr = expr;
    return t;
}

ExprParser::Token ExprParser::Token::From(TokenType type, Expr::Op op) {
    Token t;
    t.type = type;
    t.expr = AllocExpr();
    t.expr->op = op;
    return t;
}

char ExprParser::ReadChar() {
    return *it++;
}

char ExprParser::PeekChar() {
    if(it == end) {
        return '\0';
    } else {
        return *it;
    }
}

std::string ExprParser::ReadWord() {
    std::string s;

    while(char c = PeekChar()) {
        if(!isalnum(c)) break;
        s.push_back(ReadChar());
    }

    return s;
}

void ExprParser::SkipSpace() {
    while(char c = PeekChar()) {
        if(!isspace(c)) break;
        ReadChar();
    }
}

ExprParser::Token ExprParser::LexNumber(std::string *error) {
    std::string s;

    while(char c = PeekChar()) {
        if(!((c >= '0' && c <= '9') || c == 'e' || c == 'E' || c == '.' || c == '_')) break;
        if(c == '_') {
            ReadChar();
            continue;
        }
        s.push_back(ReadChar());
    }

    char *endptr;
    double d = strtod(s.c_str(), &endptr);

    Token t = Token::From();
    if(endptr == s.c_str() + s.size()) {
        t = Token::From(TokenType::OPERAND, Expr::Op::CONSTANT);
        t.expr->v = d;
    } else {
        *error = "'" + s + "' is not a valid number";
    }
    return t;
}

ExprParser::Token ExprParser::Lex(std::string *error) {
    SkipSpace();

    Token t = Token::From();
    char c = PeekChar();
    if(isupper(c)) {
        std::string n = ReadWord();
        t = Token::From(TokenType::OPERAND, Expr::Op::VARIABLE);
    } else if(isalpha(c)) {
        std::string s = ReadWord();
        if(s == "sqrt") {
            t = Token::From(TokenType::UNARY_OP, Expr::Op::SQRT);
        } else if(s == "square") {
            t = Token::From(TokenType::UNARY_OP, Expr::Op::SQUARE);
        } else if(s == "sin") {
            t = Token::From(TokenType::UNARY_OP, Expr::Op::SIN);
        } else if(s == "cos") {
            t = Token::From(TokenType::UNARY_OP, Expr::Op::COS);
        } else if(s == "asin") {
            t = Token::From(TokenType::UNARY_OP, Expr::Op::ASIN);
        } else if(s == "acos") {
            t = Token::From(TokenType::UNARY_OP, Expr::Op::ACOS);
        } else if(s == "pi") {
            t = Token::From(TokenType::OPERAND, Expr::Op::CONSTANT);
            t.expr->v = PI;
        } else {
            *error = "'" + s + "' is not a valid variable, function or constant";
        }
    } else if(isdigit(c) || c == '.') {
        return LexNumber(error);
    } else if(ispunct(c)) {
        ReadChar();
        if(c == '+') {
            t = Token::From(TokenType::BINARY_OP, Expr::Op::PLUS);
        } else if(c == '-') {
            t = Token::From(TokenType::BINARY_OP, Expr::Op::MINUS);
        } else if(c == '*') {
            t = Token::From(TokenType::BINARY_OP, Expr::Op::TIMES);
        } else if(c == '/') {
            t = Token::From(TokenType::BINARY_OP, Expr::Op::DIV);
        } else if(c == '(') {
            t = Token::From(TokenType::PAREN_LEFT);
        } else if(c == ')') {
            t = Token::From(TokenType::PAREN_RIGHT);
        } else {
            *error = "'" + std::string(1, c) + "' is not a valid operator";
        }
    } else if(c == '\0') {
        t = Token::From(TokenType::END);
    } else {
        *error = "Unexpected character '" + std::string(1, c) + "'";
    }

    return t;
}

ExprParser::Token ExprParser::PopOperand(std::string *error) {
    Token t = Token::From();
    if(stack.empty() || stack.back().type != TokenType::OPERAND) {
        *error = "Expected an operand";
    } else {
        t = stack.back();
        stack.pop_back();
    }
    return t;
}

ExprParser::Token ExprParser::PopOperator(std::string *error) {
    Token t = Token::From();
    if(stack.empty() || (stack.back().type != TokenType::UNARY_OP &&
                         stack.back().type != TokenType::BINARY_OP)) {
        *error = "Expected an operator";
    } else {
        t = stack.back();
        stack.pop_back();
    }
    return t;
}

int ExprParser::Precedence(Token t) {
    ssassert(t.type == TokenType::BINARY_OP ||
             t.type == TokenType::UNARY_OP ||
             t.type == TokenType::OPERAND,
             "Unexpected token type");

    if(t.type == TokenType::UNARY_OP) {
        return 30;
    } else if(t.expr->op == Expr::Op::TIMES ||
              t.expr->op == Expr::Op::DIV) {
        return 20;
    } else if(t.expr->op == Expr::Op::PLUS ||
              t.expr->op == Expr::Op::MINUS) {
        return 10;
    } else if(t.type == TokenType::OPERAND) {
        return 0;
    } else ssassert(false, "Unexpected operator");
}

bool ExprParser::Reduce(std::string *error) {
    Token a = PopOperand(error);
    if(a.IsError()) return false;

    Token op = PopOperator(error);
    if(op.IsError()) return false;

    Token r = Token::From(TokenType::OPERAND);
    switch(op.type) {
        case TokenType::BINARY_OP: {
            Token b = PopOperand(error);
            if(b.IsError()) return false;
            r.expr = b.expr->AnyOp(op.expr->op, a.expr);
            break;
        }

        case TokenType::UNARY_OP: {
            Expr *e = a.expr;
            switch(op.expr->op) {
                case Expr::Op::NEGATE: e = e->Negate(); break;
                case Expr::Op::SQRT:   e = e->Sqrt(); break;
                case Expr::Op::SQUARE: e = e->Times(e); break;
                case Expr::Op::SIN:    e = e->Times(Expr::From(PI/180))->Sin(); break;
                case Expr::Op::COS:    e = e->Times(Expr::From(PI/180))->Cos(); break;
                case Expr::Op::ASIN:   e = e->ASin()->Times(Expr::From(180/PI)); break;
                case Expr::Op::ACOS:   e = e->ACos()->Times(Expr::From(180/PI)); break;
                default: ssassert(false, "Unexpected unary operator");
            }
            r.expr = e;
            break;
        }

        default: ssassert(false, "Unexpected operator");
    }
    stack.push_back(r);

    return true;
}

bool ExprParser::Parse(std::string *error, size_t reduceUntil) {
    while(true) {
        Token t = Lex(error);
        switch(t.type) {
            case TokenType::ERROR:
                return false;

            case TokenType::END:
            case TokenType::PAREN_RIGHT:
                while(stack.size() > 1 + reduceUntil) {
                    if(!Reduce(error)) return false;
                }

                if(t.type == TokenType::PAREN_RIGHT) {
                    stack.push_back(t);
                }
                return true;

            case TokenType::PAREN_LEFT: {
                // sub-expression
                if(!Parse(error, /*reduceUntil=*/stack.size())) return false;

                if(stack.empty() || stack.back().type != TokenType::PAREN_RIGHT) {
                    *error = "Expected ')'";
                    return false;
                }
                stack.pop_back();
                break;
            }

            case TokenType::BINARY_OP:
                if((stack.size() > reduceUntil && stack.back().type != TokenType::OPERAND) ||
                   stack.size() == reduceUntil) {
                    if(t.expr->op == Expr::Op::MINUS) {
                        t.type = TokenType::UNARY_OP;
                        t.expr->op = Expr::Op::NEGATE;
                        stack.push_back(t);
                        break;
                    }
                }

                while(stack.size() > 1 + reduceUntil &&
                      Precedence(t) <= Precedence(stack[stack.size() - 2])) {
                    if(!Reduce(error)) return false;
                }

                stack.push_back(t);
                break;

            case TokenType::UNARY_OP:
            case TokenType::OPERAND:
                stack.push_back(t);
                break;
        }
    }

    return true;
}

Expr *ExprParser::Parse(const std::string &input, std::string *error) {
    ExprParser parser;
    parser.it  = input.cbegin();
    parser.end = input.cend();
    if(!parser.Parse(error)) return NULL;

    Token r = parser.PopOperand(error);
    if(r.IsError()) return NULL;
    return r.expr;
}

Expr *Expr::Parse(const std::string &input, std::string *error) {
    return ExprParser::Parse(input, error);
}

Expr *Expr::From(const std::string &input, bool popUpError) {
    std::string error;
    Expr *e = ExprParser::Parse(input, &error);
    if(!e) {
        dbp("Parse/lex error: %s", error.c_str());
        if(popUpError) {
            Error("Not a valid number or expression: '%s'.\n%s.",
                  input.c_str(), error.c_str());
        }
    }
    return e;
}

void ExprJacobian::Clear() {
    code.clear();
    paramOf.clear();
    rows.clear();
    rowParams.clear();
}

int ExprJacobian::Write(const Expr *e, Row *row) {
    Step s = {};
    s.op = e->op;
    s.a = s.b = -1;
    int param = -1;
    switch(e->Children()) {
        case 0:
            switch(e->op) {
                case Expr::Op::PARAM:
                case Expr::Op::PARAM_PTR: {
                    const Param *p = (e->op == Expr::Op::PARAM_PTR) ? e->parp
                                                                    : SK.GetParam(e->parh);
                    s.op = Expr::Op::PARAM_PTR;
                    s.p = &(p->val);
                    for(int i = row->firstParam; i < row->firstParam + row->params; i++) {
                        if(rowParams[i].param == p) param = i;
                    }
                    if(param < 0) {
                        param = (int)rowParams.size();
                        rowParams.push_back({ p, -1 });
                        row->params++;
                    }
                    break;
                }
                case Expr::Op::CONSTANT:
                    s.v = e->v;
                    break;
                default: ssassert(false, "Unexpected operation");
            }
            break;
        case 2:
            s.b = Write(e->b, row);
            // fallthrough
        case 1:
            s.a = Write(e->a, row);
            break;
    }
    code.push_back(s);
    paramOf.push_back(param);
    return (int)code.size() - 1;
}

void ExprJacobian::AddRow(const Expr *e, const std::function<int(const Param *)> &columnOf) {
    Row row = {};
    row.start = (int)code.size();
    row.firstParam = (int)rowParams.size();
    Write(e, &row);
    row.end = (int)code.size();
    for(int i = row.firstParam; i < row.firstParam + row.params; i++) {
        rowParams[i].col = columnOf(rowParams[i].param);
    }
    rows.push_back(row);
}

void ExprJacobian::Evaluate(std::vector<Entry> *entries) {
    entries->clear();
    value.resize(code.size());
    adjoint.resize(code.size());
    derivative.resize(rowParams.size());
    double *v = value.data(), *d = adjoint.data();
    for(size_t r = 0; r < rows.size(); r++) {
        const Row &row = rows[r];
        // Its value, step by step,
        for(int i = row.start; i < row.end; i++) {
            const Step &s = code[i];
            switch(s.op) {
                case Expr::Op::PARAM_PTR:   v[i] = *s.p; break;
                case Expr::Op::CONSTANT:    v[i] = s.v; break;
                case Expr::Op::PLUS:        v[i] = v[s.a] + v[s.b]; break;
                case Expr::Op::MINUS:       v[i] = v[s.a] - v[s.b]; break;
                case Expr::Op::TIMES:       v[i] = v[s.a] * v[s.b]; break;
                case Expr::Op::DIV:         v[i] = v[s.a] / v[s.b]; break;
                case Expr::Op::ATAN2:       v[i] = atan2(v[s.a], v[s.b]); break;
                case Expr::Op::NEGATE:      v[i] = -v[s.a]; break;
                case Expr::Op::SQRT:        v[i] = sqrt(v[s.a]); break;
                case Expr::Op::SQUARE:      v[i] = v[s.a] * v[s.a]; break;
                case Expr::Op::SIN:         v[i] = sin(v[s.a]); break;
                case Expr::Op::COS:         v[i] = cos(v[s.a]); break;
                case Expr::Op::ACOS:        v[i] = acos(v[s.a]); break;
                case Expr::Op::ASIN:        v[i] = asin(v[s.a]); break;
                default: ssassert(false, "Unexpected operation");
            }
            d[i] = 0;
        }
        for(int i = row.firstParam; i < row.firstParam + row.params; i++) derivative[i] = 0;
        // and back from it, by how much it changes with each step.
        d[row.end - 1] = 1;
        for(int i = row.end - 1; i >= row.start; i--) {
            const Step &s = code[i];
            double g = d[i];
            if(g == 0) continue;
            switch(s.op) {
                case Expr::Op::PARAM_PTR:   derivative[paramOf[i]] += g; break;
                case Expr::Op::CONSTANT:    break;
                case Expr::Op::PLUS:        d[s.a] += g; d[s.b] += g; break;
                case Expr::Op::MINUS:       d[s.a] += g; d[s.b] -= g; break;
                case Expr::Op::TIMES:
                    d[s.a] += g * v[s.b];
                    d[s.b] += g * v[s.a];
                    break;
                case Expr::Op::DIV:
                    d[s.a] += g / v[s.b];
                    d[s.b] -= g * v[s.a] / (v[s.b] * v[s.b]);
                    break;
                case Expr::Op::ATAN2: {
                    double r2 = v[s.a] * v[s.a] + v[s.b] * v[s.b];
                    d[s.a] += g * v[s.b] / r2;
                    d[s.b] -= g * v[s.a] / r2;
                    break;
                }
                case Expr::Op::NEGATE:      d[s.a] -= g; break;
                case Expr::Op::SQRT:        d[s.a] += g * 0.5 / v[i]; break;
                case Expr::Op::SQUARE:      d[s.a] += g * 2.0 * v[s.a]; break;
                case Expr::Op::SIN:         d[s.a] += g * cos(v[s.a]); break;
                case Expr::Op::COS:         d[s.a] -= g * sin(v[s.a]); break;
                case Expr::Op::ASIN:
                    d[s.a] += g / sqrt(1 - v[s.a] * v[s.a]);
                    break;
                case Expr::Op::ACOS:
                    d[s.a] -= g / sqrt(1 - v[s.a] * v[s.a]);
                    break;
                default: ssassert(false, "Unexpected operation");
            }
        }
        for(int i = row.firstParam; i < row.firstParam + row.params; i++) {
            int col = rowParams[i].col;
            if(col < 0 || EXACT(derivative[i] == 0.0)) continue;
            entries->push_back({ (int)r, col, derivative[i] });
        }
    }
}

//-----------------------------------------------------------------------------
// An equation's derivatives, each the same expression as PartialWrt then
// FoldConstants make, but without writing out again what doesn't depend on
// the parameter, nor what's used again.
//-----------------------------------------------------------------------------
void ExprPartials::Clear() {
    f = NULL;
    k = -1;
    params.clear();
    slots.clear();
}

int ExprPartials::ParamIndex(hParam h) {
    for(size_t i = 0; i < params.size(); i++) {
        if(params[i] == h) return (int)i;
    }
    params.push_back(h);
    return (int)params.size() - 1;
}

// Where what's found of a part is kept, as it's marked with; or new, if it's
// not, or marked by another.
ExprPartials::Slot *ExprPartials::SlotOf(const Expr *e) {
    uint32_t m = e->mark;
    if(m > 0 && m <= slots.size() && slots[m - 1].e == e) return &slots[m - 1];
    slots.push_back({ e, 0, 0, 0, NULL, NULL });
    e->mark = (uint32_t)slots.size();
    return &slots.back();
}

// Which of the parameters it depends on, a bit for each.
uint64_t ExprPartials::Mask(const Expr *e) {
    typedef Expr::Op Op;
    if(e->op == Op::PARAM || e->op == Op::PARAM_PTR) {
        int i = ParamIndex(e->op == Op::PARAM ? e->parh : e->parp->h);
        return (i < MOST_PARAMS) ? (1ull << i) : 0;
    }
    int c = e->Children();
    if(c == 0) return 0;
    Slot *s = SlotOf(e);
    if(s->maskOf == equation) return s->mask;
    uint64_t m = Mask(e->a);
    if(c > 1) m |= Mask(e->b);
    // Found again, since the slots may have moved.
    s = SlotOf(e);
    s->mask = m;
    s->maskOf = equation;
    return m;
}

bool ExprPartials::Of(const Expr *of) {
    // What doesn't depend on any is the same of every equation, so kept.
    f = of;
    k = -1;
    params.clear();
    equation++;
    Mask(f);
    return params.size() <= (size_t)MOST_PARAMS;
}

Expr *ExprPartials::Wrt(int kk) {
    k = kk;
    derivative++;
    return D(f);
}

Expr *ExprPartials::D(const Expr *e) {
    if(e->Children() == 0) return Made(e);
    bool depends = (Mask(e) >> k) & 1;
    Slot *s = SlotOf(e);
    if(depends ? (s->ofThisOf == derivative) : (s->none != NULL)) {
        return depends ? s->ofThis : s->none;
    }
    Expr *d = Made(e);
    s = SlotOf(e);
    if(depends) {
        s->ofThis = d;
        s->ofThisOf = derivative;
    } else {
        s->none = d;
    }
    return d;
}

// As PartialWrt writes it, each part folded as FoldConstants would, from the
// bottom up, once its parts are.
Expr *ExprPartials::Made(const Expr *e) {
    typedef Expr::Op Op;
    // Folded as FoldConstants folds a node whose parts are, to what it would
    // be the same as; but a constant, or one of its parts, as it is, without
    // making a node first.
    auto fold = [](Op op, Expr *a, Expr *b) {
        bool binary = (b != NULL);
        if(a->op == Op::CONSTANT && (!binary || b->op == Op::CONSTANT)) {
            Expr n;
            n.op = op;
            n.a = a;
            n.b = b;
            // But -0 as it is, which From would make 0.
            double v = n.Eval();
            if(v == 0.0 && std::signbit(v)) {
                Expr *c = AllocExpr();
                c->op = Op::CONSTANT;
                c->v = v;
                return c;
            }
            return Expr::From(v);
        }
        if(binary) {
            bool ac = (a->op == Op::CONSTANT), bc = (b->op == Op::CONSTANT);
            if(op == Op::PLUS && bc && Expr::Tol(b->v, 0)) return a;
            if(op == Op::PLUS && ac && Expr::Tol(a->v, 0)) return b;
            if(op == Op::TIMES && bc && Expr::Tol(b->v, 1)) return a;
            if(op == Op::TIMES && ac && Expr::Tol(a->v, 1)) return b;
            if(op == Op::TIMES && bc && Expr::Tol(b->v, 0)) return Expr::From(0.0);
            if(op == Op::TIMES && ac && Expr::Tol(a->v, 0)) return Expr::From(0.0);
        }
        return a->AnyOp(op, b);
    };
    auto from = [](double v) { return Expr::From(v); };
    Expr *a = e->a, *b = e->b;
    switch(e->op) {
        case Op::PARAM_PTR:
        case Op::PARAM: {
            bool depends = (Mask(e) >> k) & 1;
            return from(depends ? 1 : 0);
        }
        case Op::CONSTANT:  return from(0.0);
        case Op::VARIABLE:  ssassert(false, "Not supported yet");

        case Op::PLUS:      return fold(Op::PLUS,  D(a), D(b));
        case Op::MINUS:     return fold(Op::MINUS, D(a), D(b));

        case Op::TIMES: {
            Expr *da = D(a), *db = D(b);
            return fold(Op::PLUS, fold(Op::TIMES, a, db), fold(Op::TIMES, b, da));
        }
        case Op::DIV: {
            Expr *da = D(a), *db = D(b);
            return fold(Op::DIV,
                        fold(Op::MINUS, fold(Op::TIMES, da, b), fold(Op::TIMES, a, db)),
                        fold(Op::SQUARE, b, NULL));
        }
        case Op::ATAN2: {
            Expr *da = D(a), *db = D(b);
            return fold(Op::DIV,
                        fold(Op::MINUS, fold(Op::TIMES, b, da), fold(Op::TIMES, a, db)),
                        fold(Op::PLUS, fold(Op::SQUARE, a, NULL), fold(Op::SQUARE, b, NULL)));
        }
        case Op::SQRT:
            return fold(Op::TIMES, fold(Op::DIV, from(0.5), fold(Op::SQRT, a, NULL)), D(a));
        case Op::SQUARE:
            return fold(Op::TIMES, fold(Op::TIMES, from(2.0), a), D(a));
        case Op::NEGATE:
            return fold(Op::NEGATE, D(a), NULL);
        case Op::SIN:
            return fold(Op::TIMES, fold(Op::COS, a, NULL), D(a));
        case Op::COS:
            return fold(Op::NEGATE, fold(Op::TIMES, fold(Op::SIN, a, NULL), D(a)), NULL);
        case Op::ASIN:
            return fold(Op::TIMES,
                        fold(Op::DIV, from(1),
                             fold(Op::SQRT, fold(Op::MINUS, from(1), fold(Op::SQUARE, a, NULL)),
                                  NULL)),
                        D(a));
        case Op::ACOS:
            return fold(Op::TIMES,
                        fold(Op::DIV, from(-1),
                             fold(Op::SQRT, fold(Op::MINUS, from(1), fold(Op::SQUARE, a, NULL)),
                                  NULL)),
                        D(a));
    }
    ssassert(false, "Unexpected operation");
}

void ExprTape::Clear() {
    code.clear();
    value.clear();
    added.clear();
    same.clear();
}

int ExprTape::Add(const Expr *e) {
    auto it = added.find(e);
    if(it != added.end()) return it->second;
    Step s = {};
    s.op = e->op;
    s.a = s.b = -1;
    uint64_t bits = 0;
    switch(e->Children()) {
        case 0:
            switch(e->op) {
                case Expr::Op::PARAM_PTR:
                    s.p = &(e->parp->val);
                    bits = (uint64_t)(uintptr_t)s.p;
                    break;
                case Expr::Op::PARAM:
                    s.h = e->parh.v;
                    bits = s.h;
                    break;
                case Expr::Op::CONSTANT:
                    s.v = e->v;
                    memcpy(&bits, &s.v, sizeof(bits));
                    break;
                default: ssassert(false, "Unexpected operation");
            }
            break;
        case 2:
            s.b = Add(e->b);
            // fallthrough
        case 1:
            s.a = Add(e->a);
            break;
    }
    // The same operation on the same, written once.
    Key key = { s.op, s.a, s.b, bits };
    auto found = same.find(key);
    int at;
    if(found != same.end()) {
        at = found->second;
    } else {
        at = (int)code.size();
        code.push_back(s);
        same[key] = at;
    }
    added[e] = at;
    return at;
}

void ExprTape::Run() {
    value.resize(code.size());
    double *r = value.data();
    for(size_t i = 0; i < code.size(); i++) {
        const Step &s = code[i];
        switch(s.op) {
            case Expr::Op::PARAM_PTR:   r[i] = *s.p; break;
            case Expr::Op::PARAM:       r[i] = SK.GetParam(hParam{ s.h })->val; break;
            case Expr::Op::CONSTANT:    r[i] = s.v; break;
            case Expr::Op::VARIABLE:    ssassert(false, "Not supported yet");

            case Expr::Op::PLUS:        r[i] = r[s.a] + r[s.b]; break;
            case Expr::Op::MINUS:       r[i] = r[s.a] - r[s.b]; break;
            case Expr::Op::TIMES:       r[i] = r[s.a] * r[s.b]; break;
            case Expr::Op::DIV:         r[i] = r[s.a] / r[s.b]; break;
            case Expr::Op::ATAN2:       r[i] = atan2(r[s.a], r[s.b]); break;

            case Expr::Op::NEGATE:      r[i] = -r[s.a]; break;
            case Expr::Op::SQRT:        r[i] = sqrt(r[s.a]); break;
            case Expr::Op::SQUARE:      r[i] = r[s.a] * r[s.a]; break;
            case Expr::Op::SIN:         r[i] = sin(r[s.a]); break;
            case Expr::Op::COS:         r[i] = cos(r[s.a]); break;
            case Expr::Op::ACOS:        r[i] = acos(r[s.a]); break;
            case Expr::Op::ASIN:        r[i] = asin(r[s.a]); break;
        }
    }
}

} // namespace SolveSpace
