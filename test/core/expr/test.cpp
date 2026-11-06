#include "expr.h"

#include "harness.h"

#define CHECK_PARSE(var, expr) \
    do { \
      var = Expr::From(expr, false); \
      CHECK_TRUE(var != NULL); \
    } while(0)

#define CHECK_PARSE_ERR(expr, msg) \
    do { \
      std::string err; \
      Expr *e = Expr::Parse(expr, &err); \
      CHECK_TRUE(e == NULL); \
      CHECK_TRUE(err.find(msg) != std::string::npos); \
    } while(0)

TEST_CASE(constant) {
  Expr *e;
  CHECK_PARSE(e, "pi");
  CHECK_EQ_EPS(e->Eval(), 3.1415926);
}

TEST_CASE(literal) {
  Expr *e;
  CHECK_PARSE(e, "42");
  CHECK_TRUE(e->Eval() == 42);
  CHECK_PARSE(e, "42.5");
  CHECK_TRUE(e->Eval() == 42.5);
  CHECK_PARSE(e, "1_000_000");
  CHECK_TRUE(e->Eval() == 1000000);
}

TEST_CASE(unary_ops) {
  Expr *e;
  CHECK_PARSE(e, "-10");
  CHECK_TRUE(e->Eval() == -10);
}

TEST_CASE(binary_ops) {
  Expr *e;
  CHECK_PARSE(e, "1 + 2");
  CHECK_TRUE(e->Eval() == 3);
  CHECK_PARSE(e, "1 - 2");
  CHECK_TRUE(e->Eval() == -1);
  CHECK_PARSE(e, "3 * 4");
  CHECK_TRUE(e->Eval() == 12);
  CHECK_PARSE(e, "3 / 4");
  CHECK_TRUE(e->Eval() == 0.75);
}

TEST_CASE(parentheses) {
  Expr *e;
  CHECK_PARSE(e, "(1 + 2) * 3");
  CHECK_TRUE(e->Eval() == 9);
  CHECK_PARSE(e, "1 + (2 * 3)");
  CHECK_TRUE(e->Eval() == 7);
}

TEST_CASE(functions) {
  Expr *e;
  CHECK_PARSE(e, "sqrt(2)");
  CHECK_EQ_EPS(e->Eval(), 1.414213);
  CHECK_PARSE(e, "square(3)");
  CHECK_EQ_EPS(e->Eval(), 9);
  CHECK_PARSE(e, "sin(180)");
  CHECK_EQ_EPS(e->Eval(), 0);
  CHECK_PARSE(e, "sin(90)");
  CHECK_EQ_EPS(e->Eval(), 1);
  CHECK_PARSE(e, "cos(180)");
  CHECK_EQ_EPS(e->Eval(), -1);
  CHECK_PARSE(e, "asin(1)");
  CHECK_EQ_EPS(e->Eval(), 90);
  CHECK_PARSE(e, "acos(0)");
  CHECK_EQ_EPS(e->Eval(), 90);
}

TEST_CASE(variable) {
  Expr *e;
  CHECK_PARSE(e, "Var");
  CHECK_TRUE(e->op == Expr::Op::VARIABLE);
}

TEST_CASE(precedence) {
  Expr *e;
  CHECK_PARSE(e, "2 + 3 * 4");
  CHECK_TRUE(e->Eval() == 14);
  CHECK_PARSE(e, "2 - 3 / 4");
  CHECK_TRUE(e->Eval() == 1.25);
  CHECK_PARSE(e, "-3 + 2");
  CHECK_TRUE(e->Eval() == -1);
  CHECK_PARSE(e, "2 + 3 - 4");
  CHECK_TRUE(e->Eval() == 1);
}

TEST_CASE(errors) {
  CHECK_PARSE_ERR("\x01",
                  "Unexpected character");
  CHECK_PARSE_ERR("notavar",
                  "'notavar' is not a valid variable, function or constant");
  CHECK_PARSE_ERR("1e2e3",
                  "'1e2e3' is not a valid number");
  CHECK_PARSE_ERR("_",
                  "'_' is not a valid operator");
  CHECK_PARSE_ERR("2 2",
                  "Expected an operator");
  CHECK_PARSE_ERR("2 + +",
                  "Expected an operand");
  CHECK_PARSE_ERR("( 2 + 2",
                  "Expected ')'");
  CHECK_PARSE_ERR("(",
                  "Expected ')'");
}

// Written on a tape, an expression and its derivatives evaluate to just what
// each does by itself, as the parameters change; with what they share
// written once.
TEST_CASE(tape) {
  ParamList params = {};
  for(uint32_t i = 1; i <= 3; i++) {
    Param p = {};
    p.h.v = 0x40000000 + i;
    p.val = 0.5 * i;
    params.Add(&p);
  }
  hParam x = { 0x40000001 }, y = { 0x40000002 }, z = { 0x40000003 };
  Expr *f = Expr::From(x)->Times(Expr::From(y)->Sin())
                ->Plus(Expr::From(z)->Square()->Div(Expr::From(x)->Plus(Expr::From(2.0))))
                ->Minus(Expr::From(y)->Times(Expr::From(z))->Cos()->Square()->Plus(Expr::From(1.0))->Sqrt()->Negate());
  f = f->DeepCopyWithParamsAsPointers(&params, &params);
  std::vector<Expr *> all = { f };
  for(hParam p : { x, y, z }) all.push_back(f->PartialWrt(p));
  ExprTape tape;
  std::vector<int> at;
  int nodes = 0;
  for(Expr *e : all) {
    at.push_back(tape.Add(e));
    nodes += e->Nodes();
  }
  CHECK_TRUE((int)tape.Size() < nodes);
  for(int round = 0; round < 3; round++) {
    tape.Run();
    for(size_t i = 0; i < all.size(); i++) {
      CHECK_TRUE(EXACT(tape.Value(at[i]) == all[i]->Eval()));
    }
    for(Param &p : params) p.val += 0.37;
  }
  params.Clear();
}

// Found from an expression as it's evaluated, its derivatives are those that
// writing each out finds, but for the last bits; none for what isn't solved.
TEST_CASE(jacobian_by_ad) {
  ParamList params = {};
  for(uint32_t i = 1; i <= 3; i++) {
    Param p = {};
    p.h.v = 0x40000000 + i;
    p.val = 0.3 * i;
    params.Add(&p);
  }
  hParam x = { 0x40000001 }, y = { 0x40000002 }, z = { 0x40000003 };
  Expr *f = Expr::From(x)->Times(Expr::From(y)->Sin())
                ->Plus(Expr::From(z)->Square()->Div(Expr::From(x)->Plus(Expr::From(2.0))))
                ->Minus(Expr::From(y)->Times(Expr::From(z))->Cos()->Square()
                            ->Plus(Expr::From(1.0))->Sqrt()->Negate())
                ->Plus(Expr::From(x)->Times(Expr::From(0.5))->ASin())
                ->Minus(Expr::From(z)->Times(Expr::From(0.4))->ACos());
  Expr *g = Expr::From(y)->Minus(Expr::From(x))->Times(Expr::From(z));
  f = f->DeepCopyWithParamsAsPointers(&params, &params);
  g = g->DeepCopyWithParamsAsPointers(&params, &params);
  // Columns for x and z; y isn't solved for.
  auto columnOf = [&](const Param *p) {
    return (p->h.v == x.v) ? 0 : (p->h.v == z.v) ? 1 : -1;
  };
  ExprJacobian jacobian;
  jacobian.AddRow(f, columnOf);
  jacobian.AddRow(g, columnOf);
  for(int round = 0; round < 3; round++) {
    std::vector<ExprJacobian::Entry> entries;
    jacobian.Evaluate(&entries);
    CHECK_TRUE(entries.size() == 4);
    for(const ExprJacobian::Entry &e : entries) {
      Expr *of = (e.row == 0) ? f : g;
      double symbolic = of->PartialWrt(e.col == 0 ? x : z)->Eval();
      CHECK_TRUE(fabs(e.value - symbolic) < 1e-12 * (1 + fabs(symbolic)));
    }
    for(Param &p : params) p.val += 0.1;
  }
  params.Clear();
}

// The angle of a point, as atan2 has it, all round: and so its derivatives, as
// written out, found as it's evaluated, and on a tape, the same; even half a
// turn round, where the angle jumps from one end of its range to the other,
// but how it changes doesn't. And of constants, a constant.
TEST_CASE(atan2_all_round) {
  ParamList params = {};
  for(uint32_t i = 1; i <= 2; i++) {
    Param p = {};
    p.h.v = 0x40000000 + i;
    params.Add(&p);
  }
  hParam x = { 0x40000001 }, y = { 0x40000002 };
  Param *px = params.FindById(x), *py = params.FindById(y);
  Expr *f = Expr::From(y)->Times(Expr::From(2.0))->Atan2(Expr::From(x)->Minus(Expr::From(0.5)));
  f = f->DeepCopyWithParamsAsPointers(&params, &params);
  Expr *dx = f->PartialWrt(x), *dy = f->PartialWrt(y);
  ExprJacobian jacobian;
  jacobian.AddRow(f, [&](const Param *p) { return (p->h.v == x.v) ? 0 : 1; });
  ExprTape tape;
  int at = tape.Add(f);
  for(int k = 0; k < 24; k++) {
    double a = 2 * PI * k / 24 + 0.01;
    for(double r : { 0.3, 2.0 }) {
      px->val = 0.5 + r * cos(a);
      py->val = r * sin(a) / 2;
      double want = atan2(2 * py->val, px->val - 0.5);
      CHECK_TRUE(fabs(f->Eval() - want) < 1e-12);
      tape.Run();
      CHECK_TRUE(EXACT(tape.Value(at) == f->Eval()));
      // Against the change over a small step either way.
      double h = 1e-6;
      for(Param *p : { px, py }) {
        p->val += h;
        double up = f->Eval();
        p->val -= 2 * h;
        double down = f->Eval();
        p->val += h;
        double numeric = (up - down) / (2 * h);
        double symbolic = ((p == px) ? dx : dy)->Eval();
        CHECK_TRUE(fabs(numeric - symbolic) < 1e-5 * (1 + fabs(symbolic)));
      }
      std::vector<ExprJacobian::Entry> entries;
      jacobian.Evaluate(&entries);
      CHECK_TRUE(entries.size() == 2);
      for(const ExprJacobian::Entry &e : entries) {
        double symbolic = ((e.col == 0) ? dx : dy)->Eval();
        CHECK_TRUE(fabs(e.value - symbolic) < 1e-12 * (1 + fabs(symbolic)));
      }
    }
  }
  // Exactly half a turn round: pi, and turning either way off it, as near.
  px->val = 0.5 - 1;
  py->val = 0;
  CHECK_TRUE(fabs(f->Eval() - PI) < 1e-15);
  CHECK_TRUE(fabs(dy->Eval() - (-2.0)) < 1e-12);
  Expr *c = Expr::From(1.0)->Atan2(Expr::From(-1.0))->FoldConstants();
  CHECK_TRUE(c->op == Expr::Op::CONSTANT && fabs(c->v - 3 * PI / 4) < 1e-15);
  params.Clear();
}
