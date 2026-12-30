// Tests of the expressions that are linear in the accelerations of the system,
// and of the sparse matrices used by Featherstone's algorithm.
#include "dyno_fixture.h"

#include <dynoSvals.h>
#include <slices.h>

namespace {

const int kSize = 4;  // constant term and three accelerations

// Leaves of the expressions; coefficients are chosen to be distinct.
class SymbolicTest : public ::testing::Test {
 protected:
  SymbolicTest() : acc(MakeVector({2, 3, 5})) {
    a = NewTriple(1);
    b = NewTriple(-7);
    s = new svScalar(kSize);
    s->ref();
    for (int i = 0; i < kSize; i++) {
      s->v[i] = 0.5 + i;
      s->flags[i] = 1;
    }
    s->computeVars();
    result = new svTripleResult(kSize);
    result->ref();
  }
  ~SymbolicTest() override {
    result->unref();
    s->unref();
    a->unref();
    b->unref();
  }
  static svTriple *NewTriple(double scale) {
    svTriple *t = new svTriple(kSize);
    t->ref();
    for (int k = 0; k < 3; k++) {
      for (int i = 0; i < kSize; i++) t->v[k][i] = scale * (1 + i * (k + 2));
    }
    for (int i = 0; i < kSize; i++) t->flags[i] = 1;
    t->computeVars();
    return t;
  }
  triple Evaluate() {
    result->setDirtyFlag();
    result->updateFlags();
    result->setDirtyFlag();
    result->eval();
    return result->collapse(acc);
  }

  vector acc;
  svTriple *a, *b;
  svScalar *s;
  svTripleResult *result;
  triple t = triple(1, 2, 4);
  double d = 3;
};

TEST_F(SymbolicTest, CollapseEvaluatesLinearFunction) {
  // 1 + (k + 2) * (1 * 2 + 2 * 3 + 3 * 5)
  ExpectNear(a->collapse(acc), triple(57, 80, 103));
  ExpectNear(a->collapse(acc, 0), triple(56, 79, 102));
  EXPECT_NEAR(s->collapse(acc), 0.5 + 1.5 * 2 + 2.5 * 3 + 3.5 * 5, 1e-12);
}

TEST_F(SymbolicTest, OperatorsMatchNumericOperations) {
  const triple va = a->collapse(acc), vb = b->collapse(acc);
  const double vs = s->collapse(acc);
  matrix3 m = MakeMatrix(3, 3, {1, 2, 3, 0, 1, 4, 5, 6, 0});

  *result = *a + t;
  ExpectNear(Evaluate(), va + t);
  *result = *a - t;
  ExpectNear(Evaluate(), va - t);
  *result = *a ^ t;
  ExpectNear(Evaluate(), va ^ t);
  *result = t ^ *a;
  ExpectNear(Evaluate(), t ^ va);
  *result = *a * d;
  ExpectNear(Evaluate(), va * d);
  *result = *s * t;
  ExpectNear(Evaluate(), vs * t);
  *result = *a + *b;
  ExpectNear(Evaluate(), va + vb);
  *result = *a - *b;
  ExpectNear(Evaluate(), va - vb);
  *result = m * *a;
  ExpectNear(Evaluate(), m * va, 1e-10);
}

TEST_F(SymbolicTest, ResultAccumulatesTerms) {
  const triple va = a->collapse(acc), vb = b->collapse(acc);
  *result = *a;
  *result += *b;
  *result += (*a ^ t);
  ExpectNear(Evaluate(), va + vb + (va ^ t));
  *result -= *a;
  ExpectNear(Evaluate(), vb + (va ^ t));
}

TEST_F(SymbolicTest, ResultFollowsChangesOfOperands) {
  *result = *a + t;
  Evaluate();
  t = triple(10, 20, 30);
  a->v[0][0] += 1;
  ExpectNear(Evaluate(), a->collapse(acc) + t);
}

TEST_F(SymbolicTest, DotProduct) {
  svScalarResult *dot = new svScalarResult(kSize);
  dot->ref();
  *dot = *a * t;
  dot->setDirtyFlag();
  dot->eval();
  EXPECT_NEAR(dot->collapse(acc), a->collapse(acc) * t, 1e-12);
  dot->unref();
}

void AddBlock(sparseColMatrix &m, int first_column, int columns, double scale) {
  matrix6X block(6, columns);
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < columns; j++) {
      block(i, j) = scale * (1 + i + 10 * (first_column + j));
    }
  }
  m.addBlock(first_column, block);
}

matrix Expand(sparseColMatrix &m) {
  matrix result(6, 8);
  result = 0;
  m.expand(result, 8);
  return result;
}

TEST(SparseColMatrixTest, KeepsColumnsInOrder) {
  sparseColMatrix m;
  AddBlock(m, 5, 2, 1);
  AddBlock(m, 1, 1, 1);
  AddBlock(m, 3, 2, 1);
  const matrix expanded = Expand(m);
  for (int j = 0; j < 8; j++) {
    const bool present = j == 1 || (j >= 3 && j < 7);
    for (int i = 0; i < 6; i++) {
      EXPECT_EQ(expanded(i, j), present ? 1 + i + 10 * j : 0);
    }
  }
  ASSERT_EQ(m.getBlocks().size(), 3u);
  EXPECT_EQ(m.getBlocks().front().c0, 1);
  EXPECT_EQ(m.getBlocks().back().c0, 5);
  EXPECT_EQ(m.ncols(), 7);
  m.clear();
  EXPECT_EQ(m.ncols(), 0);
}

TEST(SparseColMatrixTest, AddsBlocks) {
  sparseColMatrix a, b;
  AddBlock(a, 0, 1, 1);
  AddBlock(a, 3, 2, 1);
  AddBlock(b, 1, 2, 1);
  AddBlock(b, 3, 2, 1);
  AddBlock(b, 5, 3, 1);
  AddBlock(b, 1, 2, 1);
  const matrix sum = Expand(a) + Expand(b);
  a += b;
  EXPECT_EQ(a.getBlocks().size(), 4u);
  ExpectNear(Expand(a), sum, 0);
}

TEST(SparseColMatrixTest, MultiplicationMatchesDenseMatrices) {
  sparseColMatrix m, product;
  AddBlock(m, 1, 2, 1);
  AddBlock(m, 5, 3, -0.5);
  matrix6 dense;
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 6; j++) dense(i, j) = i == j ? 2 : 0.1 * i - 0.2 * j;
  }
  mmult(product, dense, m);
  const matrix expected = dense * Expand(m);
  ExpectNear(Expand(product), expected, 1e-10);
  mmultAccum(product, dense, m);
  ExpectNear(Expand(product), 2 * expected, 1e-10);

  const vector v = MakeVector({1, 2, 3, 4, 5, 6, 7, 8});
  vector6 result;
  mvMult(result, m, v);
  ExpectNear(vector(result), Expand(m) * v, 1e-10);
}

}  // namespace
