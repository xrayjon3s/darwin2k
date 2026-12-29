#include <matrix_matchers.h>

namespace {

const matrix A = MakeMatrix(2, 3, {1, 2, 3, 4, 5, 6});
const matrix B = MakeMatrix(3, 2, {7, 8, 9, 10, 11, 12});
const matrix kInvertible = MakeMatrix(3, 3, {2, 0, 1, 1, 3, 2, 1, 1, 2});

TEST(MatrixTest, SizedConstructorClearsElements) {
  const matrix m(5, 7);
  EXPECT_EQ(m.nrows(), 5);
  EXPECT_EQ(m.ncols(), 7);
  for (int r = 0; r < 5; r++) {
    for (int c = 0; c < 7; c++) EXPECT_EQ(m(r, c), 0);
  }
}

TEST(MatrixTest, DefaultConstructedMatrixIsEmpty) {
  const matrix m;
  EXPECT_EQ(m.nrows(), 0);
  EXPECT_EQ(m.ncols(), 0);
}

TEST(MatrixTest, ElementsAreInRowMajorOrder) {
  const double elements[6] = {1, 2, 3, 4, 5, 6};
  const matrix m(2, 3, elements);
  ExpectNear(m, A, 0);
  EXPECT_EQ(m.elem()[4], m(1, 1));
  EXPECT_EQ(m.addr(1, 2), m.elem() + 5);
  EXPECT_EQ(m.rowAddr(1), m.elem() + 3);
}

TEST(MatrixTest, CopiesAreIndependent) {
  // one matrix that fits in the internal storage, and one that does not
  for (int n : {3, 10}) {
    matrix original = matrix::identity(n);
    matrix copy(original);
    matrix assigned;
    assigned = original;
    original(1, 1) = 5;
    EXPECT_EQ(copy(1, 1), 1);
    EXPECT_EQ(assigned(1, 1), 1);
  }
}

TEST(MatrixTest, AssignmentOfIntegerClearsOrMakesIdentity) {
  matrix m(3, 3);
  m = 1;
  ExpectNear(m, matrix::identity(3), 0);
  m = 0;
  ExpectNear(m, matrix(3, 3), 0);
}

TEST(MatrixTest, ResizeChangesDimensions) {
  matrix m(2, 2);
  m.resize(6, 7);
  EXPECT_EQ(m.nrows(), 6);
  EXPECT_EQ(m.ncols(), 7);
  m = 0;
  EXPECT_EQ(m(5, 6), 0);
}

TEST(MatrixTest, TransposeSwapsRowsAndColumns) {
  const matrix expected = MakeMatrix(3, 2, {1, 4, 2, 5, 3, 6});
  ExpectNear(transpose(A), expected, 0);
  matrix result;
  transpose(result, A);
  ExpectNear(result, expected, 0);
}

TEST(MatrixTest, TransposesInPlace) {
  matrix square = kInvertible, wide = A;
  square.transposeInPlace();
  wide.transposeInPlace();
  ExpectNear(square, transpose(kInvertible), 0);
  ExpectNear(wide, transpose(A), 0);
}

TEST(MatrixTest, MultipliesMatrices) {
  const matrix expected = MakeMatrix(2, 2, {58, 64, 139, 154});
  ExpectNear(A * B, expected, 0);
  matrix result;
  EXPECT_TRUE(mmult(result, A, B));
  ExpectNear(result, expected, 0);
}

TEST(MatrixTest, MultiplicationSkipsIgnoredRowsAndColumns) {
  matrix result = MakeMatrix(2, 2, {-1, -1, -1, -1});
  int ignored_rows[] = {1, 0}, ignored_columns[] = {0, 1};
  mmult(result, A, B, ignored_rows, ignored_columns);
  ExpectNear(result, MakeMatrix(2, 2, {-1, -1, 139, -1}), 0);
}

TEST(MatrixTest, MultipliesByTranspose) {
  matrix result;
  EXPECT_TRUE(mmultTranspose(result, A, A));
  ExpectNear(result, A * transpose(A), 0);
}

TEST(MatrixTest, MultipliesInPlaceBySquareMatrix) {
  matrix m = A;
  m *= kInvertible;
  ExpectNear(m, A * kInvertible, 0);
}

TEST(MatrixTest, MultipliesColumnsByDiagonal) {
  matrix m = A;
  EXPECT_TRUE(diagMatrixMult(m, MakeVector({1, 10, 100})));
  ExpectNear(m, MakeMatrix(2, 3, {1, 20, 300, 4, 50, 600}), 0);
}

TEST(MatrixTest, MultipliesVectors) {
  ExpectNear(A * MakeVector({1, 0, -1}), MakeVector({-2, -2}), 0);
  ExpectNear(MakeVector({1, -1}) * A, MakeVector({-3, -3, -3}), 0);
  ExpectNear(kInvertible * triple(1, 2, 3), triple(5, 13, 9), 0);
  ExpectNear(triple(1, 2, 3) * kInvertible, triple(7, 9, 11), 0);
}

TEST(MatrixTest, AddsSubtractsAndScales) {
  matrix a = A, twice = A * 2.0;
  ExpectNear(a + a, twice, 0);
  ExpectNear(twice - a, a, 0);
  ExpectNear(2.0 * a, twice, 0);
  matrix m = a;
  m += a;
  ExpectNear(m, twice, 0);
  m -= a;
  ExpectNear(m, a, 0);
  m *= 2;
  ExpectNear(m, twice, 0);
  m /= 2;
  ExpectNear(m, a, 0);
  m.negate();
  ExpectNear(m, -1.0 * a, 0);
}

TEST(MatrixTest, EqualityHasTolerance) {
  matrix m = A;
  EXPECT_TRUE(m == A);
  m(0, 0) += MATRIX_TOL / 2;
  EXPECT_TRUE(m == A);
  m(0, 0) += MATRIX_TOL;
  EXPECT_TRUE(m != A);
  EXPECT_FALSE(A == B);
}

TEST(MatrixTest, GetsAndSetsRowsAndColumns) {
  matrix m = A;
  const double row[] = {-1, -2, -3}, column[] = {8, 9};
  m.setRow(1, row);
  m.setColumn(0, column);
  ExpectNear(m, MakeMatrix(2, 3, {8, 2, 3, 9, -2, -3}), 0);
  vector r(3), c(2);
  m.getRow(1, r);
  m.getCol(2, c);
  ExpectNear(r, MakeVector({9, -2, -3}), 0);
  ExpectNear(c, MakeVector({3, -3}), 0);
}

TEST(MatrixTest, ClearsRowsAndColumns) {
  matrix m = kInvertible;
  m.clearColumn(1);
  ExpectNear(m, MakeMatrix(3, 3, {2, 0, 1, 1, 0, 2, 1, 0, 2}), 0);
  m.clearRow(0);
  ExpectNear(m, MakeMatrix(3, 3, {0, 0, 0, 1, 0, 2, 1, 0, 2}), 0);
}

TEST(MatrixTest, SetsPartsOfRowsAndColumns) {
  const double values[] = {7, 8};
  matrix m(3, 4);
  m.setSubRow(1, 2, 2, values);
  ExpectNear(m, MakeMatrix(3, 4, {0, 0, 0, 0, 0, 0, 7, 8, 0, 0, 0, 0}), 0);
  m = 0;
  m.setSubColumn(3, 1, 2, values);
  ExpectNear(m, MakeMatrix(3, 4, {0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 8}), 0);
}

TEST(MatrixTest, SetsCopiesAndClearsBlocks) {
  matrix m(3, 4);
  m.setBlock(A, 1, 1);
  const matrix with_block =
      MakeMatrix(3, 4, {0, 0, 0, 0, 0, 1, 2, 3, 0, 4, 5, 6});
  ExpectNear(m, with_block, 0);

  matrix copy(2, 2);
  copy.copyBlock(m, 0, 0, 1, 2, 2, 3);
  ExpectNear(copy, MakeMatrix(2, 2, {2, 3, 5, 6}), 0);
  ExpectNear(m, with_block, 0);

  m.clearBlock(1, 2, 2, 2);
  ExpectNear(m, MakeMatrix(3, 4, {0, 0, 0, 0, 0, 1, 0, 0, 0, 4, 0, 0}), 0);
}

TEST(MatrixTest, OuterProduct) {
  matrix result;
  outerProduct(result, triple(1, 2, 3), triple(4, 5, 6));
  ExpectNear(result, MakeMatrix(3, 3, {4, 5, 6, 8, 10, 12, 12, 15, 18}), 0);
  ExpectNear(outerProduct(MakeVector({1, 2}), MakeVector({4, 5, 6})),
             MakeMatrix(2, 3, {4, 5, 6, 8, 10, 12}), 0);
}

TEST(MatrixTest, EliminatesAndRestoresUnusedDimensions) {
  const matrix m = MakeMatrix(3, 3, {1, 2, 3, 4, 5, 6, 7, 8, 9});
  const int unused[] = {0, 1, 0};
  int num_unused = -1;
  matrix reduced;
  eliminateUnusedDims(reduced, m, unused, num_unused);
  EXPECT_EQ(num_unused, 1);
  ExpectNear(reduced, MakeMatrix(2, 2, {1, 3, 7, 9}), 0);
  matrix restored(3, 3);
  restoreUnusedDims(restored, reduced, unused);
  ExpectNear(restored, MakeMatrix(3, 3, {1, 0, 3, 0, 0, 0, 7, 0, 9}), 0);
}

TEST(MatrixTest, InverseOfFixedSizeMatrix) {
  matrix3 m, result;
  m = MakeMatrix(3, 3, {0, 2, 1, 3, 1, 0, 1, 0, 4});
  EXPECT_TRUE(inverse(result, m));
  matrix3 identity;
  identity = 1;
  ExpectNear(result * m, identity);
  m = MakeMatrix(3, 3, {1, 2, 3, 2, 4, 6, 0, 1, 0});
  EXPECT_FALSE(inverse(result, m));
}

TEST(MatrixTest, InverseTimesMatrixIsIdentity) {
  matrix result;
  double determinant = 0;
  EXPECT_TRUE(inverse(result, kInvertible, NULL, &determinant));
  ExpectNear(result * kInvertible, matrix::identity(3));
  EXPECT_NEAR(determinant, 6, 1e-12);
}

TEST(MatrixTest, DeterminantAccountsForRowSwaps) {
  matrix result;
  double determinant = 0;
  // needs a row swap, since the first pivot is zero
  EXPECT_TRUE(
      inverse(result, MakeMatrix(2, 2, {0, 2, 3, 1}), NULL, &determinant));
  EXPECT_NEAR(determinant, -6, 1e-12);
  ExpectNear(result, MakeMatrix(2, 2, {-1 / 6., 1 / 3., 1 / 2., 0}));
}

TEST(MatrixTest, InverseSkipsUnusedDimensions) {
  // singular as a whole
  const matrix m = MakeMatrix(3, 3, {2, 9, 0, 0, 0, 0, 0, 9, 4});
  const int unused[] = {0, 1, 0};
  matrix result;
  EXPECT_TRUE(inverse(result, m, unused));
  ExpectNear(result, MakeMatrix(3, 3, {0.5, 0, 0, 0, 0, 0, 0, 0, 0.25}));
}

TEST(MatrixTest, InverseFailsForSingularMatrix) {
  matrix result;
  EXPECT_FALSE(inverse(result, MakeMatrix(2, 2, {1, 2, 2, 4})));
}

TEST(MatrixTest, ComposeAndDecomposeRotation) {
  matrix m;
  m.compose(0.1, 0.2, 0.3);
  // rotates about x, then y, then z
  const tmatrix expected = tmatrix(tmatrix::z, 0.3) * tmatrix(tmatrix::y, 0.2) *
                           tmatrix(tmatrix::x, 0.1);
  matrix rotation(3, 3);
  rotation = expected;
  ExpectNear(m, rotation);
  double rx, ry, rz;
  EXPECT_TRUE(m.decompose(rx, ry, rz));
  EXPECT_NEAR(rx, 0.1, 1e-12);
  EXPECT_NEAR(ry, 0.2, 1e-12);
  EXPECT_NEAR(rz, 0.3, 1e-12);
}

TEST(MatrixTest, PrintsToFile) {
  FILE *fp = tmpfile();
  A.print(fp);
  rewind(fp);
  char text[200] = "";
  const size_t length = fread(text, 1, sizeof(text) - 1, fp);
  fclose(fp);
  EXPECT_EQ(std::string(text, length),
            "  1.000   2.000   3.000 \n  4.000   5.000   6.000 \n");
}

TEST(CholeskyTest, SolvesPositiveDefiniteSystem) {
  const matrix m = MakeMatrix(3, 3, {4, 1, 0, 1, 3, 1, 0, 1, 2});
  const vector x = MakeVector({1, -2, 3});
  vector result(3);
  matrix workspace(3, 3);
  EXPECT_TRUE(choleskySolve(m, result, m * x, workspace, NULL));
  ExpectNear(result, x);
}

TEST(CholeskyTest, SkipsIgnoredDimensions) {
  const matrix m = MakeMatrix(3, 3, {4, 9, 1, 9, -5, 9, 1, 9, 2});
  const int ignored[] = {0, 1, 0};
  vector result(3);
  result = 0;
  matrix workspace(3, 3);
  EXPECT_TRUE(
      choleskySolve(m, result, MakeVector({5, 7, 3}), workspace, ignored));
  ExpectNear(result, MakeVector({1, 0, 1}));
}

TEST(CholeskyTest, FailsForIndefiniteMatrix) {
  vector result(2);
  matrix workspace(2, 2);
  EXPECT_FALSE(choleskySolve(MakeMatrix(2, 2, {1, 2, 2, 1}), result,
                             MakeVector({1, 1}), workspace, NULL));
}

TEST(JacobianTest, PutsAndGetsColumnsAndBlocks) {
  matrix j(6, 2);
  putColumnIntoJacobian(j, 0, 1, triple(1, 2, 3), triple(4, 5, 6));
  triple v, omega;
  getColumnFromJacobian(j, 1, v, omega);
  ExpectNear(v, triple(1, 2, 3), 0);
  ExpectNear(omega, triple(4, 5, 6), 0);
  EXPECT_EQ(j(3, 0), 0);
  putColumnIntoJacobian(j, 3, 0, triple(7, 8, 9));
  EXPECT_EQ(j(4, 0), 8);
  clearBlockInJacobian(j, 1, 0, 4, 2);
  ExpectNear(j, MakeMatrix(6, 2, {0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 9, 6}), 0);
  matrix block = MakeMatrix(1, 2, {5, 6});
  putBlockIntoJacobian(j, block, 2, 0);
  EXPECT_EQ(j(2, 1), 6);
}

TEST(ProjectionTest, RemovesComponentAlongNormal) {
  matrix3 m;
  makeProjectionMatrixFromTriple(triple(0, 0, 1), m);
  ExpectNear(m * triple(1, 2, 3), triple(1, 2, 0));
}

}  // namespace
