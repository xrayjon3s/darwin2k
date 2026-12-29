#include <matrix_matchers.h>
#include <svd.h>

namespace {

const matrix kFullRank = MakeMatrix(3, 3, {4, 1, 2, 1, 5, 3, 2, 0, 6});
const matrix kRankTwo = MakeMatrix(3, 3, {1, 2, 3, 2, 4, 6, 1, 0, 1});

void ExpectOrthonormalNullspace(const matrix &nullspace, int columns) {
  ASSERT_EQ(nullspace.ncols(), columns);
  ExpectNear(transpose(nullspace) * nullspace, matrix::identity(columns));
}

TEST(SvdTest, SolvesSquareSystem) {
  const vector x = MakeVector({1, -2, 3});
  vector result(3);
  int rank = 0;
  EXPECT_EQ(doSVD(kFullRank, result, kFullRank * x, &rank), 0);
  EXPECT_EQ(rank, 3);
  ExpectNear(result, x);
}

TEST(SvdTest, OmegaIsProductOfSingularValues) {
  vector result(3);
  int rank;
  double omega;
  doSVD(MakeMatrix(3, 3, {2, 0, 0, 0, -3, 0, 0, 0, 5}), result,
        MakeVector({1, 1, 1}), &rank, &omega);
  EXPECT_NEAR(omega, 30, 1e-12);
}

TEST(SvdTest, FindsLeastSquaresSolution) {
  // a line through (0, 1), (1, 3), (2, 5), and (3, 7.4)
  const matrix a = MakeMatrix(4, 2, {0, 1, 1, 1, 2, 1, 3, 1});
  vector result(2);
  EXPECT_EQ(doSVD(a, result, MakeVector({1, 3, 5, 7.4})), 0);
  ExpectNear(result, MakeVector({2.12, 0.92}));
}

TEST(SvdTest, FindsMinimumNormSolutionAndNullspace) {
  vector result(3);
  int rank;
  matrix nullspace;
  const vector b = kRankTwo * MakeVector({1, 1, 1});
  EXPECT_EQ(doSVD(kRankTwo, result, b, &rank, NULL, &nullspace), 1);
  EXPECT_EQ(rank, 2);
  ExpectNear(kRankTwo * result, b, 1e-11);
  ExpectOrthonormalNullspace(nullspace, 1);
  ExpectNear(kRankTwo * nullspace, matrix(3, 1), 1e-11);
  // the minimum norm solution has no part in the nullspace
  ExpectNear(result * nullspace, MakeVector({0}), 1e-11);
}

TEST(SvdTest, HandlesFewerRowsThanColumns) {
  const matrix a = MakeMatrix(1, 3, {1, 2, 2});
  vector result(3);
  matrix nullspace;
  EXPECT_EQ(doSVD(a, result, MakeVector({9}), NULL, NULL, &nullspace), 1);
  ExpectNear(result, MakeVector({1, 2, 2}));
  ExpectOrthonormalNullspace(nullspace, 2);
}

TEST(SvdTest, SkipsUnusedRowsAndColumns) {
  const matrix a = MakeMatrix(3, 3, {2, 9, 0, 9, 9, 9, 0, 9, 4});
  const int unused[] = {0, 1, 0};
  vector result(3);
  EXPECT_EQ(
      doSVD(a, result, MakeVector({2, 5, 8}), NULL, NULL, NULL, unused, unused),
      0);
  ExpectNear(result, MakeVector({1, 0, 2}));
}

TEST(SvdTest, NullspaceHasZerosForUnusedColumns) {
  // x0 + x2 = 0, with x1 fixed
  const matrix a = MakeMatrix(1, 3, {1, 5, 1});
  int unused[] = {0, 1, 0};
  matrix nullspace;
  EXPECT_EQ(findNullspace(a, nullspace, NULL, unused), 1);
  ASSERT_EQ(nullspace.nrows(), 3);
  ExpectOrthonormalNullspace(nullspace, 1);
  EXPECT_EQ(nullspace(1, 0), 0);
  EXPECT_NEAR(nullspace(0, 0) + nullspace(2, 0), 0, 1e-12);

  matrix from_svd;
  vector result(3);
  doSVD(a, result, MakeVector({0}), NULL, NULL, &from_svd, NULL, unused);
  ASSERT_EQ(from_svd.nrows(), 3);
  ExpectOrthonormalNullspace(from_svd, 1);
  EXPECT_EQ(from_svd(1, 0), 0);
}

TEST(SvdTest, UnusedRowsEnlargeNullspace) {
  int unused[] = {0, 1, 1};
  matrix nullspace;
  EXPECT_EQ(findNullspace(kFullRank, nullspace, unused), 1);
  ExpectOrthonormalNullspace(nullspace, 2);
}

TEST(SvdTest, FullRankMatrixHasNoNullspace) {
  matrix nullspace;
  EXPECT_EQ(findNullspace(kFullRank, nullspace), 0);
}

TEST(SvdTest, PseudoInverse) {
  for (const matrix &a :
       {kFullRank, kRankTwo, MakeMatrix(2, 3, {1, 2, 3, 4, 5, 6}),
        MakeMatrix(3, 2, {1, 2, 3, 4, 5, 6})}) {
    matrix inverse;
    ASSERT_TRUE(pseudoInverse(a, inverse));
    ASSERT_EQ(inverse.nrows(), a.ncols());
    ASSERT_EQ(inverse.ncols(), a.nrows());
    ExpectNear(a * inverse * a, a, 1e-11);
    ExpectNear(inverse * a * inverse, inverse, 1e-11);
    ExpectNear(transpose(a * inverse), a * inverse, 1e-11);
    ExpectNear(transpose(inverse * a), inverse * a, 1e-11);
  }
}

TEST(SvdTest, LudSolvesSystem) {
  const vector x = MakeVector({1, -2, 3});
  vector result(3);
  EXPECT_TRUE(doLUD(kFullRank, result, kFullRank * x));
  ExpectNear(result, x);
}

TEST(SvdTest, LudSkipsUnusedDimensions) {
  const matrix a = MakeMatrix(3, 3, {2, 9, 0, 9, 9, 9, 0, 9, 4});
  const int unused[] = {0, 1, 0};
  vector result(3);
  EXPECT_TRUE(doLUD(a, result, MakeVector({2, 5, 8}), unused));
  ExpectNear(result, MakeVector({1, 0, 2}));
}

TEST(SvdTest, LudFallsBackToSvdForSingularMatrix) {
  const matrix a = MakeMatrix(2, 2, {1, 1, 0, 0});
  vector result(2);
  EXPECT_FALSE(doLUD(a, result, MakeVector({4, 0}), NULL, 0));
  EXPECT_TRUE(doLUD(a, result, MakeVector({4, 0})));
  ExpectNear(result, MakeVector({2, 2}));
}

TEST(SvdTest, LudRecognizesSingularMatrixInSpiteOfRounding) {
  const matrix a = MakeMatrix(3, 3, {.1, .2, .3, .4, .5, .6, .7, .8, .9});
  vector result(3);
  EXPECT_FALSE(doLUD(a, result, MakeVector({1, 1, 1}), NULL, 0));
  EXPECT_TRUE(doLUD(a, result, MakeVector({1, 1, 1})));
  ExpectNear(result, MakeVector({-5, 0, 5}), 1e-10);

  // nothing but rounding errors
  const matrix noise = MakeMatrix(2, 2, {2e-33, 1e-33, 1e-33, 2e-33});
  result.resize(2);
  EXPECT_FALSE(doLUD(noise, result, MakeVector({1, 1}), NULL, 0));
  EXPECT_TRUE(doLUD(noise, result, MakeVector({1, 1})));
  ExpectNear(result, MakeVector({0, 0}));
}

TEST(SvdTest, LudAcceptsSmallPivots) {
  const matrix a = MakeMatrix(2, 2, {1e6, 0, 0, 1e-6});
  vector result(2);
  EXPECT_TRUE(doLUD(a, result, MakeVector({1, 1}), NULL, 0));
  ExpectNear(result, MakeVector({1e-6, 1e6}));
}

TEST(SvdTest, LudAcceptsOnlyUnusedDimensions) {
  const int unused[] = {1, 1};
  vector result(2);
  EXPECT_TRUE(doLUD(matrix(2, 2), result, vector(2), unused));
  ExpectNear(result, MakeVector({0, 0}));
}

TEST(SvdTest, SolutionMayReplaceRightHandSide) {
  const vector x = MakeVector({1, -2, 3});
  const int none_unused[] = {0, 0, 0};
  for (const int *unused : {(const int *)NULL, none_unused}) {
    vector v = kFullRank * x;
    EXPECT_TRUE(doLUD(kFullRank, v, v, unused));
    ExpectNear(v, x);
    v = kFullRank * x;
    EXPECT_EQ(doSVD(kFullRank, v, v, NULL, NULL, NULL, unused, unused), 0);
    ExpectNear(v, x);
    const matrix spd = kFullRank * transpose(kFullRank);
    v = spd * x;
    EXPECT_TRUE(choleskySolve(spd, v, v, unused));
    ExpectNear(v, x);
  }
}

TEST(SvdTest, CutoffOfSingularValuesIsAbsolute) {
  const matrix a = MakeMatrix(2, 2, {1000, 0, 0, 1e-3});
  vector result(2);
  int rank;
  setMinSV(1e-2);
  EXPECT_EQ(doSVD(a, result, MakeVector({1000, 1}), &rank), 1);
  EXPECT_EQ(rank, 1);
  ExpectNear(result, MakeVector({1, 0}));
  setMinSV(1e-4);
  EXPECT_EQ(doSVD(a, result, MakeVector({1000, 1}), &rank), 0);
  ExpectNear(result, MakeVector({1, 1000}));
  setMinSV(1e-12);
}

TEST(SvdTest, EmptyMatrixHasFullNullspace) {
  const int unused_rows[] = {1, 1}, unused_cols[] = {0, 1};
  vector result(2);
  matrix nullspace;
  EXPECT_EQ(doSVD(matrix(2, 2), result, MakeVector({1, 2}), NULL, NULL,
                  &nullspace, unused_rows, unused_cols),
            1);
  ExpectNear(result, MakeVector({0, 0}));
  ExpectNear(nullspace, MakeMatrix(2, 1, {1, 0}));
}

TEST(SvdTest, DecompositionFailsForNan) {
  const matrix a = MakeMatrix(2, 2, {1, NAN, 0, 1});
  vector result(2);
  EXPECT_EQ(doSVD(a, result, MakeVector({1, 2})), -1);
}

TEST(SvdTest, LudAcceptsEmptySystem) {
  vector result;
  EXPECT_TRUE(doLUD(matrix(0, 0), result, vector()));
}

TEST(CholeskyTest, SolvesPositiveDefiniteSystem) {
  const matrix m = MakeMatrix(3, 3, {4, 1, 0, 1, 3, 1, 0, 1, 2});
  const vector x = MakeVector({1, -2, 3});
  vector result(3);
  EXPECT_TRUE(choleskySolve(m, result, m * x));
  ExpectNear(result, x);
}

TEST(CholeskyTest, SkipsIgnoredDimensions) {
  const matrix m = MakeMatrix(3, 3, {4, 9, 1, 9, -5, 9, 1, 9, 2});
  const int ignored[] = {0, 1, 0};
  vector result(3);
  result = 0;
  EXPECT_TRUE(choleskySolve(m, result, MakeVector({5, 7, 3}), ignored));
  ExpectNear(result, MakeVector({1, 0, 1}));
}

TEST(CholeskyTest, FailsForIndefiniteMatrix) {
  vector result(2);
  EXPECT_FALSE(choleskySolve(MakeMatrix(2, 2, {1, 2, 2, 1}), result,
                             MakeVector({1, 1})));
}

}  // namespace
