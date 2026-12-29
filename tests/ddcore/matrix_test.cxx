#include <gtest/gtest.h>
#include <matrix.h>

namespace {

TEST(MatrixTest, TransposeSwapsRowsAndColumns) {
  matrix m(2, 3);
  for (int r = 0; r < 2; r++) {
    for (int c = 0; c < 3; c++) m(r, c) = 10 * r + c;
  }

  const matrix t = transpose(m);

  ASSERT_EQ(t.nrows(), 3);
  ASSERT_EQ(t.ncols(), 2);
  for (int r = 0; r < 2; r++) {
    for (int c = 0; c < 3; c++) EXPECT_EQ(t(c, r), m(r, c));
  }
}

TEST(MatrixTest, InverseFailsForSingularMatrix) {
  matrix m(2, 2);
  m(0, 0) = 1;
  m(0, 1) = 2;
  m(1, 0) = 2;
  m(1, 1) = 4;
  matrix result;

  EXPECT_FALSE(inverse(result, m));
}

}  // namespace
