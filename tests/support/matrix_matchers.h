#ifndef TESTS_SUPPORT_MATRIX_MATCHERS_H_
#define TESTS_SUPPORT_MATRIX_MATCHERS_H_

#include <gtest/gtest.h>

#include <initializer_list>

#include <mathClasses.h>

// Checks that all elements of two values agree to within 'tolerance'.

inline void ExpectNear(const triple &actual, const triple &expected,
                       double tolerance = 1e-12) {
  for (int i = 0; i < 3; i++) {
    EXPECT_NEAR(actual(i), expected(i), tolerance) << "element " << i;
  }
}

inline void ExpectNear(const vector &actual, const vector &expected,
                       double tolerance = 1e-12) {
  ASSERT_EQ(actual.size(), expected.size());
  for (int i = 0; i < actual.size(); i++) {
    EXPECT_NEAR(actual(i), expected(i), tolerance) << "element " << i;
  }
}

inline void ExpectNear(const matrix &actual, const matrix &expected,
                       double tolerance = 1e-12) {
  ASSERT_EQ(actual.nrows(), expected.nrows());
  ASSERT_EQ(actual.ncols(), expected.ncols());
  for (int r = 0; r < actual.nrows(); r++) {
    for (int c = 0; c < actual.ncols(); c++) {
      EXPECT_NEAR(actual(r, c), expected(r, c), tolerance)
          << "row " << r << " column " << c;
    }
  }
}

template <int N>
void ExpectNear(const basicMatrix<N, N> &actual,
                const basicMatrix<N, N> &expected, double tolerance = 1e-12) {
  ExpectNear(matrix(actual), matrix(expected), tolerance);
}

inline void ExpectNear(const tmatrix &actual, const tmatrix &expected,
                       double tolerance = 1e-12) {
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 4; c++) {
      EXPECT_NEAR(actual(r, c), expected(r, c), tolerance)
          << "row " << r << " column " << c;
    }
  }
}

inline void ExpectNear(const quaternion &actual, const quaternion &expected,
                       double tolerance = 1e-12) {
  EXPECT_NEAR(actual.w(), expected.w(), tolerance);
  EXPECT_NEAR(actual.x(), expected.x(), tolerance);
  EXPECT_NEAR(actual.y(), expected.y(), tolerance);
  EXPECT_NEAR(actual.z(), expected.z(), tolerance);
}

// q and -q are the same rotation.
inline void ExpectSameRotation(const quaternion &actual,
                               const quaternion &expected,
                               double tolerance = 1e-12) {
  const double dot = actual.w() * expected.w() + actual.x() * expected.x() +
                     actual.y() * expected.y() + actual.z() * expected.z();
  ExpectNear(actual, dot < 0 ? -expected : expected, tolerance);
}

// Makes a matrix from its elements, given row by row.
inline matrix MakeMatrix(int rows, int columns,
                         std::initializer_list<double> elements) {
  EXPECT_EQ(int(elements.size()), rows *columns);
  matrix m(rows, columns);
  int i = 0;
  for (double element : elements) {
    m(i / columns, i % columns) = element;
    i++;
  }
  return m;
}

inline vector MakeVector(std::initializer_list<double> elements) {
  vector v(int(elements.size()));
  int i = 0;
  for (double element : elements) v(i++) = element;
  return v;
}

#endif  // TESTS_SUPPORT_MATRIX_MATCHERS_H_
