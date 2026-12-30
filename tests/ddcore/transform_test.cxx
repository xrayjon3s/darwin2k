#include <matrix_matchers.h>

namespace {

quaternion AxisAngle(const triple &axis, double angle) {
  return quaternion(cos(angle / 2), sin(angle / 2) * normalize(axis));
}

const quaternion kRotation = AxisAngle(triple(1, 2, -1), 0.7);

TEST(QuaternionTest, DefaultsToNoRotation) {
  ExpectNear(quaternion(), quaternion(1, 0, 0, 0), 0);
  ExpectNear(quaternion(0), quaternion(1, 0, 0, 0), 0);
}

TEST(QuaternionTest, RotatesCounterclockwiseAboutAxis) {
  const quaternion q = AxisAngle(triple(0, 0, 1), M_PI / 2);
  ExpectNear(q * triple(1, 0, 0) * ~q, triple(0, 1, 0));
  ExpectNear(~q * triple(0, 1, 0) * q, triple(1, 0, 0));
}

TEST(QuaternionTest, ProductComposesRotations) {
  const quaternion q = AxisAngle(triple(0, 1, 0), 0.3);
  const triple t(3, 4, 5);
  const triple once = q * t * ~q;
  ExpectNear((kRotation * q) * t * ~(kRotation * q),
             kRotation * once * ~kRotation);
}

TEST(QuaternionTest, MatchesRotationMatrix) {
  const triple t(3, 4, 5);
  const triple expected = kRotation * t * ~kRotation;
  ExpectNear(matrix(kRotation) * t, expected);
  ExpectNear(tmatrix(kRotation) * t, expected);
}

TEST(QuaternionTest, ConvertsFromMatricesInAllCases) {
  // each of these makes a different component the largest
  for (const triple &axis : {triple(1, 1, 1), triple(1, 0, 0.1),
                             triple(0, 1, 0.1), triple(0.1, 0, 1)}) {
    for (double angle : {0.1, 3.0, -3.0}) {
      const quaternion q = AxisAngle(axis, angle);
      ExpectSameRotation(quaternion(matrix(q)), q);
      ExpectSameRotation(quaternion(tmatrix(q)), q);
    }
  }
}

TEST(QuaternionTest, Arithmetic) {
  const quaternion a(1, 2, 3, 4), b(5, 6, 7, 8);
  ExpectNear(a + b, quaternion(6, 8, 10, 12), 0);
  ExpectNear(b - a, quaternion(4, 4, 4, 4), 0);
  ExpectNear(-a, quaternion(-1, -2, -3, -4), 0);
  ExpectNear(a * 2.0, quaternion(2, 4, 6, 8), 0);
  ExpectNear(a / 2.0, quaternion(.5, 1, 1.5, 2), 0);
  ExpectNear(a * b, quaternion(-60, 12, 30, 24), 0);
  EXPECT_EQ(sqr(a), 30);
  EXPECT_DOUBLE_EQ(abs(a), sqrt(30.));
  EXPECT_NEAR(abs(normalize(a)), 1, 1e-15);
}

TEST(QuaternionTest, ComputesOmegaBetweenOrientations) {
  const triple omega(0.1, -0.2, 0.3);
  const double dt = 0.5;
  const quaternion end = AxisAngle(omega, abs(omega) * dt) * kRotation;
  ExpectNear(computeOmega(kRotation, end, dt), omega, 1e-9);
  ExpectNear(computeOmega(kRotation, kRotation, dt), triple(0, 0, 0), 0);
}

TEST(TmatrixTest, DefaultsToIdentity) {
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 4; c++) EXPECT_EQ(tmatrix()(r, c), r == c);
  }
}

TEST(TmatrixTest, RotationsAboutAxesAreCounterclockwise) {
  ExpectNear(tmatrix(tmatrix::x, M_PI / 2) * triple(0, 1, 0), triple(0, 0, 1));
  ExpectNear(tmatrix(tmatrix::y, M_PI / 2) * triple(0, 0, 1), triple(1, 0, 0));
  ExpectNear(tmatrix(tmatrix::z, M_PI / 2) * triple(1, 0, 0), triple(0, 1, 0));
}

TEST(TmatrixTest, TranslationMovesPointsButNotDirections) {
  const tmatrix t(tmatrix::translate, 1, 2, 3);
  ExpectNear(t * triple(1, 1, 1), triple(2, 3, 4), 0);
  ExpectNear(t.transformDirection(triple(1, 1, 1)), triple(1, 1, 1), 0);
}

TEST(TmatrixTest, RollPitchYawOrder) {
  ExpectNear(tmatrix(tmatrix::rpy, 0.1, 0.2, 0.3),
             tmatrix(tmatrix::z, 0.1) * tmatrix(tmatrix::y, 0.3) *
                 tmatrix(tmatrix::x, 0.2));
}

TEST(TmatrixTest, DecomposeUndoesConstructor) {
  const tmatrix t(0.1, 0.2, 0.3, 4, 5, 6);
  ExpectNear(t, tmatrix(tmatrix::translate, 4, 5, 6) *
                    tmatrix(tmatrix::z, 0.3) * tmatrix(tmatrix::y, 0.2) *
                    tmatrix(tmatrix::x, 0.1));
  double rx, ry, rz, x, y, z;
  t.decompose(rx, ry, rz, x, y, z);
  ExpectNear(triple(rx, ry, rz), triple(0.1, 0.2, 0.3));
  ExpectNear(triple(x, y, z), triple(4, 5, 6), 0);
}

TEST(TmatrixTest, InverseUndoesTransform) {
  tmatrix t(kRotation, triple(4, 5, 6));
  ExpectNear(t * tmatrix::inverse(t), tmatrix());
  tmatrix inverse;
  t.getInverse(inverse);
  ExpectNear(inverse, tmatrix::inverse(t), 0);
  t.invert();
  ExpectNear(t, inverse, 0);
  EXPECT_NEAR(tmatrix::determinant(t), 1, 1e-12);
}

TEST(TmatrixTest, MultiplicationInPlace) {
  const tmatrix a(kRotation, triple(4, 5, 6)), b(tmatrix::x, 0.3);
  tmatrix c = a;
  c *= b;
  ExpectNear(c, a * b);
}

TEST(TmatrixTest, ComposesAndDecomposesPose) {
  tmatrix m;
  composeTmatrix(m, kRotation, triple(4, 5, 6));
  ExpectNear(m, tmatrix(kRotation, triple(4, 5, 6)), 0);
  quaternion q;
  triple t;
  decomposeTmatrix(q, t, m);
  ExpectSameRotation(q, kRotation);
  ExpectNear(t, triple(4, 5, 6), 0);

  tmatrix from_matrix;
  composeTmatrix(from_matrix, matrix3(kRotation), triple(4, 5, 6));
  ExpectNear(from_matrix, m);

  tmatrix from_axes;
  composeTmatrix(from_axes, triple(0, 1, 0), triple(-1, 0, 0), triple(0, 0, 1),
                 triple(4, 5, 6));
  ExpectNear(from_axes, tmatrix(tmatrix::translate, 4, 5, 6) *
                            tmatrix(tmatrix::z, M_PI / 2));
}

TEST(TmatrixTest, ArraysAreRowMajor) {
  double d[16];
  tmatrix t(tmatrix::translate, 1, 2, 3);
  t.dump(d);
  EXPECT_EQ(d[3], 1);
  EXPECT_EQ(d[7], 2);
  EXPECT_EQ(d[11], 3);
  ExpectNear(tmatrix(d), t, 0);
  // for OpenGL
  float f[16];
  t.getTranspose(f);
  EXPECT_EQ(f[12], 1);
  EXPECT_EQ(f[13], 2);
  EXPECT_EQ(f[14], 3);
}

TEST(TmatrixTest, WritesAndReadsFiles) {
  const tmatrix t(kRotation, triple(4, 5, 6));
  FILE *fp = tmpfile();
  t.write(fp);
  rewind(fp);
  tmatrix result;
  EXPECT_TRUE(result.read(fp));
  fclose(fp);
  ExpectNear(result, t, 1e-6);
}

}  // namespace
