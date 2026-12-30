#include <matrix_matchers.h>

namespace {

TEST(VectorTest, ResizeKeepsStorageUsable) {
  // small vectors are stored inside the object, others on the heap
  vector v(3);
  for (int size : {3, 20, 6, 7, 0, 2}) {
    v.resize(size);
    ASSERT_EQ(v.size(), size);
    v = 0;
    for (int i = 0; i < size; i++) v(i) = i;
    for (int i = 0; i < size; i++) EXPECT_EQ(v(i), i);
  }
}

TEST(VectorTest, CopiesAreIndependent) {
  for (int size : {2, 12}) {
    vector original(size);
    original = 0;
    vector copy(original), assigned;
    assigned = original;
    original(1) = 5;
    EXPECT_EQ(copy(1), 0);
    EXPECT_EQ(assigned(1), 0);
  }
}

TEST(VectorTest, ConstructsFromArraysAndTriples) {
  const double data[] = {1, 2, 3, 4};
  ExpectNear(vector(4, data), MakeVector({1, 2, 3, 4}), 0);
  ExpectNear(vector(triple(1, 2, 3)), MakeVector({1, 2, 3}), 0);
  ExpectNear(vector(triple(1, 2, 3), triple(4, 5, 6)),
             MakeVector({1, 2, 3, 4, 5, 6}), 0);
}

TEST(VectorTest, Arithmetic) {
  const vector a = MakeVector({1, 2, 3, 4, 5, 6, 7});
  const vector b = MakeVector({7, 6, 5, 4, 3, 2, 1});
  ExpectNear(a + b, 8 * MakeVector({1, 1, 1, 1, 1, 1, 1}), 0);
  ExpectNear(a - b, MakeVector({-6, -4, -2, 0, 2, 4, 6}), 0);
  ExpectNear(-a, a * -1.0, 0);
  ExpectNear(a / 2, 0.5 * a, 0);
  EXPECT_EQ(a * b, 7 + 12 + 15 + 16 + 15 + 12 + 7);
  EXPECT_EQ(sqr(a), 140);
  EXPECT_DOUBLE_EQ(abs(a), sqrt(140.));
  EXPECT_NEAR(abs(normalize(a)), 1, 1e-15);

  vector c = a;
  c += b;
  ExpectNear(c, a + b, 0);
  c -= b;
  ExpectNear(c, a, 0);
  c *= 2;
  c /= 4;
  ExpectNear(c, a / 2, 0);
  c.negate();
  ExpectNear(c, a / -2, 0);
}

TEST(VectorTest, ElementwiseOperations) {
  const vector a = MakeVector({8, 6}), b = MakeVector({2, 3});
  vector result(2);
  ExpectNear(vadd(result, a, b), MakeVector({10, 9}), 0);
  ExpectNear(vsub(result, a, b), MakeVector({6, 3}), 0);
  ExpectNear(vmult(result, a, b), MakeVector({16, 18}), 0);
  ExpectNear(vdiv(result, a, b), MakeVector({4, 2}), 0);
}

TEST(VectorTest, CrossProduct) {
  const vector x = triple(1, 0, 0), y = triple(0, 1, 0);
  ExpectNear(x ^ y, triple(0, 0, 1), 0);
  triple result;
  ExpectNear(vcross(result, y, x), triple(0, 0, -1), 0);
}

TEST(VectorTest, Slices) {
  vector v = MakeVector({0, 1, 2, 3, 4});
  vector part(2);
  v.getSlice(3, part);
  ExpectNear(part, MakeVector({3, 4}), 0);
  v.setSlice(part, 0);
  ExpectNear(v, MakeVector({3, 4, 2, 3, 4}), 0);
  const double values[] = {8, 9};
  v.setSlice(values, 1, 2);
  ExpectNear(v, MakeVector({3, 8, 9, 3, 4}), 0);
}

TEST(VectorTest, SpatialTransposeSwapsHalves) {
  vector v(6), result(6);
  v.setSV(triple(1, 2, 3), triple(4, 5, 6));
  v.getSVTranspose(result);
  ExpectNear(result, MakeVector({4, 5, 6, 1, 2, 3}), 0);
}

TEST(TripleTest, DefaultsToZero) {
  ExpectNear(triple(), triple(0, 0, 0), 0);
  ExpectNear(triple(0), triple(0, 0, 0), 0);
}

TEST(TripleTest, Arithmetic) {
  const triple a(1, 2, 3), b(4, 5, 6);
  ExpectNear(a + b, triple(5, 7, 9), 0);
  ExpectNear(b - a, triple(3, 3, 3), 0);
  ExpectNear(-a, triple(-1, -2, -3), 0);
  ExpectNear(a * 2.0, 2.0 * a, 0);
  ExpectNear(b / 2.0, triple(2, 2.5, 3), 0);
  EXPECT_EQ(a * b, 32);
  EXPECT_EQ(sqr(a), 14);
  EXPECT_DOUBLE_EQ(abs(a), sqrt(14.));
  EXPECT_NEAR(abs(normalize(a)), 1, 1e-15);
  triple c = a;
  c += b;
  c -= a;
  c *= 3;
  c /= 3;
  ExpectNear(c, b, 1e-15);
}

TEST(TripleTest, CrossProduct) {
  const triple a(1, 2, 3), b(4, 5, 6);
  ExpectNear(a ^ b, triple(-3, 6, -3), 0);
  EXPECT_EQ(crossz(a, b), -3);
  triple result;
  ExpectNear(vcross(result, a, b), a ^ b, 0);
}

TEST(TripleTest, ElementwiseOperations) {
  const triple a(8, 6, 4), b(2, 3, 4);
  triple result;
  ExpectNear(vmult(result, a, b), triple(16, 18, 16), 0);
  ExpectNear(vdiv(result, a, b), triple(4, 2, 1), 0);
}

TEST(IsNanTest, DetectsNan) {
  EXPECT_FALSE(isNan(1.0));
  EXPECT_TRUE(isNan(NAN));
  EXPECT_FALSE(isNan(triple(1, 2, 3)));
  EXPECT_TRUE(isNan(triple(1, NAN, 3)));
}

}  // namespace
