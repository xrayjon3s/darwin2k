#include <mesh.h>

#include <gtest/gtest.h>

#include <cmath>

namespace viewer {
namespace {

Vertex vertexAt(float x, float y, float z) { return {{x, y, z}, {}, {}}; }

TEST(BoundsTest, EmptyMeshHasEmptyBounds) {
  EXPECT_TRUE(meshBounds(Mesh()).empty());
}

TEST(BoundsTest, EnclosesAllVertices) {
  Mesh mesh;
  mesh.vertices = {vertexAt(1, 0, 5), vertexAt(3, -2, 5), vertexAt(2, 4, 7)};
  Bounds bounds = meshBounds(mesh);
  EXPECT_FALSE(bounds.empty());
  EXPECT_EQ(bounds.center(), (Vec3{2, 1, 6}));
  EXPECT_DOUBLE_EQ(bounds.radius(), std::sqrt(1 + 9 + 1));
  EXPECT_EQ(bounds.corner(0), (Vec3{1, -2, 5}));
  EXPECT_EQ(bounds.corner(7), (Vec3{3, 4, 7}));
}

TEST(LineSetTest, StoresTwoPointsPerLine) {
  LineSet lines;
  lines.add({0, 0, 0}, {1, 2, 3}, {0, 1, 0});
  ASSERT_EQ(lines.points().size(), 2u);
  EXPECT_FLOAT_EQ(lines.points()[1].position[2], 3);
  EXPECT_FLOAT_EQ(lines.points()[0].color[1], 1);
  lines.clear();
  EXPECT_TRUE(lines.points().empty());
}

TEST(ViewMathTest, RigidInverseUndoesTransformation) {
  double c = std::cos(0.3), s = std::sin(0.3);
  Mat4 m = {c, s, 0, 0, -s, c, 0, 0, 0, 0, 1, 0, 1, 2, 3, 1};
  Vec3 p = {4, -5, 6};
  Vec3 q = transformPoint(rigidInverse(m), transformPoint(m, p));
  for (int i = 0; i < 3; i++) EXPECT_NEAR(q[i], p[i], 1e-12);

  Mat4 product = m * rigidInverse(m);
  for (int i = 0; i < 16; i++) EXPECT_NEAR(product[i], identity()[i], 1e-12);
}

}  // namespace
}  // namespace viewer
