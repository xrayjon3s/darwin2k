#define D2K_INTERNAL
// Ahead of the system headers: unistd.h declares a function called link, which
// hides our class.
#include <dyno.h>
#include <dynoAux.h>
#include <dynoUser.h>
#include <paramParser.h>

#include <sceneAdapter.h>

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <memory>
#include <string>

namespace viewer {
namespace {

void expectNear(const Vec3 &a, const Vec3 &b) {
  for (int i = 0; i < 3; i++) EXPECT_NEAR(a[i], b[i], 1e-9) << "element " << i;
}

/// a quarter turn around the z axis
quaternion quarterTurn() {
  return quaternion(std::cos(M_PI / 4), triple(0, 0, std::sin(M_PI / 4)));
}

/// a square in the xy plane
std::unique_ptr<mpoly> makeSquare() {
  std::unique_ptr<mpoly> mp(new mpoly);
  mp->npts = 4;
  mp->pts = new triple[4];
  mp->pts[0] = triple(0, 0, 0);
  mp->pts[1] = triple(1, 0, 0);
  mp->pts[2] = triple(1, 1, 0);
  mp->pts[3] = triple(0, 1, 0);
  mp->nfaces = 1;
  mp->faces = new polyhedronFace[1];
  polyhedronFace &f = mp->faces[0];
  f.npts = 4;
  f.indices = new int[4]{0, 1, 2, 3};
  f.mp = mp.get();
  const float color[3] = {0.5f, 0.25f, 1};
  mp->setColor(color);
  return mp;
}

TEST(SceneAdapterTest, ConvertsOrientationAndPosition) {
  Mat4 m = toMat4(quarterTurn(), triple(10, 20, 30));
  expectNear(transformPoint(m, {0, 0, 0}), {10, 20, 30});
  expectNear(transformPoint(m, {1, 0, 0}), {10, 21, 30});
  expectNear(transformPoint(m, {0, 1, 0}), {9, 20, 30});
}

TEST(SceneAdapterTest, LinkTurnsAroundItsCenterOfMass) {
  class link l;
  l.com = triple(1, 2, 3);
  l.x = triple(5, 5, 5);
  l.Q = quarterTurn();
  Mat4 m = linkPose(l);
  expectNear(transformPoint(m, {1, 2, 3}), {5, 5, 5});
  expectNear(transformPoint(m, {2, 2, 3}), {5, 6, 5});
}

TEST(SceneAdapterTest, SplitsFacesIntoTriangles) {
  Mesh mesh;
  std::unique_ptr<mpoly> mp = makeSquare();
  addToMesh(mp.get(), true, &mesh);
  ASSERT_EQ(mesh.vertices.size(), 6u);
  for (const Vertex &v : mesh.vertices) {
    EXPECT_FLOAT_EQ(v.normal[2], 1);
    EXPECT_FLOAT_EQ(v.color[1], 0.25);
  }
  EXPECT_FLOAT_EQ(mesh.vertices[5].position[1], 1);
}

TEST(SceneAdapterTest, LeavesOutHiddenFaces) {
  Mesh mesh;
  std::unique_ptr<mpoly> mp = makeSquare();
  mp->faces[0].noDisplay = 1;
  addToMesh(mp.get(), true, &mesh);
  EXPECT_TRUE(mesh.vertices.empty());
}

TEST(SceneAdapterTest, UsesVertexNormalsForSmoothShadingOnly) {
  std::unique_ptr<mpoly> mp = makeSquare();
  mp->faces[0].narr = new triple[4];
  for (int i = 0; i < 4; i++) mp->faces[0].narr[i] = triple(1, 0, 0);
  Mesh smooth, flat;
  addToMesh(mp.get(), true, &smooth);
  addToMesh(mp.get(), false, &flat);
  EXPECT_FLOAT_EQ(smooth.vertices[0].normal[0], 1);
  EXPECT_FLOAT_EQ(flat.vertices[0].normal[2], 1);
}

SceneSettings parse(const std::string &text) {
  // Tests can run at the same time, so each needs a file of its own.
  std::string filename =
      testing::TempDir() + "scene_adapter_test_" +
      testing::UnitTest::GetInstance()->current_test_info()->name() + ".p";
  std::ofstream(filename) << text;
  paramParser parser;
  EXPECT_TRUE(parser.parseFile(filename.c_str()));
  SceneSettings settings;
  readSceneSettings(&parser, &settings);
  return settings;
}

TEST(ReadSceneSettings, ReadsVariablesOfTheOldDisplays) {
  SceneSettings s = parse(
      "double eyePosX = 3.0;\n"
      "double eyePosY = 9.5;\n"
      "double eyePosZ = 2.5;\n"
      "float backgroundG = 1.0;\n"
      "double fov = 45.0;\n"
      "int xsize = 500;\n"
      "int smoothShading = 0;\n"
      "int relativeToBase = 1;\n");
  EXPECT_EQ(s.eyePos, (Vec3{3, 9.5, 2.5}));
  EXPECT_EQ(s.background, (std::array<float, 3>{0, 1, 0}));
  EXPECT_DOUBLE_EQ(s.fov, 45);
  EXPECT_EQ(s.xsize, 500);
  EXPECT_FALSE(s.smoothShading);
  EXPECT_TRUE(s.relativeToBase);
}

TEST(ReadSceneSettings, KeepsDefaultsOfMissingVariables) {
  SceneSettings s = parse("double lookAtY = 2.0;\n");
  EXPECT_EQ(s.lookAt, (Vec3{0, 2, 0}));
  EXPECT_EQ(s.vup, (Vec3{0, 1, 0}));
  EXPECT_EQ(s.ysize, 480);
  EXPECT_TRUE(s.useLowDetail);
}

}  // namespace
}  // namespace viewer
