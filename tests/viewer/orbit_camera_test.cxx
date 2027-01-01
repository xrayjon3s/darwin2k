#include <orbitCamera.h>

#include <gtest/gtest.h>

#include <cmath>

namespace viewer {
namespace {

const double kPi = 3.14159265358979323846;

void expectNear(const Vec3 &a, const Vec3 &b) {
  for (int i = 0; i < 3; i++) EXPECT_NEAR(a[i], b[i], 1e-9) << "element " << i;
}

/// position on the screen, from -1 to 1 in both directions, and depth
Vec3 project(const OrbitCamera &camera, const Vec3 &p, double aspect = 1) {
  Mat4 m = camera.projectionMatrix(aspect) * camera.viewMatrix();
  double w = m[3] * p[0] + m[7] * p[1] + m[11] * p[2] + m[15];
  return (1 / w) * transformPoint(m, p);
}

class OrbitCameraTest : public testing::Test {
 protected:
  // Looks along the y axis, with x to the right and z up.
  OrbitCameraTest() { camera.setView({1, -5, 2}, {1, 0, 2}, {0, 0, 1}); }

  OrbitCamera camera;
};

TEST_F(OrbitCameraTest, ViewMatrixHasEyeAtOriginAndLooksAlongMinusZ) {
  expectNear(camera.eye(), {1, -5, 2});
  Mat4 view = camera.viewMatrix();
  expectNear(transformPoint(view, {1, -5, 2}), {0, 0, 0});
  expectNear(transformPoint(view, {1, 0, 2}), {0, 0, -5});
  expectNear(transformPoint(view, {2, 0, 2}), {1, 0, -5});
  expectNear(transformPoint(view, {1, 0, 3}), {0, 1, -5});
}

TEST_F(OrbitCameraTest, MoveByKeepsDirection) {
  const Vec3 before = project(camera, {1.5, 0, 2.5});
  camera.moveBy({3, 4, -1});
  expectNear(camera.eye(), {4, -1, 1});
  expectNear(project(camera, {4.5, 4, 1.5}), before);
  // moving the camera is the same as moving the world the other way
  camera.moveBy({-3, -4, 1});
  const Mat4 m = camera.viewMatrix() * translation({-3, -4, 1});
  camera.moveBy({3, 4, -1});
  for (int i = 0; i < 16; i++) EXPECT_NEAR(m[i], camera.viewMatrix()[i], 1e-9);
}

TEST_F(OrbitCameraTest, ProjectionCoversFieldOfView) {
  camera.fov = 90;
  // At a distance of 5, the image is 10 high.
  expectNear(project(camera, {1, 0, 7}), {0, 1, project(camera, {1, 0, 2})[2]});
  EXPECT_NEAR(project(camera, {11, 0, 2}, 2)[0], 1, 1e-9);
}

TEST_F(OrbitCameraTest, ClippingPlanesMapToDepthRange) {
  camera.nearClip = 1;
  camera.farClip = 20;
  EXPECT_NEAR(project(camera, {1, -4, 2})[2], -1, 1e-9);
  EXPECT_NEAR(project(camera, {1, 15, 2})[2], 1, 1e-9);
}

TEST_F(OrbitCameraTest, OrbitKeepsTargetAndDistance) {
  camera.orbit(0.7, 0.4);
  expectNear(camera.target(), {1, 0, 2});
  EXPECT_NEAR(length(camera.eye() - camera.target()), 5, 1e-9);
}

TEST_F(OrbitCameraTest, OrbitTurnsAroundUpDirection) {
  // Turning the scene to the right moves the camera to the left.
  camera.orbit(kPi / 2, 0);
  expectNear(camera.eye(), {-4, 0, 2});
}

TEST_F(OrbitCameraTest, ElevationStopsAtTheTop) {
  camera.orbit(0, 10);
  expectNear(camera.eye(), {1, 0, 7});
  Mat4 view = camera.viewMatrix();
  expectNear(transformPoint(view, {2, 0, 2}), {1, 0, -5});
  expectNear(transformPoint(view, {1, 1, 2}), {0, 1, -5});
}

TEST_F(OrbitCameraTest, PanMovesTargetOnTheScreen) {
  camera.orbit(0.3, 0.2);
  Vec3 target = camera.target();
  camera.pan(0.25, 0.1);
  Vec3 p = project(camera, target);
  // The screen coordinates range from -1 to 1, so half a unit is a quarter.
  EXPECT_NEAR(p[0], 0.5, 1e-9);
  EXPECT_NEAR(p[1], 0.2, 1e-9);
}

TEST_F(OrbitCameraTest, ZoomScalesDistance) {
  camera.zoom(2);
  EXPECT_NEAR(camera.distance(), 10, 1e-9);
  camera.zoom(0);
  camera.zoom(-1);
  EXPECT_NEAR(camera.distance(), 10, 1e-9);
}

TEST_F(OrbitCameraTest, ZoomingOutDoesNotClipTheTarget) {
  camera.farClip = 6;
  camera.zoom(100);
  double depth = project(camera, camera.target())[2];
  EXPECT_GT(depth, -1);
  EXPECT_LT(depth, 1);
}

TEST_F(OrbitCameraTest, ZoomKeepsPointOnTheScreen) {
  camera.orbit(0.3, 0.2);
  Vec3 target = camera.target();
  camera.pan(0.25, 0.1);
  camera.zoom(0.1, 0.25, 0.1);
  Vec3 p = project(camera, target);
  EXPECT_NEAR(p[0], 0.5, 1e-9);
  EXPECT_NEAR(p[1], 0.2, 1e-9);
  EXPECT_NEAR(camera.distance(), 0.5, 1e-9);
}

TEST_F(OrbitCameraTest, SetDistanceKeepsTheEye) {
  camera.orbit(0.3, 0.2);
  Vec3 eye = camera.eye();
  Mat4 view = camera.viewMatrix();
  camera.setDistance(17);
  expectNear(camera.eye(), eye);
  EXPECT_NEAR(camera.distance(), 17, 1e-9);
  for (int i = 0; i < 16; i++)
    EXPECT_NEAR(camera.viewMatrix()[i], view[i], 1e-9);
}

TEST_F(OrbitCameraTest, SceneIsNotClipped) {
  // A long truss, with the camera close to one end and looking along it
  camera.setScene({1, 25, 2}, 30);
  double depth = project(camera, {1, 55, 2})[2];
  EXPECT_GT(depth, -1);
  EXPECT_LT(depth, 1);
  // Zooming in does not change that.
  camera.zoom(0.01);
  EXPECT_LT(project(camera, {1, 55, 2})[2], 1);
  EXPECT_GT(project(camera, camera.target())[2], -1);
  // A scene that is far away does not use up the depth range before it.
  camera.setScene({1, 995, 2}, 10);
  EXPECT_LT(project(camera, {1, 985, 2})[2], 0.8);
  EXPECT_GT(project(camera, {1, 985, 2})[2], -1);
  // One behind the camera is no problem either.
  camera.setScene({1, -995, 2}, 10);
  depth = project(camera, camera.target())[2];
  EXPECT_GT(depth, -1);
  EXPECT_LT(depth, 1);
}

TEST_F(OrbitCameraTest, DepthToDistance) {
  camera.setScene({1, 25, 2}, 30);
  for (double y : {-4.0, 0.0, 30.0}) {
    double depth = (project(camera, {3, y, 1}, 2)[2] + 1) / 2;
    EXPECT_NEAR(camera.depthToDistance(depth), y + 5, 1e-6);
  }
}

TEST_F(OrbitCameraTest, ResetReturnsToView) {
  camera.orbit(1, 1);
  camera.pan(1, 1);
  camera.zoom(3);
  camera.reset();
  expectNear(camera.eye(), {1, -5, 2});
  expectNear(camera.target(), {1, 0, 2});
}

TEST_F(OrbitCameraTest, ShowSphereFitsIt) {
  const Vec3 center = {3, 4, 5};
  for (double aspect : {0.5, 1.0, 2.0}) {
    camera.showSphere(center, 2, aspect);
    expectNear(camera.target(), center);
    // The top of the sphere as seen from the camera
    EXPECT_LE(project(camera, {3, 4, 7}, aspect)[1], 1) << aspect;
    EXPECT_LE(project(camera, {5, 4, 5}, aspect)[0], 1) << aspect;
    EXPECT_GE(project(camera, {5, 4, 5}, aspect)[0], 0.3) << aspect;
  }
}

TEST_F(OrbitCameraTest, DegenerateViewsStayFinite) {
  camera.setView({0, 0, 5}, {0, 0, 0}, {0, 0, 1});
  expectNear(camera.eye(), {0, 0, 5});
  expectNear(transformPoint(camera.viewMatrix(), {0, 0, 0}), {0, 0, -5});

  camera.setView({1, 1, 1}, {1, 1, 1}, {0, 0, 0});
  for (double value : camera.viewMatrix()) EXPECT_TRUE(std::isfinite(value));
}

}  // namespace
}  // namespace viewer
