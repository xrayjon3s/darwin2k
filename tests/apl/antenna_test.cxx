// Must come first: see d2k_fixture.h
#include <systemIncs.h>

#include <gtest/gtest.h>

#include <antennaPath.h>
#include <apModules.h>
#include <dyno.h>
#include <matrix_matchers.h>
#include <sineTerrain.h>

#include <cmath>
#include <memory>

namespace {

TEST(SineProfileTest, DerivativesMatchFiniteDifferences) {
  const sineProfile ground(0.3, 9);
  const double h = 1e-6;
  for (double x = -5; x < 5; x += 0.7) {
    EXPECT_NEAR(ground.slope(x),
                (ground.height(x + h) - ground.height(x - h)) / (2 * h), 1e-8);
    EXPECT_NEAR(ground.curvature(x),
                (ground.slope(x + h) - ground.slope(x - h)) / (2 * h), 1e-8);
    double x0, z0, x1, z1, wx, wz, dx, dz;
    ground.wheelCenter(x - h, 0.4, x0, z0);
    ground.wheelCenter(x + h, 0.4, x1, z1);
    ground.wheelCenter(x, 0.4, wx, wz, &dx, &dz);
    EXPECT_NEAR(dx, (x1 - x0) / (2 * h), 1e-7);
    EXPECT_NEAR(dz, (z1 - z0) / (2 * h), 1e-7);
    EXPECT_NEAR(std::hypot(wx - x, wz - ground.height(x)), 0.4, 1e-12);
  }
}

TEST(SineProfileTest, FollowerKeepsItsDistance) {
  // the second one is very rough
  for (const auto &ground : {sineProfile(0.3, 9), sineProfile(1.5, 4)}) {
    for (double front = 0; front < 20; front += 0.37) {
      const double back = ground.findFollower(front, 1.5, 0.3);
      EXPECT_LT(back, front);
      double fx, fz, bx, bz;
      ground.wheelCenter(front, 0.3, fx, fz);
      ground.wheelCenter(back, 0.3, bx, bz);
      EXPECT_NEAR(std::hypot(fx - bx, fz - bz), 1.5, 1e-9);
    }
  }
}

class TerrainVehicleTest
    : public ::testing::TestWithParam<terrainVehicle::chassisType> {};

TEST_P(TerrainVehicleTest, IsLevelOnFlatGround) {
  const sineProfile flat(0, 9);
  terrainVehicle vehicle(GetParam(), flat, flat, 1.6, 1.5, 0.3);
  vehicle.move(3);
  EXPECT_NEAR(vehicle.roll, 0, 1e-12);
  EXPECT_NEAR(vehicle.pitch, 0, 1e-12);
}

TEST_P(TerrainVehicleTest, HasThePitchOfASlope) {
  // almost a constant slope of 2*pi*100/6283.2 = 0.1
  const sineProfile hill(100, 2000 * M_PI);
  terrainVehicle vehicle(GetParam(), hill, hill, 1.6, 1.5, 0.3);
  vehicle.move(1);
  EXPECT_NEAR(vehicle.pitch, std::atan(0.1), 1e-5);
  EXPECT_NEAR(vehicle.roll, 0, 1e-12);
}

TEST_P(TerrainVehicleTest, RollsAwayFromTheHigherSide) {
  // the left side climbs, and the right one stays level
  terrainVehicle vehicle(GetParam(), sineProfile(100, 2000 * M_PI),
                         sineProfile(0, 9), 1.6, 1.5, 0.3);
  vehicle.move(4);
  EXPECT_GT(vehicle.roll, 0.1);
  terrainVehicle mirrored(GetParam(), sineProfile(0, 9),
                          sineProfile(100, 2000 * M_PI), 1.6, 1.5, 0.3);
  mirrored.move(4);
  EXPECT_NEAR(mirrored.roll, -vehicle.roll, 1e-12);
  EXPECT_NEAR(mirrored.pitch, vehicle.pitch, 1e-12);
}

INSTANTIATE_TEST_SUITE_P(Chassis, TerrainVehicleTest,
                         ::testing::Values(terrainVehicle::CONVENTIONAL,
                                           terrainVehicle::NOMAD,
                                           terrainVehicle::ROCKER_BOGIE));

TEST(AntennaPathTest, TargetDirection) {
  antennaPath path;
  ExpectNear(antennaPath::direction(path.orientation[0]), triple(1, 0, 0));
  path.el = M_PI / 2;
  path.updateTarget();
  ExpectNear(antennaPath::direction(path.orientation[0]), triple(0, 0, 1));
  path.az = M_PI / 2;
  path.el = M_PI / 6;
  path.updateTarget();
  ExpectNear(antennaPath::direction(path.orientation[0]),
             triple(0, std::cos(M_PI / 6), std::sin(M_PI / 6)));
  // rotations around that direction don't count
  ExpectNear(
      path.makeRotationProjection(antennaPath::direction(path.orientation[0])),
      triple(0, 0, 0));
}

TEST(AntennaPathTest, RotationReachesTheTarget) {
  matrix3 all;
  all.makeIdentity();
  const triple z1 = normalize(triple(1, 2, 3));
  for (const triple &z2 :
       {normalize(triple(-1, 0.5, 2)), z1, triple(-1 * z1)}) {
    const triple rot = antennaPath::computeRotation(z1, z2, all);
    const double angle = abs(rot);
    const quaternion q =
        angle > 0 ? quaternion(cos(angle / 2), sin(angle / 2) / angle * rot)
                  : quaternion(0);
    ExpectNear(q * z1 * ~q, z2, 1e-9);
  }
}

TEST(AntennaPathTest, RotationUsesPossibleAxes) {
  // an azimuth joint can only turn around z
  matrix3 onlyZ;
  onlyZ.makeIdentity();
  onlyZ(0, 0) = onlyZ(1, 1) = 0;
  ExpectNear(antennaPath::computeRotation(triple(1, 0, 0),
                                          normalize(triple(1, 1, 0.2)), onlyZ),
             triple(0, 0, M_PI / 4), 1e-9);
  // and doesn't move a vertical antenna
  ExpectNear(antennaPath::computeRotation(triple(0, 0, 1),
                                          normalize(triple(1, 1, 1)), onlyZ),
             triple(0, 0, 0));
}

}  // namespace
