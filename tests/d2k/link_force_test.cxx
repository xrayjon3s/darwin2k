#include "d2k_fixture.h"

#include <linkForce.h>

namespace {

TEST(StressTest, VonMises) {
  EXPECT_NEAR(computeVonMisesStress(5, 0, 0, 0, 0, 0), 5, 1e-12);
  EXPECT_NEAR(computeVonMisesStress(5, 5, 5, 0, 0, 0), 0, 1e-12);
  EXPECT_NEAR(computeVonMisesStress(0, 0, 0, 2, 0, 0), 2 * sqrt(3.), 1e-12);
}

TEST(StressTest, CylinderInertias) {
  double i, j, a;
  computeCylindricalInertias(2, 1, i, j, a);  // solid
  EXPECT_NEAR(i, M_PI / 4, 1e-12);
  EXPECT_NEAR(j, M_PI / 2, 1e-12);
  EXPECT_NEAR(a, M_PI, 1e-12);
}

TEST(StressTest, CubicMaximum) {
  double max;
  // x^3 - 3x on [-1.5, 1.2]: extrema of 2 at -1 and of -2 at 1
  auto f = [](double x) { return x * x * x - 3 * x; };
  auto df = [](double x) { return 3 * x * x - 3; };
  EXPECT_NEAR(findCubicMax(-1.2, 0.5, f(-1.2), f(0.5), df(-1.2), df(0.5), max),
              -1, 1e-9);
  EXPECT_NEAR(max, 2, 1e-9);
}

// A cantilever without mass along x with a force at its tip.
class BeamTest : public ::testing::Test {
 protected:
  linkForceContext Context(const triple &force, const triple &moment) {
    matrix inertia(3, 3);
    inertia = 0;
    return linkForceContext(triple(0, 0, 0), triple(kLength, 0, 0),
                            triple(kLength / 2, 0, 0), force, moment,
                            triple(0, 0, 0), triple(0, 0, 0), triple(0, 0, 0),
                            0, inertia);
  }
  const double kLength = 2;
};

}  // namespace
