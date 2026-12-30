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

TEST(StressTest, ParabolaMaximum) {
  double max;
  // 1 - (x - 1)^2 on [0, 3]: smallest at the end
  EXPECT_NEAR(findParabolaMax(0, 3, 0, -3, 2, -4, max), 3, 1e-12);
  EXPECT_NEAR(max, -3, 1e-12);
  // 4 - (x - 1)^2 on [0, 1.5]
  EXPECT_NEAR(findParabolaMax(0, 1.5, 3, 3.75, 2, -1, max), 1, 1e-12);
  EXPECT_NEAR(max, 4, 1e-12);
  // linear functions
  EXPECT_NEAR(findParabolaMax(1, 2, 5, 4, -1, -1, max), 1, 1e-12);
  EXPECT_NEAR(max, 5, 1e-12);
  EXPECT_NEAR(findParabolaMax(1, 2, -4, -5, -1, -1, max), 2, 1e-12);
  EXPECT_NEAR(max, -5, 1e-12);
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

TEST_F(BeamTest, MomentGrowsTowardBase) {
  linkForceContext beam = Context(triple(0, 0, 10), triple(0, 0, 0));
  double max;
  const double d = beam.findMaxMoment(0, kLength, triple(0, 1, 0), max);
  EXPECT_NEAR(d, 0, 1e-9);
  EXPECT_NEAR(fabs(max), 20, 1e-9);
  triple shear;
  beam.findMaxShearForce(0, kLength, shear);
  EXPECT_NEAR(abs(shear), 10, 1e-9);
}

TEST_F(BeamTest, DeflectionOfCantilever) {
  const double ei = 100, gj = 50, ea = 1000, force = 0.1, moment = 0.2;
  triple dx;
  quaternion dq;
  linkForceContext bent = Context(triple(0, 0, force), triple(0, 0, 0));
  bent.computeDeflection(0, kLength, 1, 1, 1, 10, ei, gj, dx, dq);
  EXPECT_NEAR(abs(dx), force * pow(kLength, 3) / (3 * ei), 1e-7);
  EXPECT_NEAR(2 * acos(fabs(dq.w())), force * kLength * kLength / (2 * ei),
              1e-6);

  linkForceContext twisted = Context(triple(0, 0, 0), triple(moment, 0, 0));
  twisted.computeDeflection(0, kLength, 1, 1, 1, 10, ei, gj, dx, dq);
  EXPECT_NEAR(2 * acos(fabs(dq.w())), moment * kLength / gj, 1e-6);

  linkForceContext stretched = Context(triple(force, 0, 0), triple(0, 0, 0));
  stretched.computeDeflection(0, kLength, 1, 1, 1, 10, ei, gj, dx, dq);
  EXPECT_NEAR(abs(dx), force * kLength / ea, 1e-9);
}

}  // namespace
