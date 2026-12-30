#include "dyno_fixture.h"

#include <cstdio>

namespace {

// Mass, center, and inertia about the center of a solid, from its surface.
struct Solid {
  explicit Solid(mpoly *p) {
    p->process();
    EXPECT_TRUE(computeInertialsVolInt(p, mass, center, inertia));
  }
  double mass;
  triple center;
  matrix3 inertia;
};

double Area(int sides, double radius) {
  return 0.5 * sides * radius * radius * sin(2 * M_PI / sides);
}

TEST(GeometryTest, Block) {
  mpoly *p = createBlock(triple(1, 2, 3), triple(4, 5, 6), 10, G_BLUE1);
  const Solid s(p);
  EXPECT_NEAR(s.mass, 60, 1e-9);
  ExpectNear(s.center, triple(4.5, 6, 7.5), 1e-9);
  EXPECT_NEAR(s.inertia(0, 0), 60 * (4 + 9) / 12., 1e-9);
  EXPECT_NEAR(s.inertia(1, 1), 60 * (1 + 9) / 12., 1e-9);
  EXPECT_NEAR(s.inertia(2, 2), 60 * (1 + 4) / 12., 1e-9);
  EXPECT_NEAR(s.inertia(0, 1), 0, 1e-9);
  delete p;
}

TEST(GeometryTest, RegularPrism) {
  mpoly *p = makeRegularPrism(8, 2, 0.5, 10, G_BLUE1);
  const Solid s(p);
  EXPECT_NEAR(s.mass, 10 * 2 * Area(8, 0.5), 1e-9);
  delete p;
}

TEST(GeometryTest, AdjustedDensityGivesMassOfCylinder) {
  for (int n : {4, 6, 13}) {
    mpoly *p = makeRegularPrism(n, 2, 0.5, 10 * adjustDensity(n), G_BLUE1);
    EXPECT_NEAR(Solid(p).mass, 10 * 2 * M_PI * 0.25, 1e-9);
    delete p;
  }
}

TEST(GeometryTest, HollowPrism) {
  const double wall = 0.1;
  std::vector<mpoly *> *list =
      makeRegularHollowPrism(6, 2, 0.5, wall, 10, G_BLUE1);
  ASSERT_GT(isize(*list), 0);
  double mass = 0;
  for (int i = 0; i < isize(*list); i++) {
    mpoly *p = (*list)[i];
    mass += Solid(p).mass;
    delete p;
  }
  delete list;
  const double inner = computeInnerRadius(6, 0.5, wall);
  EXPECT_NEAR(computeOuterRadius(6, inner, wall), 0.5, 1e-12);
  EXPECT_NEAR(mass, 20 * (Area(6, 0.5) - Area(6, inner)), 1e-9);
}

TEST(GeometryTest, SphereConvergesToBall) {
  double z;
  mpoly *p = createSphere(0.5, 10, 40, 40, G_BLUE1, G_BLUE2, z);
  const Solid s(p);
  const double mass = 10 * 4 / 3. * M_PI * 0.125;
  EXPECT_NEAR(s.mass, mass, 0.02 * mass);
  ExpectNear(s.center, triple(0, 0, 0), 1e-9);
  EXPECT_NEAR(s.inertia(0, 0), 0.4 * mass * 0.25, 0.04 * mass * 0.1);
  EXPECT_NEAR(z, computeSphereActualZ(0.5, 40, 40), 1e-12);
  EXPECT_LE(z, 0.5);
  delete p;
}

TEST(GeometryTest, ExtrudedPolygon) {
  triple points[3] = {triple(0, 0, 0), triple(1, 0, 0), triple(0, 1, 0)};
  mpoly *p = extrudePolygon(3, points, triple(0, 0, 2), 3, G_BLUE1, 0);
  const Solid s(p);
  EXPECT_NEAR(fabs(s.mass), 3, 1e-9);
  ExpectNear(s.center, triple(1 / 3., 1 / 3., 1), 1e-9);
  delete p;
}

TEST(GeometryTest, RoundedRectangle) {
  mpoly *p = makeRoundedRectangle(0.5, 1, 0.2, 10, G_BLUE1);
  EXPECT_NEAR(fabs(Solid(p).mass), 10 * 0.2 * (1 + 0.5 * Area(8, 0.5)), 1e-9);
  delete p;
}

TEST(GeometryTest, BoxBeam) {
  part *p = makeBoxBeam(2, 0.3, 0.4, 0.1, 0.2, 10, 0, G_BLUE1);
  double mass = 0;
  for (int i = 0; i < isize(*p->mpolyList); i++) {
    mass += Solid((*p->mpolyList)[i].get()).mass;
  }
  EXPECT_NEAR(mass, 10 * 2 * (0.4 * 0.2 - 0.3 * 0.1), 1e-9);
  delete p;
}

TEST(GeometryTest, TransformedPolyhedron) {
  mpoly *p = createBlock(triple(1, 2, 3), triple(0, 0, 0), 10, G_BLUE1);
  const quaternion q(cos(M_PI / 4), 0, 0, sin(M_PI / 4));
  transformPolyCoords(p, triple(1, 0, 0), q);
  const Solid s(p);
  EXPECT_NEAR(s.mass, 60, 1e-9);
  EXPECT_NEAR(s.inertia(0, 0), 60 * (1 + 9) / 12., 1e-9);
  EXPECT_NEAR(s.inertia(1, 1), 60 * (4 + 9) / 12., 1e-9);
  delete p;
}

TEST(GeometryTest, ReadsPolyhedron) {
  FILE *fp = tmpfile();
  fprintf(fp,
          "1000 1 0 0 8 0 0 0 1 0 0 1 1 0 0 1 0 0 0 1 1 0 1 1 1 1 0 1 1 "
          "6 4 3 2 1 0 4 4 5 6 7 4 0 1 5 4 4 2 3 7 6 4 1 2 6 5 4 0 4 7 3 ");
  rewind(fp);
  const std::unique_ptr<mpoly> p = readMPoly(fp);
  fclose(fp);
  ASSERT_NE(p, nullptr);
  const Solid s(p.get());
  EXPECT_NEAR(s.mass, 1000, 1e-6);
  ExpectNear(s.center, triple(0.5, 0.5, 0.5), 1e-9);
}

TEST(GeometryTest, ReadsElevationMap) {
  FILE *fp = tmpfile();
  fprintf(fp, "0 1 2 3 4 5");
  rewind(fp);
  const std::unique_ptr<mpoly> p = daReadElevationMap(fp, 3, 2, 0.5, 2, 1, 2);
  fclose(fp);
  ASSERT_NE(p, nullptr);
  EXPECT_EQ(isize(p->pts), 6);
  ExpectNear(p->pts[0], triple(1, 2, 0));
  double low = 1e9, high = -1e9;
  for (int i = 0; i < isize(p->pts); i++) {
    low = std::min(low, p->pts[i](2));
    high = std::max(high, p->pts[i](2));
  }
  EXPECT_EQ(low, 0);
  EXPECT_EQ(high, 5);
}

TEST(GeometryTest, RejectsIncompleteElevationMap) {
  FILE *fp = tmpfile();
  fprintf(fp, "0 1 2");
  rewind(fp);
  EXPECT_EQ(daReadElevationMap(fp, 3, 2, 1, 1), nullptr);
  fclose(fp);
}

}  // namespace
