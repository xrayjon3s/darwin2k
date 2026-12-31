// Must come first: see d2k_fixture.h
#include <d2k_fixture.h>

#include <path.h>
#include <skyComponents.h>
#include <skyModules.h>

#include <memory>

namespace {

triple Origin(const tmatrix &t) {
  triple x;
  quaternion q;
  decomposeTmatrix(q, x, t);
  return x;
}

/// one of the axes of a frame
triple Axis(const tmatrix &t, const triple &axis) {
  return t * axis - t * triple(0, 0, 0);
}

class SkyTest : public D2kTest {
 protected:
  void SetUp() override {
    structure.len = 4;
    structure.tubeDiameter = 0.05;
    structure.mass = 30;
    ASSERT_TRUE(structure.createGeometry());
    beam.len = 2;
    beam.tubeDiameter = 0.05;
    beam.mass = 20;
    ASSERT_TRUE(beam.createGeometry());
  }

  trussSection structure;
  trussPayload beam;
};

TEST_F(SkyTest, TubesHaveTheGivenMass) {
  EXPECT_NEAR(structure.l->mass, 30, 1e-6);
  EXPECT_NEAR(beam.l->mass, 20, 1e-6);
}

TEST_F(SkyTest, CenterOfMassIsThatOfSolidTubes) {
  // the mean of the centers of the three tubes
  ExpectNear(structure.l->com, triple(10. / 3, 2, 2. / 3), 1e-6);
  ExpectNear(beam.l->com, triple(0, 0, 0), 1e-6);
}

TEST_F(SkyTest, TubesFormAChain) {
  for (int i = 0; i < trussSection::NUM_SEGMENTS; i++) {
    const trussSegment *seg = structure.getSegment(i);
    ASSERT_NE(seg, nullptr);
    EXPECT_NEAR(abs(seg->p2 - seg->p1), 4, 1e-9);
    if (i > 0) {
      const trussSegment *last = structure.getSegment(i - 1);
      ExpectNear(seg->p1, last->p2, 1e-9);
      EXPECT_NEAR(seg->y * last->y, 0, 1e-9);
    }
  }
  EXPECT_EQ(structure.getSegment(-1), nullptr);
  EXPECT_EQ(structure.getSegment(3), nullptr);
}

TEST_F(SkyTest, HandsAreOnTheTubes) {
  tmatrix t;
  for (int i = 0; i < trussSection::NUM_SEGMENTS; i++) {
    const trussSegment *seg = structure.getSegment(i);
    ASSERT_TRUE(structure.computeFramePosition(t, i, 1, 0));
    ExpectNear(Origin(t), seg->p1 + seg->y, 1e-9);
    ExpectNear(Axis(t, triple(0, 0, 1)), seg->z, 1e-9);
    // from the end
    ASSERT_TRUE(structure.computeFramePosition(t, i, -1, 0));
    ExpectNear(Origin(t), seg->p2 - seg->y, 1e-9);
    // rolling goes around the tube, and twisting around the axis of the hand
    ASSERT_TRUE(structure.computeFramePosition(t, i, 1, 0, 0.5));
    ExpectNear(Axis(t, triple(0, 1, 0)), seg->y, 1e-9);
    ASSERT_TRUE(structure.computeFramePosition(t, i, 1, 0.5));
    ExpectNear(Axis(t, triple(0, 0, 1)), seg->z, 1e-9);
  }
  EXPECT_FALSE(structure.computeFramePosition(t, 3, 1, 0));
}

TEST_F(SkyTest, BadDimensionsAreRejected) {
  trussPayload bad;
  bad.len = 1;
  bad.tubeDiameter = 0.05;
  EXPECT_FALSE(bad.createGeometry());  // no mass
}

template <class T>
void CheckConnectors(int expected) {
  T module;
  EXPECT_EQ(module.numConnectors(), expected);
  ASSERT_NE(module.getParamSpec(), nullptr);
}

TEST_F(SkyTest, ModulesHaveTheirConnectors) {
  CheckConnectors<skyGripper>(1);
  CheckConnectors<skyGrip2>(1);
  CheckConnectors<tLink>(3);
  CheckConnectors<skyLink1>(2);
  CheckConnectors<skyLink2>(3);
  CheckConnectors<skyLink3>(2);
  CheckConnectors<skyLink4>(2);
}

}  // namespace
