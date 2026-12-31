// Must come first: see d2k_fixture.h
#include <d2k_fixture.h>

#include <stackModules.h>
#include <stackerPath.h>

#include <memory>
#include <vector>

std::unique_ptr<componentDB> D2kTest::components;

namespace {

TEST(StackerRackTest, HasEnoughBins) {
  int ny, nz;
  stackerBase::computeRack(16, 4, ny, nz);
  EXPECT_EQ(ny, 4);
  EXPECT_EQ(nz, 4);
  for (int bins = 1; bins <= 40; bins++) {
    for (int rows = 0; rows <= 10; rows++) {
      stackerBase::computeRack(bins, rows, ny, nz);
      EXPECT_GE(ny * nz, bins) << bins << " bins, " << rows << " rows";
      // but not one more row than needed
      EXPECT_LT(ny * (nz - 1), bins) << bins << " bins, " << rows << " rows";
      EXPECT_GE(ny, 1);
    }
  }
}

class StackerTest : public D2kTest {
 protected:
  static void SetUpTestSuite() {
    D2kTest::SetUpTestSuite();
    static const bool added = [] {
      addStackerModules();
      return true;
    }();
    ASSERT_TRUE(added);
    stackerComponents = parseComponentFile("p/stacker/stackerDB.hjson");
    ASSERT_NE(stackerComponents, nullptr);
  }
  static void TearDownTestSuite() { stackerComponents.reset(); }

  void SetUp() override {
    ASSERT_NO_FATAL_FAILURE(Read("p/stacker/gantry.cfg.hjson"));
  }

  void Read(const char *name) {
    cfg = readConfigurationFile(name, stackerComponents.get());
    ASSERT_NE(cfg, nullptr);
    ASSERT_TRUE(cfg->init(&ds));
    ASSERT_EQ(cfg->numModules(), 4);
    base = (const stackerBase *)cfg->getModule(0);
  }

  // Moves a joint, and returns how far that moves the gripper.
  triple Move(int i, double distance) {
    cfg->updatePose();
    const triple before = cfg->getEndPoint(0)->l->x;
    cfg->mech->getJoint(i)->pos(0) += distance;
    cfg->updatePose();
    return cfg->getEndPoint(0)->l->x - before;
  }

  static std::unique_ptr<componentDB> stackerComponents;
  dynamicSystem ds;
  std::unique_ptr<configuration> cfg;
  const stackerBase *base;
};

std::unique_ptr<componentDB> StackerTest::stackerComponents;

TEST_F(StackerTest, GantryCoversTheRack) {
  const auto *gantry = (const stackerGantry *)cfg->getModule(1);
  EXPECT_DOUBLE_EQ(gantry->len, (base->ny + 3) * stackerBinWidth);
  EXPECT_DOUBLE_EQ(gantry->height, (base->nz + 2) * stackerBinHeight);
  // the vertical joint has its own motor and gearbox: a rack and pinion with a
  // 25:1 gearbox, whose motor turns at 1940 rpm
  for (const componentLimits &lim : gantry->lim) {
    EXPECT_NEAR(lim.maxVel, 1940 * 2 * M_PI / 60 / 25.01 * gantryCogRadius,
                1e-6);
  }
}

TEST_F(StackerTest, GantryMovesAlongTheRackAndUp) {
  ExpectNear(Move(0, 0.1), triple(0, 0.1, 0), 1e-9);
  ExpectNear(Move(1, 0.1), triple(0, 0, 0.1), 1e-9);
}

TEST_F(StackerTest, TranslatorsMoveAlongTheRackAndUp) {
  ASSERT_NO_FATAL_FAILURE(Read(TRANSLATORS_CFG));
  ASSERT_EQ(cfg->mech->numJoints(), 2);
  ExpectNear(Move(0, 0.1), triple(0, 0.1, 0), 1e-9);
  ExpectNear(Move(1, 0.1), triple(0, 0, 0.1), 1e-9);
}

TEST_F(StackerTest, PathVisitsTheCornersOfTheRack) {
  stackerPath path;
  path.setNumPoints(15, 1);
  path.setWaypoints(base);

  const double right = (base->ny - 0.5) * stackerBinWidth;
  const double top = (base->nz + 1) * stackerBinHeight - 0.05;
  const double bottom = 2 * stackerBinHeight - 0.05;
  const double inside = -stackerBinDepth / 2;
  ExpectNear(path.waypt[2], triple(inside, stackerBinWidth / 2, bottom));
  ExpectNear(path.waypt[5], triple(inside, right, bottom));
  ExpectNear(path.waypt[9], triple(inside, stackerBinWidth / 2, top));
  ExpectNear(path.waypt[12], triple(inside, right, top));
  for (int i : {0, 7, 14}) {
    ExpectNear(path.waypt[i], triple(base->xgoal, base->ygoal, bottom));
  }
  for (int i : {2, 5, 9, 12}) {
    // it goes straight in and out
    ExpectNear(path.waypt[i - 1], path.waypt[i + 1]);
    ExpectNear(path.waypt[i + 1] - path.waypt[i],
               triple(stackerBinDepth, 0, 0));
  }
  for (int i = 0; i < 15; i++) EXPECT_EQ(path.stopAtPoint[i], 1) << i;
}

TEST_F(StackerTest, MovesBetweenBinsOrIntoThem) {
  stackerPath path;
  // from a bin to the one next to it, or to the platform
  for (int i : {0, 1, 4, 7, 8, 11, 14}) {
    path.targetPt = i;
    EXPECT_TRUE(path.movingToNextBin()) << i;
  }
  for (int i : {2, 3, 5, 6, 9, 10, 12, 13}) {
    path.targetPt = i;
    EXPECT_FALSE(path.movingToNextBin()) << i;
  }
}

}  // namespace
