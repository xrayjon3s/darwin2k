#define D2K_INTERNAL
// Ahead of the system headers: unistd.h declares a function called link, which
// hides our class.
#include <globals.h>
#include <dynoUser.h>
#include <darwin2k.h>
#include <parseCfg.h>
#include <synDB.h>

#include <jointControl.h>

#include <gtest/gtest.h>

#include <unistd.h>

#include <memory>
#include <vector>

namespace viewer {
namespace {

class JointControlTest : public testing::Test {
 protected:
  void SetUp() override {
    // The component database names other files in the same directory.
    ASSERT_EQ(chdir(DEMO_DIR), 0);
    initializeDB(NULL);
    db = parseComponentFile("componentDB");
    FILE *fp = fopen("dyn4.l", "r");
    ASSERT_TRUE(fp);
    cfg = readConfigurationFile(fp, db.get());
    fclose(fp);
    ASSERT_TRUE(cfg);
    ASSERT_TRUE(cfg->init(&ds));
    chains = jointControls(cfg.get());
    ASSERT_FALSE(chains.empty());
    ASSERT_FALSE(chains[0].empty());
  }

  dynamicSystem ds;
  std::unique_ptr<componentDB> db;
  std::unique_ptr<configuration> cfg;
  std::vector<std::vector<JointControl>> chains;
};

TEST_F(JointControlTest, ListsJointsOfEachChain) {
  ASSERT_EQ(static_cast<int>(chains.size()), cfg->numChains());
  for (int i = 0; i < cfg->numChains(); i++) {
    EXPECT_EQ(static_cast<int>(chains[i].size()),
              cfg->getChain(i)->numJoints());
  }
  EXPECT_EQ(chains[0][0].name(), "Joint 0");
}

TEST_F(JointControlTest, SetValueMovesTheRobot) {
  class link *tip = cfg->mech->getLink(cfg->mech->numLinks() - 1);
  triple before = tip->x;
  ASSERT_GE(chains.back().size(), 2u);
  JointControl &jt = chains.back()[1];
  jt.setValue(jt.value() > 0 ? jt.value() - 0.5 : jt.value() + 0.5);
  EXPECT_GT(abs(tip->x - before), 1e-3);
}

TEST_F(JointControlTest, SetValueStaysWithinLimits) {
  bool foundLimits = false;
  for (JointControl &jt : chains[0]) {
    EXPECT_LT(jt.min(), jt.max());
    double old = jt.value();
    jt.setValue(1e6);
    if (jt.value() < 1e6) {
      foundLimits = true;
      EXPECT_DOUBLE_EQ(jt.value(), jt.max());
      jt.setValue(-1e6);
      EXPECT_DOUBLE_EQ(jt.value(), jt.min());
    }
    jt.setValue(old);
  }
  EXPECT_TRUE(foundLimits);
}

}  // namespace
}  // namespace viewer
