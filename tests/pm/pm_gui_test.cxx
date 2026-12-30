#define D2K_INTERNAL
// Ahead of the system headers: unistd.h declares a function called link, which
// hides our class.
#include <genOps.h>
#include <pm.h>
#include <pmControls.h>
#include <pmGui.h>

#include <gtest/gtest.h>

#include <functional>
#include <string>
#include <vector>

namespace {

struct Calls {
  int created = 0;
  int updates = 0;
  std::vector<std::string> messages;
  std::function<void()> onUpdate;
} calls;

class FakeGui : public pmGui {
 public:
  void showStatus(const char *message) override {
    calls.messages.push_back(message);
  }
  void update() override {
    calls.updates++;
    if (calls.onUpdate) calls.onUpdate();
  }
};

bool provideGui;

}  // namespace

std::unique_ptr<pmGui> createPmGui(int, char *[], pmObject *, const char *) {
  calls.created++;
  if (!provideGui) return nullptr;
  return std::unique_ptr<pmGui>(new FakeGui);
}

namespace {

class PmGuiTest : public testing::Test {
 protected:
  void open(bool useDisplay, bool guiAvailable) {
    provideGui = guiAvailable;
    obj.params.useDisplay = useDisplay;
    initDisplay(0, nullptr, &obj, "test.hjson");
  }

  void SetUp() override {
    // Drop the display left by the previous test.
    open(true, false);
    calls = Calls();
  }

  pmObject obj;
};

TEST_F(PmGuiTest, WorksWithoutDisplay) {
  open(true, false);
  checkDisplay();
  printStatusMessage("pass %d", 1);
  clearStatusBar();
  EXPECT_EQ(calls.created, 1);
  EXPECT_EQ(calls.updates, 0);
}

TEST_F(PmGuiTest, CreatesDisplayOnlyIfRequested) {
  open(false, true);
  checkDisplay();
  EXPECT_EQ(calls.created, 0);
  EXPECT_EQ(calls.updates, 0);
}

TEST_F(PmGuiTest, ShowsFormattedMessagesWithoutNewline) {
  open(true, true);
  printStatusMessage("wrote %s\n", "pop5.cfg.hjson");
  clearStatusBar();
  EXPECT_EQ(calls.messages,
            (std::vector<std::string>{"wrote pop5.cfg.hjson", ""}));
}

TEST_F(PmGuiTest, TruncatesLongMessages) {
  open(true, true);
  printStatusMessage("%s", std::string(10000, 'x').c_str());
  ASSERT_EQ(calls.messages.size(), 1u);
  EXPECT_LT(calls.messages[0].size(), 5000u);
}

TEST_F(PmGuiTest, UpdatesDoNotNest) {
  open(true, true);
  calls.onUpdate = [] { printStatusMessage("from an event handler"); };
  checkDisplay();
  EXPECT_EQ(calls.updates, 1);
  EXPECT_EQ(calls.messages.size(), 1u);
}

TEST_F(PmGuiTest, StatusOfNewPopulationManager) {
  obj.currentIndividual = 12;
  obj.params.popSize = 30;
  pmStatus s = getPmStatus(obj);
  EXPECT_EQ(s.individuals, 12);
  EXPECT_EQ(s.populationSize, 30);
  EXPECT_EQ(s.population, 0);
  EXPECT_EQ(s.numGroups, 0);
  EXPECT_TRUE(pmConfigurationIds(obj).empty());
}

TEST_F(PmGuiTest, StatusCountsQueuesAndPopulation) {
  obj.pdb = std::make_unique<populationDB>(10, 0);
  obj.addToEvalQueue(std::make_unique<cfgRecord>(nullptr, 0));
  pmStatus s = getPmStatus(obj);
  EXPECT_EQ(s.evaluationQueue, 1);
  EXPECT_EQ(s.pendingQueue, 0);
  EXPECT_EQ(s.population, 0);
  EXPECT_EQ(s.feasible, 0);
}

}  // namespace
