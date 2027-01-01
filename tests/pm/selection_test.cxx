#include "d2k_fixture.h"

#include <df.h>
#include <pdb.h>
#include <req.h>

// for the relations in metricSpecifier::op
#include <df_grammar.h>

#include <memory>
#include <vector>
#include <ddRandom.h>

namespace {

class PopulationTest : public D2kTest {
 protected:
  void SetUp() override {
    seedRandom(1);
    dfStatement::theFDF = NULL;
    prototype = ReadConfiguration(DataFile("manip.cfg.hjson"));
    ASSERT_TRUE(prototype);
    db.reset(new populationDB(100, 2));
    db->selectionMode = populationDB::weightedSum;
    db->metricWt[0] = db->metricWt[1] = 0.5;
    db->metricSense[0] = db->metricSense[1] = 1;
    db->preventDuplicates = 0;
  }

  std::unique_ptr<cfgRecord> NewRecord(double fitness0, double fitness1) {
    auto cfg = std::make_unique<configuration>(*prototype);
    cfg->id = next_id++;
    auto rec = std::make_unique<cfgRecord>(std::move(cfg), 2);
    const double fitness[] = {fitness0, fitness1};
    for (int i = 0; i < 2; i++) {
      rec->fitness[i].raw = rec->fitness[i].std = rec->fitness[i].adj =
          fitness[i];
    }
    return rec;
  }

  cfgRecord *Add(double fitness0, double fitness1) {
    cfgRecord *rec = db->addCfg(NewRecord(fitness0, fitness1));
    EXPECT_NE(rec, nullptr);
    return rec;
  }

  std::unique_ptr<configuration> prototype;
  std::unique_ptr<populationDB> db;
  int next_id = 0;
};

TEST_F(PopulationTest, OptimalSetIsParetoFront) {
  cfgRecord *worse = Add(0.2, 0.2);
  EXPECT_TRUE(worse->inOptimalSet);
  cfgRecord *first = Add(0.9, 0.3);
  cfgRecord *second = Add(0.3, 0.9);
  cfgRecord *inferior = Add(0.8, 0.2);
  EXPECT_FALSE(worse->inOptimalSet);
  EXPECT_TRUE(first->inOptimalSet);
  EXPECT_TRUE(second->inOptimalSet);
  EXPECT_FALSE(inferior->inOptimalSet);
  EXPECT_EQ(isize(db->optimalCfgs), 2);
}

TEST_F(PopulationTest, RemovalKeepsIndicesAndSums) {
  std::vector<cfgRecord *> recs;
  for (int i = 1; i <= 5; i++) recs.push_back(Add(0.1 * i, 0.5));
  EXPECT_NEAR(db->sumAdj[0], 1.5, 1e-12);
  const std::unique_ptr<cfgRecord> removed = db->removeCfg(recs[1]);
  EXPECT_EQ(removed.get(), recs[1]);
  EXPECT_EQ(removed->index, -1);
  EXPECT_EQ(db->removeCfg(removed.get()), nullptr);
  EXPECT_NEAR(db->sumAdj[0], 1.3, 1e-12);
  EXPECT_EQ(db->numCfgs(), 4);
  // the last one takes its place
  EXPECT_EQ(db->getCfgRec(1), recs[4]);
  for (int i = 0; i < db->numCfgs(); i++) {
    EXPECT_EQ(db->getCfgRec(i)->index, i);
  }
}

TEST_F(PopulationTest, DuplicatesAreNotAdded) {
  db->preventDuplicates = 1;
  cfgRecord *first = Add(0.5, 0.5);
  EXPECT_EQ(db->inHash(NewRecord(0.5, 0.5).get()), first);
  EXPECT_EQ(db->addCfg(NewRecord(0.5, 0.5)), nullptr);
  EXPECT_EQ(db->numCfgs(), 1);
  db->removeCfg(first);
  EXPECT_NE(db->addCfg(NewRecord(0.5, 0.5)), nullptr);
}

TEST_F(PopulationTest, SelectionPrefersFitConfigurations) {
  cfgRecord *good = Add(0.8, 0.8);
  cfgRecord *middle = Add(0.3, 0.3);
  cfgRecord *bad = Add(0.1, 0.1);
  cfgRecord *middle2 = Add(0.3, 0.3);
  int num_good[4] = {}, num_bad[4] = {};
  for (int i = 0; i < 1500; i++) {
    num_good[db->chooseGoodCfg()->index]++;
    num_bad[db->chooseBadCfg()->index]++;
  }
  EXPECT_NEAR(num_good[good->index], 800, 80);
  EXPECT_NEAR(num_good[middle->index], 300, 60);
  EXPECT_NEAR(num_good[bad->index], 100, 40);
  // proportional to the inverse, and never one of the optimal set
  EXPECT_NEAR(num_bad[bad->index], 900, 80);
  EXPECT_NEAR(num_bad[middle->index], 300, 60);
  EXPECT_NEAR(num_bad[middle2->index], 300, 60);
  EXPECT_EQ(num_bad[good->index], 0);
}

TEST_F(PopulationTest, DecimationKeepsOptimalSet) {
  for (int i = 0; i < 50; i++) Add(0.01 + 0.01 * i, 0.5);
  cfgRecord *best = Add(0.9, 0.9);
  db->decimate(10);
  EXPECT_LE(db->numCfgs(), 10);
  bool found = false;
  for (int i = 0; i < db->numCfgs(); i++) found |= db->getCfgRec(i) == best;
  EXPECT_TRUE(found);
}

// The sums decide how likely each configuration is to be replaced.
TEST_F(PopulationTest, OptimalSumsFollowOptimalSet) {
  const auto check = [&] {
    double sum = 0;
    for (const cfgRecord *rec : db->optimalCfgs) sum += 1 / rec->fitness[0].adj;
    EXPECT_NEAR(db->optSumInv[0], sum, 1e-9);
  };
  for (int i = 0; i < 30; i++) Add(0.01 + 0.03 * i, 1 - 0.02 * (i % 10));
  check();
  db->decimate(20);
  check();
  ASSERT_FALSE(db->optimalCfgs.empty());
  db->removeCfg(db->optimalCfgs[0]);
  check();
  db->clearOptimalSet();
  check();
}

TEST_F(PopulationTest, RequirementsAreAdvancedByPriority) {
  metricSpecifierList specs = {};
  specs.numMetrics = 2;
  specs.specs[0].priority = 0;
  specs.specs[0].op = GTE;
  specs.specs[0].acceptanceThresh = 0.5;
  specs.specs[1].priority = 1;
  specs.specs[1].op = GTE;
  specs.specs[1].acceptanceThresh = 0.7;
  metricSelector selector(&specs);
  ASSERT_EQ(isize(selector.groups), 2);
  std::unique_ptr<cfgRecord> one(NewRecord(0.6, 0.1)),
      both(NewRecord(0.6, 0.8));
  EXPECT_FALSE(selector.satisfied());
  EXPECT_EQ(selector.chooseMetric(), 0);
  EXPECT_TRUE(selector.acceptable(one.get()));
  EXPECT_TRUE(selector.satisfied());
  EXPECT_TRUE(selector.moveToNext());
  EXPECT_TRUE(selector.onFinalGroup());
  EXPECT_FALSE(selector.acceptable(one.get()));
  EXPECT_TRUE(selector.acceptable(both.get()));
  EXPECT_FALSE(selector.moveToNext());
}

TEST_F(PopulationTest, DecisionFunctionsAreEvaluated) {
  const std::string name = ::testing::TempDir() + "test.fdf";
  FILE *fp = fopen(name.c_str(), "w");
  ASSERT_TRUE(fp);
  fprintf(fp,
          "if (metric[0] > 0.5 && metric[1] + 0.1 <= 0.5) return 1;\n"
          "return 0;\n");
  fclose(fp);
  dfStatement::setContext(db.get(), 2, NULL, NULL);
  dfStatement *f = parseFdfFile(name.c_str());
  remove(name.c_str());
  ASSERT_NE(f, nullptr);
  std::unique_ptr<cfgRecord> yes(NewRecord(0.6, 0.3)), no(NewRecord(0.6, 0.6));
  dfStatement::setContext(db.get(), 2, yes.get(), NULL);
  EXPECT_EQ(f->eval(), 1);
  dfStatement::setContext(db.get(), 2, no.get(), NULL);
  EXPECT_EQ(f->eval(), 0);
}

}  // namespace
