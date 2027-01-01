// Evaluates configurations of p/ssSimp on several threads. Runs in a copy of
// the directory that has p/, with D2K_MODULE_DIR set.
#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <darwin2k.h>
#include <ddRandom.h>
#include <componentDB.h>
#include <jsonReader.h>
#include <paramParser.h>
#include <parseCfg.h>
#include <pm.h>

#include <cfgEvaluation.h>
#include <evaluationPool.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <numeric>
#include <set>
#include <string>
#include <vector>

namespace {

constexpr char kEvalFile[] = "p/ssSimp/ssEval.hjson";

class EvaluationPoolTest : public testing::Test {
 protected:
  static void SetUpTestSuite() {
    initializeDB();
    initializeEvalDB();
    initializePMDB();
    pm = readFiles("p/ssSimp/pm.hjson", NULL, INITIALIZE_EVAL_TYPES).release();
    ASSERT_NE(pm, nullptr);
    paramParser parser;
    ASSERT_TRUE(parser.parseFile("p/ssSimp/pm.hjson"));
    db = new componentDB(parser.root().child("componentDB"));
    cfgs = readConfigurations("robots.cfg.hjson", db);
    ASSERT_EQ(isize(cfgs), kCount);
    for (int i = 0; i < kCount; i++) Cfg(i)->id = 100 + i;
    std::fill_n(useMetric, MAX_METRICS, 1);
  }
  static void TearDownTestSuite() {
    cfgs.clear();
    delete db;
    delete pm;
  }

  static configuration *Cfg(int i) { return cfgs[i].get(); }

  static std::unique_ptr<evaluationPool> MakePool(int numThreads) {
    return evaluationPool::create(numThreads, kEvalFile, pm->metrics,
                                  "pooltest");
  }

  // The results of the configurations, which are submitted in this order.
  static std::vector<evaluationResult> Evaluate(int numThreads,
                                                const std::vector<int> &order) {
    std::vector<evaluationResult> results(kCount);
    const auto pool = MakePool(numThreads);
    if (!pool) {
      ADD_FAILURE() << "no pool";
      return results;
    }
    for (int i : order) pool->submit(*Cfg(i), useMetric);
    EXPECT_EQ(pool->numPending(), isize(order));
    for (int i : order) {
      EXPECT_TRUE(pool->next(&results[i]));
      EXPECT_EQ(results[i].id, 100 + i);
    }
    EXPECT_EQ(pool->numPending(), 0);
    return results;
  }

  static void ExpectSame(const std::vector<evaluationResult> &a,
                         const std::vector<evaluationResult> &b) {
    for (int i = 0; i < kCount; i++) {
      for (int j = 0; j < pm->metrics.numMetrics; j++) {
        EXPECT_EQ(a[i].raw[j], b[i].raw[j])
            << "configuration " << i << ", " << pm->metrics.specs[j].name;
      }
    }
  }

  static constexpr int kCount = 8;  // final result of an optimization
  static componentDB *db;
  static std::vector<std::unique_ptr<configuration>> cfgs;
  static pmObject *pm;
  static char useMetric[MAX_METRICS];
};

componentDB *EvaluationPoolTest::db;
std::vector<std::unique_ptr<configuration>> EvaluationPoolTest::cfgs;
pmObject *EvaluationPoolTest::pm;
char EvaluationPoolTest::useMetric[MAX_METRICS];

TEST_F(EvaluationPoolTest, ResultsDoNotDependOnThreads) {
  std::vector<int> order(kCount);
  std::iota(order.begin(), order.end(), 0);

  const auto evaluator = createEvaluator(kEvalFile, pm->metrics);
  ASSERT_NE(evaluator, nullptr);
  std::vector<evaluationResult> expected(kCount);
  for (int i : order) {
    seedRandom(Cfg(i)->id);
    evaluateCfg(evaluator.get(), *Cfg(i), useMetric, &expected[i]);
  }
  // If all robots were equally bad, this would test nothing.
  std::set<double> errors;
  for (const auto &result : expected) errors.insert(result.raw[2]);
  EXPECT_GT(errors.size(), 5u);

  ExpectSame(expected, Evaluate(1, order));
  ExpectSame(expected, Evaluate(4, order));
  std::reverse(order.begin(), order.end());
  ExpectSame(expected, Evaluate(4, order));
}

TEST_F(EvaluationPoolTest, DropsConfigurationsAtTheEnd) {
  const auto pool = MakePool(2);
  ASSERT_NE(pool, nullptr);
  for (int i = 0; i < kCount; i++) pool->submit(*Cfg(i), useMetric);
  evaluationResult result;
  EXPECT_TRUE(pool->next(&result));
  EXPECT_EQ(result.id, 100);
}

TEST_F(EvaluationPoolTest, FailsWithoutParameterFile) {
  EXPECT_EQ(evaluationPool::create(3, "missing.hjson", pm->metrics, "pooltest"),
            nullptr);
}

TEST_F(EvaluationPoolTest, VariablesOfOtherThreadsStay) {
  useSVDforSRI = 0;
  simTime = 12;
  const auto pool = MakePool(1);
  ASSERT_NE(pool, nullptr);
  pool->submit(*Cfg(0), useMetric);
  evaluationResult result;
  EXPECT_TRUE(pool->next(&result));
  EXPECT_EQ(simTime, 12);
  EXPECT_EQ(theSynDisplay, nullptr);
}

}  // namespace
