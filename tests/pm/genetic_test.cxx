#include "d2k_fixture.h"

#include <cfgFilter.h>
#include <genOps.h>

#include <memory>
#include <ddRandom.h>

void doAttachmentCrossover(module *m1, module *m2);
void doParameterCrossover(module *m1, module *m2);

std::unique_ptr<componentDB> D2kTest::components;

namespace {

class GeneticTest : public D2kTest {
 protected:
  void SetUp() override {
    seedRandom(1);
    a = ReadConfiguration(DataFile("hex4.cfg.hjson"));
    b = ReadConfiguration(DataFile("rocker2.cfg.hjson"));
    ASSERT_TRUE(a && b);
    if (theModuleDB.numLinks() + theModuleDB.numJoints() > 0) return;
    for (configuration *cfg : {a.get(), b.get()}) {
      for (int i = 0; i < cfg->numPrototypes(); i++) {
        std::unique_ptr<module> m((module *)cfg->getPrototype(i)->copy());
        m->attachments.clear();
        theModuleDB.addModule(std::move(m));
      }
    }
  }

  // References must point to modules later in the list, so that there are no
  // cycles, and to connectors that exist.
  static void CheckReferences(configuration *cfg) {
    for (int i = 0; i < cfg->numPrototypes(); i++) {
      module *m = cfg->getPrototype(i);
      ASSERT_EQ(m->ref, i);
      for (int j = 0; j < m->numAttachments(); j++) {
        const attachment *att = m->getAttachment(j);
        ASSERT_GT(att->otherModuleRef, i);
        ASSERT_LT(att->otherModuleRef, cfg->numPrototypes());
        const module *other = cfg->getPrototype(att->otherModuleRef);
        ASSERT_GE(att->connectorID, 0);
        ASSERT_LT(att->connectorID, m->numConnectors());
        ASSERT_GE(att->otherConnectorID, 0);
        ASSERT_LT(att->otherConnectorID, other->numConnectors());
      }
    }
  }

  static void CheckValue(const param &p) {
    EXPECT_NEAR(p.val, param(p).computeVal(), 1e-9);
  }

  // The simulation uses val, but only ival is stored.
  static void CheckValues(configuration *cfg) {
    for (int i = 0; i < cfg->numPrototypes(); i++) {
      module *m = cfg->getPrototype(i);
      for (int j = 0; j < isize(m->params); j++) CheckValue(*m->getParam(j));
      for (int j = 0; j < m->numAttachments(); j++) {
        CheckValue(m->getAttachment(j)->twist);
      }
    }
  }

  // Applies the operator repeatedly. Returns how many children differ from
  // both parents.
  int Apply(geneticOp &&op, int change_in_size = 1000) {
    int changed = 0;
    const configuration copy_a(*a), copy_b(*b);
    for (int k = 0; k < 40; k++) {
      std::vector<std::unique_ptr<configuration>> offspring;
      op.apply({a.get(), b.get()}, &offspring);
      EXPECT_LE(isize(offspring), op.numOffspring());
      for (const auto &cfg : offspring) {
        CheckReferences(cfg.get());
        CheckValues(cfg.get());
        if (change_in_size != 1000) {
          EXPECT_EQ(cfg->numPrototypes(), a->numPrototypes() + change_in_size);
        }
        if (*cfg != *a && *cfg != *b) changed++;
      }
      EXPECT_TRUE(*a == copy_a) << "changed a parent";
      EXPECT_TRUE(*b == copy_b) << "changed a parent";
      if (HasFailure()) break;
    }
    return changed;
  }

  std::unique_ptr<configuration> a, b;
};

TEST_F(GeneticTest, ParameterMutation) {
  EXPECT_GT(Apply(paramMutationOp(1), 0), 0);
}
TEST_F(GeneticTest, AttachmentMutation) { Apply(attachmentMutationOp(1), 0); }
TEST_F(GeneticTest, ModuleReplacement) {
  EXPECT_GT(Apply(moduleReplacementOp(1), 0), 0);
}
TEST_F(GeneticTest, Permutation) { Apply(permutationOp(1), 0); }
TEST_F(GeneticTest, Insertion) { EXPECT_GT(Apply(insertionOp(1), 1), 0); }
TEST_F(GeneticTest, Deletion) { Apply(deletionOp(1)); }
TEST_F(GeneticTest, Crossover) { EXPECT_GT(Apply(crossoverOp(1)), 0); }
// Swaps bits of the twists between the two modules, which may have different
// numbers of attachments.
TEST_F(GeneticTest, AttachmentCrossover) {
  std::unique_ptr<module> m1((module *)b->getPrototype(0)->copy());
  std::unique_ptr<module> m2((module *)b->getPrototype(0)->copy());
  ASSERT_EQ(m1->numAttachments(), 2);
  m2->attachments.pop_back();
  param &twist1 = m1->getAttachment(0)->twist;
  param &twist2 = m2->getAttachment(0)->twist;
  ASSERT_EQ(twist1.constFlag, VAR);
  const unsigned long all = 3, other = m1->getAttachment(1)->twist.ival;
  int changed = 0;
  for (int k = 0; k < 20; k++) {
    twist1.ival = 0;
    twist2.ival = all;
    doAttachmentCrossover(m1.get(), m2.get());
    EXPECT_EQ(twist1.ival | twist2.ival, all);
    EXPECT_EQ(twist1.ival & twist2.ival, 0ul);
    CheckValue(twist1);
    CheckValue(twist2);
    if (twist1.ival) changed++;
    // The connector of this one is not used in the other module.
    EXPECT_EQ(m1->getAttachment(1)->twist.ival, other);
  }
  EXPECT_GT(changed, 0);
}

param MakeParam(double min, double max, int bits, int ival) {
  param p;
  p.constFlag = VAR;
  p.min = min;
  p.max = max;
  p.bits = bits;
  p.ival = ival;
  p.computeVal();
  return p;
}

TEST(MatchParameterRangesTest, KeepsValuesAndResolution) {
  const std::vector<std::pair<param, param>> cases = {
      {MakeParam(0, 1, 3, 5), MakeParam(0, 2, 3, 2)},  // only max differs
      {MakeParam(0, 1, 2, 1), MakeParam(0, 1, 6, 40)},
      {MakeParam(-1, 1, 6, 40), MakeParam(0, 3, 2, 3)},
      {MakeParam(0.5, 0.5, 1, 0), MakeParam(0, 1, 4, 9)},
  };
  for (const auto &[a, b] : cases) {
    for (bool swap : {false, true}) {
      param p1 = swap ? b : a, p2 = swap ? a : b;
      const param old1 = p1, old2 = p2;
      matchParameterRanges(&p1, &p2);
      EXPECT_EQ(p1.min, p2.min);
      EXPECT_EQ(p1.max, p2.max);
      EXPECT_EQ(p1.bits, p2.bits);
      EXPECT_EQ(p1.min, std::min(old1.min, old2.min));
      EXPECT_EQ(p1.max, std::max(old1.max, old2.max));
      const double step = (p1.max - p1.min) / ((1 << p1.bits) - 1);
      EXPECT_NEAR(p1.val, old1.val, 0.51 * step);
      EXPECT_NEAR(p2.val, old2.val, 0.51 * step);
      for (const param &old : {old1, old2}) {
        if (old.max > old.min) {
          EXPECT_LE(step, (old.max - old.min) / ((1 << old.bits) - 1) * 1.1);
        }
      }
    }
  }
}

TEST_F(GeneticTest, ModuleParameterCrossover) {
  int numVariable = 0;
  for (int i = 0; i < b->numPrototypes(); i++) {
    std::unique_ptr<module> m1((module *)b->getPrototype(i)->copy());
    std::unique_ptr<module> m2((module *)b->getPrototype(i)->copy());
    for (int k = 0; k < 10; k++) {
      for (module *m : {m1.get(), m2.get()}) {
        for (auto &p : m->params) {
          if (p->constFlag == VAR) p->randomize();
        }
      }
      doParameterCrossover(m1.get(), m2.get());
      for (module *m : {m1.get(), m2.get()}) {
        for (auto &p : m->params) {
          CheckValue(*p);
          if (p->constFlag == VAR) numVariable++;
        }
      }
    }
  }
  EXPECT_GT(numVariable, 0);
}

TEST_F(GeneticTest, ParameterCrossover) { Apply(paramCrossoverOp(1)); }
TEST_F(GeneticTest, CommonSubgraphCrossover) { Apply(CPCrossoverOp(1)); }

TEST_F(GeneticTest, FiltersCheckRanges) {
  auto dofs = std::make_unique<dofFilter>();
  dofs->min = 0;
  dofs->max = 1000;
  EXPECT_TRUE(dofs->acceptable(a.get()));
  dofs->min = 1000;
  EXPECT_FALSE(dofs->acceptable(a.get()));
  std::vector<std::unique_ptr<pmComponent>> filters;
  EXPECT_TRUE(applyFilters(a.get(), &filters));
  filters.push_back(std::move(dofs));
  EXPECT_FALSE(applyFilters(a.get(), &filters));
}

}  // namespace
