#include "d2k_fixture.h"

#include <cfgFilter.h>
#include <genOps.h>

#include <memory>

componentDB *D2kTest::components = NULL;

namespace {

class GeneticTest : public D2kTest {
 protected:
  void SetUp() override {
    srand48(1);
    a.reset(ReadConfiguration(DataFile("hex4.l")));
    b.reset(ReadConfiguration(DataFile("rocker2.l")));
    ASSERT_TRUE(a && b);
    if (theModuleDB.numLinks() + theModuleDB.numJoints() > 0) return;
    for (configuration *cfg : {a.get(), b.get()}) {
      for (int i = 0; i < cfg->numPrototypes(); i++) {
        module *m = (module *)cfg->getPrototype(i)->copy();
        for (int j = 0; j < m->numAttachments(); j++)
          delete m->getAttachment(j);
        m->attachments->clear();
        theModuleDB.addModule(m);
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

  // Applies the operator repeatedly. Returns how many children differ from
  // both parents.
  int Apply(geneticOp &&op, int change_in_size = 1000) {
    int changed = 0;
    const configuration copy_a(*a), copy_b(*b);
    for (int k = 0; k < 40; k++) {
      std::vector<configuration *> parents, offspring;
      parents.push_back(a.get());
      parents.push_back(b.get());
      op.apply(&parents, &offspring);
      EXPECT_LE(isize(offspring), op.numOffspring());
      for (int i = 0; i < isize(offspring); i++) {
        std::unique_ptr<configuration> cfg(offspring[i]);
        CheckReferences(cfg.get());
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
TEST_F(GeneticTest, ParameterCrossover) { Apply(paramCrossoverOp(1)); }
TEST_F(GeneticTest, CommonSubgraphCrossover) { Apply(CPCrossoverOp(1)); }

TEST_F(GeneticTest, FiltersCheckRanges) {
  dofFilter dofs;
  dofs.min = 0;
  dofs.max = 1000;
  EXPECT_TRUE(dofs.acceptable(a.get()));
  dofs.min = 1000;
  EXPECT_FALSE(dofs.acceptable(a.get()));
  std::vector<pmComponent *> filters;
  EXPECT_TRUE(applyFilters(a.get(), &filters));
  filters.push_back(&dofs);
  EXPECT_FALSE(applyFilters(a.get(), &filters));
}

}  // namespace
