// Applies the genetic operators to configurations with a fixed seed, evolves a
// population with made-up metrics, and writes the results:
//   golden_pm <output> <configuration>...
#include <systemIncs.h>
#include <ddRandom.h>

#include <dyno.h>
#include <genOps.h>
#include <log.h>
#include <parseCfg.h>
#include <pdb.h>
#include <synDB.h>

#include <memory>
#include <vector>

int initializeEvalDB(void);

namespace {

struct Keys {
  explicit Keys(configuration *cfg) { computeKeys(cfg, module, param); }
  unsigned long module, param;
};

const char *const kFlags[] = {"var", "const", "commp", "subp"};

void Write(const param &p, FILE *out) {
  fprintf(out, "(%s %g %g %lu %lu)", kFlags[p.constFlag], p.min, p.max, p.bits,
          p.ival);
}

// The parameters without their names, which is shorter than writeCfg().
void Write(configuration *cfg, FILE *out) {
  static const char *const kSides[] = {"left", "right", "inherit"};
  const Keys keys(cfg);
  for (int i = 0; i < cfg->numPrototypes(); i++) {
    module *m = cfg->getPrototype(i);
    fprintf(out, "%s(%s ", i ? "" : "(", m->className());
    if (m->context) fprintf(out, "%s ", m->context->ctxName.c_str());
    fprintf(out, "(");
    for (int j = 0; j < isize(m->params); j++) {
      if (j) fprintf(out, "\n");
      Write(*m->getParam(j), out);
    }
    fprintf(out, ")\n (");
    for (int j = 0; j < isize(m->attachments); j++) {
      const attachment &att = *m->getAttachment(j);
      if (j) fprintf(out, "\n");
      fprintf(out, "(%s %d ", kFlags[att.constFlag], att.connectorID);
      if (att.otherModuleRef < 0) {
        fprintf(out, "NIL)\n");
        continue;
      }
      fprintf(out, "(%d %d %s ", att.otherModuleRef, att.otherConnectorID,
              kSides[att.whichSide]);
      Write(att.twist, out);
      fprintf(out, "))");
    }
    fprintf(out, "))%s\n", i == cfg->numPrototypes() - 1 ? ")" : "");
  }
  fprintf(out, "key %lu\n", keys.param);
}

double Metric(configuration *cfg, int which) {
  if (which == 0) return 1. / cfg->numPrototypes();
  return 1e-3 + (Keys(cfg).param % 1000) / 1000.;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc < 3 || !initializeDB(initializeEvalDB)) return 1;
  auto components = parseComponentFile("componentDB.hjson");
  if (!components) return 1;
  std::vector<std::unique_ptr<configuration>> ownedCfgs;
  std::vector<configuration *> cfgs;
  for (int i = 2; i < argc; i++) {
    ownedCfgs.push_back(readConfigurationFile(argv[i], components.get()));
    configuration *cfg = ownedCfgs.back().get();
    if (!cfg) return 1;
    cfg->id = i - 2;
    cfgs.push_back(cfg);
    for (int j = 0; j < cfg->numPrototypes(); j++) {
      std::unique_ptr<module> m((module *)cfg->getPrototype(j)->copy());
      m->attachments.clear();
      theModuleDB.addModule(std::move(m));
    }
  }

  FILE *out = fopen(argv[1], "w");
  if (!out) return 1;
  std::vector<std::unique_ptr<geneticOp>> ops;
  ops.emplace_back(new paramMutationOp(1));
  ops.emplace_back(new attachmentMutationOp(1));
  ops.emplace_back(new moduleReplacementOp(1));
  ops.emplace_back(new permutationOp(1));
  ops.emplace_back(new insertionOp(1));
  ops.emplace_back(new deletionOp(1));
  ops.emplace_back(new crossoverOp(1));
  ops.emplace_back(new paramCrossoverOp(1));
  ops.emplace_back(new CPCrossoverOp(1));

  seedRandom(1);
  for (auto &op : ops) {
    for (size_t i = 0; i < cfgs.size(); i++) {
      std::vector<configuration *> parents;
      std::vector<std::unique_ptr<configuration>> offspring;
      parents.push_back(cfgs[i]);
      parents.push_back(cfgs[(i + 1) % cfgs.size()]);
      op->apply(parents, &offspring);
      fprintf(out, "%s %d\n", op->className(), isize(offspring));
      for (int j = 0; j < isize(offspring); j++) {
        Write(offspring[j].get(), out);
      }
    }
  }

  const int kMetrics = 2;
  populationDB population(60, kMetrics);
  population.selectionMode = populationDB::weightedSum;
  for (int i = 0; i < kMetrics; i++) {
    population.metricWt[i] = 0.5;
    population.metricSense[i] = 1;
  }
  int id = 0;
  auto add = [&](std::unique_ptr<configuration> cfg) {
    cfg->id = id++;
    auto rec = std::make_unique<cfgRecord>(std::move(cfg), kMetrics);
    for (int i = 0; i < kMetrics; i++) {
      rec->fitness[i].raw = rec->fitness[i].std = rec->fitness[i].adj =
          Metric(rec->cfg.get(), i);
    }
    population.addCfg(std::move(rec));
  };
  for (configuration *cfg : cfgs) add(std::make_unique<configuration>(*cfg));
  for (int i = 0; i < 400; i++) {
    geneticOp *op = ops[randomInteger() % ops.size()].get();
    std::vector<configuration *> parents;
    std::vector<std::unique_ptr<configuration>> offspring;
    parents.push_back(population.chooseGoodCfg()->cfg.get());
    parents.push_back(population.chooseGoodCfg()->cfg.get());
    op->apply(parents, &offspring);
    for (int j = 0; j < isize(offspring); j++) add(std::move(offspring[j]));
    if (population.numCfgs() > 50) population.decimate(40);
    if (i % 50 == 49) {
      fprintf(out, "step %d size %d optimal %d\n", i, population.numCfgs(),
              isize(population.optimalCfgs));
      for (int j = 0; j < population.numCfgs(); j++) {
        cfgRecord *rec = population.getCfgRec(j);
        fprintf(out, "cfg %d optimal %d fitness %.10g %.10g key %lu\n",
                rec->cfg->id, rec->inOptimalSet, rec->fitness[0].adj,
                rec->fitness[1].adj, rec->paramKey);
      }
    }
  }
  fclose(out);
  return 0;
}
