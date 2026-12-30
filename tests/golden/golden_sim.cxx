// Runs a simulator demo without a display and writes the state of the system
// at regular intervals, for comparison with recorded results.
//
// usage: golden_sim <parameter file> <output file> <configuration file>...

#include <stdio.h>
#include <stdlib.h>

#include <algorithm>

#include <systemIncs.h>
#include <containers.h>
#include <dyno.h>
#include <synDB.h>
#include <componentDB.h>
#include <configuration.h>
#include <d2kSimulator.h>
#include <dynoAux.h>
#include <evaluator.h>
#include <paramParser.h>
#include <parseCfg.h>

int initializeEvalDB(void);

static const int numSnapshots = 8;

int main(int argc, char *argv[]) {
  if (argc < 5) {
    fprintf(stderr, "usage: golden_sim <p-file> <output> <time> <cfg>...\n");
    return 2;
  }

  initializeDB(initializeEvalDB);
  d2kSimulator *sim = d2kSimulator::createD2kSimulatorFromFile(argv[1]);
  if (!sim) return 1;

  const char *dbName;
  std::unique_ptr<componentDB> db;
  if (theSimParser.getString("componentDBFilename", dbName)) {
    db = parseComponentFile(dbName);
  }

  std::vector<std::unique_ptr<configuration>> ownedCfgs;
  std::vector<configuration *> cfgs;
  for (int i = 4; i < argc; i++) {
    FILE *fp = fopen(argv[i], "r");
    auto cfg = fp ? readConfigurationFile(fp, db.get()) : nullptr;
    if (fp) fclose(fp);
    if (!cfg) return 1;
    cfgs.push_back(cfg.get());
    ownedCfgs.push_back(std::move(cfg));
  }
  if (!sim->init(&cfgs)) return 1;

  FILE *out = fopen(argv[2], "w");
  if (!out) return 1;
  daWriteState(sim->ds, out);
  const double endTime = std::min(sim->simTimeout, atof(argv[3]));
  for (int i = 1; i <= numSnapshots; i++) {
    const double until = i * endTime / numSnapshots;
    // the tolerance keeps rounding from adding a step
    while (sim->ds->currentTime() < until - 1e-6) sim->ds->stepForward(sim->dt);
    daWriteState(sim->ds, out);
  }
  fclose(out);

  sim->cleanup();
  ownedCfgs.clear();
  sim->dynoCleanup();
  delete sim;
  return 0;
}
