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
#include <jsonReader.h>
#include <paramParser.h>
#include <parseCfg.h>

int initializeEvalDB(void);

static const int numSnapshots = 8;

int main(int argc, char *argv[]) {
  if (argc < 5) {
    fprintf(stderr,
            "usage: golden_sim <parameter file> <output> <time> <cfg>...\n");
    return 2;
  }

  initializeDB(initializeEvalDB);
  std::unique_ptr<d2kSimulator> sim =
      d2kSimulator::createD2kSimulatorFromFile(argv[1]);
  if (!sim) return 1;

  std::unique_ptr<componentDB> db;
  const json::Reader dbReader =
      theSimParser.root().optionalChild("componentDB");
  if (dbReader.exists()) {
    db = std::make_unique<componentDB>(dbReader);
    if (!theSimParser.reportErrors()) return 1;
  }

  std::vector<std::unique_ptr<configuration>> ownedCfgs;
  std::vector<configuration *> cfgs;
  for (int i = 4; i < argc; i++) {
    auto cfg = readConfigurationFile(argv[i], db.get());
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
  return 0;
}
