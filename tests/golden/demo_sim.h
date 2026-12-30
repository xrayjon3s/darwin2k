// Sets up a simulator demo without a display, for the programs that run it.

#ifndef TESTS_GOLDEN_DEMO_SIM_H_
#define TESTS_GOLDEN_DEMO_SIM_H_

#include <stdio.h>
#include <stdlib.h>

#include <algorithm>
#include <memory>
#include <vector>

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

class DemoSim {
 public:
  ~DemoSim() {
    if (!sim) return;
    if (initialized) sim->cleanup();
    ownedCfgs.clear();
    sim->dynoCleanup();
  }

  bool init(const char *params, char *cfgNames[], int numCfgs) {
    initializeDB(initializeEvalDB);
    sim = d2kSimulator::createD2kSimulatorFromFile(params);
    if (!sim) return false;

    const json::Reader dbReader =
        theSimParser.root().optionalChild("componentDB");
    if (dbReader.exists()) {
      db = std::make_unique<componentDB>(dbReader);
      if (!theSimParser.reportErrors()) return false;
    }

    for (int i = 0; i < numCfgs; i++) {
      auto cfg = readConfigurationFile(cfgNames[i], db.get());
      if (!cfg) return false;
      cfgs.push_back(cfg.get());
      ownedCfgs.push_back(std::move(cfg));
    }
    initialized = sim->init(&cfgs);
    return initialized;
  }

  std::unique_ptr<componentDB> db;
  std::vector<std::unique_ptr<configuration>> ownedCfgs;
  std::vector<configuration *> cfgs;
  std::unique_ptr<d2kSimulator> sim;
  bool initialized = false;
};

#endif  // TESTS_GOLDEN_DEMO_SIM_H_
