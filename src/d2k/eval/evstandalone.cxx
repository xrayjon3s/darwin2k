//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330,
// Boston, MA  02111-1307, USA.
//
// CVS ID:
//   $Id: evstandalone.cxx,v 1.27 2003/01/07 22:06:19 xrayjones Exp $
//
// Change history:
//   $Log: evstandalone.cxx,v $
//   Revision 1.27  2003/01/07 22:06:19  xrayjones
//   update
//
//   Revision 1.26  2002/01/30 03:55:53  xrayjones
//   Lots of changes
//
//   Revision 1.25  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.24  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <evlocal.h>
#include <d2kSimulator.h>
#include <evaluator.h>
#include <jsonReader.h>

#include <paramParser.h>
#include <parseCfg.h>

int useDisplay = 0;
static int numTrials = 1;

static std::unique_ptr<componentDB> compDB;

int initializeEvalDB(void);

int readMetrics(evaluator *ev, const char *pmFilename) {
  paramParser parser;
  if (!d2kParseFile(&parser, pmFilename)) {
    logError("readMetrics");
    logPrintf("  couldn't parse PM parameter file %s\n", pmFilename);
    return 0;
  }
  parser.pushContext("populationManager");
  ev->metricSpec.numMetrics = parser.numElements("metrics", "numMetrics");
  for (int i = 0; i < ev->metricSpec.numMetrics; i++) {
    parser.pushElement("metrics", i);
    if (!ev->metricSpec.specs[i].readParams(&parser)) {
      logError("readMetrics");
      logPrintf("  error in metric %d of %s\n", i, pmFilename);
      return 0;
    }
    parser.popContext();
  }

  return 1;
}

std::unique_ptr<d2kSimulator> readFiles(const char *pmFilename,
                                        const char *simFilename) {
  std::unique_ptr<d2kSimulator> sim =
      d2kSimulator::createD2kSimulatorFromFile(simFilename);
  if (!sim) {
    logError("readFiles");
    logPrintf("  couldn't create simulator.\n");
    exit(-1);
  }
  theSimParser.QGET_INT(numTrials);

  // The component database is optional, since not all modules need it.
  const json::Reader dbReader =
      theSimParser.root().optionalChild("componentDB");
  if (dbReader.exists()) {
    compDB = std::make_unique<componentDB>(dbReader);
    if (!theSimParser.reportErrors()) exit(-1);
  }

  if (pmFilename) {
    printf("pm filename: %s\n", pmFilename);
    if (IS_OF_TYPE(sim, evaluator, 1)) {
      evaluator *ev = (evaluator *)sim.get();
      if (!readMetrics(ev, pmFilename)) {
        logError("readFiles");
        logPrintf("  failed to read metrics\n");
        return NULL;
      }
      if (!ev->createMetricsFromSpecs()) {
        logError("evaluator::readFiles");
        logPrintf("  createMetricsFromSpecs() failed\n");
        return 0;
      }
    } else {
      logWarning("readFiles");
      logPrintf("  PM file specified, but simulator is not an evaluator.\n");
      logPrintf("  ignoring metrics.\n");
    }
  }

  return sim;
}

/** Reads the configurations in a file, which may have been written by the
 * population manager. */
std::vector<std::unique_ptr<configuration>> readCfgs(const char *filename,
                                                     int numTaskParams) {
  auto cfgs = readConfigurations(filename, compDB.get(),
                                 [](const json::Reader &reader, int) {
                                   reader.optionalChild("fitness").markUsed();
                                   reader.optionalChild("instances").markUsed();
                                 });
  if (cfgs.empty()) {
    logError("readCfgs");
    logPrintf("  Couldn't read configurations from %s\n", filename);
    exit(-1);
  }
  for (const auto &cfg : cfgs) {
    if (cfg->numTaskParams() != numTaskParams) {
      logError("readCfgs");
      logPrintf("  configuration %d has %d task parameters instead of %d\n",
                cfg->id, cfg->numTaskParams(), numTaskParams);
      exit(-1);
    }
  }
  return cfgs;
}

int doSimulation(d2kSimulator *sim, std::unique_ptr<configuration> cfg) {
  evaluator *ev = NULL;
  std::vector<configuration *> cfgs;

  cfgs.push_back(cfg.get());

  if (!sim->init(&cfgs)) {
    logError("doEvaluation");
    logPrintf("  %s::init() failed.\n", sim->className());
    return 0;
  }

  double start = getSecs();

  if (IS_OF_TYPE(sim, evaluator, 1)) {
    ev = (evaluator *)sim;
    ev->evaluateConfiguration();
  } else {
    logWarning("doSimulation");
    logPrintf("  simulator is not an evaluator; doing nothing\n");
  }

  double end = getSecs();

  if (sim->verboseLevel >= SO_INFO) {
    logPrintf("finished simulation: %.3f seconds\n", end - start);
  }

  if (ev) {
    if (ev->metricSpec.numMetrics > 0) {
      for (int i = 0; i < isize(ev->metrics); i++) {
        ev->getMetric(i)->print(stdout);
      }
    }
  }

  sim->cleanup();

  cfg.reset();
  sim->cfg = NULL;

  if (!sim->dynoCleanup()) {
    logError("doSimulation");
    logPrintf("%s::dynoCleanup() failed\n", sim->className());
    return 0;
  }

  return 1;
}

std::unique_ptr<configuration> findCfgById(
    const std::vector<std::unique_ptr<configuration>> &cfgs, int id) {
  if (isize(cfgs) == 1) {
    return std::make_unique<configuration>(*cfgs[0]);
  }
  for (const auto &cfg : cfgs) {
    if (cfg->id == id) return std::make_unique<configuration>(*cfg);
  }

  return NULL;
}

int main(int argc, char *argv[]) {
  std::unique_ptr<configuration> cfg;
  const char *pmFilename = NULL;
  const char *simFilename = NULL;
  const char *cfgFilename = NULL;
  const char *popFilename = NULL;
  int id = 0;

  switch (argc) {
    case 3:
      simFilename = argv[1];
      cfgFilename = argv[2];
      break;
    case 4:
      pmFilename = argv[1];
      simFilename = argv[2];
      cfgFilename = argv[3];
      break;
    case 5:
      pmFilename = argv[1];
      simFilename = argv[2];
      popFilename = argv[3];
      id = atoi(argv[4]);
      break;
    default:
      logPrintf("usage: %s <ev-param-file> <cfg-file>\n", argv[0]);
      logPrintf("       %s <pm-param-file> <ev-param-file> <cfg-file>\n",
                argv[0]);
      logPrintf(
          "       %s <pm-param-file> <ev-param-file> <pop-file> <cfg-id>\n",
          argv[0]);
      exit(-1);
  }

  initializeDB(initializeEvalDB);
  std::unique_ptr<d2kSimulator> sim = readFiles(pmFilename, simFilename);

  if (!sim) {
    logPrintf("Exiting due to previous errors\n");
    exit(-1);
  }

  int numTaskParams = 0;

  evaluator *ev = NULL;

  if (IS_OF_TYPE(sim, evaluator, 1)) {
    ev = (evaluator *)sim.get();
    numTaskParams = ev->numTaskParams();
  }

  if (argc != 5) {
    for (int i = 0; i < numTrials; i++) {
      cfg = std::move(readCfgs(cfgFilename, numTaskParams).front());
      if (!doSimulation(sim.get(), std::move(cfg))) exit(-1);
    }
  } else {
    if (!ev) {
      logError("main");
      logPrintf("  an evaluator (not just a d2kSimulator) is required\n");
      logPrintf("  when reading a population of configurations.\n");
      exit(-1);
    }
    const auto cfgs = readCfgs(popFilename, numTaskParams);

    do {
      cfg = findCfgById(cfgs, id);
      if (cfg) {
        logPrintf("Evaluating cfg %d\n", id);
        doSimulation(sim.get(), std::move(cfg));
      } else
        logPrintf("couldn't find cfg %d\n", id);

      logPrintf("Next cfg id? (-1 to quit) ");
      scanf("%d", &id);
    } while (id != -1);
  }
  if (sim->verboseLevel >= SO_INFO) {
    logPrintf("deleting evaluator\n");
  }
  sim.reset();
  return 0;
}
