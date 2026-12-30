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

#include <paramParser.h>
#include <parseCfg.h>

int useDisplay = 0;
static int numTrials = 1;

static paramParser parser;
static std::unique_ptr<componentDB> compDB;

int initializeEvalDB(void);

int readMetrics(evaluator *ev, const char *pmFilename) {
  int i, mode;
  char paramName[80];
  const char *funcName;
  int newMetricSpec = 1;

  if (!d2kParseFile(&parser, pmFilename)) {
    logError("readMetrics");
    logPrintf("  couldn't parse PM p-file %s\n", pmFilename);
    return 0;
  }
  parser.pushContext("populationManager");
  parser.getInt("numMetrics", ev->metricSpec.numMetrics);
  parser.QGET_INT(newMetricSpec);

  for (i = 0; i < ev->metricSpec.numMetrics; i++) {
    if (newMetricSpec) {
      sprintf(paramName, "metric%d", i);
      parser.pushContext(paramName);

      parser.getString("name", funcName);
      strcpy(ev->metricSpec.specs[i].name, funcName);

      parser.GET_ENUM(mode);
      if (mode < stateDependentMetric::MIN)
        mode = stateDependentMetric::MIN;
      else if (mode > stateDependentMetric::INTEGRAL) {
        mode = stateDependentMetric::INTEGRAL;
      }

      parser.getDouble("min", ev->metricSpec.specs[i].min);
      parser.getDouble("max", ev->metricSpec.specs[i].max);

      //
      // try to read afdi
      //
      double afdi;
      if (parser.QGET_DOUBLE(afdi)) {
        // scale = ln(2)/afdi;
        ev->metricSpec.specs[i].scale = 0.69315 / afdi;
      } else if (!parser.getDouble("scale", ev->metricSpec.specs[i].scale)) {
        logError("readMetrics");
        logPrintf("  error parsing pm file %s:\n", pmFilename);
        logPrintf("  couldn't read scale or afdi for metric %d\n", i);
        exit(-1);
      }
      logPrintf("read metric %d\n", i);
      parser.popContext();
    } else {
      sprintf(paramName, "metricName%d", i);
      parser.getString(paramName, funcName);
      strcpy(ev->metricSpec.specs[i].name, funcName);

      sprintf(paramName, "metricMode%d", i);
      parser.getEnum(paramName, mode);
      if (mode < stateDependentMetric::MIN)
        mode = stateDependentMetric::MIN;
      else if (mode > stateDependentMetric::INTEGRAL) {
        mode = stateDependentMetric::INTEGRAL;
      }
      sprintf(paramName, "metricMin%d", i);
      parser.getDouble(paramName, ev->metricSpec.specs[i].min);

      sprintf(paramName, "metricMax%d", i);
      parser.getDouble(paramName, ev->metricSpec.specs[i].max);

      sprintf(paramName, "metricScale%d", i);
      parser.getDouble(paramName, ev->metricSpec.specs[i].scale);
    }
    ev->metricSpec.specs[i].mode = (stateDependentMetric::statMode)mode;
    ev->metricSpec.specs[i].idx = 0;
  }

  return 1;
}

d2kSimulator *readFiles(const char *pmFilename, const char *simFilename) {
  const char *temp = NULL;
  const char *componentDBFilename = NULL;
  d2kSimulator *sim = NULL;

  sim = d2kSimulator::createD2kSimulatorFromFile(simFilename);
  parser.parseFile(simFilename);

  if (parser.getString("componentDBFilename", temp)) {
    componentDBFilename = copyString(temp);
  } else {
    logWarning("readFiles");
    logPrintf("Warning: couldn't read componentDB filename.\n");
  }

  parser.QGET_INT(numTrials);

  if (!sim) {
    logError("readFiles");
    logPrintf("  couldn't create evaluator.\n");
    exit(-1);
  }

  //
  // read component DB
  //
  if (componentDBFilename) {
    compDB = parseComponentFile(temp);
    if (!compDB) {
      logError("readFiles");
      logPrintf("  Failed to parse componentDB file %s\n", temp);
      exit(-1);
    }

    delete[] componentDBFilename;
  }

  if (pmFilename) {
    printf("pm filename: %s\n", pmFilename);
    if (IS_OF_TYPE(sim, evaluator, 1)) {
      evaluator *ev = (evaluator *)sim;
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

std::unique_ptr<configuration> readCfg(const char *filename,
                                       int numTaskParams) {
  FILE *fp = fopen(filename, "r");
  std::unique_ptr<configuration> cfg;

  if (!fp) {
    logError("readCfg");
    logPrintf("  Couldn't open configuration file %s\n", filename);
    exit(-1);
  }

  if (!(cfg = readConfigurationFile(fp, compDB.get()))) {
    logError("readCfg");
    logPrintf("  Couldn't read configuration from file %s\n", filename);
    exit(-1);
  }
  if (numTaskParams > 0) {
    if (!(cfg->taskParams = readParameterList(fp, numTaskParams))) {
      logError("readCfg");
      logPrintf("  Couldn't read %d task parameters from file %s\n",
                numTaskParams, filename);
      exit(-1);
    }
  }

  fclose(fp);

  return cfg;
}

std::vector<std::unique_ptr<configuration>> readCfgs(const char *filename,
                                                     evaluator *ev) {
  FILE *fp = fopen(filename, "r");
  double dummy;
  int idummy;
  unsigned long key1, key2;
  int id;
  std::unique_ptr<configuration> cfg;

  if (!fp) {
    logError("readCfgs");
    logPrintf("  Couldn't open population file %s\n", filename);
    exit(-1);
  }

  std::vector<std::unique_ptr<configuration>> cfgs;

  while (fscanf(fp, "%d", &id) == 1) {
    if (fscanf(fp, "%d %lu %lu", &idummy, &key1, &key2) != 3) {
      logError("readCfgs");
      logPrintf("  Couldn't read # instances & keys for cfg %d\n", id);
      exit(-1);
    }

    for (int i = 0; i < ev->metricSpec.numMetrics; i++) {
      if (fscanf(fp, "%lf %lf %lf %lf %lf", &dummy, &dummy, &dummy, &dummy,
                 &dummy) != 5) {
        logError("readCfgs");
        logPrintf("  Couldn't read metric %d for cfg %d\n", i, id);
        exit(-1);
      }
    }

    if (!(cfg = readConfigurationFile(fp, compDB.get()))) {
      logError("readCfgs");
      logPrintf("  Couldn't read configuration %d\n", id);
      exit(-1);
    }

    cfg->id = id;

    if (ev->numTaskParams() > 0) {
      if (!(cfg->taskParams = readParameterList(fp, ev->numTaskParams()))) {
        logError("readCfgs");
        logPrintf("  Couldn't read %d task parameters from file %s, cfg %d\n",
                  ev->numTaskParams(), filename, cfg->id);
        exit(-1);
      }
    }

    cfgs.push_back(std::move(cfg));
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
  d2kSimulator *sim = readFiles(pmFilename, simFilename);

  if (!sim) {
    logPrintf("Exiting due to previous errors\n");
    exit(-1);
  }

  int numTaskParams = 0;

  evaluator *ev = NULL;

  if (IS_OF_TYPE(sim, evaluator, 1)) {
    ev = (evaluator *)sim;
    numTaskParams = ev->numTaskParams();
  }

  if (argc != 5) {
    for (int i = 0; i < numTrials; i++) {
      cfg = readCfg(cfgFilename, numTaskParams);
      if (!doSimulation(sim, std::move(cfg))) exit(-1);
    }
  } else {
    if (!ev) {
      logError("main");
      logPrintf("  an evaluator (not just a d2kSimulator) is required\n");
      logPrintf("  when reading a population of configurations.\n");
      exit(-1);
    }
    const auto cfgs = readCfgs(popFilename, ev);

    do {
      cfg = findCfgById(cfgs, id);
      if (cfg) {
        logPrintf("Evaluating cfg %d\n", id);
        doSimulation(sim, std::move(cfg));
      } else
        logPrintf("couldn't find cfg %d\n", id);

      logPrintf("Next cfg id? (-1 to quit) ");
      scanf("%d", &id);
    } while (id != -1);
  }
  if (sim->verboseLevel >= SO_INFO) {
    logPrintf("deleting evaluator\n");
  }
  delete sim;
  return 0;
}
