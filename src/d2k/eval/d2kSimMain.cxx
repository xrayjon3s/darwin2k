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
//   $Id: d2kSimMain.cxx,v 1.3 2002/01/30 03:55:53 xrayjones Exp $
//
// Change history:
//   $Log: d2kSimMain.cxx,v $
//   Revision 1.3  2002/01/30 03:55:53  xrayjones
//   Lots of changes
//
//   Revision 1.2  2002/01/29 08:10:00  xrayjones
//   Updated
//
//   Revision 1.1  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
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

d2kSimulator *readFiles(const char *simFilename) {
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
    logPrintf("  couldn't create d2kSimulator.\n");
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

  return sim;
}

std::unique_ptr<configuration> readCfg(const char *filename) {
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

  fclose(fp);

  return cfg;
}

int doSimulation(d2kSimulator *sim,
                 std::vector<std::unique_ptr<configuration>> ownedCfgs) {
  std::vector<configuration *> cfgs;
  for (const auto &cfg : ownedCfgs) cfgs.push_back(cfg.get());

  if (!sim->init(&cfgs)) {
    logError("doEvaluation");
    logPrintf("  %s::init() failed.\n", sim->className());
    return 0;
  }

  double start = getSecs();

  if (IS_OF_TYPE(sim, evaluator, 1)) {
    evaluator *ev = (evaluator *)sim;
    ev->evaluateConfiguration();
  } else {
    sim->doSimulation();
  }

  double end = getSecs();

  if (sim->verboseLevel >= SO_INFO) {
    logPrintf("finished simulation: %.3f seconds\n", end - start);
  }

  sim->cleanup();
  ownedCfgs.clear();
  sim->cfg = NULL;

  if (!sim->dynoCleanup()) {
    logError("doSimulation");
    logPrintf("%s::dynoCleanup() failed\n", sim->className());
    return 0;
  }

  return 1;
}

int main(int argc, char *argv[]) {
  std::vector<std::unique_ptr<configuration>> cfgs;
  std::unique_ptr<configuration> cfg;
  const char *pfile = NULL;
  int id = 0;

  if (argc < 3) {
    logPrintf("usage: %s <param-file> <cfg-file1> [<cfg-file2> ...]\n",
              argv[0]);
    exit(-1);
  }

  pfile = argv[1];

  initializeDB(initializeEvalDB);
  d2kSimulator *sim = readFiles(pfile);

  if (!sim) {
    logPrintf("Exiting due to previous errors\n");
    exit(-1);
  }

  for (int i = 2; i < argc; i++) {
    cfg = readCfg(argv[i]);
    if (!cfg) {
      logError("main");
      logPrintf("  couldn't read configuration\n");
      exit(-1);
    }
    cfgs.push_back(std::move(cfg));
  }

  if (!doSimulation(sim, std::move(cfgs))) exit(-1);

  if (sim->verboseLevel >= SO_INFO) {
    logPrintf("deleting evaluator\n");
  }
  delete sim;

  return 0;
}
