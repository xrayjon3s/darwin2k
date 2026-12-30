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
#include <jsonReader.h>

#include <paramParser.h>
#include <parseCfg.h>

int useDisplay = 0;
static int numTrials = 1;

static std::unique_ptr<componentDB> compDB;

int initializeEvalDB(void);

std::unique_ptr<d2kSimulator> readFiles(const char *simFilename) {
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

  return sim;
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
  std::unique_ptr<d2kSimulator> sim = readFiles(pfile);

  if (!sim) {
    logPrintf("Exiting due to previous errors\n");
    exit(-1);
  }

  for (int i = 2; i < argc; i++) {
    cfg = readConfigurationFile(argv[i], compDB.get());
    if (!cfg) {
      logError("main");
      logPrintf("  couldn't read configuration\n");
      exit(-1);
    }
    cfgs.push_back(std::move(cfg));
  }

  if (!doSimulation(sim.get(), std::move(cfgs))) exit(-1);

  if (sim->verboseLevel >= SO_INFO) {
    logPrintf("deleting evaluator\n");
  }
  sim.reset();

  return 0;
}
