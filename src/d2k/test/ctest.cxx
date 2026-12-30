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
//   $Id: ctest.cxx,v 1.24 2002/03/19 16:59:00 xrayjones Exp $
//
// Change history:
//   $Log: ctest.cxx,v $
//   Revision 1.24  2002/03/19 16:59:00  xrayjones
//   Fixing rigidClosure bugs
//
//   Revision 1.23  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.22  2002/01/30 03:55:53  xrayjones
//   Lots of changes
//
//   Revision 1.21  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.20  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dynoUser.h>
#include <dynoAux.h>
#include <darwin2k.h>
#include <time.h>
#include <jsonReader.h>
#include <paramParser.h>
#include <synDisp.h>

int useDisplay = 1;
int recordFrames = 0;
const char *animBaseName = "csim";
synDisplay *synDisp = NULL;

void initDisplay(evaluator *ev, configuration *cfg) {
  if (!useDisplay) return;

  synDisp = theSynDisplay;

  synDisp->drawScene();
  synDisp->_paused = 0;
  if (recordFrames) {
    synDisp->renderFramesToFiles(animBaseName);
  }
  logPrintf("recordFrames = %d\n", recordFrames);
  synDisp->recording = 0;
}

void setPause(int state) {
  if (!useDisplay) return;
  synDisp->_paused = state;
}

int main(int argc, char *argv[]) {
  paramParser parser;
  std::unique_ptr<componentDB> compDB;
  std::unique_ptr<configuration> cfg;
  int i, j;
  serialChain *c;
  initializeDB(initializeEvalDB);
  double displayDt = 0.03;
  double kp = 100000, kv = -1, ki = -1;
  int addRigidConstraint = 0;
  const char *pfilename = "disp.hjson";
  int lockRevoluteJoints = 0;
  triple initPos;
  quaternion initQ;
  double endTime = 10.0;

  if (argc < 2 || argc > 3) {
    printf("usage: %s <cfg file> [<parameter file>]\n", argv[0]);
    exit(-1);
  }
  if (argc > 2) pfilename = argv[2];

  //
  // allocate d2kComponents
  //
  printf("reading parameter file %s\n", pfilename);
  std::unique_ptr<evaluator> ev = evaluator::createEvaluatorFromFile(pfilename);
  if (!ev) exit(-1);

  const json::Reader dbReader =
      theSimParser.root().optionalChild("componentDB");
  if (dbReader.exists()) {
    compDB = std::make_unique<componentDB>(dbReader);
    if (!theSimParser.reportErrors()) exit(-1);
  }

  cfg = readConfigurationFile(argv[1], compDB.get());
  if (!cfg) {
    printf("error parsing configuration file %s\n", argv[1]);
    exit(-1);
  }

  theSimParser.popContext();

  theSimParser.GET_INT(recordFrames);
  if (recordFrames) {
    theSimParser.GET_STRING(animBaseName);
  }
  theSimParser.QGET_INT(addRigidConstraint);
  theSimParser.QGET_QUANTITY(initPos, "m");
  theSimParser.QGET_QUATERNION(initQ);
  theSimParser.QGET_QUANTITY(endTime, "s");
  theSimParser.QGET_INT(useDisplay);

  std::vector<configuration *> cfgs;
  cfgs.push_back(cfg.get());

  if (!ev->init(&cfgs)) {
    exit(-1);
  }

  dynamicSystem *ds = ev->ds;
  cfg->mech->root->Q = initQ;
  cfg->updatePose();
  cfg->updateStateFromMech();

  if (addRigidConstraint) {
    int last = cfg->mech->numLinks() - 1;
    auto owned = std::make_unique<rigidClosure>(cfg->mech->getLink(last));
    owned->verboseLevel = constraintVerboseLevel;
    rigidClosure *rigid = ds->addObject(std::move(owned));
    if (!rigid) return -1;

    rigid->print(0);
    rigid->print(1);
  }

  cfg->updatePose();
  cfg->mech->getDynamicEquations(NULL, NULL);

  if (useDisplay) initDisplay(ev.get(), cfg.get());
  if (useDisplay && ev->updateDisplay()) exit(-1);

  //
  // initialize constraint
  //

  if (dynamicVerboseLevel >= SO_INFO) {
    cfg->mech->printDynamics(0);
    cfg->mech->printDynamics(1);
  }

  //
  // simulation loop
  //

  double t = 0;

  clock_t start = clock();

  if (useDisplay) synDisp->recording = recordFrames;

  while (ds->currentTime() < endTime) {
    int error = 0;
    ds->stepForward(displayDt, &error);
    if (error == dynamicSystem::STEP_STUCK) break;
    if (useDisplay && ev->updateDisplay()) break;
  }

  clock_t end = clock();

  printf("elapsed: %g\n", (end - start) / (double)CLOCKS_PER_SEC);
  cfg.reset();

  return 1;
}
