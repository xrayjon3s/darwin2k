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
//   $Id: ctest.cxx,v 1.21 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: ctest.cxx,v $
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

#include <time.h>
#include <dyno.h>
#include <configuration.h>
#include <dynoSvals.h>
#include <dynoSvOps.h>
#include <parseCfg.h>
#include <synDB.h>
#include <synDisp.h>
#include <d2kComponent.h>
#include <evaluator.h>
#include <ffController.h>
#include <hexController.h>
#include <pidController.h>
#include <terrain.h>
#include <dynoConstraint.h>
#include <collision.h>
#include <intersect.h>
#include <paramParser.h>

int useDisplay = 1;
int recordFrames = 0;
const char *animBaseName = "csim";
synDisplay *synDisp = NULL;

void initDisplay(evaluator *ev, configuration *cfg) {
  if (!useDisplay) return;
  ev->initDisplay();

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

void main(int argc, char *argv[]) {
  paramParser parser;
  componentDB *compDB = NULL;
  configuration *cfg;
  int i, j;
  serialChain *c;
  initializeDB(initializeEvalDB);
  double displayDt = 0.03; 
  double kp = 100000, kv = -1, ki = -1;
  int addRigidConstraint = 0;
  const char *dbfilename = "componentDB";
  const char *pfilename = "disp.p";
  int lockRevoluteJoints = 0;
  triple initPos;
  quaternion initQ;
  double endTime = 10.0;

  if (argc < 2 || argc > 4) { 
    printf("usage: %s <cfg file> [<componentDB file>] [<p-file>]\n", argv[0]);
    exit(-1);
  }
  for (i = 2; i < argc; i++) {
    if (strstr(argv[i], ".p")) {
      pfilename = argv[i];
    } else {
      dbfilename = argv[i];
    }
  }

  //
  // allocate d2kComponents
  //
  printf("parsing p-file %s\n", pfilename);
  evaluator *ev = evaluator::createEvaluatorFromFile(pfilename);
  if (!ev) exit(-1);

  compDB = parseComponentFile(dbfilename);
  if (!compDB) {
    printf("Error: error(s) reading componentDB file %s\n", argv[2]);
  }

  cfg = readConfigurationFile(fopen(argv[1], "r"), compDB);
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
  theSimParser.QGET_TRIPLE(initPos);
  theSimParser.QGET_QUATERNION(initQ);
  theSimParser.QGET_DOUBLE(endTime);
  theSimParser.QGET_INT(useDisplay);

  ptrList cfgs;
  cfgs.addPtr(cfg);

  if (!ev->init(&cfgs)) {
    exit(-1);
  }

  dynamicSystem *ds = ev->ds;
  cfg->mech->root->Q = initQ;
  cfg->updatePose();
  cfg->updateStateFromMech();

  if (addRigidConstraint) {
    int last = cfg->mech->numLinks()-1;
    rigidClosure *rigid = new rigidClosure(cfg->mech->getLink(last));
    rigid->verboseLevel = constraintVerboseLevel;
    ds->addObject(rigid);

    rigid->print(0);
    rigid->print(1);
  } 

  cfg->updatePose();
  cfg->mech->getDynamicEquations(NULL, NULL);

  if (useDisplay) initDisplay(ev, cfg);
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
    ds->stepForward(displayDt);
    if (useDisplay && ev->updateDisplay()) exit(-1); 
  }

  clock_t end = clock();

  printf("elapsed: %g\n", (end-start)/(double)CLOCKS_PER_SEC);
  delete cfg;
  delete compDB;
}
