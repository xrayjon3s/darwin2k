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
//   $Id: ttest.cxx,v 1.13 2002/01/26 19:37:23 xrayjones Exp $
//
// Change history:
//   $Log: ttest.cxx,v $
//   Revision 1.13  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.12  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.11  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>  

#include <time.h>
#include <dyno.h>
#include <dynoConstraint.h>
#include <configuration.h>
#include <parseCfg.h>
#include <synDB.h>
#include <synDisp.h>
#include <d2kComponent.h>
#include <evaluator.h>
#include <ffController.h>
#include <hexController.h>
#include <pidController.h>
#include <tether.h>
#include <terrain.h>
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
  int chainIndex = 0;
  triple bodyPt;
  triple anchorPt;
  int linkIndex = -1;
  int addTetherConstraint = 0;
  int useTetherImpulses = 1;
  double timeLimit = 10.0;
  link *l;
  tetherConstraint *tc = NULL;
  tetherModule *tm = NULL;
  ptrList cfgs;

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
    exit(-1);
  }

  cfg = readConfigurationFile(fopen(argv[1], "r"), compDB);
  if (!cfg) {
    printf("error parsing configuration file %s\n", argv[1]);
    exit(-1);
  }


  theSimParser.popContext();

  theSimParser.QGET_INT(recordFrames);
  if (recordFrames) {
    theSimParser.QGET_STRING(animBaseName);
  }
  if (!theSimParser.GET_TRIPLE(anchorPt)) exit(-1);

  if (theSimParser.QGET_INT(addTetherConstraint)) {
    if (!theSimParser.GET_TRIPLE(bodyPt)) exit(-1);
    if (!theSimParser.GET_INT(linkIndex)) exit(-1);
    theSimParser.QGET_INT(chainIndex);
  }

  theSimParser.QGET_INT(lockRevoluteJoints);
  theSimParser.QGET_INT(useTetherImpulses);
  theSimParser.QGET_DOUBLE(timeLimit);
  theSimParser.getDouble("initX", initPos(0), 1);
  theSimParser.getDouble("initY", initPos(1), 1);
  theSimParser.getDouble("initZ", initPos(2), 1);
  theSimParser.getDouble("initR", initQ.r, 1);
  theSimParser.getDouble("initI", initQ.i, 1);
  theSimParser.getDouble("initJ", initQ.j, 1);
  theSimParser.getDouble("initK", initQ.k, 1);
  
  cfgs.addPtr(cfg);

  if (!ev->init(&cfgs)) {
    exit(-1);
  }

  dynamicSystem *ds = ev->ds;

  for (int i = 0; i < cfg->modules->n; i++) {
    module *m = cfg->getModule(i);
    if (IS_OF_TYPE(m, tetherModule, 1)) {
      tm = (tetherModule *)m;
    }
  }

  cfg->mech->root->Q = initQ;
  cfg->mech->root->x = initPos;
  cfg->updatePose();
  cfg->updateStateFromMech();

  if (addTetherConstraint) {
    logPrintf("--adding tether constraint--\n");
    c = cfg->getChain(chainIndex);
    if (linkIndex < 0) linkIndex = c->numLinks()+linkIndex;
    if (linkIndex < 0) linkIndex = 0;
    else if (linkIndex >= c->numLinks()) linkIndex = c->numLinks()-1;
    l = c->getLink(linkIndex);
    
    tc = new tetherConstraint(l, bodyPt, anchorPt);
    ds->addObject(tc);
  } else if (tm) {
    logPrintf("setting anchor\n");
    fflush(logFP);
    logPrintf("tm: %p %s\n", tm, tm->className());
    fflush(logFP);
    PRINT_TRIPLE(tm->anchorPt);
    fflush(logFP);
    tm->setAnchor(anchorPt);
  } else {
    logError("main");
    logPrintf("couldn't find tether module\n");
    exit(-1);
  }

  initDisplay(ev, cfg);
  if (ev->updateDisplay()) exit(-1);

  if (lockRevoluteJoints) {
    for (i = 0; i < cfg->numChains(); i++) {
      c = cfg->getChain(i);
      for (j = 0; j < c->numJoints(); j++) {
	joint *jt = c->getJoint(j);
	if (jt->type == joint::REVOLUTE) {
	  c->setJointLock(j, 1);
	}
      }
    }
  }

  if (tc) tc->useImpulses = useTetherImpulses;
  if (tm && tm->tc) tm->tc->useImpulses = useTetherImpulses;

  //
  // simulation loop
  //

  double t = 0;

  clock_t start = clock();

  synDisp->recording = recordFrames;

  while (t < timeLimit) {
    double dt = ds->stepForward(displayDt);
    t += dt;

    if (ev->updateDisplay()) exit(-1); 
  }

  clock_t end = clock();

  printf("elapsed: %g\n", (end-start)/(double)CLOCKS_PER_SEC);
  delete cfg;
  delete compDB;
}
