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
//////////////////////////////////////////////////////////////////////

#include <globals.h> 
#include <time.h>
#include <configuration.h>
#include <dynoSvals.h>
#include <dynoSvOps.h>
#include <parseCfg.h>
#include <synDB.h>
#include <synIvDisp.h>
#include <evComponent.h>
#include <dynoSolver.h>
#include <pidController.h>
#include <dynoConstraint.h>
#include <paramParser.h>

#define USE_DISPLAY 1
#if USE_DISPLAY
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#endif
 
char *cfgStr2[] = {
  "(testBase ((var 0 0.4 3 7)"
  "(var 0 0.4 3 7)"
  "(var 0 0.4 3 7))"
  "((var 0 (1 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (2 0 left (var 0 270 2 1)))))",
  "(hollowTube hollowTube ((var 0 1 2 0)"
  "(var 0.1 1.0 3 5)"
  "(var 0.1 0.4 3 0)"
  "(var 0.003 0.1 3 1))"
  "((var 1 (3 0 left (var 0 270 2 0)))))",
  "(simpleTool ((const 0.05 0.1 3 0)) nil)",
  NULL
};

char *cfgStr[] = {
  "(fixedBase ((var 0 2 5 0)"
  "(var 0 1.5 5 0)"
  "(const 0 1 1 0)"
  "(const 0 1 1 0)"
  "(const 0 1 1 0)"
  "(const 0 1 1 0)"
  "(const 0.1 0.8 3 2)"
  "(const 0.1 0.8 3 2)"
  "(var 0.01 1 3 1))"
  "((var 0 (1 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (2 0 left (var 0 270 2 1)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (3 0 left (var 0 270 2 0)))))",
  "(hollowTube hollowTube ((var 0 1 2 0)"
  "(var 0.1 1.0 3 5)"
  "(var 0.1 0.4 3 0)"
  "(var 0.003 0.1 3 1))"
  "((var 1 (4 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (5 0 left (var 0 270 2 1)))))",
  "(hollowTube hollowTube ((var 0 1 2 0)"
  "(var 0.1 1.0 3 5)"
  "(var 0.1 0.4 3 0)"
  "(var 0.003 0.1 3 1))"
  "((var 1 (6 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (7 0 left (var 0 270 2 1)))))",
  "(simpleTool ((const 0.05 0.1 3 0)) nil)",
  NULL
};

char *cfgStr3[] = {
  "(fixedBase ((var 0 2 5 0)"
  "(var 0 1.5 5 0)"
  "(const 0 1 1 0)"
  "(const 0 1 1 0)"
  "(const 0 1 1 0)"
  "(const 0 1 1 0)"
  "(const 0.1 0.8 3 2)"
  "(const 0.1 0.8 3 2)"
  "(var 0.01 1 3 1))"
  "((var 0 (1 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (2 0 left (var 0 270 2 0)))))",
  "(hollowTube hollowTube ((var 0 1 2 0)"
  "(var 0.1 1.0 3 5)"
  "(var 0.1 0.4 3 0)"
  "(var 0.003 0.1 3 1))"
  "((var 1 (3 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (4 0 left (var 0 270 2 1)))))",
  "(hollowTube hollowTube ((var 0 1 2 0)"
  "(var 0.1 1.0 3 0)"
  "(var 0.1 0.4 3 0)"
  "(var 0.003 0.1 3 1))"
  "((var 1 (5 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (6 0 left (var 0 270 2 1)))))",
  "(simpleTool ((const 0.05 0.1 3 0)) nil)",
  NULL
};

#if USE_DISPLAY
synIvDisplay *synDisp = NULL;

void initDisplay(configuration *cfg) {
  synDisp = new synIvDisplay();

  synDisp->addCfg(cfg, synDisplay::NONE, 1);
  synDisp->addWorldAxes();
  synDisp->drawScene();
  synDisp->viewer->viewAll();
  synDisp->viewer->setDrawStyle(SoXtViewer::STILL, 
				SoXtViewer::VIEW_HIDDEN_LINE);
  synDisp->viewer->setDrawStyle(SoXtViewer::INTERACTIVE, 
				SoXtViewer::VIEW_SAME_AS_STILL);
  synDisp->_paused = 1;
}

void updateDisplay(void) {
  synDisp->updateDisplay();
}

void setPause(int state) {
  synDisp->_paused = state;
}

#else
void initDisplay(configuration *cfg) {}
void updateDisplay(void) {}
void setPause(int state) {}
#endif

void main(int argc, char *argv[]) {
  paramParser parser;
  componentDB *compDB = NULL;
  configuration *cfg;
  int i, j;
  serialChain *c;
  initializeDB(NULL);

  if (argc == 3) {
    compDB = parseComponentFile(argv[2]);
    if (!compDB) {
      printf("Error: error(s) reading componentDB file %s\n", argv[2]);
      exit(-1);
    }
  }
  if (argc > 1) {
    cfg = readConfigurationFile(fopen(argv[1], "r"), compDB);
    if (!cfg) {
      printf("error parsing configuration file %s\n", argv[1]);
      exit(-1);
    }
  } else {
    printf("usage: %s cfg-file [componentDB-file]\n", argv[0]);
    exit(-1);
  }

  cfg->init();
  initDisplay(cfg);
  updateDisplay();

  //
  // allocate evComponents
  //
  dynoSolver *s = new rungeKutta4;
  pidController *pid = new pidController;

  configuration::dynamicVerboseLevel = SO_DEBUG;
  
  //
  // parse file
  //
  parser.parseFile("constraint.p");
  parser.pushContext("rungeKutta4");
  s->readParams(&parser);
  parser.popContext();
  parser.pushContext("pidController");
  pid->readParams(&parser);
  parser.popContext();
  
  //
  // initialize evComponents 
  //
  s->init(cfg);
  pid->init(cfg);
  s->setController(pid);
  s->useDynamics = 1;
  
  for (i = 0; i < cfg->numChains(); i++) {
    c = cfg->getChain(i); 

    for (j = 0; j < c->numJoints(); j++) {
      joint *jt = c->getJoint(j);

      if (!jt->locked) {
	pid->setTorqueGains(c->ix(j), 5, 0);
	pid->pos(c->ix(j)) = (jt->min*3 + jt->max*2)/5;
      } 
    }
  }

  //
  // initialize dynamics + display
  //
  cfg->initializeDynamics(); 

  // 
  // initialize constraint
  //
  c = cfg->getChain(0);
  int last = c->links->n - 1;
  svBaseContext *svb = cfg->getBase()->sv;
 
  rigidClosure *rigid = new rigidClosure(cfg, 
					 c->sv->vcDot[last],
					 svb->vDot,
					 c->sv->omegaDot[last],
					 svb->omegaDot,
					 c->sv->f[last],
					 svb->f,
					 c->sv->n[last],
					 svb->n);
#if 0
  rigidClosure *rigid = new rigidClosure(cfg, 
					 c->sv->vcDot[last],
					 c->
					 c->sv->omegaDot[last],
					 c->sv->f[last],
					 c->sv->n[last]);
#endif
  rigid->verboseLevel = SO_DEBUG;
  cfg->addConstraint(rigid);

  cfg->computeDynamics();

  if (cfg->baseIsMobile()) cfg->getBase()->sv->print();
  if (cfg->baseIsMobile()) cfg->getBase()->sv->print(1);
  if (cfg->baseIsMobile()) cfg->getBase()->sv->printFlags();

  for (i = 0; i < cfg->numChains(); i++) {
    c = cfg->getChain(i);
    c->sv->print();
    c->sv->print(1);
    c->sv->printFlags();
  }
  rigid->print();
  rigid->print(1);
  rigid->vDiff->printFlags();
  rigid->omegaDiff->printFlags();
  rigid->fc->printFlags();
  rigid->nc->printFlags();

  //
  // simulation loop
  //

  double t = 0;

  clock_t start = clock();

  while (t < 10.0) {
    t += s->adaptiveStep(0.03);

    updateDisplay();
  }

  clock_t end = clock();

  printf("elapsed: %g\n", (end-start)/(double)CLOCKS_PER_SEC);
  delete s;
  delete cfg;
  delete compDB;
}
