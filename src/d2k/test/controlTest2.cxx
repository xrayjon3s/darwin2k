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

#include <time.h>
#include <configuration.h>
#include <parseCfg.h>
#include <path.h>
#include <simControl.h>
#include <matrixAux.h>

#define USE_DISPLAY
#ifdef USE_DISPLAY
#include <synIvDisp.h>
#include <visPath.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#include <Inventor/events/SoKeyboardEvent.h>
#include <Inventor/nodes/SoEventCallback.h>
#endif


//#define BASE_CONTROL

char *cfgStr[] = {
  "(testBase ((var 0.1 0.8 3 4)"
             "(var 0.1 0.8 3 4)"
	     "(var 0.1 0.8 3 4))"
	     "((var 0 (1 0 left (var 0.0 270.0 2 1)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (2 0 right (var 0.0 270.0 2 1)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (3 0 right (var 0.0 270.0 2 1)))))",
  "(dualArmBase ((var 0.1 0.8 3 1)"
                "(var 0.1 0.8 3 5))"
               "((var 1 (4 0 left (var 0.0 270.0 2 0)))"
               "(var 2 (4 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (5 0 right (var 0.0 270.0 2 1)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (6 0 right (var 0.0 270.0 2 0)))))",
  "(inlineRevolute ((var 0.1 0.8 3 1)" 
                   "(var 0.1 0.8 3 1)"
                   "(var 0.0 0.75 4 1))"
                   "((var 1 (7 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.1 0.8 4 15))"
               "((var 1 (8 0 right (var 0.0 270.0 2 3)))))",
  "(inlineRevolute ((var 0.1 0.8 3 1)" 
                   "(var 0.1 0.8 3 1)"
                   "(var 0.0 0.75 4 1))"
                   "((var 1 (9 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (10 0 right (var 0.0 270.0 2 1)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))" 
               "((var 1 (11 0 right (var 0.0 270.0 2 1)))))",
  "(simpleTool ((var 0.05 0.2 3 0))"
               "())",
  NULL
};

#ifdef USE_DISPLAY
pointDisplay *pointDisp[2];
pathDisplay *pathDisp[2];
#endif
path *paths[2];
link *endLink;
triple endPoint;
static triple center, goalPt;
static double radius;

#ifdef USE_DISPLAY
void updatePathDisplay(configuration *cfg) {  
  vector endPointVector(cfg->numEndPoints()*3);
  triple pt;

  for (int j = 0; j < cfg->numEndPoints(); j++) {
    endLink = cfg->getEndPoint(j)->l;
    endPoint = cfg->getEndPoint(j)->tool->xlink;
    pt = endLink->T(endPoint);
    pointDisp[j]->addPoint(pt);
  }
}

#endif

#define NPTS 30

path *setupPath(triple &start, quaternion &startQ) {
  path *p = new path;
  int i;

  p->np = NPTS;
  p->useMaxV = 1;
  p->ks = 400.0;
  p->kd = 2.0*sqrt(p->ks);
  p->qks = 0.0;
  p->qkd = 1.0;
  p->em = 0.0;
  p->ld = 0.005;
  p->maxVelocity = 2.0;
  p->maxOmega = M_PI;

  radius = 0.4;
  center = start - triple(radius+0.2, 0, 0);

  fflush(stdout);
  cout << "start: " << start << "\n" << flush;
  p->waypt[0] = start;

  for (i = 0; i < 5; i++) {
    p->waypt[i] = start - triple(i*0.02, 0, 0);
    p->orientation[i] = startQ;
  }

  for (i = 0; i < NPTS-5; i++) {
    p->waypt[i+5] = center + triple(radius*cos(i*2.0*M_PI/(NPTS-5)), 
				  radius*sin(i*2.0*M_PI/(NPTS-5)),
				  i*0.8/(NPTS-5));
    p->orientation[i+5] = startQ;
  }

  p->ignoreRotation[0] = triple(1, 0, 0);
  p->ignoreRotation[1] = triple(0, 1, 0);
  p->ignoreRotation[2] = triple(0, 0, 1);
  p->numRotationsIgnored = 0;

  p->computeProjectionMatrix();

  return p;
}

path *setupPath2(triple &start, quaternion &startQ) {
  path *p = new path;
  int i;

  p->np = NPTS;
  p->useMaxV = 1;
  p->ks = 400.0;
  p->kd = 2.0*sqrt(p->ks);
  p->qks = 0.0;
  p->qkd = 1.0;
  p->em = 0.0;
  p->ld = 0.003;
  p->maxVelocity = 2.0;
  p->maxOmega = M_PI;

  for (i = 0; i < NPTS; i++) {
    p->waypt[i] = start + triple(1.5*i/NPTS, 1.5*i/NPTS, 1.5*i/NPTS);
    p->orientation[i] = startQ;
  }

  return p;
}

void updateDisplay(BodySystem *bs) {
#ifdef USE_DISPLAY
  ((IvBodySystem *)bs)->updateDisplay();
#endif
}

void main(int argc, char *argv[]) {
  serialChain *c;
  double displayDt;
#ifdef USE_DISPLAY
  IvBodySystem bs;
#else
  BodySystem bs;
#endif
  int i;
  clock_t start, end;
  double simTime, realTime;

  if (argc == 2) {
    displayDt = atof(argv[1]);
  } else {
    displayDt = 0.03;
  }

  configuration *cfg = parseConfigurationStrings(cfgStr);
  cfg->init(&bs);

  simController ctrl(cfg);
  ctrl.maxDt = displayDt;
  ctrl.maxTipVel = 2;
  ctrl.maxTipOmega = 3.14;
  ctrl.maxJointVel = 1.57;
  ctrl.maxError = 0.002;
 
  // setup base stuff
  ((baseModule *)(cfg->base))->fixed = 0;
  ((baseModule *)(cfg->base))->cost = 1.0;
  
  // set up first path
  paths[0] = setupPath(triple(9, 2, 0), quaternion(0, 1, 0, 0));
  paths[1] = setupPath2(triple(10, 1, 1), quaternion(0, 1, 0, 0));
  
  for (i = 0; i < 2; i++) {
    cfg->setToolPath(i, paths[i]);
#ifdef USE_DISPLAY
    pointDisp[i] = new pointDisplay();
    pathDisp[i] = new pathDisplay(paths[i]);
    bs.scene->addChild(pointDisp[i]->sep);
    bs.scene->addChild(pathDisp[i]->sep);
#endif
  }

  ctrl.setMode(simController::FIND_BASE_POSE);
  cfg->setBaseCost(1.0);

#ifdef USE_DISPLAY
  bs.createDisplays();
  bs.addWorldAxes();
  bs.drawScene();
  bs.viewer->viewAll();

#endif

  simTime = 0.0;
  start = clock();
  i = 0;

  while(1) {
    simTime += ctrl.stepForward(displayDt);

    if (simTime > 2.0 && ctrl.mode == simController::FIND_BASE_POSE) {
      cfg->setChainCost(10.0);
      cfg->setBaseCost(1.0);
      ctrl.setMode(simController::FIND_MECH_POSE);
    } 
    if (simTime > 4.0 && ctrl.mode == simController::FIND_MECH_POSE) {
      cfg->setChainCost(1.0);
      cfg->setBaseCost(1.0);
      ctrl.setMode(simController::NORMAL);
    }
    
#ifdef USE_DISPLAY
    updatePathDisplay(cfg);

    updateDisplay(&bs);
#endif
    i++;
    if (!(i&127)) {
      realTime = (clock()-start)/(double)CLOCKS_PER_SEC;
      printf("sim time: %lf  real time: %lf   ratio: %lf\n",
	     simTime, realTime, simTime/realTime);
      fflush(stdout);
    }
  }
}




