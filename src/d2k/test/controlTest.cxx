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
#include <stdlib.h>
#include <configuration.h>
#include <parseCfg.h>
#include <path.h>
#include <visPath.h>
#include <simControl.h>
#include <matrixAux.h>
#include <metric.h>

#define USE_DISPLAY
#ifdef USE_DISPLAY
#include <synIvDisp.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#include <Inventor/events/SoKeyboardEvent.h>
#include <Inventor/nodes/SoEventCallback.h>
#endif


//#define BASE_CONTROL

char *cfgStr1[] = {
  "(mechanumBase ((var 2.000000 4.500000 3 7)"
  "(var 1.000000 2.500000 4 15)"
  "(const 0.700000 2.000000 3 0)"
  "(var 0.100000 0.900000 4 15)"
  "(const 0.200000 0.900000 3 6))"
  "((var 0 (1 0 left (var 0.000000 270.000000 2 2)))))",
  "(elbowJoint ((const 0.100000 0.800000 3 3)"
  "(const 0.100000 0.800000 3 3)"
  "(const 0.100000 0.750000 4 1))"
  "((var 1 (2 1 left (var 0.000000 270.000000 2 2)))))",
  "(prismaticBeam2 ((var 1.000000 4.000000 4 11)"
  "(const 0.100000 0.800000 3 3))"
  "((var 0 (3 1 left (var 0.000000 270.000000 2 1)))))",
  "(counterWeight ((const 0.100000 0.800000 3 5)"
  "(const 0.100000 0.800000 3 5)"
  "(const 0.100000 0.800000 3 0))"
  "((var 0 (4 1 left (var 0.000000 270.000000 2 1)))))",
  "(elbowJoint ((const 0.100000 0.800000 3 3)"
  "(const 0.100000 0.800000 3 3)"
  "(const 0.100000 0.750000 4 1))"
  "((var 0 (5 0 left (var 0.000000 270.000000 2 2)))))",
  "(palletFork () ())",
  NULL,
};

char *cfgStr[] = {
  "(mechanumBase ((var 1.5 7 4 6)"
                   "(var 1   4 4 6)"
                   "(var 0.7 2 3 1)"
                   "(var 0.1 0.9 3 0)"
                   "(var 0.2 0.9 3 6))"
		   "((var 0 (1 0 left (var 0.0 270.0 2 0)))))",
  "(squarePrism ((var 0.1 0.8 3 3)"
                "(var 0.1 1 3 7))"
               "((var 1 (2 0 left (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 3)"
               "(var 0.1 0.8 3 3)"
	       "(var 0.0 0.75 4 5))"
              "((var 1 (3 0 right (var 0.0 270.0 2 0)))))",
  "(prismaticBeam3 ((var 1 4 4 11)"
                   "(var 0.1 0.8 3 3))"
                  "((var 1 (4 0 right (var 0.0 270.0 2 2)))))",
  "(elbowJoint ((var 0.1 0.8 3 3)"
               "(var 0.1 0.8 3 3)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (5 0 right (var 0.0 270.0 2 0)))))",
  "(palletFork () ())",
  NULL
  };

char *cfgStr2[] = {
  "(mechanumBase ((var 2.000000 4.500000 3 7)"
                 "(var 1.000000 2.500000 4 15)"
                 "(const 0.500000 2.000000 3 0)"
                 "(var 0.100000 0.900000 4 4)"
                 "(const 0.200000 0.500000 3 6))"
                "((var 0 (1 0 left (var 0.000000 270.000000 2 2)))))",
  "(elbowJoint ((const 0.100000 0.800000 3 2)"
               "(const 0.100000 0.800000 3 2)"
                "(const 0.100000 0.750000 4 1))"
               "((var 1 (2 0 left (var 0.000000 270.000000 2 0)))))",
  "(prismaticBeam3 ((var 1.000000 4.000000 4 5)"
                   "(const 0.100000 0.800000 3 2))"
                   "((var 1 (3 1 left (var 0.000000 270.000000 2 1)))))",
  "(squarePrism ((const 0.100000 0.800000 3 2)"
                "(var 0.100000 1.000000 3 0))"
               "((var 0 (4 0 left (var 0.000000 270.000000 2 1)))))",
  "(elbowJoint ((const 0.100000 0.800000 3 2)"
               "(const 0.100000 0.800000 3 2)"
               "(const 0.100000 0.750000 4 1))"
              "((var 1 (5 0 left (var 0.000000 270.000000 2 2)))))",
  "(palletFork () ())",
  NULL
};

#ifdef USE_DISPLAY
pointDisplay *pointDisp[2];
pathDisplay *pathDisp[2];
#endif
path *paths[2];
vector *startCfg[2];
double *basePose[2];


void updatePathDisplay(configuration *cfg) {  
#ifdef USE_DISPLAY
  vector endPointVector(cfg->numEndPoints()*3);
  triple pt;

  for (int j = 0; j < cfg->numEndPoints(); j++) {
    link *endLink = cfg->getEndPoint(j)->l;
    triple endPoint = cfg->getEndPoint(j)->tool->xlink;
    pt = endLink->T(endPoint);
    pointDisp[j]->addPoint(pt);
  }
#endif
}

#define NPTS 30

void setupPaths(path *p[2]) {
  int i;

  p[0] = new path;
  p[0]->np = 3;
  p[0]->payloadMass = 2500;

  p[1] = new path;
  p[1]->np = 4;
  p[1]->payloadMass = 2500;
  for (i = 0; i < 2; i++) {
    p[i]->useMaxV = 1;
    p[i]->ks = 400.0;
    p[i]->kd = 2.0*sqrt(p[i]->ks);
    p[i]->qks = 0.0;
    p[i]->qkd = 1.0;
    p[i]->em = 0.0;
    p[i]->ld = 0.005;
    p[i]->maxVelocity = 2.0;
    p[i]->maxOmega = M_PI;
  }


  p[0]->waypt[0] = triple(0, 5, 0.05);
  p[0]->waypt[1] = triple(0, 6, 0.05);
  p[0]->waypt[2] = triple(0, 6, 1.5);

  for (i = 0; i < 3; i++) {
    p[0]->orientation[i] = quaternion(cos(M_PI/4), 
				      triple(0, 0, 1)*sin(M_PI/4));
  }

  p[1]->waypt[0] = triple(6, -1, 1.5);
  p[1]->waypt[1] = triple(6, -1, 6);
  p[1]->waypt[2] = triple(6, -2, 6);
  p[1]->waypt[3] = triple(6, -1, 6);

  for (i = 0; i < 4; i++) {
    p[1]->orientation[i] = quaternion(cos(-M_PI/4), 
				      triple(0, 0, 1)*sin(-M_PI/4));
  }
}

void setupObstacles(motionPlanner *mp) {
  obstacle *ob = new obstacle;
  ob->np = 4;
  ob->h = 0.3;
  ob->pts[0] = triple(2, 4, 0);
  ob->pts[1] = triple(4, 4, 0);
  ob->pts[2] = triple(4, 6, 0);
  ob->pts[3] = triple(2, 6, 0);
  mp->obstacles->addPtr(ob);

  ob = new obstacle;
  ob->np = 4;
  ob->h = 0.3;
  ob->pts[0] = triple(-4, 0, 0);
  ob->pts[1] = triple(-2, 0, 0);
  ob->pts[2] = triple(-2, 4, 0);
  ob->pts[3] = triple(-4, 4, 0);
  mp->obstacles->addPtr(ob);
}

#ifdef USE_DISPLAY

int addTCPAxes(toolModule *tool, SoSeparator *parent) {
  double blue[3] = {0.3, 0.3, 1};
  triple p, p2, worldPt;
  quaternion qlink, qworld;
  tmatrix linkPose;
  link *l = tool->tcpPart->l;
  
  tool->getWorldCoords(worldPt, qworld);

  /*
  worldPt = tool->tcpPart->l->T(p);
  cout << " worldPt: " << worldPt << "\n";
  cout << "l->x: " << l->x << "\n";
  cout << "diff: " << l->x-worldPt << " \n";
  cout << "l->Q: " << l->Q << "\n";


  qworld = tool->tcpPart->l->Q*qlink;
  */
  matrixToTmatrix(linkPose, matrix(qworld));
  linkPose[0][3] = worldPt(0);
  linkPose[1][3] = worldPt(1);
  linkPose[2][3] = worldPt(2);
  
  int childNum = parent->getNumChildren();
  addAxes2(parent, blue, linkPose, 0.4); 

  return childNum;
}
#endif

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
  int i, pathnum;
  double dt, realTime;
  double elapsed = 0.0;
  double totalElapsed = 0.0;
  clock_t start, end;
  vector jointCmds, jointState[2];
  ptrList metrics(3);

  if (argc == 2) {
    displayDt = atof(argv[1]);
  } else {
    displayDt = 0.03;
  }

  configuration *cfg = parseConfigurationStrings(cfgStr);
  cfg->init(&bs);
  
  simController ctrl(cfg);
  ctrl.maxDt = displayDt;
  ctrl.maxTipVel = 1;
  ctrl.maxTipOmega = 3.14;
  ctrl.maxJointVel = 3.14;
 
  // setup base stuff
  ((baseModule *)(cfg->base))->fixed = 0;
  ((baseModule *)(cfg->base))->cost = 1.0;

  cfg->mech->root->setOriginPose(quaternion(0), triple(-3, 0, 0));
  cfg->mech->setPoseFromJoints();

  cfg->getBase()->computeBoundingPoints();
  for (i = 0; i < cfg->getBase()->numBoundingPts; i++) {
    printf("%f %f %f\n", cfg->getBase()->boundingPts[i].xworld(0),
	   cfg->getBase()->boundingPts[i].xworld(1),
	   cfg->getBase()->boundingPts[i].xworld(2));
  }
  
  setupPaths(paths);

  stabilityMetric sm;
  peakTorqueMetric tm;
  powerMetric pm;

  metrics.addPtr(&sm);
  metrics.addPtr(&tm);
  metrics.addPtr(&pm);

  motionPlanner mp(cfg, triple(4, 4, 0), 10.0, 0.25, 12.0*M_PI/180.0);
  

#ifdef USE_DISPLAY

  /*
  workspaceBoundaryDisplay *bdisp = 
    new workspaceBoundaryDisplay(&bs, mp.min[0], mp.min[1], 
				 mp.min[0]+mp.size, mp.min[1]+mp.size);
				 */
  for (i = 0; i < 2; i++) {
    pointDisp[i] = new pointDisplay();
    pathDisp[i] = new pathDisplay(paths[i]);
    bs.scene->addChild(pointDisp[i]->sep);
    bs.scene->addChild(pathDisp[i]->sep);
  }
    
  bs.createDisplays();
  bs.addWorldAxes();
  bs.drawScene();
  bs.viewer->viewAll();
#endif

  setupObstacles(&mp);

#ifdef USE_DISPLAY
  for (i = 0; i < mp.obstacles->n; i++) {
    new obstacleDisplay((obstacle *)(mp.obstacles->list[i]), &bs); 
  }

  //bs.print("scene.iv");
#endif

  cfg->trackEndpointChanges = 1;

  start = clock();
  //
  // find base pose
  //
  for (i = 0; i < 2; i++) {
    startCfg[i] = cfg->mech->allocateStateVector();
    cfg->setToolPath(0, paths[i]);

    ctrl.setMode(simController::FIND_BASE_POSE);
    cfg->setBaseCost(1.0);
    elapsed = 0;
    do {
#ifdef USE_DISPLAY	
      bs.handleXEvents();
      elapsed += ctrl.stepForward(displayDt*10);
      updateDisplay(&bs);
#else
      elapsed += ctrl.stepForward(displayDt*10);
#endif
      dt = ctrl.lastStepsize;

    } while ((cfg->dposition/dt > 0.2 || cfg->dorientation/dt > M_PI/6.0) &&
	     !paths[i]->passedFirstPt);
    totalElapsed += elapsed;

    ctrl.setMode(simController::FIND_MECH_POSE);
    cfg->setChainCost(50.0);
    cfg->setBaseCost(1.0);

    elapsed = 0;
    do {
 #ifdef USE_DISPLAY	
      bs.handleXEvents();
      elapsed += ctrl.stepForward(displayDt*10);
      dt = ctrl.lastStepsize;
      updateDisplay(&bs);
#else
      elapsed += ctrl.stepForward(displayDt*10);
#endif
    } while ((cfg->dposition/dt > 0.001 || cfg->dorientation/dt > M_PI/30.0) &&
	     !paths[i]->passedFirstPt);

    totalElapsed += elapsed;
    cfg->mech->saveState(*startCfg[i]);

    basePose[i] = new double[6];
    ((baseModule *)(cfg->base))->getState(basePose[i]);

    // if this is the 2nd path, get the joint state at the start of the path
    if (i == 1) cfg->getJointVector(jointState[1]);
  }

  ctrl.setMode(simController::NORMAL);
  cfg->setChainCost(10.0);
  cfg->setBaseCost(1.0);

  pathnum = 0;
  cfg->mech->setState(*(startCfg[pathnum]));
  cfg->setToolPath(0, paths[pathnum]);

  i = 0;
  bs.current_time = 0;
  while (!paths[0]->reachedEndPt) {
#ifdef USE_DISPLAY
    bs.handleXEvents();
    bs.current_time += ctrl.stepForward(displayDt);
    updatePathDisplay(cfg);
    updateDisplay(&bs);
#else 
    bs.current_time += ctrl.stepForward(displayDt);
#endif
    applyMetrics(&metrics, &bs, cfg, 0, 1);
    i++;
  }

  // get current joint state 
  cfg->getJointVector(jointState[0]);

  //
  // plan base motion between paths
  //
  baseModule *base = (baseModule *)cfg->base;

  double startState[6];
  base->getState(startState);
  ptrList *cmds = mp.planPath(startState, basePose[1]);
  if (!cmds) {
    printf("No valid path.\n");
    exit(-1);
  }


  // compute differential joint commands
  jointCmds = (jointState[1] - jointState[0])/cmds->n;

  double actualDt;
  while (!ctrl.moveToState(cmds, jointCmds, actualDt)) {
    if (mp.checkIntersections()) {
      printf("collision\n");
      fflush(stdout);
    }
    updateDisplay(&bs);
    bs.current_time += actualDt;
  }


  //
  // execute final path
  //

  ctrl.setMode(simController::NORMAL);
  cfg->mech->setState(*(startCfg[1]));
  cfg->setToolPath(0, paths[1]);

  while (!paths[1]->reachedEndPt) {
#ifdef USE_DISPLAY
    bs.handleXEvents();
    bs.current_time += ctrl.stepForward(displayDt);
    updatePathDisplay(cfg);

    updateDisplay(&bs);
#else
    bs.current_time += ctrl.stepForward(displayDt);
#endif
    applyMetrics(&metrics, &bs, cfg, 0, 1);
    i++;
  }
  end = clock();
  
  totalElapsed += bs.current_time;
  
  sm.mode = stateDependentMetric::MIN;
  tm.mode = stateDependentMetric::MAX;
  pm.mode = stateDependentMetric::MAX;

  cout << "i: " << i << endl;
  cout << "len: " << sm.len << endl;

  for (i = 0; i < sm.len; i++) {
    cout << sm.val[i] << endl;
  }

  cout << "stability: " << sm.getVal() << endl;
    cout << "peak torque: " << tm.getVal() << endl;
  cout << "peak power:  " << pm.getVal() << endl;

  pm.mode = stateDependentMetric::INTEGRAL;
  cout << "energy: " << pm.getVal() << endl;

  double m;
  triple cg;
  cfg->computeCG(m, cg);
  cout << "mass: " << m << endl;

  double realtime = (end-start)/(double)CLOCKS_PER_SEC;
  printf("elapsed: %f  ratio: %f\n", realtime, totalElapsed/realtime);
}
