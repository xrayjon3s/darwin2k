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

#include <synIvDisp.h>
#include <configuration.h>
#include <parseCfg.h>
#include <path.h>
#include <visPath.h>
#include <simControl.h>
#include <matrixAux.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>


//#define BASE_CONTROL

char *cfgStr[] = {
  "(bushJoint ((var 0.1 0.5 3 7))"
             "((var 1 (1 0 left (var 0.0 270.0 2 1)))"
              "(var 2 (1 0 left (var 0.0 270.0 2 1)))))",
  "(bushJoint ((var 0.1 0.5 3 7))"
             "((var 1 (2 0 left (var 0.0 270.0 2 1)))"
              "(var 2 (2 0 left (var 0.0 270.0 2 1)))))",
  "(bushJoint ((var 0.1 0.5 3 7))"
             "((var 1 (3 0 left (var 0.0 270.0 2 1)))"
              "(var 2 (3 0 left (var 0.0 270.0 2 1)))))",
  "(bushJoint ((var 0.1 0.5 3 7))"
             "((var 1 (4 0 left (var 0.0 270.0 2 1)))))",
  "(simpleTool ((var 0.01 0.05 3 7))"
              "())",
  NULL
  };



#define NUM_PATHS 8

pointDisplay *pointDisp[NUM_PATHS];
pathDisplay *pathDisp[NUM_PATHS];
path *paths[NUM_PATHS];
vector *startCfg[NUM_PATHS];

void updatePathDisplay(configuration *cfg) {  
  vector endPointVector(cfg->numEndPoints()*3);
  triple pt;

  for (int j = 0; j < cfg->numEndPoints(); j++) {
    link *endLink = cfg->getEndPoint(j)->l;
    triple endPoint = cfg->getEndPoint(j)->tool->xlink;
    pt = endLink->T(endPoint);
    pointDisp[j]->addPoint(pt);
  }
}

#define NPTS 30

void setupPaths(path *p[]) {
  int i, j;

  for (i = 0; i < NUM_PATHS; i++) {
    p[i] = new path(2);
    p[i]->useMaxV = 1;
    p[i]->ks = 400.0;
    p[i]->kd = 2.0*sqrt(p[i]->ks);
    p[i]->qks = 0.0;
    p[i]->qkd = 1.0;
    p[i]->em = 0.0;
    p[i]->ld = 0.005;
    p[i]->maxVelocity = 2.0;
    p[i]->maxOmega = M_PI;

    for (j = 0; j < 2; j++) {
      p[i]->orientation[j] = quaternion(0);
      p[i]->waypt[j] = triple(1.5, i/8.0-0.5, j);
    }
  }
}

void main(int argc, char *argv[]) {
  serialChain *c;
  double displayDt;
  IvBodySystem bs;
  int i, pathnum;

  if (argc == 2) {
    displayDt = atof(argv[1]);
  } else {
    displayDt = 0.03;
  }

  configuration *cfg = parseConfigurationStrings(cfgStr);
  cfg->init(bs);

  simController ctrl(cfg);
  ctrl.maxDt = displayDt;
  ctrl.maxvel = 1;
  ctrl.maxError *= 8;
 
  cfg->mech->root->setOriginPose(quaternion(0), triple(0, 0, 0));
  cfg->mech->setPoseFromJoints();
  
  setupPaths(paths);

  ctrl.setMode(simController::NORMAL);
  cfg->setChainCost(1.0);

  for (i = 0; i < NUM_PATHS; i++) {
    pointDisp[i] = new pointDisplay();
    pathDisp[i] = new pathDisplay(paths[i]);
    bs.scene->addChild(pointDisp[i]->sep);
    bs.scene->addChild(pathDisp[i]->sep);
    cfg->setToolPath(i, paths[i]);
  }
    
  bs.createDisplays();
  bs.addWorldAxes();
  bs.drawScene();
  bs.viewer->viewAll();

  XEvent event;

  while(1) {
    while (XPending(SoXt::getDisplay())) {
      SoXt::nextEvent(SoXt::getAppContext(), &event);
      SoXt::dispatchEvent(&event);
    }
    ctrl.stepForward(displayDt);

    updatePathDisplay(cfg);

    bs.drawScene();
    
  }
}
