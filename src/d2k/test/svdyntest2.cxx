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
#include <svd.h>
#include <dynoSolver.h>

#define USE_DISPLAY 0

#if USE_DISPLAY
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#endif
 
char *cfgStr1b[] = {
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (1 0 left (var 0 270 2 1)))))",
  "(simpleTool ((const 0.05 0.1 3 0)) nil)",
  NULL
};

char *cfgStr1[] = {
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
  "(hollowTube hollowTube ((var 0 1 2 0)"
  "(var 0.1 1.0 3 5)"
  "(var 0.1 0.4 3 0)"
  "(var 0.003 0.1 3 1))"
  "((var 1 (3 0 left (var 0 270 2 0)))))",
  "(simpleTool ((const 0.05 0.1 3 0)) nil)",
  NULL
};

char *cfgStr2[] = {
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
  "(simpleTool ((const 0.05 0.1 3 0)) nil)",
  NULL
};

char *cfgStr4[] = {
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


void main(int argc, char *argv[]) {
  componentDB *compDB = NULL;
  serialChain *c;
#if USE_DISPLAY
  IvBodySystem bs;
#else
  BodySystem bs;
#endif
  int i, j;

  initializeDB();

  compDB = parseComponentFile("componentDB");
  if (!compDB) {
    printf("Error: error(s) reading componentDB file componentDB\n");
    exit(-1);
  }

  configuration *cfg = parseConfigurationStrings(cfgStr4, compDB);
  cfg->init(&bs);

  cfg->updatePose(quaternion(cos(M_PI/2), 
			     sin(M_PI/2)*triple(1, 0, 0)), 
		  triple(0, 0, 0)); 

#if USE_DISPLAY
  bs.createDisplays();
  bs.addWorldAxes();
  bs.drawScene();
  bs.viewer->viewAll();
  bs.viewer->setDrawStyle(SoXtViewer::STILL, SoXtViewer::VIEW_HIDDEN_LINE);
  bs.viewer->setDrawStyle(SoXtViewer::INTERACTIVE, 
			  SoXtViewer::VIEW_SAME_AS_STILL);
#endif

  cfg->allocateCommands();

  //cfg->gravity = 0;
  //cfg->getEndPoint(0)->tipForce = triple(0, 0, 10*9.8);
  //cfg->getEndPoint(0)->tipForce = 0;
  //cfg->getEndPoint(0)->payloadMass = 10;
  //cfg->getEndPoint(0)->usePayloadMass = 1;
  

  for (i = 0; i < cfg->numDOFs; i++) {
    (*cfg->pos)(i) = 0;
    (*cfg->vel)(i) = 1;
    (*cfg->acc)(i) = 1;
  }

  (*cfg->pos)(0) = M_PI/2;
  
  cfg->updatePose();
  cfg->computeTorques();

  for (i = 0; i < cfg->numChains(); i++) {
    c = cfg->getChain(i);
    for (j = 0; j < c->numJoints(); j++) {
      printf("torque[%d] = %g\n", j, c->torque[j]);
    }
  }
  printf("\n\n========================================\n");
  cfg->mech->printPose();
  printf("\n\n========================================\n");

  cfg->initializeDynamics(); 
  cfg->computeDynamics();

#if 0
  printf("\n\n========================================\n");
  for (i = 0; i < cfg->numChains(); i++) {
    c = cfg->getChain(i);
    c->sv->print();
  }

  printf("\n\n========================================\n");
  for (i = 0; i < cfg->numChains(); i++) {
    c = cfg->getChain(i);
    c->sv->print(1);
  }
#endif

  printf("\n\n========================================\n");
  for (i = 0; i < cfg->numChains(); i++) {
    c = cfg->getChain(i);
    c->sv->printCollapsed(*cfg->acc);
  }


#if USE_DISPLAY	
  bs.drawScene();
  SoXt::mainLoop();
#endif
}


