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



char *cfgStr[] = {
  "(offroadChassis ((var 1.5 7 4 6)"
                   "(var 1   4 4 6)"
                   "(var 0.5 2 3 0)"
                   "(var 0 1 4 1)"
                   "(var 0.2 0.5 3 6))"
		   "((var 0 (1 0 left (var 0.0 270.0 2 0)))))",
  "(squarePrism ((var 0.1 0.5 3 4)"
                "(var 0.1 1 3 7))"
               "((var 1 (2 0 left (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 2)"
               "(var 0.1 0.8 3 2)"
	       "(var 0.0 0.75 4 5))"
              "((var 1 (3 0 right (var 0.0 270.0 2 0)))))",
  "(prismaticBeam3 ((var 1 4 4 12)"
                   "(var 0.1 0.5 3 4))"
                  "((var 1 (4 0 right (var 0.0 270.0 2 2)))))",
  "(elbowJoint ((var 0.1 0.8 3 2)"
               "(var 0.1 0.8 3 2)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (5 0 right (var 0.0 270.0 2 0)))))",
  "(palletFork () ())",
  NULL
  };

void main(int argc, char *argv[]) {
  serialChain *c;
  double displayDt;
  IvBodySystem bs;
  int i, pathnum;
  double mass;
  triple cg;
  triple grav(0, 0, -9.8);

  if (argc == 2) {
    displayDt = atof(argv[1]);
  } else {
    displayDt = 0.03;
  }

  configuration *cfg = parseConfigurationStrings(cfgStr);
  cfg->init(&bs);
  cfg->mech->root->setOriginPose(quaternion(0), triple(0, 0, 0));
  
  cfg->getEndPoint(0)->payloadMass = 500;
  cfg->getChain(0)->getJoint(0)->val = 0;
  cfg->getChain(0)->getJoint(1)->val = 1;
  cfg->mech->setPoseFromJoints();

  bs.createDisplays();
  bs.addWorldAxes();
  bs.drawScene();
  bs.viewer->viewAll();

  cfg->computeCG(mass, cg);
  cout << "cfg mass: " << mass << " cg: " << cg << endl;
  
  while (1) {
    double d;
    for (d = -M_PI/2; d <= M_PI/2; d += M_PI/100) {
      cfg->getChain(0)->getJoint(0)->val = d;
      cfg->mech->setPoseFromJoints();
      bs.handleXEvents();
      bs.drawScene();
      printf("%f\n", cfg->computeEnergyStability());
      fflush(stdout);
    } 
    for (; d <= M_PI/2; d += M_PI/100) {
      cfg->getChain(0)->getJoint(0)->val = d;
      cfg->mech->setPoseFromJoints();
      bs.handleXEvents();
      bs.drawScene();
      printf("%f\n", cfg->computeEnergyStability());
      fflush(stdout);
    } 
    
    for (d = -M_PI/4; d <= M_PI/4; d+= M_PI/100) {
      quaternion q(cos(d/2), sin(d/2)*triple(0, 1, 0));
      cfg->mech->root->setOriginPose(q, triple(0, 0, 0));
      cfg->mech->setPoseFromJoints();
      bs.handleXEvents();
      bs.drawScene();
      printf("%f\n", cfg->computeEnergyStability());
      fflush(stdout);
    }
  }
}
