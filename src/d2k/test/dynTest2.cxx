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
#include <visPath.h>
#include <simControl.h>
#include <matrixAux.h>




double __dcis;

char *cfgStr[] = {
  "(dualArmBase ((var 0.1 0.8 3 1)"
                "(var 0.1 0.8 3 5))"
               "((var 1 (1 0 left (var 0.0 270.0 2 0)))"
               "(var 2 (1 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 1 3 7)"
               "(var 0.1 1 3 7)"
               "(var 0.0 0.5 3 7))"
              "nil)",
  NULL
  };



void main(int argc, char *argv[]) {
  serialChain *c;
  BodySystem bs;
  double thetadot[2], thetadotdot[2];
  triple baseAcc(0, 0, 0);


  configuration *cfg = parseConfigurationStrings(cfgStr);
  cfg->init(bs);

  cfg->mech->root->setOriginPose(quaternion(0), triple(0, 0, 0));

  cfg->allocateCommands();
  
  for (int i = 0; i < cfg->numChains(); i++) {
    c = cfg->getChain(i);
    c->allocateCommands();
    (*c->cmds)(0) = 0;
    (*c->acc)(0) = 0;
    if (i > 0) c->getJoint(0)->val = M_PI/2.0;
    else (*c->cmds)(0) = 1;
  }
  
  cfg->mech->setPoseFromJoints();

  cfg->computeTorques();
}
