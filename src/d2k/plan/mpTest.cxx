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
//   $Id: mpTest.cxx,v 1.4 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: mpTest.cxx,v $
//   Revision 1.4  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.3  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <genOps.h>
#include <moduleDB.h>
#include <parseCfg.h>
#include <plan.h>
#include <synIvDisp.h>
#include <bases.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>


char *cfgStr[] = {
  "(offroadChassis4WS ((var 1.5 7 4 6)"
                   "(var 1   4 4 6)"
                   "(var 0.5 2 3 0)"
                   "(var 0 1 4 1)"
                   "(var 0.2 0.5 3 6))"
                   "())",
  //"((var 0 (1 0 left (var 0.0 270.0 2 0)))))",
  NULL,
  "(squarePrism ((var 0.1 0.5 3 3)"
                "(var 0.1 1 3 7))"
               "((var 1 (2 0 left (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 2)"
               "(var 0.1 0.8 3 2)"
	       "(var 0.0 0.75 4 5))"
              "((var 1 (3 0 right (var 0.0 270.0 2 0)))))",
  "(prismaticBeam3 ((var 1 4 4 11)"
                   "(var 0.1 0.5 3 3))"
                  "((var 1 (4 0 right (var 0.0 270.0 2 2)))))",
  "(elbowJoint ((var 0.1 0.8 3 2)"
               "(var 0.1 0.8 3 2)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (5 0 right (var 0.0 270.0 2 0)))))",
  "(palletFork () ())",
  NULL
};

int main(void) {
  triple center(5, 5, 0);
  configuration *cfg = parseConfigurationStrings(cfgStr);
  IvBodySystem bs;
  double startState[6];
  double state[6], newState[6], goalState[6];
  double cmd[6];
  int coord[6];
  int i, j;
  offroadChassis4WS *base;

  cfg->init(bs);
  motionPlanner mp(cfg, center, 20.0, 0.25, 10.0*M_PI/180.0);
  base = (offroadChassis4WS *)cfg->base;

  base->setCommandDistance(0.25);

  bs.createDisplays();
  bs.addWorldAxes();
  bs.drawScene();
  bs.viewer->viewAll();

  triple cp = base->as->root->convertToLinkCoords(base->refPt);

  cout << "x:   " << base->as->root->l->x;
  cout << "\ncom: " << base->as->root->l->com;
  cout << "\nrefPt:  " << cp << '\n' << flush;

  base->as->root->l->x = base->as->root->l->com - cp;
  cfg->mech->setPoseFromJoints();

  mp.base->getState(state);
  mp.base->getState(startState);
  goalState[0] = state[0] + 5;
  goalState[1] = state[1] + 8;
  goalState[2] = 3*M_PI/4.0;

  mp.nmwt = 1;
  mp.pwt = 4;
  ptrList *cmds = mp.planPath(state, goalState);

  if (!cmds) {
    printf("Couldn't find path.\n");
    exit(-1);
  }

  while (1) {
    base->putState(startState);
    cfg->mech->setPoseFromJoints();
    base->getState(state);
    for (i = cmds->n-1; i >= 0; i--) {
      base->getCommand((int)(cmds->list[i]), cmd);
      mp.base->integrateCommand(cmd, state, newState);
      mp.base->putState(newState);
      cfg->mech->setPoseFromJoints();
      mp.base->getState(state);
      bs.handleXEvents();
      bs.drawScene();
    }
  }

  return 1;
}






