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
//   $Id: makeMaps.cxx,v 1.5 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: makeMaps.cxx,v $
//   Revision 1.5  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.4  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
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
#include <metrics.h>

#define USE_DISPLAY
#ifdef USE_DISPLAY
#include <synIvDisp.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#endif


//#define BASE_CONTROL

double __dcis;

char *cfgStr[] = {
  "(offroadChassis4WS ((var 1.5 7 4 6)"
                   "(var 1   4 4 6)"
                   "(var 0.5 2 3 0)"
                   "(var 0 1 4 1)"
                   "(var 0.2 0.5 3 6))"
		   "nil)",
  NULL
};

vector *startCfg[2];
double *basePose[2];


void setupObstacles(motionPlanner *mp) {
  obstacle *ob = new obstacle;
  ob->np = 4;
  ob->h = 0.3;
  ob->pts[0] = triple(2, 6, 0);
  ob->pts[1] = triple(4, 6, 0);
  ob->pts[2] = triple(4, 8, 0);
  ob->pts[3] = triple(2, 8, 0);
  mp->obstacles->addPtr(ob);

  ob = new obstacle;
  ob->np = 4;
  ob->h = 0.3;
  ob->pts[0] = triple(-4, 0, 0);
  ob->pts[1] = triple(-1, 0, 0);
  ob->pts[2] = triple(-1, 4, 0);
  ob->pts[3] = triple(-4, 4, 0);
  mp->obstacles->addPtr(ob);

  ob = new obstacle;
  ob->np = 10;
  ob->h = 0.3;
  triple center(6, 0, 0);
  for (int i = 0; i < 10; i++) {
    ob->pts[i] = center + triple(cos(i*M_PI/5.0), sin(i*M_PI/5.0), 0);
  }
  mp->obstacles->addPtr(ob);
}

int main(int argc, char *argv[]) {
  serialChain *c;
  double displayDt;
  BodySystem bs;

  int i, pathnum;
  double dt, realTime;
  double elapsed = 0.0;
  double totalElapsed = 0.0;
  clock_t start, end;
  vector jointCmds, jointState[2];
  ptrList metrics(2);

  if (argc == 2) {
    displayDt = atof(argv[1]);
  } else {
    displayDt = 0.03;
  }

  configuration *cfg = parseConfigurationStrings(cfgStr);
  cfg->init(&bs);

  cfg->mech->root->setOriginPose(quaternion(0), triple(-3, 0, 0));
  cfg->mech->setPoseFromJoints();

  cfg->getBase()->computeBoundingPoints();
  motionPlanner mp(cfg, triple(2, 4, 0), 12.0, 0.05, 30.0*M_PI/180.0);
  

  setupObstacles(&mp);
  
  for (i = 0; i < cfg->getBase()->numControlPts; i++) {
    mp.goalControlPts[i] = cfg->getBase()->controlPts[i].xworld;
  }

  mp.computeWorkspacePotentials();
  mp.drawObstacles(1, 1); 
  mp.writeMaps(1);

  return 1;
}
