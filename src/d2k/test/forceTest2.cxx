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
#include <metric.h>
#include <synIvDisp.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#include <Inventor/events/SoKeyboardEvent.h>
#include <Inventor/nodes/SoEventCallback.h>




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
"((var 0 (1 2 left (var 0 270 2 1)))))",
"(elbowJoint2 ((var 0 1 2 0) "
"(var 0 1 2 0)"
"(var 0 1 2 0))"
"((var 1 (2 0 left (var 0 270 2 0)))))",
"(prismaticTube ((var 0 1 2 0) "
"(var 0 1 2 0)"
"(var 0.1 0.4 3 2)"
"(var 0.001 0.05 3 0)" 
"(var 0.1 2.0 3 7))"
"((var 1 (3 0 left (var 0 270 2 0)))))",
"(elbowJoint2 ((var 0 1 2 0) "
"(var 0 1 2 0)"
"(var 0 1 2 0))"
"((var 1 (4 0 left (var 0 270 2 0)))))",
"(inlineRevolute2 ((var 0 1 2 0) "
"(var 0 1 2 0)"
"(var 0 1 2 0)"
"(var 0.1 0.4 3 0)"
"(var 0.003 0.01 3 0)"
"(var 0.1 1.0 3 5))"
"((var 1 (5 0 left (var 0 270 2 0)))))",
"(elbowJoint2 ((var 0 1 2 0) "
"(var 0 1 2 0)"
"(var 0 1 2 0))"
"((var 1 (6 0 left (var 0 270 2 0)))))",
"(prismaticTube ((var 0 1 2 0)"
"(var 0 1 2 0)"
"(var 0.1 0.4 3 0)"
"(var 0.001 0.005 3 0) "
"(var 0.1 2.0 3 7))"
"((var 1 (7 0 left (var 0 270 2 0)))))",
"(hollowTube ((var 0 1 2 0)"
"(var 0.1 1.0 3 5)"
"(var 0.1 0.4 3 0)"
"(var 0.001 0.1 3 0))"
"((var 1 (8 0 left (var 0 270 2 0)))))",
"(simpleTool ((const 0.05 0.1 3 0)) nil)",
NULL
};

void main(int argc, char *argv[]) {
  IvBodySystem bs;
  double thetadot[2], thetadotdot[2];
  triple baseAcc(0, 0, 9.8);
  double totalElapsed = 0;
  int total = 0;
  int i;

  configuration *cfg = parseConfigurationStrings(cfgStr2);
  cfg->init(&bs);

  cfg->mech->root->setOriginPose(quaternion(0), triple(0, 0, 0));
  cfg->getEndPoint(0)->payloadMass = 100;

  cfg->allocateCommands();

  
  while (1) {
    for (i = 0; i < cfg->numChains(); i++) {
      serialChain *c = cfg->getChain(i);

      for (int j = 0; j < c->numJoints(); j++) {
	joint *jt = c->getJoint(j);
	jt->val = jt->min + drand48()*(jt->max - jt->min);
	/*	
	if (jt->type == joint::PRISMATIC) {
	jt->val = (jt->min*3 + jt->max)/4;
	} else {
	jt->val = M_PI/2;
	}
	*/
	//printf("joint: %d  min: %g  max: %g\n", j, jt->min, jt->max);
	if (jt->val < jt->min) jt->val = jt->min;
	else if (jt->val > jt->max) jt->val = jt->max;
	(*c->cmds)(j) = 0.4;
	(*c->acc)(j) = 0.4;
      }
    }
  
    cfg->mech->setPoseFromJoints();

    cfg->computeTorques();

    for (i = 0; i < cfg->numChains(); i++) {
      serialChain *c = cfg->getChain(i);
      c->allocateCommands();
      
      for (int j = 0; j < c->numJoints(); j++) {
	joint *jt = c->getJoint(j);
      /*
      printf("torque: %g  axis: %g %g %g  pos: %g %g %g\n",
	     c->torque[j],
	     jt->axis(0), jt->axis(1), jt->axis(2),
	     jt->pos(0), jt->pos(1), jt->pos(2));
      printf("  f[%d] = %g %g %g\n", j, c->f[j](0), c->f[j](1), c->f[j](2)); 
      printf("  n[%d] = %g %g %g\n", j, c->n[j](0), c->n[j](1), c->n[j](2)); 
      */
      }
    }

    double trans, rot;
  
    clock_t start, end;
    start = clock();
    for (i = 0; i < 1000; i++) {
      cfg->computeDeflections();
    }
    end = clock();

    double elapsed = (end-start)/(double)CLOCKS_PER_SEC;
    printf("elapsed: %g   ms/call: %g   added sim time: %g\n",
	   elapsed, elapsed, (20/.03)*elapsed/1000);

    printf("total deflection: %g trans\n", cfg->linearDeflection);
    totalElapsed += elapsed;
    total += 1000;
    printf("totalElapsed: %g  ms/call: %g  added sim time: %g\n",
	   totalElapsed, totalElapsed*1000/total,
	   (20/0.03)*totalElapsed/total);
    fflush(stdout);
  }

  bs.createDisplays();
  bs.addWorldAxes();
  bs.drawScene();
  bs.viewer->viewAll();
  bs.viewer->setDrawStyle(SoXtViewer::STILL, SoXtViewer::VIEW_HIDDEN_LINE);
  bs.viewer->setDrawStyle(SoXtViewer::INTERACTIVE, 
			  SoXtViewer::VIEW_SAME_AS_STILL);
  
  while (1) {
    bs.handleXEvents();
  }
}




