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
#include <obstacles.h>
#include <simControl.h>
#include <matrixAux.h>
#include <metric.h>
#include <pathEvaluator.h>



double displayDt;

char *cfgStr3[] = {
"(offroadChassis ((var 2.000000 4.500000 3 7)"
"(var 1.000000 2.500000 3 7)"
"(const 0.700000 2.000000 3 0)"
"(var 0.100000 0.900000 3 7)"
"(const 0.200000 0.900000 3 7))"
 "((var 0 (1 0 left (var 0.000000 270.000000 2 2)))))",
"(elbowJoint ((const 0.100000 0.800000 3 3)"
"(const 0.100000 0.800000 3 3)"
"(const 0.100000 1.000000 3 1))"
"((var 1 (2 1 left (var 0.000000 270.000000 2 3)))))",
"(prismaticBeam3 ((var 0.100000 4.000000 3 3)"
"(const 0.100000 0.800000 3 3))"
 "((var 0 (3 0 left (var 0.000000 270.000000 2 3)))))",
"(elbowJoint ((const 0.100000 0.800000 3 3)"
"(const 0.100000 0.800000 3 3)"
"(const 0.100000 1.000000 3 1))"
 "((var 1 (4 0 left (var 0.000000 270.000000 2 0)))))",
"(palletFork () ())",
NULL,
};

char *cfgStr1[] = {
"(mechanumBase ((var 2.000000 4.500000 3 7)"
"(var 1.000000 2.500000 4 15)"
"(const 0.700000 2.000000 3 0)"
"(var 0.100000 0.900000 4 0)"
"(const 0.200000 0.900000 3 7))"
" ((var 0 (1 0 left (var 0.000000 270.000000 2 0)))))",
"(elbowJoint ((const 0.100000 0.800000 3 3)"
"(const 0.100000 0.800000 3 3)"
"(const 0.100000 0.750000 4 1))"
" ((var 1 (2 1 left (var 0.000000 270.000000 2 2)))))",
"(prismaticBeam3 ((var 1.000000 4.000000 4 3)"
"(const 0.100000 0.800000 3 3))"
" ((var 0 (3 1 left (var 0.000000 270.000000 2 0)))))",
"(elbowJoint ((const 0.100000 0.800000 3 3)"
"(const 0.100000 0.800000 3 3)"
"(const 0.100000 0.750000 4 1))"
" ((var 0 (4 0 left (var 0.000000 270.000000 2 0)))))",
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
                 "(const 0.700000 2.000000 3 0)"
                 "(var 0.100000 0.900000 4 4)"
                 "(const 0.200000 0.900000 3 6))"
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

#define NPTS 30

void setupParameters(evaluator *ev) {
  simObject *so = ev->so;

  so->dt = displayDt;
  so->simTimeout = 30.0;

  so->baseCost = 1.0;
  so->simChainCost = 10.0;
  so->chainCost = 10.0;
  so->doBaseMoves = 1;
  
  so->posThresh[0] = 0.1;
  so->posThresh[1] = 0.001;
  so->posThresh[2] = 0.001;
  so->orientationThresh[0] = 1.0*M_PI/180.0;
  so->orientationThresh[1] = 0.1*M_PI/180.0;
  so->orientationThresh[2] = 0.01*M_PI/180.0;
  
  so->center = triple(4, 4, 0);
  so->size = 12.0;
  so->resolution = 0.25;
  so->angularResolution = 12.0*M_PI/180.0;

  so->numBasePoses = 2;

  so->maxDt = displayDt;
  so->maxTipVel = 1.0;
  so->maxTipOmega = 3.14;
  so->maxJointVel = 3.14;
  so->travelVel = 3.0;

  so->originOrientation = quaternion(0);
  so->origin = triple(-3, 0, 0);
}

void setupPaths(evaluator *ev) {
  int i;
  path *p[2];

  p[0] = new path;
  p[0]->np = 3;
  p[0]->payloadMass = 2500;
  
  ptrList *l = new ptrList(1);
  l->addPtr(p[0]);
  ev->so->paths.addPtr(l);

  p[1] = new path;
  p[1]->np = 4;
  p[1]->payloadMass = 2500;

  l = new ptrList(1);
  l->addPtr(p[1]);
  ev->so->paths.addPtr(l);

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

void setupObstacles(evaluator *ev) {
  obstacle *ob = new obstacle;
  ob->np = 4;
  ob->h = 0.3;
  ob->pts[0] = triple(2, 4, 0);
  ob->pts[1] = triple(4, 4, 0);
  ob->pts[2] = triple(4, 6, 0);
  ob->pts[3] = triple(2, 6, 0);
  ev->so->obstacles.addPtr(ob);

  ob = new obstacle;
  ob->np = 4;
  ob->h = 0.3;
  ob->pts[0] = triple(-4, 0, 0);
  ob->pts[1] = triple(-2, 0, 0);
  ob->pts[2] = triple(-2, 4, 0);
  ob->pts[3] = triple(-4, 4, 0);
  ev->so->obstacles.addPtr(ob);
}

void setupMetrics(evaluator *ev) {
  stabilityMetric *sm = new stabilityMetric;
  powerMetric *pm = new powerMetric;
  peakTorqueMetric *tm = new peakTorqueMetric;
  pathCompletionMetric *cm = new pathCompletionMetric;
  timeMetric *tmm = new timeMetric;

  ev->so->metrics.addPtr(sm);
  ev->so->metrics.addPtr(pm);
  ev->so->metrics.addPtr(tm);
  ev->so->metrics.addPtr(cm);
  ev->so->metrics.addPtr(tmm);
}

void main(int argc, char *argv[]) {
  pathEvaluator ev;

  if (argc == 2) {
    displayDt = atof(argv[1]);
  } else {
    displayDt = 0.03;
  }

  setupParameters(&ev);
  setupPaths(&ev);
  setupMetrics(&ev);
  setupObstacles(&ev);

  configuration *cfg = parseConfigurationStrings(cfgStr3);

  ev.init(cfg);
 
  // setup base stuff
  cfg->getBase()->fixed = 0;
  cfg->getBase()->cost = 1.0;

  ev.evaluateConfiguration();

  for (int i = 0; i < ev.so->metrics.n; i++) {
    ev.so->getMetric(i)->print(stdout);
  }

  ev.cleanup();
}



