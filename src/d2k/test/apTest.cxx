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
#include <antennaEvaluator.h>



static double displayDt;

char *badCfg3[] = {
"(antennaChassis ((var 0.000000 3.000000 2 2)"
"(var 1.250000 2.000000 3 3)"
"(var 0.000000 1.000000 3 1))"
"((var 0 (1 0 left (var 0.000000 270.000000 2 0)))))",
"(inlineRevolute ((const 0.100000 0.800000 3 1)"
"(const 0.100000 0.800000 3 1)"
"(var 0.020000 0.500000 3 5))"
 "((var 1 (2 1 left (var 0.000000 270.000000 2 2)))))",
"(elbowJoint ((const 0.100000 0.800000 3 1)"
"(const 0.100000 0.800000 3 1)"
"(var 0.020000 0.500000 3 3))"
 "((var 0 (3 1 left (var 0.000000 270.000000 2 3)))))",
"(elbowJoint ((const 0.100000 0.800000 3 1)"
"(const 0.100000 0.800000 3 1)"
"(var 0.020000 0.500000 3 1))"
 "((var 0 (4 0 left (var 0.000000 270.000000 2 0)))))",
"(simpleTool ((const 0.050000 0.100000 3 0)) ())",
  NULL
};

char *goodCfg[] = {
"(antennaChassis ((var 0.000000 3.000000 2 1)"
"(var 1.250000 2.000000 3 1)"
"(var 0.000000 1.000000 3 7))"
 "((var 0 (1 0 left (var 0.000000 270.000000 2 0)))))",
"(inlineRevolute ((const 0.100000 0.800000 3 1)"
"(const 0.100000 0.800000 3 1)"
"(var 0.020000 0.500000 3 5))"
 "((var 1 (2 0 left (var 0.000000 270.000000 2 2)))))",
"(elbowJoint ((const 0.100000 0.800000 3 1)"
"(const 0.100000 0.800000 3 1)"
"(var 0.020000 0.500000 3 0))"
 "((var 1 (3 0 left (var 0.000000 270.000000 2 1)))))",
"(elbowJoint ((const 0.100000 0.800000 3 1)"
"(const 0.100000 0.800000 3 1)"
  "(var 0.020000 0.500000 3 2))"
 "((var 1 (4 0 left (var 0.000000 270.000000 2 2)))))",
"(simpleTool ((const 0.050000 0.100000 3 0)) ())",
NULL
};


// controller barfed	
char *badCfg2[] = {
"(antennaChassis ((var 0.000000 3.000000 2 1)"
"(var 1.250000 2.000000 3 1)"
"(var 0.000000 1.000000 3 5))"
"((var 0 (1 0 left (var 0.000000 270.000000 2 0)))))",
"(inlineRevolute ((const 0.100000 0.800000 3 1)"
"(const 0.100000 0.800000 3 1)"
"(var 0.020000 0.500000 3 1))"
"((var 1 (2 0 left (var 0.000000 270.000000 2 3)))))",
"(elbowJoint ((const 0.100000 0.800000 3 1)"
"(const 0.100000 0.800000 3 1)"
"(var 0.020000 0.500000 3 6))"
"((var 1 (3 0 left (var 0.000000 270.000000 2 1)))))",
"(elbowJoint ((const 0.100000 0.800000 3 1)"
"(const 0.100000 0.800000 3 1)"
"(var 0.020000 0.500000 3 6))"
"((var 1 (4 0 left (var 0.000000 270.000000 2 2)))))",
"(simpleTool ((const 0.050000 0.100000 3 0)) ())",
NULL
};

char *badCfg[] = {
  "(antennaChassis ((var 0.000000 3.000000 2 3)"
  "(var 1.250000 2.000000 3 7)"
  "(var 0.000000 1.000000 3 5))"
  "((var 0 (1 0 left (var 0.000000 270.000000 2 1)))))",
  "(inlineRevolute ((const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.800000 3 1)"
  "(var 0.020000 0.500000 3 7))"
  "((var 1 (2 1 left (var 0.000000 270.000000 2 2)))))",
  "(inlineRevolute ((const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.800000 3 1)"
  "(var 0.020000 0.500000 3 7))"
  "((var 0 (3 1 left (var 0.000000 270.000000 2 1)))))",
  "(inlineRevolute ((const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.800000 3 1)"
  "(var 0.020000 0.500000 3 3))"
  "((var 0 (4 0 left (var 0.000000 270.000000 2 1)))))",
  "(simpleTool ((const 0.050000 0.100000 3 0))"
  "()))",
  NULL
};

char *cfgStr3[] = {
  "(antennaChassis ((const 0.000000 3.000000 2 2)"
  "(var 1.250000 2.000000 3 2)"
  "(var 0.000000 1.000000 3 7))"
  "((var 0 (1 1 left (var 0.000000 270.000000 2 3)))))",
  "(inlineRevolute ((const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.800000 3 1)"
  "(var 0.010000 0.500000 3 4))"
  "((var 0 (2 1 left (var 0.000000 270.000000 2 2)))))",
  "(inlineRevolute ((const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.800000 3 1)"
  "(var 0.010000 0.500000 3 2))"
  "((var 0 (3 0 left (var 0.000000 270.000000 2 3)))))",
  "(simpleTool ((const 0.050000 0.100000 3 0)) nil)",
  NULL
};

char *cfgStr2[] = {
  "(antennaChassis ((const 0.000000 3.000000 2 2)"
  "(var 1.250000 2.000000 3 4)"
  "(var 0.000000 1.000000 3 5))"
  "((var 0 (1 0 left (var 0.000000 270.000000 2 1)))))",
  "(elbowJoint ((const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.750000 3 4))"
  "((var 1 (2 0 left (var 0.000000 270.000000 2 3)))))",
  "(elbowJoint ((const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.750000 3 4))"
  "((var 1 (3 0 left (var 0.000000 270.000000 2 3)))))",
  "(simpleTool ((const 0.050000 0.100000 3 0)) nil)",
  NULL,
};

char *cfgStr[] = {
  "(antennaChassis ((const 0.0 3.0 2 2)"
  "(var 1.25 2.0 3 7)"
  "(var 0.0 1.0 3 5))"
  "((var 0 (1 0 left (var 0.000000 270.000000 2 0)))))",
  "(inlineRevolute ((const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.750000 4 1))"
  "((var 1 (2 1 left (var 0.000000 270.000000 2 0)))))",
  "(elbowJoint ((const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.800000 3 1)"
  "(const 0.100000 0.750000 4 1))"
  "((var 0 (3 0 left (var 0.000000 270.000000 2 0)))))",
  "(simpleTool ((const 0.05 0.1 3 0)) nil)",
  NULL,
};

char *cfgBlah[] = {
"(antennaChassis ((var 0.000000 3.000000 2 1)"
"(var 1.250000 2.000000 3 1)"
"(var 0.000000 1.000000 3 5))"
"((var 0 (1 1 left (var 0.000000 270.000000 2 0)))))",
"(inlineRevolute ((const 0.100000 0.800000 3 1)"
"(const 0.100000 0.800000 3 1)"
"(var 0.020000 0.500000 3 6))"
"((var 0 (2 0 left (var 0.000000 270.000000 2 0)))))",
"(elbowJoint ((const 0.100000 0.800000 3 1)"
"(const 0.100000 0.800000 3 1)"
"(var 0.020000 0.500000 3 6))"
"((var 1 (3 1 left (var 0.000000 270.000000 2 1)))))",
"(elbowJoint ((const 0.100000 0.800000 3 1)"
"(const 0.100000 0.800000 3 1)"
"(var 0.020000 0.500000 3 7))"
"((var 0 (4 0 left (var 0.000000 270.000000 2 3)))))",
"(simpleTool ((const 0.050000 0.100000 3 0)) ())"
};


void setupParameters(antennaEvaluator *ev, double az, double el) {
  simObject *so = ev->so;

  so->maxDt = displayDt;
  so->maxTipVel = 1.0;
  so->maxTipOmega = M_PI;
  so->maxJointVel = M_PI;
  so->travelVel = 3.0;
 
  ev->terrainAmplitudeL = 0.1;
  ev->terrainAmplitudeR = 0.1;
  ev->terrainWavelengthL = 4.5;
  ev->terrainWavelengthR = 4.0;

  so->dt = displayDt;
  so->simTimeout = 30.0;

  so->baseFixed = 1;
  so->baseCost = 1.0;
  so->simChainCost = 1.0;
  so->chainCost = 1.0;
  so->doBaseMoves = 1;
  
  so->posThresh[0] = 0.1;
  so->posThresh[1] = 0.001;
  so->posThresh[2] = 0.001;
  so->orientationThresh[0] = 1.0*M_PI/180.0;
  so->orientationThresh[1] = 0.1*M_PI/180.0;
  so->orientationThresh[2] = 0.01*M_PI/180.0;
  
  so->numBasePoses = 1;

  ev->numTargets = 2;
  ev->az = new double[2];
  ev->el = new double[2];

  ev->az[0] = 0;
  ev->el[0] = 0;
  ev->az[1] = 0;
  ev->el[1] = 90*M_PI/180.0;
  ev->setupPaths();
}

void setupMetrics(evaluator *ev) {
  pathCompletionMetric *pm = new pathCompletionMetric;
  peakTorqueMetric *tm = new peakTorqueMetric;
  peakVelocityMetric *vm = new peakVelocityMetric;
  rotationErrorMetric *em = new rotationErrorMetric;
  powerMetric *powm = new powerMetric;
  
  tm->mode = stateDependentMetric::MAX;
  vm->mode = stateDependentMetric::MAX;
  em->mode = stateDependentMetric::MAX;
  powm->mode = stateDependentMetric::INTEGRAL;

  ev->so->metrics.addPtr(pm);
  ev->so->metrics.addPtr(tm);
  ev->so->metrics.addPtr(vm);
  ev->so->metrics.addPtr(em);
  ev->so->metrics.addPtr(powm);
}

void main(int argc, char *argv[]) {
  antennaEvaluator ev;
  double az = 30.0*M_PI/180.0;
  double el = 90.0*M_PI/180.0;

  if (argc >= 2) {
    displayDt = atof(argv[1]);
  } else {
    displayDt = 0.05;
  }

  setupParameters(&ev, az, el);
  setupMetrics(&ev);

  configuration *cfg = parseConfigurationStrings(badCfg3);

  ev.init(cfg);
  ev.evaluateConfiguration();
  ev.cleanup();
  
  ev.so->printMetrics(stdout);

  delete cfg;
}


