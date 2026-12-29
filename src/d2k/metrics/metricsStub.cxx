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
//   $Id: metricsStub.cxx,v 1.5 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: metricsStub.cxx,v $
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <synObject.h>
#include <metrics.h>

const char *modeNames[] = {"min", "max", "average", "RMS", "integral"};

const char *metricModeName(stateDependentMetric::statMode m) {
  return modeNames[m];
}

DEFINE_CLASS_ID(metric);
DEFINE_CLASS_ID(stateDependentMetric);
DEFINE_CLASS_ID(timeMetric);
DEFINE_CLASS_ID(massMetric);
DEFINE_CLASS_ID(taskCompletionMetric);
DEFINE_CLASS_ID(pathCompletionMetric);
DEFINE_CLASS_ID(motorRevolutionMetric);
DEFINE_CLASS_ID(dynamicPathCompletionMetric);
DEFINE_CLASS_ID(actuatorSaturationMetric);
DEFINE_CLASS_ID(continuousSaturationMetric);
DEFINE_CLASS_ID(peakTorqueMetric);
DEFINE_CLASS_ID(linkDeflectionMetric);
DEFINE_CLASS_ID(peakVelocityMetric);
DEFINE_CLASS_ID(positionErrorMetric);
DEFINE_CLASS_ID(rotationErrorMetric);
DEFINE_CLASS_ID(powerMetric);
DEFINE_CLASS_ID(specificPowerMetric);
DEFINE_CLASS_ID(stabilityMetric);
DEFINE_CLASS_ID(collisionMetric);
DEFINE_CLASS_ID(wheelSlippageMetric);
DEFINE_CLASS_ID(structuralSafetyMetric);

void applyMetrics(std::vector<metric *> *metrics, evaluator *ev,
                  int applyStatic, int applySD) {}

void resetMetrics(std::vector<metric *> *metrics) {}
void applySDMetrics(std::vector<metric *> *metrics, evaluator *ev) {}
void metric::print(FILE *fp) {}
void stateDependentMetric::print(FILE *fp) {}
double metric::getStdVal(void) { return 0; }
stateDependentMetric::stateDependentMetric(void) {}
stateDependentMetric::~stateDependentMetric(void) {}
void stateDependentMetric::addVal(double v, double t) {}
void stateDependentMetric::computeStats(void) {}
double stateDependentMetric::getVal(void) { return 0; }
double stateDependentMetric::getStdVal(void) { return 0; }
void timeMetric::evaluate(evaluator *ev) {}
void massMetric::evaluate(evaluator *ev) {}
void pathCompletionMetric::evaluate(evaluator *ev) {}
double pathCompletionMetric::getVal(void) { return 0; }
double pathCompletionMetric::getStdVal(void) { return 0; }
void peakTorqueMetric::evaluate(evaluator *ev) {}
void peakVelocityMetric::evaluate(evaluator *ev) {}
void powerMetric::evaluate(evaluator *ev) {}
void specificPowerMetric::evaluate(evaluator *ev) {}
void specificPowerMetric::reset(void) {}
void stabilityMetric::evaluate(evaluator *ev) {}
void rotationErrorMetric::evaluate(evaluator *ev) {}
void positionErrorMetric::evaluate(evaluator *ev) {}
actuatorSaturationMetric::actuatorSaturationMetric(void) {}
actuatorSaturationMetric::~actuatorSaturationMetric(void) {}
void actuatorSaturationMetric::evaluate(evaluator *ev) {}
void actuatorSaturationMetric::computeStats(void) {}
void actuatorSaturationMetric::reset(void) {}
continuousSaturationMetric::continuousSaturationMetric(void) {}
continuousSaturationMetric::~continuousSaturationMetric(void) {}
void continuousSaturationMetric::evaluate(evaluator *ev) {}
void continuousSaturationMetric::computeStats(void) {}
void continuousSaturationMetric::reset(void) {}
void linkDeflectionMetric::evaluate(evaluator *ev) {}
void collisionMetric::evaluate(evaluator *ev) {}
void wheelSlippageMetric::evaluate(evaluator *ev) {}
void wheelSlippageMetric::reset(void) {}
void structuralSafetyMetric::evaluate(evaluator *ev) {}

void stateDependentMetric::pause(double pauseVal) {}

void stateDependentMetric::resume(double currentTime) {}
