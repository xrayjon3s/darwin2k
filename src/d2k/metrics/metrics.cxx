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
//   $Id: metrics.cxx,v 1.8 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: metrics.cxx,v $
//   Revision 1.8  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>  
#include <dyno.h>
#include <configuration.h>
#include <evaluator.h>
#include <metrics.h>
#include <collision.h>
#include <matrixAux.h>
#include <path.h>
#include <locomotion.h>

extern int isNan(volatile double x);

const char *modeNames[] = {
  "min",
  "max",
  "average",
  "RMS",
  "integral"
};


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

//////////////////////////////////////////////////////////////////////
//
// void applyMetrics(ptrList *metrics, evalautor *ev,
//                     	int applyStatic, int applySD)
//   for each metric in the ptrList, the metric is applied to cfg.
//
//////////////////////////////////////////////////////////////////////
void applyMetrics(ptrList *metrics, evaluator *ev,
		  int applyStatic, int applySD) {
  metric *m;
  
  for (int i = 0; i < metrics->n; i++) {
    m = (metric *)(metrics->list[i]);
    if (m->isActive() &&
	((m->isStateDependent() && applySD) || 
	 !m->isStateDependent() && applyStatic)) m->evaluate(ev);
  }
}

void resetMetrics(ptrList *metrics) {
  metric *m;
  
  for (int i = 0; i < metrics->n; i++) {
    m = (metric *)(metrics->list[i]);
    m->reset();
    m->paused = 0;
  }
}

//////////////////////////////////////////////////////////////////////
//
// void applySDMetrics(ptrList *metrics, evaluator *ev)
//   for each metric in the ptrList, the metric is applied to cfg.
//   This function is separate from applyMetrics() above because it's
//   wasteful to apply non-state-dependent metrics at every time step
//
//////////////////////////////////////////////////////////////////////
void applySDMetrics(ptrList *metrics, evaluator *ev) {
  stateDependentMetric *m;
  
  for (int i = 0; i < metrics->n; i++) {
    m = (stateDependentMetric *)(metrics->list[i]);
    if (m->active && !m->paused) m->evaluate(ev);
  }
}




//////////////////////////////////////////////////////////////////////
//
// void metric::print(FILE *fp) - prints metric name & value to a 
//   file in human-readable format
//
//////////////////////////////////////////////////////////////////////
void metric::print(FILE *fp) {
  fprintf(fp, "%s: val = %f\n", className(), getVal());
}

double metric::getStdVal(void) {
  double v = getVal();
  double retval;

  if (isNan(v)) {
    logWarning("metric::getStdVal");
    logPrintf("  NaN detected in metric %s\n", className());
    if (biggerIsBetter()) v = lowLimit;
    else v = highLimit;
  }

  if (v >= highLimit) v = highLimit;
  else if (v <= lowLimit) v = lowLimit;

  if (biggerIsBetter()) retval = highLimit - v;
  else retval = v - lowLimit;

  return retval*scale;
}

//////////////////////////////////////////////////////////////////////
//
//  stateDependentMetric::stateDependentMetric(void) - constructor
//
//////////////////////////////////////////////////////////////////////
stateDependentMetric::stateDependentMetric(void) {
  mode = AVG;
  len = 0;
  maxlen = 200;
  val = new double[maxlen];
  time = new double[maxlen];
  statsCurrent = 0;
  scale = 1.0;
  useWorst = 0;
  elapsed = 0;
  paused = 0;
}

//////////////////////////////////////////////////////////////////////
//
//  stateDependentMetric::~stateDependentMetric(void) - destructor
//
//////////////////////////////////////////////////////////////////////
stateDependentMetric::~stateDependentMetric(void) {
  delete [] val;
  delete [] time;
}

//////////////////////////////////////////////////////////////////////
// 
// void stateDependentMetric::pause(double pauseVal)
// 
//////////////////////////////////////////////////////////////////////
void stateDependentMetric::pause(double pauseVal) {
  paused = 1;
  if (len > 0) addVal(pauseVal, time[len-1]);
  else addVal(pauseVal, 0);
}

//////////////////////////////////////////////////////////////////////
// 
// void stateDependentMetric::resume(double currentTime)
// 
//////////////////////////////////////////////////////////////////////
void stateDependentMetric::resume(double currentTime) {
  paused = 0;
  if (len > 0) addVal(currentTime, val[len-1]);
  else addVal(currentTime, 0);
}

//////////////////////////////////////////////////////////////////////
//
//  stateDependentMetric::addVal() - adds a value to the table, growing
//    it if necessary.
//
//////////////////////////////////////////////////////////////////////
void stateDependentMetric::addVal(double v, double t) {
  statsCurrent = 0;
  if (len >= maxlen) {
    maxlen *= 2;
    double *newVal = new double[maxlen];
    double *newTime = new double[maxlen];
    bcopy(val, newVal, len*sizeof(double));
    bcopy(time, newTime, len*sizeof(double));
    delete [] val;
    delete [] time;
    val = newVal;
    time = newTime;
  }

  if (isNan(v)) {
    logWarning("stateDependentMetric::addVal");
    logPrintf("NaN detected in metric %s [val]\n", className());
    if (biggerIsBetter()) v = lowLimit;
    else v = highLimit;
  }

  if (isNan(t)) {
    logWarning("stateDependentMetric::addVal");
    logPrintf("NaN detected in metric %s [time]\n", className());
    return;
  }

  val[len] = v;
  time[len] = t;

  elapsed = t-time[0];
  len++;
}

//////////////////////////////////////////////////////////////////////
//
//  void statDependentMetric::computeStats(void) - computes min, max,
//    avg, rms, and integral for later use
//
//////////////////////////////////////////////////////////////////////
void stateDependentMetric::computeStats(void) {
  int i;

  if (len < 1) {
    if (biggerIsBetter()) {
      min = max = avg = lowLimit;
      rms = 0;
      integral = lowLimit;
    } else {
      min = max = avg = highLimit;
      rms = 0;
      integral = highLimit;
    }
    return;
  }
  statsCurrent = 1;

  max = min = val[0];
  elapsed = 0;
  integral = 0;

  for (i = 0; i < len-1; i++) {
    double dt = time[i+1] - time[i];
    if (dt > 0) {
      integral += dt*(val[i+1]+val[i])/2.0;
      elapsed += dt;
    }
    if (val[i] < min) min = val[i];
    if (val[i] > max) max = val[i];
  }

  if (val[i] < min) min = val[i];
  if (val[i] > max) max = val[i];

  
  if (len <= 1 || elapsed < 1e-6) avg = val[0];
  else avg = integral/elapsed;

  rms = 0;
  for (i = 0; i < len-1; i++) {
    double temp = (val[i]+val[i+1])/2.0;

    if (time[i+1] > time[i]) rms += temp*temp*(time[i+1]-time[i]);
  }

  if (elapsed > 1e-3) {
    rms = sqrt(rms/elapsed); 
  } else {
    rms = 0;
  }

}

//////////////////////////////////////////////////////////////////////
//
// stateDependentMetric::getVal(void) - based on the current statistic
//   mode, computes a statistic from val[] and time[].  
//
//////////////////////////////////////////////////////////////////////
double stateDependentMetric::getVal(void) {
  double v;

  if (len < 1) {
    useWorst = 1;
  }
  if (!statsCurrent) computeStats();

  if (useWorst) {
    switch(mode) {
    case MIN:
    case MAX:
    case AVG:
      if (biggerIsBetter()) return lowLimit;
      return highLimit;

    case INTEGRAL:
      if (biggerIsBetter()) return lowLimit;
      return highLimit;

    case RMS:
      if (biggerIsBetter()) return lowLimit;
      return highLimit;
    }
  }

  switch(mode) {
  case MIN:
    v = min;
    break;
  case MAX:
    v = max;
    break;
  case AVG:
    v = avg;
    break;
  case INTEGRAL:
    v = integral;
    break;
  case RMS:
    v = rms;
    break;
  }
  return v;

}

//////////////////////////////////////////////////////////////////////
//
//  double stateDependentMetric::getStdVal(void) - returns
//    the standardized fitness (>=0, with 0 best)
//
//////////////////////////////////////////////////////////////////////
double stateDependentMetric::getStdVal(void) {
  double retval;
  double v = getVal();

  switch(mode) {
  case MIN:
  case MAX:
  case AVG:
    if (v >= highLimit) v = highLimit;
    else if (v <= lowLimit) v = lowLimit;

    if (biggerIsBetter()) retval = highLimit-v;
    else retval = v - lowLimit;
    break;

  case INTEGRAL:
    if (v >= highLimit) v = highLimit;
    if (v <= lowLimit) v = lowLimit;

    if (biggerIsBetter()) retval = highLimit - v;
    else retval = v - lowLimit;
    break;

  case RMS:
    // always lower-bounded by zero
    if (biggerIsBetter()) retval = (highLimit-lowLimit)/2.0 - v;
    else retval = v;
  }

  return retval*scale;
}

//////////////////////////////////////////////////////////////////////
//
//  void stateDependentMetric::print(FILE *fp) - writes stats to a
//    file in human-readable form
//
//////////////////////////////////////////////////////////////////////
void stateDependentMetric::print(FILE *fp) {
  fprintf(fp, "%s\n", className()); 
  if (!statsCurrent) computeStats();
  
  fprintf(fp, "  min:      %f\n", min);
  fprintf(fp, "  max:      %f\n", max);
  fprintf(fp, "  avg:      %f\n", avg);
  fprintf(fp, "  rms:      %f\n", rms);
  fprintf(fp, "  integral: %f\n", integral);
}

//////////////////////////////////////////////////////////////////////
//
// void timeMetric::evaluate(evaluator *ev)
//   just gets current time
//
//////////////////////////////////////////////////////////////////////
void timeMetric::evaluate(evaluator *ev) {
  elapsed = ev->ds->currentTime();
}

//////////////////////////////////////////////////////////////////////
//
// void massMetric::evaluate(evaluator *ev)
//   just gets current time
//
//////////////////////////////////////////////////////////////////////
void massMetric::evaluate(evaluator *ev) {
  mass = ev->cfg->computeMass();
}

//////////////////////////////////////////////////////////////////////
//
// void pathCompletionMetric::evaluate(evaluator *ev)
//   measures portion of paths completed, and total # path points
//
//////////////////////////////////////////////////////////////////////
void pathCompletionMetric::evaluate(evaluator *ev) {
  int i, j;
  int found = 0;
  completion = 0;

  for (i = 0; i < ev->cfg->numEndPoints(); i++) {
    genericPath *p = ev->cfg->getEndPoint(i)->p;

    if (p) {
      // see if p is in list of paths;

      found = 0;
      for (j = 0; j < paths->n; j++) {
	if (paths->list[j] == p) {
	  found = 1;
	  break;
	}
      }
      if (!found) paths->addPtr(p);
    }
  }
  
  if (paths->n > 0) {
    for (i = 0; i < paths->n; i++) {
      genericPath *p = (genericPath *)(paths->list[i]);
      completion += p->completion();
    }
    completion /= paths->n;
  }
}

double pathCompletionMetric::getVal(void) {
  return completion;
}

double pathCompletionMetric::getStdVal(void) {
  double v = getVal();
  double retval;

  if (isNan(v)) {
    logWarning("pathCompletionMetric::getStdVal");
    logPrintf("  NaN detected in metric %s\n", className());
    v = lowLimit;
  }

  if (v >= highLimit) v = highLimit;
  else if (v <= lowLimit) v = lowLimit;

  retval = highLimit - v;

  return retval*retval*scale;
}

//////////////////////////////////////////////////////////////////////
//
// peakTorqueMetric::evaluate() - finds peak actuator torque in cfg's
//   serial chains, and stores as value for current time step
//
//////////////////////////////////////////////////////////////////////
void peakTorqueMetric::evaluate(evaluator *ev) {
  int i, j;
  serialChain *c;
  double maxTorque = 0;

  for (i = 0; i < ev->cfg->numJoints(); i++) {
    joint *jt = ev->cfg->getJoint(i);

    for (j = 0; j < jt->dim(); j++) {
      int braking = (jt->torque(j)*jt->vel(j) < 0 ? 1 : 0);
      if (fabs(jt->torque(j)) > ev->cfg->maxTorque(jt, j, braking)) {
	maxTorque = fabs(jt->torque(j));
      }
    }
  }

  addVal(maxTorque, ev->ds->currentTime());
}

//////////////////////////////////////////////////////////////////////
//
// peakVelocityMetric::evaluate() - finds peak actuator velocity in cfg's
//   serial chains, and stores as value for current time step
//
//////////////////////////////////////////////////////////////////////
void peakVelocityMetric::evaluate(evaluator *ev) {
  int i, j;
  serialChain *c;
  double maxVel = 0;

  for (i = 0; i < ev->cfg->mech->numJoints(); i++) {
    joint *jt = ev->cfg->mech->getJoint(i);
    
    for (j = 0; j < jt->dim(); j++) {
      double vel = fabs(jt->vel(j));
      if (vel > maxVel) maxVel = vel;
    }
  }

  addVal(maxVel, ev->ds->currentTime());
}

//////////////////////////////////////////////////////////////////////
//
// powerMetric::evaluate() 
//
//////////////////////////////////////////////////////////////////////
void powerMetric::evaluate(evaluator *ev) {
  int i, j;
  serialChain *c;
  double power = 0;

  for (i = 0; i < ev->cfg->mech->numJoints(); i++) {
    joint *jt = ev->cfg->mech->getJoint(i);

    for (j = 0; j < jt->dim(); j++) {
      power += ev->cfg->power(jt, j);
    }
  }

  addVal(power, ev->ds->currentTime());
}

//////////////////////////////////////////////////////////////////////
// 
// void specificPowerMetric::reset(void)
// 
//////////////////////////////////////////////////////////////////////
void specificPowerMetric::reset(void) {
  cfg = NULL;
  mass = 1;
  stateDependentMetric::reset();
}

//////////////////////////////////////////////////////////////////////
//
// specificPowerMetric::evaluate() 
//
//////////////////////////////////////////////////////////////////////
void specificPowerMetric::evaluate(evaluator *ev) {
  int i, j;
  serialChain *c;
  double power = 0;

  if (!cfg) {
    cfg = ev->cfg;
    mass = cfg->computeMass();
  }

  for (i = 0; i < cfg->mech->numJoints(); i++) {
    joint *jt = cfg->mech->getJoint(i);

    for (j = 0; j < jt->dim(); j++) {
      /*
      logPrintf("joint %d, dim %d:  t = %.1f v = %.1f power = %.1f (%.1f)\n",
		i, j, jt->torque(j), jt->vel(j),
		jt->torque(j)*jt->vel(j), cfg->power(jt, j));
      */
      power += cfg->power(jt, j);
    }
  }

  double powerPerMass = power/mass;

  //logPrintf("--> %.1fW / %.1fkg = %.1f\n", power, mass, powerPerMass);

  addVal(powerPerMass, ev->ds->currentTime());
}

//////////////////////////////////////////////////////////////////////
//
// stabilityMetric::evaluate() 
//
//////////////////////////////////////////////////////////////////////
void stabilityMetric::evaluate(evaluator *ev) {
  addVal(ev->cfg->computeEnergyStability(ev->gravity), 
	 ev->ds->currentTime());
}


//////////////////////////////////////////////////////////////////////
//
// void rotationErrorMetric::evaluate(evaluator *ev)
//
//////////////////////////////////////////////////////////////////////
void rotationErrorMetric::evaluate(evaluator *ev) {
  int i, j, numPaths;
  int found = 0;
  double error;

  error = numPaths = 0;
  for (i = 0; i < ev->cfg->numEndPoints(); i++) {
    endPointRec *endPt = ev->cfg->getEndPoint(i);
    genericPath *p = endPt->p;

    if (p) {
      // see if p is in list of paths;

      found = 0;
      for (j = 0; j < paths->n; j++) {
	if (paths->list[j] == p) {
	  found = 1;
	  break;
	}
      }
      if (!found) paths->addPtr(p);
      error += abs(p->computeOrientationError(endPt->qworld));
      numPaths++;
    }
  }
  if (numPaths > 0) error /= numPaths;
  addVal(error, ev->ds->currentTime());
  //cout << "error " << simTime << " " << error << endl;
}

//////////////////////////////////////////////////////////////////////
//
// void positionErrorMetric::evaluate(evaluator *ev)
//
//////////////////////////////////////////////////////////////////////
void positionErrorMetric::evaluate(evaluator *ev) {
  int i, j, numPaths;
  int found = 0;
  double error;

  error = numPaths = 0;
  for (i = 0; i < ev->cfg->numEndPoints(); i++) {
    endPointRec *endPt = ev->cfg->getEndPoint(i);
    genericPath *p = endPt->p;

    if (p) {
      // see if p is in list of paths;

      found = 0;
      for (j = 0; j < paths->n; j++) {
	if (paths->list[j] == p) {
	  found = 1;
	  break;
	}
      }
      if (!found) paths->addPtr(p);

      triple endPoint, rot;
      quaternion qtool;

      //endPt->tool->getWorldCoords(endPoint, qtool);
      error += abs(endPt->p->computeCrossTrackError(endPt->xworld));
      numPaths++;
    }
  }
  if (numPaths > 0) error /= numPaths;
  addVal(error, ev->ds->currentTime());
  //cout << "error " << simTime << " " << error << endl;
}

actuatorSaturationMetric::actuatorSaturationMetric(void) {
  numActuators = -1;
  avgTorque = NULL;

  scale = 1.0;
  highLimit = 1000.0;
  lowLimit = 0;
  minSaturationTime = 0.02;
  timeSaturated = 0;
}

actuatorSaturationMetric::~actuatorSaturationMetric(void) {
  if (avgTorque) {
    delete [] avgTorque;
    delete [] peakTorque;
  }
}

void actuatorSaturationMetric::reset(void) {
  if (avgTorque) {
    delete [] avgTorque;
    delete [] peakTorque;
    avgTorque = NULL;
    peakTorque = NULL;
    numActuators = -1;
  }

  stateDependentMetric::reset();
}

//////////////////////////////////////////////////////////////////////
//
// void actuatorSaturationMetric::evaluate(evaluator *ev)
//
//////////////////////////////////////////////////////////////////////
void actuatorSaturationMetric::evaluate(evaluator *ev) {
  double maxSat = 0;
  int i, j, k;

  if (numActuators == -1) {
    // need to count # dofs
    cfg = ev->cfg;

    numActuators = 0;

    for (i = 0; i < cfg->chains->n; i++) {
      serialChain *c = cfg->getChain(i);
      numActuators += c->numJoints();
    }

    avgTorque = new double[numActuators];
    peakTorque = new double[numActuators];

    bzero(avgTorque, numActuators*sizeof(double));
    bzero(peakTorque, numActuators*sizeof(double));
    timeSaturated = 0;
  }

  k = 0;
  double dt, t;

  if (len == 0) {
    dt = ev->ds->currentTime();
    t = 0;
  } else {
    dt = ev->ds->currentTime() - time[len-1];
    t = time[len-1];
  }

  for (i = 0; i < cfg->mech->numJoints(); i++) {
    joint *jt = cfg->mech->getJoint(i);
    
    for (j = 0; j < jt->dim(); j++, k++) {
      double sat;
      if (jt->isLocked(j) || cfg->isPassive(jt, j)) {
	sat = 0;
      } else {
	int braking = (jt->torque(j)*jt->vel(j) < 0 ? 1 : 0);
	sat = fabs(jt->torque(j)/cfg->maxTorque(jt, j, braking)) - lowLimit;
	if (sat > 0) {
	  if (fabs(jt->torque(j)) > peakTorque[k]) {
	    peakTorque[k] = fabs(jt->torque(j));
	  }
	  timeSaturated += dt;
	  if (sat > maxSat) maxSat = sat;
	} 
	sat = fabs(jt->torque(j)/cfg->contTorque(jt, j));
      }

      // compute a running average of torque for each joint

      avgTorque[k] = 
	(avgTorque[k]*t + sat*dt) / (t+dt);
    }
  }
  if (maxSat > 1e-6) maxSat += lowLimit;

  addVal(maxSat, ev->ds->currentTime());
}

void actuatorSaturationMetric::computeStats(void) {
  int i, j, k;
  double sum = 0;

  if (numActuators <= 0) return;

  k = 0;

  for (i = 0; i < cfg->chains->n; i++) {
    serialChain *c = cfg->getChain(i);

    for (j = 0; j < c->numJoints(); j++, k++) {
      double temp = avgTorque[k] - lowLimit;
      
      if (temp > 0) {
	sum += temp;
      }

      if (verboseLevel >= SO_DEBUG) {
	if (peakTorque[k] > 0 || temp > 0) {
	  joint *jt = c->getJoint(j);
	  logPrintf("  module %s (chain %d, joint %d): \n",
		    jt->owner->className(),i, j);
	}
	if (avgTorque[k] >= lowLimit) {
	  logPrintf("    cont. saturation = %g\n", avgTorque[k]);
	}
	if (peakTorque[k] > 0) {
	  logPrintf("    peakTorque = %g\n", peakTorque[k]);
	}
      }
    }
  }

  if (timeSaturated < elapsed*minSaturationTime) {
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("timeSaturated = %g (< %g)\n", timeSaturated,
		elapsed*minSaturationTime);
    }
    // set saturated entries to lowLimit
    for (i = 0; i < len; i++) {
      if (val[i] > lowLimit) val[i] = lowLimit;
    }
  } else if (verboseLevel >= SO_DEBUG) {
    logPrintf("timeSaturated = %g (> %g)\n", timeSaturated,
	   elapsed*minSaturationTime);
  }

  if (sum < 1e-6) {
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("no continuous saturation.\n");
    }
  } else {
    sum += lowLimit;
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  continuous saturation = %g\n\n", sum);
    }

    for (i = 0; i < len; i++) {
      if (val[i] < sum) val[i] = sum;
    }
  }

  stateDependentMetric::computeStats();
}
 
continuousSaturationMetric::continuousSaturationMetric(void) {
  numActuators = -1;
  avgTorque = NULL;

  scale = 1.0;
  highLimit = 1000.0;
  lowLimit = 0;
}

continuousSaturationMetric::~continuousSaturationMetric(void) {
  if (avgTorque) {
    delete [] avgTorque;
  }
}

void continuousSaturationMetric::reset(void) {
  if (avgTorque) {
    delete [] avgTorque;
    avgTorque = NULL;
    numActuators = -1;
  }

  stateDependentMetric::reset();
}

//////////////////////////////////////////////////////////////////////
//
// void continuousSaturationMetric::evaluate(evaluator *ev)
//
//////////////////////////////////////////////////////////////////////
void continuousSaturationMetric::evaluate(evaluator *ev) {
  int i, j, k;

  //////////////////////////////
  // count # joints
  //////////////////////////////
  if (numActuators == -1) {
    // need to count # dofs
    cfg = ev->cfg;

    numActuators = 0;
    for (i = 0; i < cfg->mech->numJoints(); i++) {
      joint *jt = cfg->mech->getJoint(i);
      numActuators += jt->dim();
    }

    avgTorque = new double[numActuators];

    bzero(avgTorque, numActuators*sizeof(double));
  }

  k = 0;
  double dt, t;

  if (len == 0) {
    dt = ev->ds->currentTime();
  } else {
    dt = ev->ds->currentTime() - time[0];
  }

  if (dt < 0) {
    time[0] = ev->ds->currentTime();
    return;
  }

  t = elapsed;
  elapsed += dt;

  for (i = 0; i < cfg->mech->numJoints(); i++) {
    joint *jt = cfg->mech->getJoint(i);

    for (j = 0; j < jt->dim(); j++, k++) {
      if (jt->isLocked(j) || cfg->isPassive(jt, j)) {
	avgTorque[k] = (avgTorque[k]*t + 0*dt) / elapsed;
      } else {
	double sat = fabs(jt->torque(j)/cfg->contTorque(jt, j));
	avgTorque[k] = (avgTorque[k]*t + sat*dt) / elapsed;
      }
    }
  }

  time[0] = ev->ds->currentTime();
  len = 1; 
}

void continuousSaturationMetric::computeStats(void) {
  int i, j, k;

  if (numActuators <= 0) {
    avg = min = max = highLimit;
    integral = highLimit;
    rms = 0;
    statsCurrent = 1;
    return;
  }

  k = 0;

  integral = 0;
  min = max = avgTorque[0];
  for (i = 0; i < cfg->mech->numJoints(); i++) {
    joint *jt = cfg->mech->getJoint(i);

    for (j = 0; j < jt->dim(); j++, k++) {
      double temp = avgTorque[k];
      if (temp < min) min = temp;
      if (temp > max) max = temp;
      integral += avgTorque[k];
    }
  }
  avg = integral/numActuators;
  rms = 0;  // not really useful
  statsCurrent = 1;
}

//////////////////////////////////////////////////////////////////////
//
// void linkDeflectionMetric::evaluate(evaluator *ev)
//
//////////////////////////////////////////////////////////////////////
void linkDeflectionMetric::evaluate(evaluator *ev) {
  configuration *cfg = ev->cfg;
  double linearDeflection, angularDeflection;

  cfg->computeDeflections(linearDeflection, angularDeflection);

  addVal(linearDeflection, ev->ds->currentTime());
}

//////////////////////////////////////////////////////////////////////
//
//  collisionMetric::evaluate(evaluator *ev)  
//
//////////////////////////////////////////////////////////////////////

void collisionMetric::evaluate(evaluator *ev) {
  if (!cdInitialized) {
    ptrList cds;
    collisionDetector *detector = NULL;
    if (ev->getComponentsByType(collisionDetector, &cds, 1)) {
      for (int i = 0; i < cds.n; i++) {
	detector = (collisionDetector *)(cds.list[i]);
	if (!detector->label || cds.n == 1) break;
	else detector = NULL;
      }
    }
    if (detector) {
      dc = detector->dc;
    } else {
      dc = getDynoObjectByType(ev->ds, dynoContactor, 1);
    }
    cdInitialized = 1;
  }

  if (!dc) return;

  addVal(dc->cd->numCollisions, ev->ds->currentTime());
}

void wheelSlippageMetric::reset(void) {
  cfg = NULL;
  mass = 1;
  stateDependentMetric::reset();
  infList.clear();
}

void wheelSlippageMetric::evaluate(evaluator *ev) {
  int i;

  if (cfg == NULL) {
    cfg = ev->cfg;
    mass = cfg->computeMass();
    if (mass < 1e-6) mass = 1e-6;
  }

  if (!ev->ds) return;

  infList.clear();
  ev->ds->getDynoObjectsByType(balloonContactInfluence, &infList, 1);

  double power = 0;
  for (i = 0; i < infList.n; i++) {
    balloonContactInfluence *inf = 
      (balloonContactInfluence *)(infList(i));

    if (!inf->active) continue;
    
    power += inf->lastFp*inf->lastVp + inf->lastNn*inf->lastOmegaN;

  }
  addVal(power/mass, ev->ds->currentTime());
}

void structuralSafetyMetric::evaluate(evaluator *ev) {
  return;
}

