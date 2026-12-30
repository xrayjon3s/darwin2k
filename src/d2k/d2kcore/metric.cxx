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
//   $Id: metric.cxx,v 1.1 2002/01/29 05:52:33 xrayjones Exp $
//
// Change history:
//   $Log: metric.cxx,v $
//   Revision 1.1  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.8  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <d2kLocal.h>
#include <metric.h>
#include <d2kSimulator.h>
#include <evaluator.h>
#include <paramParser.h>

extern int isNan(volatile double x);

const char *modeNames[] = {"min", "max", "average", "RMS", "integral"};

const char *metricModeName(stateDependentMetric::statMode m) {
  return modeNames[m];
}

DEFINE_CLASS_ID(metric);
DEFINE_CLASS_ID(stateDependentMetric);

//////////////////////////////////////////////////////////////////////
//
// void applyMetrics(std::vector<metric *> *metrics, evalautor *ev,
//                     	int applyStatic, int applySD)
//   for each metric in the vector, the metric is applied to cfg.
//
//////////////////////////////////////////////////////////////////////
void applyMetrics(std::vector<metric *> *metrics, evaluator *ev,
                  int applyStatic, int applySD) {
  metric *m;

  for (int i = 0; i < isize(*metrics); i++) {
    m = (*metrics)[i];
    if (m->isActive() && ((m->isStateDependent() && applySD) ||
                          !m->isStateDependent() && applyStatic))
      m->evaluate(ev);
  }
}

void resetMetrics(std::vector<metric *> *metrics) {
  metric *m;

  for (int i = 0; i < isize(*metrics); i++) {
    m = (*metrics)[i];
    m->reset();
    m->paused = 0;
  }
}

//////////////////////////////////////////////////////////////////////
//
// void applySDMetrics(std::vector<metric *> *metrics, evaluator *ev)
//   for each metric in the vector, the metric is applied to cfg.
//   This function is separate from applyMetrics() above because it's
//   wasteful to apply non-state-dependent metrics at every time step
//
//////////////////////////////////////////////////////////////////////
void applySDMetrics(std::vector<metric *> *metrics, evaluator *ev) {
  stateDependentMetric *m;

  for (int i = 0; i < isize(*metrics); i++) {
    m = (stateDependentMetric *)((*metrics)[i]);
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
    if (biggerIsBetter())
      v = lowLimit;
    else
      v = highLimit;
  }

  if (v >= highLimit)
    v = highLimit;
  else if (v <= lowLimit)
    v = lowLimit;

  if (biggerIsBetter())
    retval = highLimit - v;
  else
    retval = v - lowLimit;

  return retval * scale;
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
  delete[] val;
  delete[] time;
}

//////////////////////////////////////////////////////////////////////
//
// void stateDependentMetric::pause(double pauseVal)
//
//////////////////////////////////////////////////////////////////////
void stateDependentMetric::pause(double pauseVal) {
  paused = 1;
  if (len > 0)
    addVal(pauseVal, time[len - 1]);
  else
    addVal(pauseVal, 0);
}

//////////////////////////////////////////////////////////////////////
//
// void stateDependentMetric::resume(double currentTime)
//
//////////////////////////////////////////////////////////////////////
void stateDependentMetric::resume(double currentTime) {
  paused = 0;
  if (len > 0)
    addVal(val[len - 1], currentTime);
  else
    addVal(0, currentTime);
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
    bcopy(val, newVal, len * sizeof(double));
    bcopy(time, newTime, len * sizeof(double));
    delete[] val;
    delete[] time;
    val = newVal;
    time = newTime;
  }

  if (isNan(v)) {
    logWarning("stateDependentMetric::addVal");
    logPrintf("NaN detected in metric %s [val]\n", className());
    if (biggerIsBetter())
      v = lowLimit;
    else
      v = highLimit;
  }

  if (isNan(t)) {
    logWarning("stateDependentMetric::addVal");
    logPrintf("NaN detected in metric %s [time]\n", className());
    return;
  }

  val[len] = v;
  time[len] = t;

  elapsed = t - time[0];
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

  for (i = 0; i < len - 1; i++) {
    double dt = time[i + 1] - time[i];
    if (dt > 0) {
      integral += dt * (val[i + 1] + val[i]) / 2.0;
      elapsed += dt;
    }
    if (val[i] < min) min = val[i];
    if (val[i] > max) max = val[i];
  }

  if (val[i] < min) min = val[i];
  if (val[i] > max) max = val[i];

  if (len <= 1 || elapsed < 1e-6)
    avg = val[0];
  else
    avg = integral / elapsed;

  rms = 0;
  for (i = 0; i < len - 1; i++) {
    double temp = (val[i] + val[i + 1]) / 2.0;

    if (time[i + 1] > time[i]) rms += temp * temp * (time[i + 1] - time[i]);
  }

  if (elapsed > 1e-3) {
    rms = sqrt(rms / elapsed);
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
    switch (mode) {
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

  switch (mode) {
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

  switch (mode) {
    case MIN:
    case MAX:
    case AVG:
      if (v >= highLimit)
        v = highLimit;
      else if (v <= lowLimit)
        v = lowLimit;

      if (biggerIsBetter())
        retval = highLimit - v;
      else
        retval = v - lowLimit;
      break;

    case INTEGRAL:
      if (v >= highLimit) v = highLimit;
      if (v <= lowLimit) v = lowLimit;

      if (biggerIsBetter())
        retval = highLimit - v;
      else
        retval = v - lowLimit;
      break;

    case RMS:
      // always lower-bounded by zero
      if (biggerIsBetter())
        retval = (highLimit - lowLimit) / 2.0 - v;
      else
        retval = v;
  }

  return retval * scale;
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
// int metricSpecifier::readParams(paramParser *parser)
//
//////////////////////////////////////////////////////////////////////
int metricSpecifier::readParams(paramParser *parser) {
  int retval = 1;
  const char *metricName;

  name[0] = 0;
  if (parser->getString("name", metricName)) {
    if (strlen(metricName) < sizeof(name)) {
      strcpy(name, metricName);
    } else {
      logError("metricSpecifier::readParams");
      logPrintf("  the name %s is too long\n", metricName);
      retval = 0;
    }
  } else {
    retval = 0;
  }

  int modeIndex = stateDependentMetric::MIN;
  retval &= parser->getEnum("mode", {"MIN", "MAX", "AVG", "RMS", "INTEGRAL"},
                            modeIndex);
  mode = (stateDependentMetric::statMode)modeIndex;

  retval &= parser->getDouble("min", min);
  retval &= parser->getDouble("max", max);

  double afdi;
  if (parser->QGET_DOUBLE(afdi)) {
    // scale = ln(2)/afdi;
    scale = 0.69315 / afdi;
  } else if (!parser->getDouble("scale", scale)) {
    logError("metricSpecifier::readParams");
    logPrintf("  couldn't read scale or afdi of %s\n", name);
    retval = 0;
  }
  idx = 0;
  return retval;
}
