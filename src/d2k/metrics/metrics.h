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
//   $Id: metrics.h,v 1.6 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: metrics.h,v $
//   Revision 1.6  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCmetric_h
#define INCmetric_h

#ifdef D2K_INTERNAL
# include <ptrList.h>
# include <synObject.h>
#else
# include <darwin2k/ptrList.h>
# include <darwin2k/synObject.h>
#endif

class configuration;
class evaluator;
class dynoContactor;

class metric : public synObject {
protected:
  metric(void) { scale = 1.0; active = 1; paused = 0;}

public:
  double scale;
  int active;
  int paused;

  double highLimit, lowLimit;

  MAKE_ABSTRACT_COVER_FUNCTIONS(metric);
  DECLARE_PARENT_CLASS(synObject);

  virtual void evaluate(evaluator *ev) = 0;
  virtual int biggerIsBetter(void) = 0;
  virtual double getVal(void) = 0;
  virtual void setToWorst(void) = 0;
  virtual void reset(void) = 0;
  virtual void pause(double pauseVal = 0) { paused = 1; }
  virtual void resume(double currentTime) { paused = 0; }

  virtual double getStdVal(void);
  virtual int isStateDependent(void) { return 0; }
  virtual int alwaysMeasure(void) { return 1; }
  virtual void print(FILE *fp);

  int isActive(void) { return (active || alwaysMeasure()) && !paused; }
};

class stateDependentMetric : public metric {
protected:
  stateDependentMetric(void);

public:
  enum statMode { MIN, MAX, AVG, RMS, INTEGRAL };

  statMode mode;
  int len, maxlen;
  double *val;
  double *time;
  double min, max, avg, rms, integral;
  double elapsed;
  int statsCurrent;
  int useWorst;

  MAKE_ABSTRACT_COVER_FUNCTIONS(stateDependentMetric);
  DECLARE_PARENT_CLASS(metric);

  virtual ~stateDependentMetric(void);
  void addVal(double v, double t);
  virtual void computeStats(void);
  
  virtual void evaluate(evaluator *ev) = 0;
  virtual double getVal(void);
  virtual double getStdVal(void);
  virtual int isStateDependent(void) { return 1; }
  virtual int biggerIsBetter(void) = 0;
  virtual void print(FILE *fp);
  virtual void reset(void) { 
    len = 0; statsCurrent = 0; useWorst = 0; 
    elapsed = min = max = rms = integral = 0;
    paused = 0;
  }

  virtual void setToWorst(void) { useWorst = 1; }

  virtual void pause(double pauseVal = 0);
  virtual void resume(double currentTime);
};

class timeMetric : public metric {
public:
  double elapsed;

  MAKE_COVER_FUNCTIONS(timeMetric);
  DECLARE_PARENT_CLASS(metric);

  timeMetric(void) { elapsed = 0.0; lowLimit = 0; highLimit = 1e12; }
  virtual void evaluate(evaluator *ev);
  virtual double getVal(void) { return elapsed; }
  virtual int biggerIsBetter(void) { return 0; }
  virtual void reset(void) { elapsed = 0; }
  virtual void setToWorst(void) { elapsed = highLimit; }
};

class massMetric : public metric {
public:
  double mass;

  MAKE_COVER_FUNCTIONS(massMetric);
  DECLARE_PARENT_CLASS(metric);

  massMetric(void) { mass = 0.0; lowLimit = 0; highLimit = 1e12; }
  virtual void evaluate(evaluator *ev);
  virtual double getVal(void) { return mass; }
  virtual int biggerIsBetter(void) { return 0; }
  virtual void reset(void) { mass = 0; }
  virtual void setToWorst(void) { mass = highLimit; }
};

class taskCompletionMetric : public metric {
public:
  double completed; // evaluators may set this to fraction of task completed

  MAKE_COVER_FUNCTIONS(taskCompletionMetric);
  DECLARE_PARENT_CLASS(metric);

  taskCompletionMetric(void) { completed = 0; lowLimit = 0; highLimit = 1.0; }
  virtual double getVal(void) { return completed; }
  virtual int biggerIsBetter(void) { return 1; }
  virtual void reset(void) { completed = 0; }
  virtual void setToWorst(void) { completed = lowLimit; }
  virtual void evaluate(evaluator *ev) {}
};

class pathCompletionMetric : public metric {
public:
  double completion;
  ptrList *paths;

  MAKE_COVER_FUNCTIONS(pathCompletionMetric);
  DECLARE_PARENT_CLASS(metric);

  pathCompletionMetric(void) {
    paths = new ptrList; completion = 0; highLimit = 1; lowLimit = 0;
    scale = 100.0;
  }
  ~pathCompletionMetric(void) {
    delete paths;
  }
  virtual void evaluate(evaluator *ev);
  virtual double getVal(void);
  virtual double getStdVal(void);
  virtual int biggerIsBetter(void) { return 1; }
  virtual void reset(void) { completion = 0; paths->clear(); }
  virtual void setToWorst(void) { completion = 0; }
};

class dynamicPathCompletionMetric : public pathCompletionMetric {
public:
  MAKE_COVER_FUNCTIONS(dynamicPathCompletionMetric);
  DECLARE_PARENT_CLASS(metric);

  dynamicPathCompletionMetric(void) : pathCompletionMetric() {}
  virtual int alwaysMeasure(void) { return 0; }
};

class actuatorSaturationMetric : public stateDependentMetric {
public:
  int numActuators;
  double *avgTorque;
  double *peakTorque;
  double timeSaturated;
  configuration *cfg;
  double minSaturationTime;

  MAKE_COVER_FUNCTIONS(actuatorSaturationMetric);
  DECLARE_PARENT_CLASS(stateDependentMetric);

  actuatorSaturationMetric(void);
  ~actuatorSaturationMetric(void);

  virtual void computeStats(void);
  virtual int biggerIsBetter(void) { return 0; }
  virtual void evaluate(evaluator *ev);
  virtual void reset(void);
};

class continuousSaturationMetric : public stateDependentMetric {
public:
  int numActuators;
  double *avgTorque;
  configuration *cfg;

  MAKE_COVER_FUNCTIONS(continuousSaturationMetric);
  DECLARE_PARENT_CLASS(stateDependentMetric);

  continuousSaturationMetric(void);
  ~continuousSaturationMetric(void);

  virtual void computeStats(void);
  virtual int biggerIsBetter(void) { return 0; }
  virtual void evaluate(evaluator *ev);
  virtual void reset(void);
};

class motorRevolutionMetric : public metric {
 public:
  double motorRevsRequired;

  MAKE_COVER_FUNCTIONS(motorRevolutionMetric);
  DECLARE_PARENT_CLASS(metric);

  motorRevolutionMetric(void) { motorRevsRequired = 0; }

  virtual int biggerIsBetter(void) { return 0; }
  virtual void evaluate(evaluator *ev) {}
  virtual double getVal(void) { return motorRevsRequired; }
  virtual void reset(void) { motorRevsRequired = 0; }
  virtual void setToWorst(void) { motorRevsRequired = highLimit; }
};

class linkDeflectionMetric : public stateDependentMetric {
public:
  MAKE_COVER_FUNCTIONS(linkDeflectionMetric);
  DECLARE_PARENT_CLASS(stateDependentMetric);

  linkDeflectionMetric(void) {
    highLimit = 0.5; lowLimit = 0; scale = 10;
  }
  virtual int biggerIsBetter(void) { return 0; }
  virtual void evaluate(evaluator *ev);
  virtual int alwaysMeasure(void) { return 0; }
};

class peakTorqueMetric : public stateDependentMetric {
public:
  MAKE_COVER_FUNCTIONS(peakTorqueMetric);
  DECLARE_PARENT_CLASS(stateDependentMetric);

  peakTorqueMetric(void) { 
    highLimit = 50000.0; lowLimit = 1000.0; scale = 0.001;
  }
  virtual void evaluate(evaluator *ev);
  virtual int biggerIsBetter(void) { return 0; }
};

class peakVelocityMetric : public stateDependentMetric {
public:
  MAKE_COVER_FUNCTIONS(peakVelocityMetric);
  DECLARE_PARENT_CLASS(stateDependentMetric);

  peakVelocityMetric(void) { 
    highLimit = 50000.0; lowLimit = 1000.0; scale = 0.001;
  }
  virtual void evaluate(evaluator *ev);
  virtual int biggerIsBetter(void) { return 0; }
};

class positionErrorMetric : public stateDependentMetric {
public:
  ptrList *paths;

  MAKE_COVER_FUNCTIONS(positionErrorMetric);
  DECLARE_PARENT_CLASS(stateDependentMetric);

  positionErrorMetric(void) { 
    paths = new ptrList;
    highLimit = 1.0; lowLimit = 0.0; scale = 16.0;
  }
  ~positionErrorMetric(void) {
    delete paths;
  }
  virtual void evaluate(evaluator *ev);
  virtual int biggerIsBetter(void) { return 0; }
  virtual void reset(void) { 
    paths->clear(); len = 0; statsCurrent = 0; 
    useWorst = 0;
  }
};

class rotationErrorMetric : public stateDependentMetric {
public:
  ptrList *paths;

  MAKE_COVER_FUNCTIONS(rotationErrorMetric);
  DECLARE_PARENT_CLASS(stateDependentMetric);

  rotationErrorMetric(void) { 
    paths = new ptrList;
    highLimit = 2.0*M_PI; lowLimit = 0.0; scale = 16.0;
  }
  ~rotationErrorMetric(void) { 
    delete paths;
  }
  virtual void evaluate(evaluator *ev);
  virtual int biggerIsBetter(void) { return 0; }
  virtual void reset(void) { 
    paths->clear(); len = 0; statsCurrent = 0; 
    useWorst = 0;
  }
};

class powerMetric : public stateDependentMetric {
public:
  MAKE_COVER_FUNCTIONS(powerMetric);
  DECLARE_PARENT_CLASS(stateDependentMetric);

  powerMetric(void) { highLimit = 10000.0; lowLimit = 0.0; scale = 0.01; }
  virtual void evaluate(evaluator *ev);
  virtual int biggerIsBetter(void) { return 0; }
};

class specificPowerMetric : public stateDependentMetric {
public:
  MAKE_COVER_FUNCTIONS(specificPowerMetric);
  DECLARE_PARENT_CLASS(stateDependentMetric);

  configuration *cfg;
  double mass;

  specificPowerMetric(void) { 
    highLimit = 10000.0; lowLimit = 0.0; scale = 0.01; 
    cfg = NULL; mass = 1;
  }
  virtual void evaluate(evaluator *ev);
  virtual int biggerIsBetter(void) { return 0; }
  virtual void reset(void);
};

class stabilityMetric : public stateDependentMetric {
public:
  MAKE_COVER_FUNCTIONS(stabilityMetric);
  DECLARE_PARENT_CLASS(stateDependentMetric);

  stabilityMetric(void) { 
    highLimit = 5000.0; lowLimit = -5000.0; scale = 0.01;
  }
  virtual void evaluate(evaluator *ev);
  virtual int biggerIsBetter(void) { 
    return (mode == RMS) ? 0 : 1;
  }
  virtual int alwaysMeasure(void) { return 0; }
};

class collisionMetric : public stateDependentMetric {
public:
  int cdInitialized;
  dynoContactor *dc;

  MAKE_COVER_FUNCTIONS(collisionMetric);
  DECLARE_PARENT_CLASS(stateDependentMetric);


  collisionMetric(void) { 
    highLimit = 100; lowLimit = 0; scale = 0.1;
    cdInitialized = 0; dc = NULL;
  }
  virtual void evaluate(evaluator *ev);
  virtual int biggerIsBetter(void) { return 0; }
  virtual void reset(void) { 
    cdInitialized = 0; dc = NULL;
    stateDependentMetric::reset();
  }
};

class wheelSlippageMetric : public stateDependentMetric {
public:
  configuration *cfg;
  double mass;
  ptrList infList;

  MAKE_COVER_FUNCTIONS(wheelSlippageMetric);
  DECLARE_PARENT_CLASS(stateDependentMetric);

  wheelSlippageMetric(void) {
    highLimit = 1000;
    lowLimit = 0.0;
    scale = 0.01;
  }
  virtual void evaluate(evaluator *ev);
  virtual int biggerIsBetter(void) { return 0; }
  virtual void reset(void);
};

class structuralSafetyMetric : public metric {
public:
  double minSafety;
  MAKE_COVER_FUNCTIONS(structuralSafetyMetric);
  DECLARE_PARENT_CLASS(metric);

  structuralSafetyMetric(void) {
    highLimit = 100; lowLimit = 0; minSafety = 0;
  }

  virtual double getVal(void) { return minSafety; }
  virtual int biggerIsBetter(void) { return 1; }
  virtual void evaluate(evaluator *ev);
  virtual int alwaysMeasure(void) { return 1; }
  virtual void setToWorst(void) { minSafety = lowLimit; }
  virtual void reset(void) { minSafety = highLimit; }
};



const char *metricModeName(stateDependentMetric::statMode m);
void applyMetrics(ptrList *metrics, evaluator *ev,
		  int applyStaticMetrics, int applySDMetrics);
void resetMetrics(ptrList *metrics);

#endif /* INCmetric_h */








