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
//   $Id: metric.h,v 1.1 2002/01/29 05:52:33 xrayjones Exp $
//
// Change history:
//   $Log: metric.h,v $
//   Revision 1.1  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.6  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCmetric_h
#define INCmetric_h

#ifdef D2K_INTERNAL
#include <containers.h>
#include <synObject.h>
#else
#include <darwin2k/containers.h>
#include <darwin2k/synObject.h>
#endif

class configuration;
class evaluator;

class metric : public synObject {
 protected:
  metric(void) {
    scale = 1.0;
    active = 1;
    paused = 0;
  }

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
  std::vector<double> val;
  std::vector<double> time;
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
    len = 0;
    statsCurrent = 0;
    useWorst = 0;
    elapsed = min = max = rms = integral = 0;
    paused = 0;
  }

  virtual void setToWorst(void) { useWorst = 1; }

  virtual void pause(double pauseVal = 0);
  virtual void resume(double currentTime);
};

class paramParser;

class metricSpecifier {
 public:
  stateDependentMetric::statMode mode;
  int idx;  // used on receiving end
  int op;
  int priority;
  double min, max, scale;
  double acceptanceThresh;
  char name[32];

  /** Reads name, mode, min, max, and either scale or afdi from the parser's
   * current section.  Returns 0 if one of them is missing. */
  int readParams(paramParser *parser);
};

class metricSpecifierList {
 public:
  enum { MAX = 30 };
  int numMetrics;
  metricSpecifier specs[MAX];
};

const char *metricModeName(stateDependentMetric::statMode m);
void applyMetrics(std::vector<std::unique_ptr<metric>> *metrics, evaluator *ev,
                  int applyStaticMetrics, int applySDMetrics);
void resetMetrics(std::vector<std::unique_ptr<metric>> *metrics);

#endif /* INCmetric_h */
