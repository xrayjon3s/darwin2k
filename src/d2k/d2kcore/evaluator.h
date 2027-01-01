//######################################################################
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
//   $Id: evaluator.h,v 1.2 2003/02/12 18:45:18 xrayjones Exp $
//
// Change history:
//   $Log: evaluator.h,v $
//   Revision 1.2  2003/02/12 18:45:18  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.1  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.23  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.22  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.21  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++ - causes doc++ to parse the comments in this file */

#ifndef INCevaluator_h
#define INCevaluator_h

#ifdef D2K_INTERNAL
#include <d2kSimulator.h>
#include <metric.h>
#else
#include <darwin2k/d2kSimulator.h>
#include <darwin2k/metric.h>
#endif

/* @name evaluator.h - Class definitions for evaluator base class.
 * @doc This header file (src/d2k/eval/evaluator.h) contains the definition
 * for the evaluator class, which serves as a container and coordinator
 * for configurations and simulation components.
 */

/** base class for robot simulation and evaluation.  Evaluators perform
 * simulation book-keeping (such as allocating dynamicSystems and
 * instantiating configurations), coordinate multiple d2kComponents,
 * and keep track of the metrics being used to evaluate configurations.
 * <p>
 * All of the above functionality is present in the evaluator base
 * class.  Derived classes can take advantage of this functionality
 * while overriding the evaluateConfiguration() method, which allows
 * the user to write application-specific simulation control (such
 * as sequentially simulating multiple scenarios, or changing
 * controllers as the simulation progresses).  If no special interactions
 * with (or between) d2kComponents is required, then the user
 * can just use the evaluator to perform initialization and bookkeeping.
 * In this case, the user can access the evaluator's dynamicSystem (ds)
 * to control the physical simulation directly.
 * <p>
 * <u>Virtual methods for derived classes</u>
 * Derived evaluators may override the following methods:
 * <ul>
 * <li>readParams()
 * <li>init()
 * <li>cleanup()
 * <li>setVariables()
 * <li>evaluateConfiguration()
 * <li>postComponentCreationHook()
 * </ul>
 * For all of the above functions except evaluateConfiguration,
 * the derived methods <em>must</em> call the parent class's
 * method (e.g. init() should call the parent class's init() method).
 * <p>
 * Users writing their own evaluator class should start with (or at least look
 * at) the dummy versions in src/d2k/apl/skeleton.
 * @see pathEvaluator
 * @see roverEvaluator
 */

class evaluator : public d2kSimulator {
 public:
  /** a list of metric specifiers.  This list is either read from the
   * synthesizer's p-file, or is received from the synthesizer in a message */
  metricSpecifierList metricSpec;

  /// a list of metrics
  std::vector<std::unique_ptr<metric>> metrics;

  /// a list of task parameter records
  std::vector<std::unique_ptr<taskParamRecord>> taskParamRecs;

  MAKE_COVER_FUNCTIONS(evaluator);
  DECLARE_PARENT_CLASS(d2kSimulator);

  /// constructor
  evaluator(void);

  evaluator(const evaluator &) = delete;
  evaluator &operator=(const evaluator &) = delete;

  /// destructor

  //###########################
  // virtual functions
  //###########################

  /** reads evaluator-specific parameters from fname.
   * Derived classes should call their parent class's init() method within
   * their own init().  */
  virtual int readParams(const char *fname);

  /** sets evaluator internal variables based on a configuration's
   * task paramters.
   * setVariables is called after init(cfgs).
   * Derived classes should call their parent class's setVariables() method
   * within their own setVariables().
   * @return Returns 1 on success, 0 on failure. */
  virtual int setVariables(const std::vector<taskParamRecord *> *taskParams) {
    return 1;
  }

  /** evaluates the configuration set by init().
   * @return Returns 1 on success, 0 on failure. */
  virtual int evaluateConfiguration(void) { return 1; }

  virtual int minCfgs(void) const { return 1; }
  virtual int maxCfgs(void) const { return 1; }

  //##############################
  // hooks
  //##############################

  /** reads task parameter info from the p-file.  Derived classes should
   * call call their parent class's postComponentCreationHook() method
   * at the beginning of their own postComponentCreationHook. */
  virtual int postComponentCreationHook(void);

  /** sets d2kComponent task parameters and other stuff not handled by
   * d2kSimulator.  Derived classes should call evaluator::postCfgInitHook()
   * (or their parent class's postCfgInitHook) at the <em>beginning</em>
   * of their own postCfgInitHook() method */

  virtual int postCfgInitHook(void);

  //##############################
  // non-virtual functions
  //##############################

  /// creates an evaluator and d2kComponents from a p-file
  static std::unique_ptr<evaluator> createEvaluatorFromFile(
      const char *evFilename);

  /** Reads metricSpec from a parameter file of the population manager. Call
   * createMetricsFromSpecs() afterwards. */
  int readMetricSpecs(const char *pmFilename);

  int createMetricsFromSpecs(void);

  /// returns the i'th metric
  inline metric *getMetric(int i) { return metrics[i].get(); }

  /// returns the first metric with given class name
  metric *getMetricByType(const char *className);

  /// returns the i'th task parameter
  inline taskParamRecord *getTaskParam(int i) { return taskParamRecs[i].get(); }

  /// returns the number of task parameters
  inline int numTaskParams(void) { return isize(taskParamRecs); }

  /** prints the metrics, including the evaluations for the current
   * configuration. */
  void printMetrics(FILE *fp);

/// Cover function for getMetricByType that does typecasting
#define getMetricByName(name) ((name *)getMetricByType(#name));
};

int initializeEvalDB(void);

#endif /* INCevaluator_h */
