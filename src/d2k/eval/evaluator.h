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
//######################################################################

/*MAKEDOC++ - causes doc++ to parse the comments in this file */


#ifndef INCevaluator_h
#define INCevaluator_h

#ifdef D2K_INTERNAL
# include <ptrList.h>
# include <messages.h>
# include <synObject.h>
# include <evComponent.h>
#else
# include <darwin2k/ptrList.h>
# include <darwin2k/messages.h>
# include <darwin2k/synObject.h>
# include <darwin2k/evComponent.h>
#endif

class dynamicSystem;
class path;
class configuration;
class evaluator;
class collisionDetector;
class controller;
class dynoSolver;
class paramParser;
class taskParamRecord;
class synDisplay;
class uniformField;

extern paramParser EVparser;

/* @name evaluator.h - Class definitions for evaluator base class.
 * @doc This header file (src/d2k/eval/evaluator.h) contains the definition
 * for the evaluator class, which serves as a container and coordinator
 * for configurations and simulation components.
 */

/** base class for robot simulation and evaluation.  Evaluators perform
 * simulation book-keeping (such as allocating dynamicSystems and 
 * instantiating configurations), coordinate multiple evComponents,
 * and keep track of the metrics being used to evaluate configurations.
 * <p>
 * All of the above functionality is present in the evaluator base
 * class.  Derived classes can take advantage of this functionality
 * while overriding the evaluateConfiguration() method, which allows
 * the user to write application-specific simulation control (such
 * as sequentially simulating multiple scenarios, or changing
 * controllers as the simulation progresses).  If no special interactions
 * with (or between) evComponents is required, then the user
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
 * <li>postComponentInit()
 * </ul>
 * For all of the above functions except evaluateConfiguration,
 * the derived methods <em>must</em> call the parent class's
 * method (e.g. init() should call the parent class's init() method).
 * <p>
 * Users writing their own evaluator class should start with (or at least look
 * at) the dummy versions created by darwin2k-makemod.
 */
class evaluator : public synObject {
public:
  /// the dynamicSystems used for simulation
  dynamicSystem *ds;

  /// the configuration currently being evaluated
  configuration *cfg;

  /** a list of metric specifiers.  This list is either read from the 
   * synthesizer's p-file, or is received from the synthesizer in a message */
  metricSpecifierList metricSpec;

  /** a list of evComponents.  evComponents are added to the list in the
   * order they appear in the p-file, and the init() and evInit() methods
   * will be called for the evComponents in the same order. */
  ptrList evComponents;

  /// a list of metrics
  ptrList metrics;

  /// a list of task parameter records
  ptrList taskParamRecs;

  /// desired stepsize for calls to dynamicSystem::stepForward
  double dt;

  /// the maximum wall-clock time to allow for a simulation
  double maxRealtime;

  /** if 1, indicates that the simulation should initially be paused
   * when a graphical display is being used */
  int startPaused;

  /// maximum simulated time for a simulation
  double simTimeout;

  /// starting time (wall-clock time) for the current evaluation
  ulong startSecs;

  /// gravitational acceleration vector
  triple gravity;

  /// dyno influence for gravity.  May be NULL if no gravity is used.
  uniformField *gravityInfluence;

  /// indicates whether gravity should be used
  int useGravity;

  /** indicates whether dynamic simulation (rather than kinematic) should
   * be used. */
  int useDynamicSimulation;

  /** indicates whether a display should be used, if compiled with display
   * capabilities */
  int useDisplay;

  MAKE_COVER_FUNCTIONS(evaluator);
  DECLARE_PARENT_CLASS(synObject);

  /// constructor
  evaluator(void);

  /// destructor
  virtual ~evaluator(void);

  //###########################
  // virtual functions
  //###########################

  /** reads evaluator-specific parameters from fname.
   * Derived classes should call their parent class's init() method within 
   * their own init().  */
  virtual int readParams(const char *fname);

  /** allocates memory, instantiates the configuration, and sets 
   * initial configuration state.  Derived classes should call
   * their parent class's init() method within their own init().  */
  virtual int init(configuration *cfg);

  /** called after evaluateConfiguration to free memory allocated in init().
   * Derived classes should call their parent class's cleanup() method 
   * within their own cleanup(). 
   * @return Returns 1 on success, 0 on failure. */
  virtual int cleanup(void);

  /** Deletes the evaluator's dynamic system and cleans up any
   * dangling pointers to dyno objects.  This should be called after
   * evaluator::cleanup and after deleting the configuration.  Derived
   * classes do not normally need to provide this method, but those that
   * do should perform their own cleanup before calling their parent
   * class's dynoCleanup() method. */
  virtual int dynoCleanup(void);

  /** sets evaluator internal variables based on a configuration's
   * task paramters.  
   * setVariables is called after init(cfg).
   * Derived classes should call their parent class's setVariables() method 
   * within their own setVariables(). 
   * @return Returns 1 on success, 0 on failure. */
  virtual int setVariables(const ptrList *taskParams) { return 1; }

  /** evaluates the configuration set by init().
   * Derived classes should call their parent class's evaluateConfiguration() 
   * method within their own evaluateConfiguration().
   * @return Returns 1 on success, 0 on failure. */
  virtual int evaluateConfiguration(void) { return 1; }
  
  /** called at the end of initializeComponents()
   * Derived classes should call their parent class's initializeComponents() 
   * method within their own initializeComponents().
   * @return Returns 1 on success, 0 on failure. */
  virtual int postComponentInit(void) { return 1; }

  //////////////////////
  // display functions
  //////////////////////

  /// @name display-related methods
  //@ {

  /// returns 1 if a graphical display is being used
  virtual int usingDisplay(void);

  /// parses variables related to the display
  virtual int parseDisplayVariables(paramParser *p);

  /// pauses or unpauses the simulation
  virtual void setPauseState(int paused);

  /// creates and initializes the display
  virtual void initDisplay(void);

  /** updates the display to reflect the current simulation state.
   * returns 1 to indicate that the user has terminated the
   * simulation through the GUI. */
  virtual int updateDisplay(void);

  /// deletes the display
  virtual void cleanupDisplay(void);


  /// initializes the GUI
  virtual void initGUI(void);

  /// updates the GUI
  virtual int updateGUI(void);

  /// closes the GUI
  virtual void closeGUI(void);

  //@}

  //##############################
  // non-virtual functions
  //##############################

  /** initializes all evComponents whose descriptions have been parsed
   * by 'p'.  This method creates evComponents specified in p, 
   * calls evComponent::readParams() for each component, and then
   * calls evComponent::evInit() for each component.  The order of components 
   * in p is maintained so that any dependencies between components 
   * (say, that one evComponent's evInit() method is called before 
   * another's) are preserved. */
  int initializeComponents(paramParser &p);

  /// allocates and initializes metrics from metricSpecs
  int createMetricsFromSpecs(void);

  /// resets the real-time clock
  void resetTimer(void);

  /** checks the real-time clock to see if the timeout specified by
   * maxRealTime has been reached.  Returns 1 if the timeout has been
   * reached, or 0 if not.  Note: this method always returns 0 when
   * a display is being used so that leaving the simulation paused (or
   * running on a particularly slow machine) will not cause a timeout. */
  int checkTimeout(void);

  /** parses the indicated p-file and then calls evaluator::readParams
   * and evaluator::initializeComponents. */
  int initializeAll(const char *pfilename);

  /** updates evComponents and the configuration during simulation.  
   * This calls configuration::updateConstraintDynamicValues and
   * evComponent::update for each evComponent.  If shortCircuit is non-zero,
   * then any evComponent whose update() method sets violated() to -1
   * will cause an immediate return. */
  int update(int &violated, int shortCircuit);

  /** convenience function for adding an evComponent.  Adds the evComponent
   * to the end of the list of evComponents. */
  int addEvComponent(evComponent *c);

  /// returns the i'th evComponent
  evComponent *getEvComponent(int i) {
    return (evComponent *)(evComponents.list[i]);
  }

  /** Creates an evaluator and evComponents as specified in a p-file.
   * This is the easiest way to parse a p-file, create an evaluator,
   * and create and initialize a number of evComponents.  Even if you do
   * not actually need an evaluator, it is often easiest to specify
   * an evaluator (of the 'evaluator' class, not a derived class) in
   * the p-file along with any evComponents you need, as the evaluator
   * will handle initialization for the evComponents. */
  static evaluator *createEvaluatorFromFile(const char *pfilename);

  /** returns the first evComponent having the indicated label, or NULL
   * if no matching evComponent was found. */
  evComponent *getEvComponentByLabel(const char *label);
  
  /** returns the first evComponent having the given classID, or 
   * if derivedOk = 1 having the classID of a subclass. */
  evComponent *getEvComponentByClassID(int classID, int derivedOk = 1);

  /** adds all evComponents having the given classID (or classID of
   * a derived class, if derivedOk is 1) to l.  Returns 1 if any
   * matching evComponents were found, or 0 otherwise. */
  int getEvComponentsByClassID(int classID, ptrList *l, int derivedOk = 1);

  /** A cover for getEvComponentByClassID that uses the classID for the
   * supplied class name and typecasts the returned result. */
#define getEvComponentByClassName(ev, classname, derivedOk)\
  (classname* )ev->getEvComponentByClassID(classname::staticClassID, derivedOk)

  /** A cover for getEvComponentsByClassID that uses the classID for the
   * supplied class name. */
#define getEvComponentsByClassName(classname, l, derivedOk)\
  getEvComponentsByClassID(classname::staticClassID, l, derivedOk)

  /// returns the i'th metric
  metric *getMetric(int i) { return (metric *)(metrics.list[i]); }

  /// returns the first metric with given class name
  metric *getMetricByClassName(const char *className);

  /// returns the i'th task parameter
  taskParamRecord *getTaskParam(int i) { 
    return (taskParamRecord *)(taskParamRecs.list[i]); 
  }

  /// returns the number of task parameters
  int numTaskParams(void) { return taskParamRecs.n; }

  /** prints the metrics, including the evaluations for the current
   * configuration. */
  void printMetrics(FILE *fp);

  /// Cover function for getMetricByClassName that does typecasting
  #define getMetricByName(name) ((name *)getMetricByClassName(#name));
};

int initializeEvalDB(void);
extern synDisplay *theSynDisplay;
extern synDisplay *createSynDisplay(evaluator *ev);

#endif /* INCevaluator_h */


