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
//   $Id: d2kSimulator.h,v 1.5 2002/01/26 19:37:23 xrayjones Exp $
//
// Change history:
//   $Log: d2kSimulator.h,v $
//   Revision 1.5  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.4  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++ - causes doc++ to parse the comments in this file */


#ifndef INCd2kSimulator_h
#define INCd2kSimulator_h

#ifdef D2K_INTERNAL
# include <ptrList.h>
# include <synObject.h>
# include <d2kComponent.h>
#else
# include <darwin2k/ptrList.h>
# include <darwin2k/synObject.h>
# include <darwin2k/d2kComponent.h>
#endif

class dynamicSystem;
class path;
class configuration;
class d2kSimulator;
class collisionDetector;
class controller;
class dynoSolver;
class paramParser;
class taskParamRecord;
class synDisplay;
class uniformField;

extern paramParser theSimParser;

/* @name d2kSimulator.h - Class definitions for d2kSimulator base class.
 * @doc This header file (src/d2k/eval/d2kSimulator.h) contains the definition
 * for the d2kSimulator class, which serves as a container and coordinator
 * for configurations and simulation components.
 */

/** base class for robot simulation and evaluation.  D2kSimulators perform
 * simulation book-keeping (such as allocating dynamicSystems and 
 * instantiating configurations), coordinate multiple d2kComponents,
 * and keep track of the metrics being used to evaluate configurations.
 * <p>
 * All of the above functionality is present in the d2kSimulator base
 * class.  Derived classes can take advantage of this functionality
 * while overriding the evaluateConfiguration() method, which allows
 * the user to write application-specific simulation control (such
 * as sequentially simulating multiple scenarios, or changing
 * controllers as the simulation progresses).  If no special interactions
 * with (or between) d2kComponents is required, then the user
 * can just use the d2kSimulator to perform initialization and bookkeeping.
 * In this case, the user can access the d2kSimulator's dynamicSystem (ds)
 * to control the physical simulation directly.
 * <p>
 * <u>Virtual methods for derived classes</u>
 * Derived d2kSimulators may override the following methods:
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
 * Users writing their own d2kSimulator class should start with (or at least look
 * at) the dummy versions created by darwin2k-makemod.
 */
class d2kSimulator : public synObject {
public:
  /// the dynamicSystems used for simulation
  dynamicSystem *ds;

  /// when only one configuration is used, cfg points to it
  configuration *cfg;

  /// list of configurations
  ptrList cfgs;

  /** a list of d2kComponents.  d2kComponents are added to the list in the
   * order they appear in the p-file, and the init() and simInit() methods
   * will be called for the d2kComponents in the same order. */
  ptrList d2kComponents;

  /// desired stepsize for calls to dynamicSystem::stepForward
  double dt;

  /// the maximum wall-clock time to allow for a simulation
  double maxRealtime;

  /** indicates whether a display should be used, if compiled with display
   * capabilities */
  int useDisplay;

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

  MAKE_COVER_FUNCTIONS(d2kSimulator);
  DECLARE_PARENT_CLASS(synObject);

  /// constructor
  d2kSimulator(void);

  /// destructor
  virtual ~d2kSimulator(void);

  //###########################
  // virtual functions
  //###########################

  /** reads d2kSimulator-specific parameters from fname.
   * Derived classes should call their parent class's init() method within 
   * their own init().  */

  virtual int readParams(const char *fname);

  /** allocates memory, instantiates the configuration, and sets 
   * initial configuration state.  Derived classes should call
   * their parent class's init() method within their own init().  */

  virtual int init(ptrList *cfgs);

  /** called after evaluateConfiguration to free memory allocated in init().
   * Derived classes should call their parent class's cleanup() method 
   * within their own cleanup(). 
   * @return Returns 1 on success, 0 on failure. */

  virtual int cleanup(void);

  /** Deletes the d2kSimulator's dynamic system and cleans up any
   * dangling pointers to dyno objects.  This should be called after
   * d2kSimulator::cleanup and after deleting the configuration.  Derived
   * classes do not normally need to provide this method, but those that
   * do should perform their own cleanup before calling their parent
   * class's dynoCleanup() method. */

  virtual int dynoCleanup(void);

  /** Returns the minimum number of configurations required for the
   * simulator.  Defaults to 1, but derived classes can override.
   */
  virtual int minCfgs(void) const { return 1; }

  /** Returns the maximum number of configurations required for the 
   * simulator, or -1 if there is no maximum.  Defaults to -1, but
   * derived classes can override.
   */
  virtual int maxCfgs(void) const { return -1;}

  //##############################
  // hooks for derived classes
  //##############################

  /// @name Hooks for derived classes
  //@{

  /** A hook that gets called at the end of readParams().
   * Derived classes should call their parent class's 
   * createComponents() method at the end of their own createComponents().
   * @return Returns 1 on success, 0 on failure. */

  virtual int postComponentCreationHook(void) { return 1; }

  /** A hook that gets called after calling d2kComponent::init() for
   * all components */

  virtual int postCfgInitHook(void) { return 1; }

  /// A hook that gets called after all cfgComponents have been initialized

  virtual int postCfgComponentInitHook(void) { return 1; }

  //##############################
  // non-virtual functions
  //##############################

  /** creates and initializes all d2kComponents whose descriptions 
   * have been parsed by 'p'.  This method creates d2kComponents 
   * specified in p, calls d2kComponent::readParams() for each component, 
   * and then calls d2kComponent::simInit() for each component.  The 
   * order of components in p is maintained so that any dependencies 
   * between components (say, that one d2kComponent's simInit() method 
   * is called before another's) are preserved. */

  virtual int createComponents(paramParser &p);

  /// resets the real-time clock
  void resetTimer(void);

  /** checks the real-time clock to see if the timeout specified by
   * maxRealTime has been reached.  Returns 1 if the timeout has been
   * reached, or 0 if not.  Note: this method always returns 0 when
   * a display is being used so that leaving the simulation paused (or
   * running on a particularly slow machine) will not cause a timeout. */

  int checkTimeout(void);

  /** parses the indicated p-file and then calls d2kSimulator::readParams
   * and d2kSimulator::createComponents. */

  virtual int initializeAll(const char *pfilename);

  /** main simulation loop.  This may be overridden by derived classes.
   * evaluators are expected to override evaluator::evaluateConfiguration()
   * instead of this method. 
   */
  virtual int doSimulation(void);

  /** updates d2kComponents and the configuration during simulation.  
   * This calls configuration::updateConstraintDynamicValues and
   * d2kComponent::update for each d2kComponent.  If shortCircuit is non-zero,
   * then any d2kComponent whose update() method sets violated() to -1
   * will cause an immediate return. */

  virtual int update(int &violated, int shortCircuit);

  /** convenience function for adding an d2kComponent.  Adds the d2kComponent
   * to the end of the list of d2kComponents. */

  virtual int addComponent(d2kComponent *c);

  //##############################
  // display functions
  //##############################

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

  /// returns the i'th d2kComponent

  d2kComponent *getComponent(int i) {
    return (d2kComponent *)(d2kComponents(i));
  }

  configuration *getCfg(int i) {
    return (configuration *)(cfgs(i));
  }

  const configuration *getCfg(int i) const {
    return (const configuration *)(cfgs(i));
  }

  /** Creates an d2kSimulator and d2kComponents as specified in a p-file.
   * This is the easiest way to parse a p-file, create an d2kSimulator,
   * and create and initialize a number of d2kComponents.  Even if you do
   * not actually need an d2kSimulator, it is often easiest to specify
   * an d2kSimulator (of the 'd2kSimulator' class, not a derived class) in
   * the p-file along with any d2kComponents you need, as the d2kSimulator
   * will handle initialization for the d2kComponents. */

  static d2kSimulator *createD2kSimulatorFromFile(const char *pfilename);

  /** returns the first d2kComponent having the indicated label, or NULL
   * if no matching d2kComponent was found. */

  d2kComponent *getComponentByLabel(const char *label);
  
  /** returns the first d2kComponent having the given classID, or 
   * if derivedOk = 1 having the classID of a subclass. */

  d2kComponent *getComponentByClassID(int classID, int derivedOk = 1);

  /** adds all d2kComponents having the given classID (or classID of
   * a derived class, if derivedOk is 1) to l.  Returns 1 if any
   * matching d2kComponents were found, or 0 otherwise. */

  int getComponentsByClassID(int classID, ptrList *l, int derivedOk = 1);

  /** A cover for getComponentByClassID that uses the classID for the
   * supplied class name and typecasts the returned result. */

#define getD2kComponentByType(sim, classname, derivedOk)\
  (classname* )sim->getComponentByClassID(classname::staticClassID,\
	 derivedOk)

#define getComponentByType(classname, derivedOk)\
  (classname* )getComponentByClassID(classname::staticClassID,\
	 derivedOk)

  /** A cover for getComponentsByClassID that uses the classID for the
   * supplied class name. */

#define getComponentsByType(classname, l, derivedOk)\
  getComponentsByClassID(classname::staticClassID, l, derivedOk)
};

int initializeSimDB(void);
extern synDisplay *theSynDisplay;
extern synDisplay *createSynDisplay(d2kSimulator *sim);

#endif /* INCd2kSimulator_h */


