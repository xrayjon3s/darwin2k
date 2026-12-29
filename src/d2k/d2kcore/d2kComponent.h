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
//   $Id: d2kComponent.h,v 1.3 2003/02/12 18:45:17 xrayjones Exp $
//
// Change history:
//   $Log: d2kComponent.h,v $
//   Revision 1.3  2003/02/12 18:45:17  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.2  2002/01/31 07:51:45  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.5  2002/01/27 06:38:34  xrayjones
//   Lots of changes for multi-cfg stuff
//
//   Revision 1.4  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++ -- causes doc++ to process this file */

#ifndef INCd2kComponent_h
#define INCd2kComponent_h

#ifdef D2K_INTERNAL
#include <synObject.h>
#include <containers.h>
#else
#include <darwin2k/synObject.h>
#include <darwin2k/containers.h>
#endif

class paramParser;
class configuration;
class d2kSimulator;
class param;
class taskParamRecord;

/** A class used by d2kComponent to associate configurations with
 * configuration arguments.
 */
class cfgLabelRecord {
 public:
  // the index of the configuration (corresponding to getCfgName(i))
  int argNum;

  // the label for the configuration
  const char *label;

  // the configuration whose label matches 'label'
  configuration *cfg;

  /** constructor.  Makes a copy of Label (or leaves label = NULL),
   * but just copies the pointer to Cfg */
  cfgLabelRecord(int ArgNum, const char *Label, configuration *Cfg = NULL) {
    argNum = ArgNum;
    label = copyString(Label);
    cfg = Cfg;
  }

  ~cfgLabelRecord(void) {
    if (label) delete[] label;
  }
};

/** base class for modular simulation components.
 *
 * Simuation components perform a variety of functions: for example,
 * a d2kComponent might be a controller, a payload, a terrain models, or
 * a timer that triggers a callback function, among other things.
 * <p>
 * d2kComponents can be explicitly created by user-defined code, or can
 * be created dynamically via a parameter file.  When a d2kSimulator parses
 * a p-file, it looks for sections starting with
 * <pre>
 *
 * #component0
 * char classname[80] = "sriController";
 * char label[80] = "myController";
 * int enabled = 1;
 * ...
 * #component1
 * char classname[80] = "relativePath";
 * char label[80] = "path0";
 * int enabled = 0;
 * ...
 *
 * </pre>
 * and so on.  Each of these sections specifies a different d2kComponent,
 * with the given classname and label.  The 'enabled' variable indicates
 * whether the d2kComponent for the section should be created at all.
 * <p>
 * d2kComponents interact with configurations in different ways.  Some, like
 * a controller, may be associated only with a single configuration, while
 * others (e.g. a terrain model) may be associated with all configurations.
 * Part of the process of parsing a p-file is to correctly associate
 * configurations with d2kComponents.  There are several different ways to do
 * this:
 *
 * <ul>
 * <li>If there's only one configuration, and all of the d2kComponents can
 * work with only one configuration, then nothing special is required in
 * the p-file; all of the d2kComponents will automatically end up being
 * associated with the configuration.
 * <li>If there are multiple configurations, and all d2kComponents can
 * either work with exactly that number of configurations, or if they all
 * don't care how many configurations there are, then again, nothing special
 * is required.
 * <li>Otherwise, certain configurations need to be associated with certain
 * d2kComponents, but not with others.  This is accomplished by specifying
 * a label for each configuration in the p-file, and then specifying which
 * configurations are used for some or all of the d2kComponents.
 * A configuration label is specified in the following manner:
 * <pre>
 *
 * #cfg0
 * char label[80] = "rover";
 * ...
 *
 * #cfg1
 * char label[80] = "arm";
 * ...
 *
 *</pre>
 * Thus, the first configuration will be called 'rover' and the second 'arm'.
 * Then, suppose there are two controllers.  The configurations would be
 * associated by:
 *
 * #component0
 * char classname[80] = "roverController";
 * char cfg0[80] = "rover";
 * ...
 *
 * #component0
 * char classname[80] = "sriController";
 * char cfg0[80] = "arm";
 *
 * </pre>
 * The above p-file segment assumes that the roverController and sriController
 * class don't define specific configuration names.  For example, if a
 * certain multi-robot controller has a leader configuration and a follower
 * configuration, then it'd be easier to have the configuration variable
 * names "leader" and "follower" rather than trying to remember whether
 * "cfg0" is the leader and "cfg1" is the follower, or vice-versa.  In this
 * case, the  p-file section for the controller might look like this:
 * <pre>
 *
 * #component0
 * char classname[80] = "multicontroller";
 * char leader[80] = "rover";
 * char follower[80] = "walker";
 * ...
 *
 * </pre>
 *
 * Or, if you're sure that the first and second configurations should be
 * associated with the first and second configuration variables of the
 * multicontroller (or if the multicontroller didn't care which configuration
 * was which), then you could just eliminate the 'leader' and 'follower'
 * p-file variables.  But different d2kComponents expect different numbers
 * of configurations, and sometimes in different orders, so this may not
 * always work.
 * <p>
 * d2kComponents that can work with any number of configurations must
 * either have no configurations explicitly identified, or must have
 * the "numConfigurations" variable specified, in which case the values for
 * the configuration variables from 0 to numConfigurations-1 will be
 * read from the p-file.  (Otherwise, there's no way of knowing how many
 * variables to try to read.)  It is up to each d2kComponent class to define
 * the behavior of one or more of the variables are not specified; it may
 * be okay for some, but not for others.
 *
 * Finally, while it's a good idea to know the specific behavior of the
 * d2kComponents you're using, there are two general rules to keep in mind:
 * <ul>
 * <li> When in doubt, be maximally specific with configuration variables
 * <li> If there's only one configuration, you probably don't need the
 * configuration variables
 * </ul>
 *
 **/
class d2kComponent : public synObject {
  friend class d2kSimulator;

 protected:
  d2kComponent(void) {
    cfg = NULL;
    label = NULL;
    sim = NULL;
    active = 1;
  }

  d2kComponent(const d2kComponent &) = delete;
  d2kComponent &operator=(const d2kComponent &) = delete;

 public:
  /** the d2kSimulator to which the d2kComponent belongs.  This is not set
   * until simInit() is called. */
  d2kSimulator *sim;

  /** the configuration associated with the component, if only 1 cfg is
   * being used, or NULL if there are multiple cfgs.
   * This is not set until init() is called. */
  configuration *cfg;

  /* the list of configurations being used, set during init() */
  std::vector<configuration *> cfgs;

  /* the cfgLabelRecords containing the cfgLabels specified for the
   * d2kComponent in the p-file, and, after init() has been called, the
   * associated configurations.  If cfgLabels.n is zero, then no labels
   * were specified in the p-file.
   */
  std::vector<std::unique_ptr<cfgLabelRecord>> cfgLabels;

  /// the d2kComponent's (optional) label
  const char *label;

  /// indicates whether the d2kComponent is active.
  int active;

  MAKE_ABSTRACT_COVER_FUNCTIONS(d2kComponent);
  DECLARE_PARENT_CLASS(synObject);

  /** Returns the minimum number of configurations required for the
   * component.  Defaults to 1, but derived classes can override.
   */
  virtual int minCfgs(void) const { return 1; }

  /** Returns the maximum number of configurations required for the
   * component, or -1 if there is no maximum.  Defaults to -1, but
   * derived classes can override.
   */
  virtual int maxCfgs(void) const { return -1; }

  /** Returns a pointer to a string containing the name of the i'th
   * configuration.  The default is cfg[i], minus the brackets.
   * A string parameter with name getCfgName(i) will be read from
   * the paramParser; the value of the variable should be the label of the
   * configuration to associate with cfgs[i].  For example, if
   * getCfgName(0) returns "roverCfg", then part of the p-file should
   * look like this:
   * <pre>
   *
   * #cfg0
   * char label[80] = "configurationA";
   * ...
   * #component0
   * char classname[80] = "myComponent";
   * char roverCfg[80] = "configurationA";
   *
   * </pre>
   * If getCfgName() is not overridden by a derived class, then the
   * variable name would be cfg0 instead of roverCfg.  cfg0, cfg1, ... can
   * always be used, regardless of whether getCfgName() is overridden.
   * <p>
   * If no configurations are explicitly specified in the component section
   * of the p-file, then the list of configurations will be used as-is
   * from the evaluator.
   *
   * Finally, getCfgName may return a pointer to a static array, so do
   * not expect the contents of the string pointed to by getCfgName()
   * to remain unchanged over multiple calls.
   */
  virtual const char *getCfgName(int i);

  /** reads parameters from a paramParser's current context.  Normally,
   * this method is called by the d2kSimulator and the parameters for
   * a given d2kComponent go in a section starting with:
   * <pre>
    #d2kComponent{int}
    char class[80] = "{classname}";
    char label[80] = "{your_label}";
    int enabled = 1;
    ...
    </pre>
   * Setting enabled to '0' will cause the entire section to be
   * ignored.  Any class-specific parameters follow the header given
   * above.  Derived classes can override this method, but should
   * call their parent class's method in their own implementation.
   *
   * The order in which setVariables() is called for all d2kComponents is
   * the same as the order in which the d2kComponents occur in the p-file.
   *
   * @return 1 on success, 0 on failure
   */
  virtual int readParams(paramParser *parser);

  /** reads task parameters and sets corresponding variables.
   * Derived classes should call their parent class's setVariables method
   * within their own setVariables().
   *
   * The order in which setVariables() is called for all d2kComponents is
   * the same as the order in which the d2kComponents occur in the p-file.
   *
   * @return 1 on success, 0 on failure
   */
  virtual int setVariables(
      const std::vector<taskParamRecord *> *taskParamRecs) {
    return 1;
  }

  /**
   * performs initialization dependent on the d2kSimulator and other
   *  d2kComponents.  This method is called by the d2kSimulator after
   *  instantiating all d2kComponents and calling their readParams()
   *  methods.  Derived should call base class's simInit() methods from
   *  within their own.
   *
   * The order in which simInit() is called for all d2kComponents is
   * the same as the order in which the d2kComponents occur in the p-file.
   *
   * @return returns 1 on success, 0 on failure
   */
  virtual int simInit(d2kSimulator *Sim) {
    sim = Sim;
    return 1;
  }

  /**
   * Performs initialization dependent on configurations.
   * This method is called by the d2kSimulator before beginning each
   * simulation.  Derived classes should call their parent class's
   * init() method <b>at the beginning</b> of their own.  The order in which
   * init() is called for all d2kComponents is the same as the order
   * in which the d2kComponents occur in the p-file.
   * <p>
   * The following descriptiong of configuration association may be a bit
   * unclear, but the guiding principle is this: allow a minimum of
   * specification information if it's possible to do an obvious 'right thing',
   * but also allow full specification if the user so desires.  Keeping this
   * in mind is probably more useful than understanding all the details.
   * <p>
   * After a derived class calls d2kComponent::init, cfgLabels
   * will be initialized to contain cfgLabelRecords for those configurations
   * that were explicitly associated with the d2kComponent. The 'cfg' entry of
   * each cfgLabelRecord will be set to point to the configuration with label
   * matching the value of 'label', and the record's argNum will be set to
   * indicate which configuration variable was set.  However, if there was an
   * error of any sort (as evidenced by a return value of zero), then
   * cfgLabels may not have been properly initialized.
   * <p>
   * Additionally, if any configurations were explicitly associated with
   * the d2kComponent, then 'cfgs' will contain pointers to only those
   * configurations.  Otherwise, cfgLabels.n will be zero and 'cfgs' will
   * contain all of the configurations known to the d2kSimulator.  If there
   * is a single, non-ambiguous configuration, then it will be assigned to
   * 'cfg'.
   * <p>
   * if the derived class's forceCfgResoultion method returns 1, then all
   * configuration associations must be resolved in d2kComponent::init();
   * if d2kComponent::init() can't figure out which configurations are
   * associated with the component, then an error will occur and the method
   * will return 0.
   *
   * <p>
   * If there is a known error condition, such as fewer than minCfgs()
   * configurations passed by the d2kSimulator or a bad valued for a cfgLabel
   * was specifiedc, then an error message will be printed and 0 will be
   * returned.
   * <p>
   * In the case that two configuration variables have the same value
   * (e.g. the same configuration has been associated with multiple
   * cfgLabels), cfgs will not contain any duplicate entries
   *
   * @return  returns 1 on success, 0 on failure
   */
  virtual int init(std::vector<configuration *> *Cfgs);

  /**
   * indicates whether configuration associations should be forced to be
   * resolved during readParams() and init().
   * @see d2kComponent::init
   */
  virtual int forceCfgResolution(void) { return 1; }

  /** performs cleanup for items allocated by init() or during simulation.
   *   This method should do nothing if cfg is NULL.  This method is
   *   called by the d2kSimulator after each simulation.  Additionally,
   *   derived classes should call their parent class's cleanup() method
   *   at some point during their own cleanup().  Note that if the derived
   *   class is relying on any data from its parent class to remain valid,
   *   then the inherited cleanup() should probably be called at the end of
   *   the derived class's cleanup().
   *
   *  @return returns 1 on success, 0 on failure
   */
  virtual int cleanup(void);

  /** a virtual method called after every simulation time step.  Derived
   * classes should override this method and observe the following API:
   * - If a violation occurs and the simulation should be backed up
   * to an earlier state, violated should be set to -1.  violated should
   * be set to 0 if there are no violated states defined for the component,
   * or if the component is on the edge of a violated state.  Otherwise,
   * violated should be set to 1 to indicate that violated states exist
   * for the component, but that the system is not currenly on the edge
   * of a violation.
   *
   * @return returns 1 on success, 0 on failure
   */
  virtual int update(int &violated) {
    violated = 0;
    return 1;
  }

  virtual configuration *getCfg(int i) { return cfgs[i]; }

  virtual const configuration *getCfg(int i) const { return cfgs[i]; }

  /** returns the i'th cfgLabelRecord.  Only those cfg variables for which
   * labels were explicity specifed are maintained in cfgLabels.
   */
  virtual const cfgLabelRecord *getLabelRec(int i) const {
    return cfgLabels[i].get();
  }

  virtual cfgLabelRecord *getLabelRec(int i) { return cfgLabels[i].get(); }
};

/** a record for storing task parameters.  task parameters are associated
 * with each configuration, yet are used by d2kSimulators and d2kComponents.
 * This allows the synthesizer to vary properties that are not part of
 * a configuration, such as controller gains. */
class taskParamRecord {
 public:
  /** the name of the d2kComponent that uses the task parameter, or NULL
   * if the task parameter is for the d2kSimulator. */
  const char *simCompName;

  /** the name of the variable represented by the task parameter.  The
   * d2kComponent or d2kSimulator using the task parameter is responsible
   * for determining the use of the task parameter on the basis of varName. */
  const char *varName;

  /** the d2kComponent that uses the task parameter, or NULL if the
   * task parameter is for the d2kSimulator */
  d2kComponent *c;

  /// the param giving the task parameter's value
  param *p;

  /// constructor
  taskParamRecord(void) {
    simCompName = varName = NULL;
    c = NULL;
    p = NULL;
  }

  /// destructor.
  ~taskParamRecord(void) {
    if (simCompName) delete[] simCompName;
    if (varName) delete[] varName;
  }
};

#endif /* INCd2kComponent_h */
