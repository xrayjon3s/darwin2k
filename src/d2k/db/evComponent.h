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
//   $Id: evComponent.h,v 1.11 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: evComponent.h,v $
//   Revision 1.11  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.10  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################


#ifndef INCd2kComponent_h
#define INCd2kComponent_h

#ifdef D2K_INTERNAL
# include <synObject.h>
#else
# include <darwin2k/synObject.h>
#endif

class ptrList;
class paramParser;
class configuration;
class evaluator;
class param;
class taskParamRecord;

/** base class for modular simulation components. */
class d2kComponent : public synObject {
protected:
  d2kComponent(void) { cfg = NULL; label = NULL; ev = NULL; active = 1; }

public:
  /** the evaluator to which the d2kComponent belongs.  This is not set
   * until simInit() is called. */
  evaluator *ev;

  /** the configuration being evaluated.  This is not set until init()
   * is called. */
  configuration *cfg;

  /// the d2kComponent's (optional) label
  const char *label;

  /// indicates whether the d2kComponent is active.
  int active;

  MAKE_ABSTRACT_COVER_FUNCTIONS(d2kComponent);
  DECLARE_PARENT_CLASS(synObject);

  /** reads parameters from a paramParser's current context.  Normally,
   * this method is called by the evaluator and the parameters for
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
  virtual int readParams(paramParser *parser) { return 1; }

  /** reads task parameters and sets corresponding variables.
   * Derived classes should call their parent class's setVariables method
   * within their own setVariables(). 
   *
   * The order in which setVariables() is called for all d2kComponents is 
   * the same as the order in which the d2kComponents occur in the p-file.
   *
   * @return 1 on success, 0 on failure 
   */
  virtual int setVariables(const ptrList *taskParamRecs) { return 1; }

  
  /** 
   * performs initialization dependent on the evaluator and other
   *  d2kComponents.  This method is called by the evaluator after
   *  instantiating all d2kComponents and calling their readParams() 
   *  methods.  Derived should call base class's simInit() methods from
   *  within their own.
   *
   * The order in which simInit() is called for all d2kComponents is 
   * the same as the order in which the d2kComponents occur in the p-file.
   *
   * @return returns 1 on success, 0 on failure
   */
  virtual int simInit(evaluator *Ev) { ev = Ev; return 1; }

  /**
   * Performs initialization dependent on the configuration.
   * This method is called by the evaluator before beginning each
   * simulation.  Derived classes should call their parent class's
   * init() method from within their own.  The order in which
   * init() is called for all d2kComponents is the same as the order
   * in which the d2kComponents occur in the p-file.
   * @return  returns 1 on success, 0 on failure
   */
  virtual int init(ptrList *Cfgs) { cfg = Cfg; return 1; }

  /** performs cleanup for items allocated by init() or during simulation.
   *   This method should do nothing if cfg is NULL.  This method is
   *   called by the evaluator after each simulation.
   *
   *  @return returns 1 on success, 0 on failure
   */
  virtual int cleanup(void) { cfg = NULL; return 1; }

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
  virtual int update(int &violated) { violated = 0; return 1; }
};


/** a record for storing task parameters.  task parameters are associated
 * with each configuration, yet are used by evaluators and d2kComponents.
 * This allows the synthesizer to vary properties that are not part of
 * a configuration, such as controller gains. */
class taskParamRecord {
public:
  /** the name of the d2kComponent that uses the task parameter, or NULL
   * if the task parameter is for the evaluator. */
  const char *evCompName;

  /** the name of the variable represented by the task parameter.  The
   * d2kComponent or evaluator using the task parameter is responsible
   * for determining the use of the task parameter on the basis of varName. */
  const char *varName;

  /** the d2kComponent that uses the task parameter, or NULL if the 
   * task parameter is for the evaluator */
  d2kComponent *c;

  /// the param giving the task parameter's value
  param *p;

  /// constructor
  taskParamRecord(void) {
    evCompName = varName = NULL;
    c = NULL;
    p = NULL;
  }

  /// destructor.
  ~taskParamRecord(void) {
    if (evCompName) delete [] evCompName;
    if (varName) delete [] varName;
  }
};

#endif /* INCd2kComponent_h */
