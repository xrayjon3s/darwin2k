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
//   $Id: templateEval.h,v 1.6 2002/01/25 23:27:10 xrayjones Exp $
//
// Change history:
//   $Log: templateEval.h,v $
//   Revision 1.6  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCtemplateEval_h
#define INCtemplateEval_h

#include <evaluator.h>

class templateEvaluator : public evaluator {
 public:
  templateEvaluator(void);
  ~templateEvaluator(void);

  MAKE_COVER_FUNCTIONS(templateEvaluator);
  DECLARE_PARENT_CLASS(evaluator);

  ///////////////////////////////////////////////////////
  // virtual functions - these should call base class's
  // corresponding member functions before body of function
  ///////////////////////////////////////////////////////

  // reads evaluator-specific parameters from fname
  virtual int readParams(const char *fname);

  // called at the end of initializeComponents() (after readParams)
  virtual int postComponentCreationHook(void);

  // allocates memory, sets initial configuration state
  virtual int init(std::vector<configuration *> *cfgs);

  // setVariables is called after init(cfgs)
  virtual int setVariables(const std::vector<param *> *taskParams);

  // called after evaluateConfiguration to free memory allocated in init()
  virtual int cleanup(void);

  // evaluates the configuration set by init()
  virtual int evaluateConfiguration(void);

  //////////////////////
  // display functions
  //////////////////////
  virtual int usingDisplay(void);
  virtual int parseDisplayVariables(paramParser *p);
  virtual void setPauseState(int paused);
  virtual void initDisplay(void);
  virtual int updateDisplay(void);

  virtual void initGUI(void);
  virtual int updateGUI(void);
  virtual void closeGUI(void);
};

class templateEvComponent : public d2kComponent {
 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(templateEvComponent);
  DECLARE_PARENT_CLASS(d2kComponent);

  //////////////////////////////////////////////////////////////////////
  // virtual int readParams(paramParser *parser)
  //   reads parameters which don't depend on cfg.
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int readParams(paramParser *parser);

  //////////////////////////////////////////////////////////////////////
  // virtual int setVariables(const std::vector<param *> *taskParamRecs)
  //   reads value for variable indicated by varName from parameter p
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int setVariables(const std::vector<param *> *taskParamRecs);

  //////////////////////////////////////////////////////////////////////
  // virtual int simInit(evaluator *ev)
  //   performs initialization dependent on ev - should call base class's
  //   simInit() function.  this function is called once after all
  //   d2kComponents have been created, and allows evComponents to
  //   interface to each other (since ev contains a list of d2kComponents)
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int simInit(evaluator *Ev);

  //////////////////////////////////////////////////////////////////////
  // virtual int init(std::vector<configuration *> *Cfgs)
  //   performs initialization dependent on cfg - should call base class's
  //   init() function.  this function is called each time a new cfg
  //   is evaluated.
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int init(std::vector<configuration *> *Cfgs);

  //////////////////////////////////////////////////////////////////////
  // virtual int cleanup(void) { cfg = NULL; }
  //   performs cleanup dependent on cfg - should call base class's cleanup
  //   function, and should do nothing if cfg is NULL.  do not call this
  //   from a derived class's destructor; it should be called before
  //   the destructor, after each cfg has been evaluated.
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int cleanup(void);

  //////////////////////////////////////////////////////////////////////
  // virtual int update(int &violated) { return 1; }
  //   this function is called each time step of simulation to
  //   allow the d2kComponent to update state-dependent variables
  //////////////////////////////////////////////////////////////////////
  virtual int update(void);
};

#endif /* INCtemplateEval_h */
