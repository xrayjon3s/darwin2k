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
  virtual int postComponentInit(void);

  // allocates memory, sets initial configuration state
  virtual int init(configuration *cfg);

  // setVariables is called after init(cfg)
  virtual int setVariables(const ptrList *taskParams);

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

class templateEvComponent : public evComponent {
public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(templateEvComponent);
  DECLARE_PARENT_CLASS(evComponent);

  //////////////////////////////////////////////////////////////////////
  // virtual int readParams(paramParser *parser) 
  //   reads parameters which don't depend on cfg.
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int readParams(paramParser *parser);

  //////////////////////////////////////////////////////////////////////
  // virtual int setVariables(const ptrList *taskParamRecs)
  //   reads value for variable indicated by varName from parameter p
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int setVariables(const ptrList *taskParamRecs);

  //////////////////////////////////////////////////////////////////////
  // virtual int evInit(evaluator *ev)
  //   performs initialization dependent on ev - should call base class's
  //   evInit() function.  this function is called once after all 
  //   evComponents have been created, and allows evComponents to
  //   interface to each other (since ev contains a list of evComponents)
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int evInit(evaluator *Ev);

  //////////////////////////////////////////////////////////////////////
  // virtual int init(configuration *Cfg) 
  //   performs initialization dependent on cfg - should call base class's
  //   init() function.  this function is called each time a new cfg
  //   is evaluated.
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int init(configuration *Cfg);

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
  // virtual int update(void) { return 1; }
  //   this function is called each time step of simulation to 
  //   allow the evComponent to update state-dependent variables
  //////////////////////////////////////////////////////////////////////
  virtual int update(void);
};

#endif /* INCtemplateEval_h */
