#ifndef INCevComponent_h
#define INCevComponent_h

#include <synObject.h>

class ptrList;
class paramParser;
class configuration;
class evaluator;
class param;
class taskParamRecord;

class evComponent : public synObject {
protected:
  evComponent(void) { cfg = NULL; label = NULL; ev = NULL; active = 1; }

public:
  evaluator *ev;
  configuration *cfg;
  const char *label;
  int active;

  MAKE_ABSTRACT_COVER_FUNCTIONS(evComponent);
  DECLARE_PARENT_CLASS(synObject);

  //////////////////////////////////////////////////////////////////////
  // virtual int readParams(paramParser *parser) 
  //   reads parameters which don't depend on cfg.
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int readParams(paramParser *parser) { return 1; }

  //////////////////////////////////////////////////////////////////////
  // virtual int setVariables(const ptrList *taskParamRecs)
  //   reads value for variable indicated by varName from parameter p
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int setVariables(const ptrList *taskParamRecs) { return 1; }

  //////////////////////////////////////////////////////////////////////
  // virtual int evInit(evaluator *ev)
  //   performs initialization dependent on ev - should call base class's
  //   evInit() function.  this function is called once after all 
  //   evComponents have been created, and allows evComponents to
  //   interface to each other (since ev contains a list of evComponents)
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int evInit(evaluator *Ev) { ev = Ev; return 1; }

  //////////////////////////////////////////////////////////////////////
  // virtual int init(configuration *Cfg) 
  //   performs initialization dependent on cfg - should call base class's
  //   init() function.  this function is called each time a new cfg
  //   is evaluated.
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int init(configuration *Cfg) { cfg = Cfg; return 1; }

  //////////////////////////////////////////////////////////////////////
  // virtual int cleanup(void) { cfg = NULL; }
  //   performs cleanup dependent on cfg - should call base class's cleanup
  //   function, and should do nothing if cfg is NULL.  do not call this
  //   from a derived class's destructor; it should be called before
  //   the destructor, after each cfg has been evaluated.  
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int cleanup(void) { cfg = NULL; return 1; }

  //////////////////////////////////////////////////////////////////////
  // virtual int update(void) { return 1; }
  //   this function is called each time step of simulation to 
  //   allow the evComponent to update state-dependent variables
  //////////////////////////////////////////////////////////////////////
  virtual int update(void) { return 1; }
};

class taskParamRecord {
public:
  const char *evCompName;
  const char *varName;
  evComponent *c;
  param *p;

  taskParamRecord(void) {
    evCompName = varName = NULL;
    c = NULL;
    p = NULL;
  }

  ~taskParamRecord(void) {
    if (evCompName) delete [] evCompName;
    if (varName) delete [] varName;
  }
};

#endif /* INCevComponent_h */
