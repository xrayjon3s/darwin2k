#ifndef INCpmComponent_h
#define INCpmComponent_h

#include <synObject.h>

class ptrList;
class paramParser;
class configuration;
class param;

class pmComponent : public synObject {
protected:
  pmComponent(void) { label = NULL; }
  
public:
  const char *label;

  //////////////////////////////////////////////////////////////////////
  // virtual int readParams(paramParser *parser) 
  //   reads parameters which don't depend on cfg.
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int readParams(paramParser *parser) { return 1; }
};

#endif /* INCpmComponent_h */
