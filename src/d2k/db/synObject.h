#ifndef INCsynObject_h
#define INCsynObject_h

#include <synMacros.h>

enum { 
  SO_NONE = -1,       // print nothing
  SO_ERRORS = 0,      // only print errors
  SO_WARNINGS = 1,    // errors, warnings
  SO_INFO = 2,        // errors, warnings, occasional useful data
  SO_DEBUG = 3,       // full output; lots of data spewed (every sim step)
  SO_ULTRASPEW = 4    // hope you have lots of free disk space
};

class synObject {
protected:
  synObject(void) { objectID = -1; verboseLevel = SO_ERRORS; }
public:
  static int staticClassID;

  int objectID;  // for general-purpose use 
  int verboseLevel;  // 0 = fatal errors, 1 = error+warnings, 2 = all

  virtual ~synObject(void) {}

  virtual const char *className(void) const = 0;
  virtual synObject *copy(void) const = 0;
  virtual int isOfType(int typeNum, int derivedOk) {
    return (typeNum == staticClassID);
  }
  static int setStaticClassID(void) {
    if (staticClassID <= 0) staticClassID = nextClassID++;
    return staticClassID;
  }
};

typedef int (*classInitFP)(void);
typedef const char *(*classNameFP)(void);
typedef int (*classSetIDFP)(void);
typedef synObject *(*classConstructorFP)(void);

#endif /* INCsynObject_h */
